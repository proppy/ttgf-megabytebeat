// SPDX-FileCopyrightText: © 2026 GNSS AFE + megabytebeat Authors
// SPDX-License-Identifier: Apache-2.0
//
// Hardened mixed-signal macro wrapper around XLS `megabytebeat` (`MegaBytebeatIshikai`:
// 4x 4-bit ramp ADC on ua[3:0] + 4x 8-bit ramp ADC on ua[15:12] + 24-track bytebeat +
// 8x simultaneous 8-bit R-2R DAC on ua[11:4] with 2-bit LP `side[1:0]` selector and
// 2-bit `adc_mode[1:0]` selector) in a dedicated VDD_BB power domain (shared VSS),
// clocked externally at 8.000 MHz (divided /25 via u_icg_adc to 320.000 kHz gclk_adc ->
// 1.250 kHz 8-bit ADC refresh, and /250 via u_icg to 32.000 kHz gclk -> 2.000 kHz 4-bit ADC
// refresh; /4 = 8000.000 Hz exact audio).
//
// Enable / quiet-by-default behavior:
//   * The chip_top pad for `ena` (bb_ena_pad) has internal pull-down (PD=1 driven by
//     VDD_BB-domain `vdd_bb_hi_s`), so when unconnected `ena` defaults to 0.
//   * While `ena == 0` and `rst_n == 1`, `u_clk_div` is held at 0 and the integrated clock gates
//     shut off `gclk` and `gclk_adc` completely (zero dynamic switching during GNSS operation)
//     while `analog_en == 0` combinationally clamps all 8 ADC and all 8 DAC ladders to 0 V (< 2 nA/ch).
//   * While `ena == 1`, `u_icg_adc` gates `gclk_adc` to 1 pulse per 25 `clk` cycles (320.000 kHz)
//     and `u_icg` gates `gclk` to 1 pulse per 250 `clk` cycles (32.000 kHz) so zero 8 MHz clock
//     edges reach `u_adc_ramp_8b`, `u_megabytebeat`, or the East R-2R DAC drivers.
//   * While `adc_mode[0] == 1'b0` (`00` or `10`), `adc8_en == 0` clamps all 4x 8-bit ADC ladders to 0 V (< 2 nA/ch).
//   * On a 1 -> 0 transition of `ena`, `ena_q` keeps `gclk` and `gclk_adc` alive for 1 cycle so the
//     synchronous reset inside XLS `megabytebeat` and `adc_ramp_8b` clears all FFs cleanly.
//   * Dedicated VDD_BB-domain constant outputs (vdd_bb_hi_s, vss_lo_s) drive all
//     static control pins (PD, PU) of the megabytebeat digital I/O pads, guaranteeing
//     ZERO GNSS-VDD cells on any megabytebeat net.
//   * Async digital inputs (`step_in`, `step_mode`, `t_reset`, `grain_up`, `grain_down`,
//     `side[1:0]`, `adc_mode[1:0]`) are 2-FF synchronized on `gclk` (32.000 kHz -> zero dynamic
//     switching while `ena == 0`). When their pads have internal pull-downs (`PD = vdd_bb_hi_s`),
//     leaving them unconnected defaults to free-run playback on Side A (`side = 2'b00`) in 4-bit
//     LUT baseline (`adc_mode = 2'b00`) with default 256-sample grain size (`grain_sel = 3`).

`default_nettype none

module megabytebeat_macro (
`ifdef USE_POWER_PINS
    inout  wire        VDD_BB,
    inout  wire        VSS,
`endif
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire        step_in,
    input  wire        step_mode,
    input  wire        t_reset,
    input  wire        grain_up,
    input  wire        grain_down,
    input  wire [1:0]  side,
    input  wire [1:0]  adc_mode,
    inout  wire [15:0] ua,
    output wire        vdd_bb_hi_s,
    output wire        vss_lo_s
);

    // 2-FF clk-domain reset synchronizer (async-assert, sync-deassert) so external `rst_n`
    // terminates strictly at clk-domain FFs and releases synchronously on `posedge clk` without
    // racing `u_icg`/`u_icg_adc` or the 405 sync-reset FFs on `gclk`/`gclk_adc`.
    (* keep *) reg rst_n_s0, rst_n_s1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_n_s0 <= 1'b0;
            rst_n_s1 <= 1'b0;
        end else begin
            rst_n_s0 <= 1'b1;
            rst_n_s1 <= rst_n_s0;
        end
    end

    // 2-FF clk-domain synchronizer for external `ena` pad (eliminates unsynchronized fanout into
    // ICG enables and `gclk`/`gclk_adc` sync-reset logic; 0 dynamic switching while `ena == 0`).
    (* keep *) reg ena_s0, ena_s1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ena_s0 <= 1'b0;
            ena_s1 <= 1'b0;
        end else begin
            ena_s0 <= ena;
            ena_s1 <= ena_s0;
        end
    end

    // 1-cycle flush register so `ena_s1 1 -> 0` delivers 1 final `gclk`/`gclk_adc` pulse for sync reset
    // (synchronously reset on `!rst_n_s1` to match all other internal FFs).
    reg ena_q;
    always @(posedge clk) begin
        if (!rst_n_s1)
            ena_q <= 1'b0;
        else
            ena_q <= ena_s1;
    end

    // Cascaded /25 + /10 clock divider (XLS ClkDiv250):
    //   - tick_adc: 8.000 MHz / 25  = 320.000 kHz gating u_icg_adc (gclk_adc)
    //   - tick_en:  8.000 MHz / 250 =  32.000 kHz gating u_icg     (gclk, half-phase staggered 1.50 us from tick_adc)
    wire tick_en;
    wire tick_adc;
    wire div_en_rdy;
    wire div_tick_en_vld;
    wire div_tick_adc_vld;
    clk_div u_clk_div (
        .clk            (clk),
        .reset          (!rst_n_s1),
        ._en_r          (ena_s1),
        ._en_r_vld      (1'b1),
        ._en_r_rdy      (div_en_rdy),
        ._tick_en_s     (tick_en),
        ._tick_en_s_vld (div_tick_en_vld),
        ._tick_en_s_rdy (1'b1),
        ._tick_adc_s    (tick_adc),
        ._tick_adc_s_vld(div_tick_adc_vld),
        ._tick_adc_s_rdy(1'b1)
    );

    wire clk_en     = tick_en  | (~rst_n_s1) | (ena_q & ~ena_s1);
    wire clk_adc_en = tick_adc | (~rst_n_s1) | (ena_q & ~ena_s1);
    wire gclk;
    wire gclk_adc;

`ifdef SYNTHESIS
    /* verilator lint_off PINMISSING */
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (
        .CLK (clk),
        .E   (clk_en),
        .TE  (1'b0),
        .Q   (gclk)
    );

    (* keep *) gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg_adc (
        .CLK (clk),
        .E   (clk_adc_en),
        .TE  (1'b0),
        .Q   (gclk_adc)
    );

    wire tieh_s_raw, tiel_s_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_s (.Z(tieh_s_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_8 u_bufh_s (.I(tieh_s_raw), .Z(vdd_bb_hi_s));

    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_s (.ZN(tiel_s_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_8 u_bufl_s (.I(tiel_s_raw), .Z(vss_lo_s));
    /* verilator lint_on PINMISSING */
`else
    // Behavioral equivalents of positive-edge integrated clock gates (low-phase latches)
    /* verilator lint_off LATCH */
    reg clk_en_lat;
    always @(*) begin
        if (!clk)
            clk_en_lat = clk_en;
    end
    reg clk_adc_en_lat;
    always @(*) begin
        if (!clk)
            clk_adc_en_lat = clk_adc_en;
    end
    /* verilator lint_on LATCH */
    assign gclk     = clk & clk_en_lat;
    assign gclk_adc = clk & clk_adc_en_lat;

    assign vdd_bb_hi_s = 1'b1;
    assign vss_lo_s    = 1'b0;
`endif

    wire eff_rst_n = rst_n_s1 & ena_s1;
    wire rst       = !eff_rst_n;
    wire analog_en = eff_rst_n;

    // 2-FF CDC synchronizers (`input_sync`, clocked on `gclk` = 32.000 kHz, tick_en=1) for
    // async Eurorack transport, grain-size controls, side selector & ADC mode — zero dynamic
    // switching when `ena == 0`:
    //   - step_in:       `sync_edge` emits a single-tick rising-edge pulse (`step_rising`,
    //                    `SUPPRESS_RESET_EDGE=1` suppresses spurious edges if held HIGH across reset/wake-up)
    //   - step_mode:     static mode level (`sync_level`, 0 = free-run, 1 = external grain-step)
    //   - t_reset:       active-HIGH soft reset of `t` (`sync_level`)
    //   - grain_up/down: `sync_edge` saturating increment/decrement of `grain_sel` (`0..7`,
    //                    `SUPPRESS_RESET_EDGE=1`), both high (`grain_up_lvl & grain_down_lvl`) snaps
    //                    immediately to `3` (256)
    //   - side[1:0]:     static LP bank (`0=SIDE_A`, `1=SIDE_B`, `2=BONUS`, `3=DMM`)
    //   - adc_mode[1:0]: orthogonal 2-bit ADC mode (`bit 0`: 0=4b / 1=8b bank; `bit 1`: 0=synth / 1=mirrored loopback)
    wire       step_sync_lvl, step_rising, step_sync_str;
    wire       step_mode_sync, mode_sync_edge, mode_sync_str;
    wire       t_rst_sync, trst_sync_edge, trst_sync_str;
    wire       grain_up_lvl, grain_up_rising, grain_up_str;
    wire       grain_down_lvl, grain_down_rising, grain_down_str;
    wire [1:0] side_sync;
    wire       side0_sync_edge, side0_sync_str;
    wire       side1_sync_edge, side1_sync_str;
    wire [1:0] adc_mode_sync;
    wire       adc_mode0_edge, adc_mode0_str;
    wire       adc_mode1_edge, adc_mode1_str;

    input_sync #(.PULSE_STRETCH(1), .SUPPRESS_RESET_EDGE(1)) u_sync_step (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (step_in),
        .sync_level     (step_sync_lvl),
        .sync_edge      (step_rising),
        .sync_stretched (step_sync_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_mode (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (step_mode),
        .sync_level     (step_mode_sync),
        .sync_edge      (mode_sync_edge),
        .sync_stretched (mode_sync_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_trst (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (t_reset),
        .sync_level     (t_rst_sync),
        .sync_edge      (trst_sync_edge),
        .sync_stretched (trst_sync_str)
    );
    input_sync #(.PULSE_STRETCH(1), .SUPPRESS_RESET_EDGE(1)) u_sync_grain_up (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (grain_up),
        .sync_level     (grain_up_lvl),
        .sync_edge      (grain_up_rising),
        .sync_stretched (grain_up_str)
    );
    input_sync #(.PULSE_STRETCH(1), .SUPPRESS_RESET_EDGE(1)) u_sync_grain_down (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (grain_down),
        .sync_level     (grain_down_lvl),
        .sync_edge      (grain_down_rising),
        .sync_stretched (grain_down_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_side0 (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (side[0]),
        .sync_level     (side_sync[0]),
        .sync_edge      (side0_sync_edge),
        .sync_stretched (side0_sync_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_side1 (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (side[1]),
        .sync_level     (side_sync[1]),
        .sync_edge      (side1_sync_edge),
        .sync_stretched (side1_sync_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_adc_mode0 (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (adc_mode[0]),
        .sync_level     (adc_mode_sync[0]),
        .sync_edge      (adc_mode0_edge),
        .sync_stretched (adc_mode0_str)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_adc_mode1 (
        .clk            (gclk),
        .rst            (rst),
        .tick_en        (1'b1),
        .async_in       (adc_mode[1]),
        .sync_level     (adc_mode_sync[1]),
        .sync_edge      (adc_mode1_edge),
        .sync_stretched (adc_mode1_str)
    );

    // Encode synchronized grain controls into `GrainCmd : u2`:
    //   2'b00 = HOLD, 2'b01 = UP, 2'b10 = DOWN, 2'b11 = RESET (both high or simultaneous rising).
    wire       grain_both = (grain_up_lvl & grain_down_lvl) | (grain_up_rising & grain_down_rising);
    wire [1:0] grain_cmd  = {grain_both | grain_down_rising, grain_both | grain_up_rising};

    // Standalone 4x 8-bit ramp ADC controller on clock-gated 320.000 kHz gclk_adc (8.000 MHz / 25):
    //   - 256-step sweep -> 0.800 ms (1.250 kHz) CV refresh on ua[15:12]
    //   - Clamped to 0 V (step_eff = 8'hFF, < 2 nA/ch) whenever !analog_en or adc_mode_sync[0] == 0
    //     (i.e. both 4-bit modes: 00 = 4b synth, 10 = 4b mirrored loopback)
    wire        adc8_en         = analog_en & adc_mode_sync[0];
    wire [31:0] adc8b_in_packed = {7'b0, ua[15], 7'b0, ua[14], 7'b0, ua[13], 7'b0, ua[12]};
    wire        adc8_en_rdy;
    wire        adc8_in_rdy;
    wire [31:0] params_8b;
    wire        params_8b_vld;

    adc_ramp_8b u_adc_ramp_8b (
        .clk             (gclk_adc),
        .reset           (rst),
        ._en_r           (adc8_en),
        ._en_r_vld       (1'b1),
        ._en_r_rdy       (adc8_en_rdy),
        ._adc_in_r       (adc8b_in_packed),
        ._adc_in_r_vld   (1'b1),
        ._adc_in_r_rdy   (adc8_in_rdy),
        ._params_8b_s    (params_8b),
        ._params_8b_s_vld(params_8b_vld),
        ._params_8b_s_rdy(1'b1)
    );

    // Fused XLS core runs 1:1 on clock-gated 32.000 kHz gclk (8.000 MHz / 250):
    //   - 16-step 4-bit ramp ADC sweep -> 32.000 kHz / 16 = 2.000 kHz CV update rate (ua[3:0])
    //   - Consumes latched 4x 8-bit ADC parameters (`params_8b`) from synchronous 320 kHz domain
    //   - 24-track bytebeat synth advances every 4 ticks -> 32.000 kHz / 4 = 8000.000 Hz exact audio
    //   - 8x simultaneous 8-bit poly R-2R DACs on ua[11:4] selected by `side_sync[1:0]`
    wire [15:0]  adc_in_packed = {3'b0, ua[3], 3'b0, ua[2], 3'b0, ua[1], 3'b0, ua[0]};
    wire [191:0] pcm_bus;
    wire         pcm_vld;
    wire         dac_vld;
    wire         en_rdy;
    wire         step_rdy;
    wire         step_mode_rdy;
    wire         t_rst_rdy;
    wire         adc_rdy;
    wire         side_rdy;
    wire         adc_mode_rdy;
    wire         params_8b_rdy;
    wire         grain_cmd_rdy;

    megabytebeat u_megabytebeat (
        .clk             (gclk),
        .reset           (rst),
        ._en_r           (analog_en),
        ._en_r_vld       (1'b1),
        ._en_r_rdy       (en_rdy),
        ._step_r         (step_rising),
        ._step_r_vld     (1'b1),
        ._step_r_rdy     (step_rdy),
        ._step_mode_r    (step_mode_sync),
        ._step_mode_r_vld(1'b1),
        ._step_mode_r_rdy(step_mode_rdy),
        ._t_rst_r        (t_rst_sync),
        ._t_rst_r_vld    (1'b1),
        ._t_rst_r_rdy    (t_rst_rdy),
        ._adc_in_r       (adc_in_packed),
        ._adc_in_r_vld   (1'b1),
        ._adc_in_r_rdy   (adc_rdy),
        ._side_r         (side_sync),
        ._side_r_vld     (1'b1),
        ._side_r_rdy     (side_rdy),
        ._adc_mode_r     (adc_mode_sync),
        ._adc_mode_r_vld (1'b1),
        ._adc_mode_r_rdy (adc_mode_rdy),
        ._params_8b_r    (params_8b),
        ._params_8b_r_vld(1'b1),
        ._params_8b_r_rdy(params_8b_rdy),
        ._grain_cmd_r    (grain_cmd),
        ._grain_cmd_r_vld(1'b1),
        ._grain_cmd_r_rdy(grain_cmd_rdy),
        ._pcm_s          (pcm_bus),
        ._pcm_s_vld      (pcm_vld),
        ._pcm_s_rdy      (1'b1),
        ._dac_s          (ua[11:4]),
        ._dac_s_vld      (dac_vld),
        ._dac_s_rdy      (1'b1)
    );

    wire _unused = &{
        pcm_bus, pcm_vld, dac_vld, en_rdy, step_rdy, step_mode_rdy, t_rst_rdy,
        adc_rdy, side_rdy, adc_mode_rdy, params_8b_rdy, grain_cmd_rdy,
        div_en_rdy, div_tick_en_vld, div_tick_adc_vld,
        adc8_en_rdy, adc8_in_rdy, params_8b_vld,
        step_sync_lvl, step_sync_str, mode_sync_edge, mode_sync_str, trst_sync_edge, trst_sync_str,
        grain_up_str, grain_down_str,
        side0_sync_edge, side0_sync_str, side1_sync_edge, side1_sync_str,
        adc_mode0_edge, adc_mode0_str, adc_mode1_edge, adc_mode1_str,
        1'b0
    };

endmodule

`default_nettype wire
