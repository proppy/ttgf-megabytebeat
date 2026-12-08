// SPDX-FileCopyrightText: © 2026 GNSS AFE + megabytebeat Authors
// SPDX-License-Identifier: Apache-2.0
//
// Hardened mixed-signal macro wrapper around XLS `megabytebeat` (`MegaBytebeatIshikai`:
// 4x 4-bit ramp ADC on ua[3:0] + 5-track bytebeat + 5x simultaneous 8-bit R-2R DAC on ua[8:4])
// in a dedicated VDD_BB power domain (shared VSS), clocked externally at 8.000 MHz
// (divided /250 via u_icg to 32.000 kHz gclk -> 2.000 kHz ADC CV refresh; /4 = 8000.000 Hz exact audio).
//
// Enable / quiet-by-default behavior:
//   * The chip_top pad for `ena` (bb_ena_pad) has internal pull-down (PD=1 driven by
//     VDD_BB-domain `vdd_bb_hi_s`), so when unconnected `ena` defaults to 0.
//   * While `ena == 0` and `rst_n == 1`, `u_clk_div` is held at 0 and the integrated clock gate
//     shuts off `gclk` completely (zero dynamic switching during GNSS operation) while
//     `analog_en == 0` combinationally clamps all 4 ADC and all 5 DAC ladders to 0 V (< 2 nA/ch).
//   * While `ena == 1`, `u_icg` gates `gclk` to 1 pulse per 250 `clk` cycles (32.000 kHz)
//     so zero 8 MHz clock edges reach `u_megabytebeat` or the East R-2R DAC drivers.
//   * On a 1 -> 0 transition of `ena`, `ena_q` keeps `gclk` alive for 1 cycle so the
//     synchronous reset inside XLS `megabytebeat` clears all FFs cleanly before `gclk` stops.
//   * Dedicated VDD_BB-domain constant outputs (vdd_bb_hi_s, vss_lo_s) drive all
//     static control pins (PD, PU) of the megabytebeat South digital I/O pads, guaranteeing
//     ZERO GNSS-VDD cells on any megabytebeat net.
//   * South transport inputs (`step_in`, `step_mode`, `t_reset`) are 2-FF synchronized on
//     `gclk` (32.000 kHz -> zero dynamic switching while `ena == 0`). When their South pads
//     have internal pull-downs (`PD = vdd_bb_hi_s`), leaving them unconnected defaults to 0
//     (free-run playback).

`default_nettype none

module megabytebeat_macro (
`ifdef USE_POWER_PINS
    inout  wire       VDD_BB,
    inout  wire       VSS,
`endif
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire       step_in,
    input  wire       step_mode,
    input  wire       t_reset,
    inout  wire [8:0] ua,
    output wire       vdd_bb_hi_s,
    output wire       vss_lo_s
);

    // 1-cycle flush register so `ena 1 -> 0` delivers 1 final `gclk` pulse for synchronous reset
    reg ena_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            ena_q <= 1'b0;
        else
            ena_q <= ena;
    end

    // /250 clock divider (XLS parametric ClkDiv<250>): 8.000 MHz -> 32.000 kHz tick gating u_icg
    wire tick_en;
    wire div_en_rdy;
    wire div_tick_vld;
    clk_div u_clk_div (
        .clk        (clk),
        .reset      (!rst_n),
        ._en_r      (ena),
        ._en_r_vld  (1'b1),
        ._en_r_rdy  (div_en_rdy),
        ._tick_s    (tick_en),
        ._tick_s_vld(div_tick_vld),
        ._tick_s_rdy(1'b1)
    );

    wire clk_en = tick_en | (~rst_n) | (ena_q & ~ena);
    wire gclk;

`ifdef SYNTHESIS
    /* verilator lint_off PINMISSING */
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (
        .CLK (clk),
        .E   (clk_en),
        .TE  (1'b0),
        .Q   (gclk)
    );

    wire tieh_s_raw, tiel_s_raw;
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tieh  u_tieh_s (.Z(tieh_s_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_8 u_bufh_s (.I(tieh_s_raw), .Z(vdd_bb_hi_s));

    (* keep *) gf180mcu_fd_sc_mcu7t5v0__tiel  u_tiel_s (.ZN(tiel_s_raw));
    (* keep *) gf180mcu_fd_sc_mcu7t5v0__buf_8 u_bufl_s (.I(tiel_s_raw), .Z(vss_lo_s));
    /* verilator lint_on PINMISSING */
`else
    // Behavioral equivalent of positive-edge integrated clock gate (low-phase latch)
    /* verilator lint_off LATCH */
    reg clk_en_lat;
    always @(*) begin
        if (!clk)
            clk_en_lat = clk_en;
    end
    /* verilator lint_on LATCH */
    assign gclk = clk & clk_en_lat;

    assign vdd_bb_hi_s = 1'b1;
    assign vss_lo_s    = 1'b0;
`endif

    wire eff_rst_n = rst_n & ena;
    wire rst       = !eff_rst_n;
    wire analog_en = eff_rst_n;

    // 2-FF CDC synchronizers (`input_sync`, clocked on `gclk` = 32.000 kHz, tick_en=1) for
    // async Eurorack transport — zero dynamic switching when `ena == 0`, matching TT:
    //   - step_in:   `sync_edge` emits a single-tick rising-edge pulse (`step_rising`)
    //                without re-triggering if held HIGH
    //   - step_mode: static mode level (`sync_level`, 0 = free-run, 1 = external grain-step)
    //   - t_reset:   active-HIGH soft reset of `t` (`sync_level`)
    wire step_sync_lvl, step_rising, step_sync_str;
    wire step_mode_sync, mode_sync_edge, mode_sync_str;
    wire t_rst_sync, trst_sync_edge, trst_sync_str;

    input_sync #(.PULSE_STRETCH(1)) u_sync_step (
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

    // Fused XLS core runs 1:1 on clock-gated 32.000 kHz gclk (8.000 MHz / 250):
    //   - 16-step ramp ADC sweep -> 32.000 kHz / 16 = 2.000 kHz CV update rate
    //   - 5-track bytebeat synth advances every 4 ticks -> 32.000 kHz / 4 = 8000.000 Hz exact audio
    //   - 5x simultaneous 8-bit poly R-2R DACs on ua[8:4] (1 DAC per track, zero dac_sel)
    wire [15:0] adc_in_packed = {3'b0, ua[3], 3'b0, ua[2], 3'b0, ua[1], 3'b0, ua[0]};
    wire [39:0] pcm_bus;
    wire        pcm_vld;
    wire        dac_vld;
    wire        en_rdy;
    wire        step_rdy;
    wire        step_mode_rdy;
    wire        t_rst_rdy;
    wire        adc_rdy;
    wire        dac_sel_rdy;
    wire        dac_ext_rdy;
    wire [7:0]  uo_unused;
    wire        uo_vld;
    wire [7:0]  uio_unused;
    wire        uio_vld;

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
        // Unused: MegaBytebeatIshikai (DAC_SEL=false, DEBUG_MODE=false) folds these to zero gates.
        ._dac_sel_r      (15'd0),
        ._dac_sel_r_vld  (1'b0),
        ._dac_sel_r_rdy  (dac_sel_rdy),
        ._dac_ext_r      (8'd0),
        ._dac_ext_r_vld  (1'b0),
        ._dac_ext_r_rdy  (dac_ext_rdy),
        ._pcm_s          (pcm_bus),
        ._pcm_s_vld      (pcm_vld),
        ._pcm_s_rdy      (1'b1),
        ._dac_s          (ua[8:4]),
        ._dac_s_vld      (dac_vld),
        ._dac_s_rdy      (1'b1),
        ._uo_s           (uo_unused),
        ._uo_s_vld       (uo_vld),
        ._uo_s_rdy       (1'b1),
        ._uio_s          (uio_unused),
        ._uio_s_vld      (uio_vld),
        ._uio_s_rdy      (1'b1)
    );

    wire _unused = &{
        pcm_bus, pcm_vld, dac_vld, en_rdy, step_rdy, step_mode_rdy, t_rst_rdy,
        adc_rdy, dac_sel_rdy, dac_ext_rdy,
        uo_unused, uo_vld, uio_unused, uio_vld,
        div_en_rdy, div_tick_vld,
        step_sync_lvl, step_sync_str, mode_sync_edge, mode_sync_str, trst_sync_edge, trst_sync_str,
        1'b0
    };

endmodule

`default_nettype wire
