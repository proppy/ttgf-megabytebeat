// Copyright 2025-2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

// Tiny Tapeout TTGF26c mixed-signal top (4x 4-bit ramp ADC + 5-track bytebeat + 2x 8-bit R-2R DAC).
//   - Direct 32.000 kHz clock (31.25 us core tick, zero /250 divider, zero multicycle SDC) drives
//     the fused XLS `megabytebeat` core 1:1:
//       * 4x 4-bit resistive-summing ramp ADCs (`ua[3:0]`, instantiated inside XLS via #[extern_verilog])
//       * 5-track 8-bit bytebeat synthesizer (advances every 4 clocks = 8000.000 Hz exact)
//       * 2x 8-bit poly R-2R DACs (`ua[5:4]`, instantiated inside XLS via #[extern_verilog])
//   - Pinout (`ui_in[1:0]` transport, `ui_in[4:2]` dac0_sel / mode, `ui_in[7:5]` dac1_sel):
//       * `ui_in[4:2] = 0..4`: Normal playback (`uo_out` = raw 8-bit PCM matching DAC0, `uio_oe = 8'h00`;
//                              `uio_in[0]` = `t_reset`, `uio_in[1]` = `raw_mode` 0=LUT/1=raw)
//       * `ui_in[4:2] = 5`:    Preset playback (ADC bypass `0x0a2a`, track = `ui_in[7:5]`, `uio_oe = 8'h00`;
//                              `uio_in[0]` = `t_reset`, `uio_in[1]` = `raw_mode` 0=LUT/1=raw)
//       * `ui_in[4:2] = 6`:    DAC char (`uio_in[7:0]` -> DAC0/DAC1 directly, `uo_out` = echo, `uio_oe = 8'h00`)
//       * `ui_in[4:2] = 7`:    ADC + ADC->DAC loopback (`uo_out = {b,a}`, `uio_out = {d,c}`, `uio_oe = 8'hFF`)
//   - Combinational zero-standby power-gating (`rst || !ena`) clamps all 4 ADC ladders,
//     both DAC ladders, `uo_out`, `uio_out`, and `uio_oe` to 0 (0 V / Hi-Z).
module tt_um_proppy_megabytebeat (
    input  wire [7:0] ui_in,    // [0]=step_in, [1]=step_mode, [4:2]=dac0_sel/mode, [7:5]=dac1_sel
    output wire [7:0] uo_out,   // [7:0]=raw 8-bit DAC0 PCM (0..5), uio_in echo (6), {adc[1],adc[0]} (7)
    input  wire [7:0] uio_in,   // [0]=t_reset, [1]=raw_mode (0..5); [7:0]=direct 8-bit DAC code (6)
    output wire [7:0] uio_out,  // [7:0]={adc[3],adc[2]} (7), 8'h00 (0..6)
    output wire [7:0] uio_oe,   // 8'hFF in mode 7 (when active), 8'h00 otherwise
    /* verilator lint_off UNUSEDSIGNAL */
    /* verilator lint_off UNDRIVEN */
    inout  wire [7:0] ua,       // ua[3:0]=adc_in[3:0], ua[4]=dac0, ua[5]=dac1
    /* verilator lint_on UNDRIVEN */
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire       ena,      // high when project is selected; 0 clamps analog ladders to 0 V
    input  wire       clk,      // 32.000 kHz (= 16 * 2.000 kHz ADC sweep = 4 * 8000 Hz audio)
    input  wire       rst_n     // active-low synchronous reset
);
    wire rst       = !rst_n;
    wire analog_en = rst_n && ena;

    wire is_char_mode = (ui_in[4:2] == 3'd6) || (ui_in[4:2] == 3'd7);
    wire is_adc_char  = (ui_in[4:2] == 3'd7);

    // 2-FF CDC synchronizers (`input_sync`, tick_en=1 at 32.000 kHz) for async Eurorack inputs:
    //   - ui_in[0]  (step_in):   `sync_edge` emits a single-tick rising-edge pulse (`step_rising`)
    //                            without re-triggering if held HIGH
    //   - ui_in[1]  (step_mode): static mode level (`sync_level`)
    //   - uio_in[0] (t_reset):   active-HIGH soft reset of `t` (`sync_level`)
    //   - uio_in[1] (raw_mode):  0 = per-formula LUTs (default), 1 = legacy raw {b,a}/{d,c} (`sync_level`)
    wire step_rising;
    wire step_mode_sync;
    wire t_rst_sync;
    wire raw_mode_sync;

    input_sync #(.PULSE_STRETCH(1)) u_sync_step (
        .clk(clk), .rst(rst), .tick_en(1'b1), .async_in(ui_in[0]),
        .sync_level(), .sync_edge(step_rising), .sync_stretched()
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_mode (
        .clk(clk), .rst(rst), .tick_en(1'b1), .async_in(ui_in[1]),
        .sync_level(step_mode_sync), .sync_edge(), .sync_stretched()
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_trst (
        .clk(clk), .rst(rst), .tick_en(1'b1), .async_in(uio_in[0]),
        .sync_level(t_rst_sync), .sync_edge(), .sync_stretched()
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_raw (
        .clk(clk), .rst(rst), .tick_en(1'b1), .async_in(uio_in[1]),
        .sync_level(raw_mode_sync), .sync_edge(), .sync_stretched()
    );

    // Gate transport & mode inputs off in characterization modes (6=DAC char uses uio_in[7:0] as
    // combinational 8-bit DAC code even with clk stopped; 7=ADC char drives uio_out[7:0]).
    wire step_eff          = is_char_mode ? 1'b0 : step_rising;
    wire step_mode_eff     = is_char_mode ? 1'b0 : step_mode_sync;
    wire t_rst_eff         = is_char_mode ? 1'b0 : t_rst_sync;
    wire [7:0] dac_ext_eff = is_char_mode ? uio_in : {6'b0, raw_mode_sync, 1'b0};

    // Fused XLS core running 1:1 at 32.000 kHz: 4x ramp ADC -> transport -> 5-track synth -> 2x R-2R DAC
    wire [15:0] adc_in_packed = {3'b0, ua[3], 3'b0, ua[2], 3'b0, ua[1], 3'b0, ua[0]};
    wire [39:0] pcm_bus;
    wire [7:0]  uo_core;
    wire [7:0]  uio_core;

    megabytebeat u_megabytebeat (
        .clk(clk),
        .reset(rst),
        ._en_r(analog_en),
        ._en_r_vld(1'b1),
        ._en_r_rdy(),
        ._step_r(step_eff),
        ._step_r_vld(1'b1),
        ._step_r_rdy(),
        ._step_mode_r(step_mode_eff),
        ._step_mode_r_vld(1'b1),
        ._step_mode_r_rdy(),
        ._t_rst_r(t_rst_eff),
        ._t_rst_r_vld(1'b1),
        ._t_rst_r_rdy(),
        ._adc_in_r(adc_in_packed),
        ._adc_in_r_vld(1'b1),
        ._adc_in_r_rdy(),
        ._dac_sel_r(ui_in[7:2]),
        ._dac_sel_r_vld(1'b1),
        ._dac_sel_r_rdy(),
        ._dac_ext_r(dac_ext_eff),
        ._dac_ext_r_vld(1'b1),
        ._dac_ext_r_rdy(),
        ._pcm_s(pcm_bus),
        ._pcm_s_vld(),
        ._pcm_s_rdy(1'b1),
        ._dac_s(ua[5:4]),
        ._dac_s_vld(),
        ._dac_s_rdy(1'b1),
        ._uo_s(uo_core),
        ._uo_s_vld(),
        ._uo_s_rdy(1'b1),
        ._uio_s(uio_core),
        ._uio_s_vld(),
        ._uio_s_rdy(1'b1)
    );

    assign uo_out  = analog_en ? uo_core  : 8'h00;
    assign uio_out = analog_en ? uio_core : 8'h00;
    assign uio_oe  = (analog_en && is_adc_char) ? 8'hFF : 8'h00;

    wire _unused = &{pcm_bus, 1'b0};
endmodule

`default_nettype wire
