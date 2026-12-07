// Copyright 2025-2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

// Tiny Tapeout TTGF26c mixed-signal top (4x 4-bit ramp ADC + 5-track bytebeat + 2x 8-bit R-2R DAC).
//   - Direct 32.000 kHz clock (31.25 us core tick, zero /250 divider, zero multicycle SDC) drives
//     the fused XLS `megabytebeat` core 1:1:
//       * 4x 4-bit resistive-summing ramp ADCs (`ua[3:0]`, instantiated inside XLS via #[extern_verilog])
//       * 5-track 8-bit bytebeat synthesizer (advances every 4 clocks = 8000.000 Hz exact)
//       * 2x 8-bit poly R-2R DACs (`ua[5:4]`, instantiated inside XLS via #[extern_verilog],
//         selected by `ui_in[3:1]` and `ui_in[6:4]`)
//   - 5x zero-FF 1-bit track MSB outputs on `uo_out[{7,3,2,1,0}]` (8.000 kHz, quiet-by-default)
//   - Combinational zero-standby power-gating (`rst || !ena`) clamps all 4 ADC ladders,
//     both DAC ladders, and `uo_out` to 0 (0 V).
module tt_um_proppy_megabytebeat (
    input  wire [7:0] ui_in,    // [0]=step_in, [3:1]=dac0_sel, [6:4]=dac1_sel, [7]=step_mode
    output wire [7:0] uo_out,   // [0..3,7]=5x 1-bit track MSBs, [6:4]=0
    input  wire [7:0] uio_in,   // [0]=t_reset (active-HIGH soft reset of t), [7:1]=unused
    output wire [7:0] uio_out,  // 0
    output wire [7:0] uio_oe,   // 0 (all inputs)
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

    // 2-FF CDC synchronizers (`input_sync`, tick_en=1 at 32.000 kHz) for async Eurorack transport:
    //   - ui_in[0]  (step_in):   `sync_edge` emits a single-tick rising-edge pulse (`step_rising`)
    //                            without re-triggering if held HIGH
    //   - ui_in[7]  (step_mode): static mode level (`sync_level`)
    //   - uio_in[0] (t_reset):   active-HIGH soft reset of `t` (`sync_level`)
    wire step_rising;
    wire step_mode_sync;
    wire t_rst_sync;

    input_sync #(.PULSE_STRETCH(1)) u_sync_step (
        .clk(clk), .rst(rst), .tick_en(1'b1), .async_in(ui_in[0]),
        .sync_level(), .sync_edge(step_rising), .sync_stretched()
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_mode (
        .clk(clk), .rst(rst), .tick_en(1'b1), .async_in(ui_in[7]),
        .sync_level(step_mode_sync), .sync_edge(), .sync_stretched()
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_trst (
        .clk(clk), .rst(rst), .tick_en(1'b1), .async_in(uio_in[0]),
        .sync_level(t_rst_sync), .sync_edge(), .sync_stretched()
    );

    // Fused XLS core running 1:1 at 32.000 kHz: 4x ramp ADC -> transport -> 5-track synth -> 2x R-2R DAC
    wire [15:0] adc_in_packed = {3'b0, ua[3], 3'b0, ua[2], 3'b0, ua[1], 3'b0, ua[0]};
    wire [39:0] pcm_bus;

    megabytebeat u_megabytebeat (
        .clk(clk),
        .reset(rst),
        ._en_r(analog_en),
        ._en_r_vld(1'b1),
        ._en_r_rdy(),
        ._step_r(step_rising),
        ._step_r_vld(1'b1),
        ._step_r_rdy(),
        ._step_mode_r(step_mode_sync),
        ._step_mode_r_vld(1'b1),
        ._step_mode_r_rdy(),
        ._t_rst_r(t_rst_sync),
        ._t_rst_r_vld(1'b1),
        ._t_rst_r_rdy(),
        ._adc_in_r(adc_in_packed),
        ._adc_in_r_vld(1'b1),
        ._adc_in_r_rdy(),
        ._dac_sel_r(ui_in[6:1]),
        ._dac_sel_r_vld(1'b1),
        ._dac_sel_r_rdy(),
        ._pcm_s(pcm_bus),
        ._pcm_s_vld(),
        ._pcm_s_rdy(1'b1),
        ._dac_s(ua[5:4]),
        ._dac_s_vld(),
        ._dac_s_rdy(1'b1)
    );

    // 5x zero-FF 1-bit track MSB outputs on uo_out[{7,3,2,1,0}] (clamped to 0 on standby/reset)
    assign uo_out[0]   = analog_en && pcm_bus[7];
    assign uo_out[1]   = analog_en && pcm_bus[15];
    assign uo_out[2]   = analog_en && pcm_bus[23];
    assign uo_out[3]   = analog_en && pcm_bus[31];
    assign uo_out[6:4] = 3'b000;
    assign uo_out[7]   = analog_en && pcm_bus[39];

    assign uio_out = 8'h00;
    assign uio_oe  = 8'h00;

    wire _unused = &{
        pcm_bus[6:0], pcm_bus[14:8], pcm_bus[22:16], pcm_bus[30:24], pcm_bus[38:32],
        uio_in[7:1], 1'b0
    };
endmodule

`default_nettype wire
