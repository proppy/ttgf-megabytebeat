// Copyright 2025-2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

// Tiny Tapeout TTGF26c mixed-signal top (4x 4-bit ramp ADC + 5-track bytebeat + 2x 8-bit R-2R DAC).
//   - /250 tick divider (8.000 MHz -> 32.000 kHz core tick) drives the fused XLS `megabytebeat` core:
//       * 4x 4-bit resistive-summing ramp ADCs (`ua[3:0]`, instantiated inside XLS via #[extern_verilog])
//       * 5-track 8-bit bytebeat synthesizer (advances every 4 ticks = /1000 clocks = 8000.000 Hz exact)
//       * 2x 8-bit poly R-2R DACs (`ua[5:4]`, instantiated inside XLS via #[extern_verilog],
//         selected by `ui_in[3:1]` and `ui_in[6:4]`)
//   - 5x 8-bit ultrasonic PWM audio outputs on `uo_out[{7,3,2,1,0}]` (8.000 MHz / 256 = 31.25 kHz)
//   - Shared Eurorack bar trigger (`bar_out`) / debug output (`dbg_out`) on `uo_out[4]`,
//     controlled by 2-FF synchronized `uio_in[2:1]` (`mode[1:0]`).
//   - Combinational zero-standby power-gating (`rst || !ena`) clamps all 4 ADC ladders,
//     both DAC ladders, and `uo_out[4]` (`dbg_out`/`bar_out`) to 0 (0 V).
module tt_um_proppy_megabytebeat (
    input  wire [7:0] ui_in,    // [0]=step_in, [3:1]=dac0_sel, [6:4]=dac1_sel, [7]=step_mode
    output wire [7:0] uo_out,   // [0..3,7]=5x PWM audio, [4]=dbg_out/bar_out, [6:5]=0
    input  wire [7:0] uio_in,   // [0]=t_reset (active-HIGH soft reset of t), [2:1]=mode[1:0], [7:3]=unused
    output wire [7:0] uio_out,  // 0
    output wire [7:0] uio_oe,   // 0 (all inputs)
    /* verilator lint_off UNUSEDSIGNAL */
    /* verilator lint_off UNDRIVEN */
    inout  wire [7:0] ua,       // ua[3:0]=adc_in[3:0], ua[4]=dac0, ua[5]=dac1
    /* verilator lint_on UNDRIVEN */
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire       ena,      // high when project is selected; 0 clamps analog ladders to 0 V
    input  wire       clk,      // 8.000 MHz (= 250 * 32.000 kHz core tick = 1000 * 8000 Hz audio)
    input  wire       rst_n     // active-low synchronous reset
);
    wire rst       = !rst_n;
    wire analog_en = rst_n && ena;

    // /250 tick divider (XLS parametric ClkDiv<250>): 8.000 MHz -> 32.000 kHz core tick
    wire tick_en;
    clk_div u_clk_div (
        .clk(clk),
        .reset(rst),
        ._en_r(1'b1),
        ._en_r_vld(1'b1),
        ._en_r_rdy(),
        ._tick_s(tick_en),
        ._tick_s_vld(),
        ._tick_s_rdy(1'b1)
    );

    // 2-FF CDC synchronizers + /250 pulse stretchers (`input_sync`) for async Eurorack transport & debug mode:
    //   - ui_in[0]    (step_in):   `sync_edge` stretches narrow triggers and emits a single-tick
    //                              rising-edge pulse (`step_rising`) without re-triggering if held HIGH
    //   - ui_in[7]    (step_mode): static mode level (`sync_level`, no pulse stretcher needed)
    //   - uio_in[0]   (t_reset):   `sync_stretched` catches narrow reset pulses and holds while HIGH
    //   - uio_in[2:1] (mode[1:0]): static bring-up/debug mode (`sync_level`, no pulse stretcher needed)
    wire       step_rising;
    wire       step_mode_sync;
    wire       t_rst_sync;
    wire [1:0] mode_sync;

    input_sync #(.PULSE_STRETCH(1)) u_sync_step (
        .clk(clk), .rst(rst), .tick_en(tick_en), .async_in(ui_in[0]),
        .sync_level(), .sync_edge(step_rising), .sync_stretched()
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_mode (
        .clk(clk), .rst(rst), .tick_en(tick_en), .async_in(ui_in[7]),
        .sync_level(step_mode_sync), .sync_edge(), .sync_stretched()
    );
    input_sync #(.PULSE_STRETCH(1)) u_sync_trst (
        .clk(clk), .rst(rst), .tick_en(tick_en), .async_in(uio_in[0]),
        .sync_level(), .sync_edge(), .sync_stretched(t_rst_sync)
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_mode0 (
        .clk(clk), .rst(rst), .tick_en(tick_en), .async_in(uio_in[1]),
        .sync_level(mode_sync[0]), .sync_edge(), .sync_stretched()
    );
    input_sync #(.PULSE_STRETCH(0)) u_sync_mode1 (
        .clk(clk), .rst(rst), .tick_en(tick_en), .async_in(uio_in[2]),
        .sync_level(mode_sync[1]), .sync_edge(), .sync_stretched()
    );

    // Fused XLS core: 4x sc_adc_ramp_1ch_4b -> step_sync -> 5-track synth -> 2x sc_r2r_dac_8bit
    wire [15:0] adc_in_packed = {3'b0, ua[3], 3'b0, ua[2], 3'b0, ua[1], 3'b0, ua[0]};
    wire [39:0] pcm_bus;
    wire        dbg_out;

    megabytebeat u_megabytebeat (
        .clk(clk),
        .reset(rst),
        ._en_r(analog_en),
        ._en_r_vld(tick_en),
        ._en_r_rdy(),
        ._step_r(step_rising),
        ._step_r_vld(tick_en),
        ._step_r_rdy(),
        ._step_mode_r(step_mode_sync),
        ._step_mode_r_vld(tick_en),
        ._step_mode_r_rdy(),
        ._t_rst_r(t_rst_sync),
        ._t_rst_r_vld(tick_en),
        ._t_rst_r_rdy(),
        ._mode_r(mode_sync),
        ._mode_r_vld(tick_en),
        ._mode_r_rdy(),
        ._adc_in_r(adc_in_packed),
        ._adc_in_r_vld(tick_en),
        ._adc_in_r_rdy(),
        ._dac_sel_r(ui_in[6:1]),
        ._dac_sel_r_vld(tick_en),
        ._dac_sel_r_rdy(),
        ._pcm_s(pcm_bus),
        ._pcm_s_vld(),
        ._pcm_s_rdy(1'b1),
        ._dac_s(ua[5:4]),
        ._dac_s_vld(),
        ._dac_s_rdy(1'b1),
        ._dbg_s(dbg_out),
        ._dbg_s_vld(),
        ._dbg_s_rdy(1'b1)
    );

    // 5x 8-bit PWM audio outputs on uo_out[{7,3,2,1,0}] directly from registered pcm
    pwm_audio u_pwm0 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[7:0]),   .pwm(uo_out[0]));
    pwm_audio u_pwm1 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[15:8]),  .pwm(uo_out[1]));
    pwm_audio u_pwm2 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[23:16]), .pwm(uo_out[2]));
    pwm_audio u_pwm3 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[31:24]), .pwm(uo_out[3]));
    assign uo_out[4]   = analog_en && dbg_out;
    assign uo_out[6:5] = 2'b00;
    pwm_audio u_pwm7 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[39:32]), .pwm(uo_out[7]));

    assign uio_out = 8'h00;
    assign uio_oe  = 8'h00;

    wire _unused = &{uio_in[7:3], 1'b0};
endmodule

`default_nettype wire
