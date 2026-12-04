// Copyright 2025-2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

// Tiny Tapeout TTGF26c mixed-signal top (4x 4-bit ramp ADC + 5-track bytebeat + 2x 8-bit R-2R DAC).
//   - /64 tick divider drives the fused XLS `megabytebeat` core:
//       * 4x 4-bit resistive-summing ramp ADCs (`ua[3:0]`, instantiated inside XLS via #[extern_verilog])
//       * 5-track 8-bit bytebeat synthesizer (advances every 4 ticks = /256 clocks)
//       * 2x 8-bit poly R-2R DACs (`ua[5:4]`, instantiated inside XLS via #[extern_verilog],
//         selected by `ui_in[3:1]` and `ui_in[6:4]`)
//   - 5x 8-bit PWM audio outputs on `uo_out[{7,3,2,1,0}]`
//   - Combinational zero-standby power-gating (`rst || !ena`) clamps all 4 ADC and 2 DAC ladders to 0 V.
module tt_um_proppy_megabytebeat (
    input  wire [7:0] ui_in,    // [0]=step_in, [3:1]=dac0_sel, [6:4]=dac1_sel, [7]=step_mode
    output wire [7:0] uo_out,   // [0..3,7]=5x PWM audio, [6:4]=0
    input  wire [7:0] uio_in,   // [0]=t_reset (active-HIGH soft reset of t), [7:1]=unused
    output wire [7:0] uio_out,  // 0
    output wire [7:0] uio_oe,   // 0 (all inputs)
    /* verilator lint_off UNUSEDSIGNAL */
    /* verilator lint_off UNDRIVEN */
    inout  wire [7:0] ua,       // ua[3:0]=adc_in[3:0], ua[4]=dac0, ua[5]=dac1
    /* verilator lint_on UNDRIVEN */
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire       ena,      // high when project is selected; 0 clamps analog ladders to 0 V
    input  wire       clk,      // clock (= 256 * sample_rate = 64 * core_tick)
    input  wire       rst_n     // active-low synchronous reset
);
    wire rst       = !rst_n;
    wire analog_en = rst_n && ena;

    // /64 tick divider: drives ADC ramp, step transport, and core tick (aligned with /256 PWM frames)
    reg [5:0] div64;
    always @(posedge clk) begin
        if (rst) div64 <= 6'h00;
        else div64 <= div64 + 6'h01;
    end
    wire tick_en = (div64 == 6'h3f);

    // 2-FF synchronizers + /64 pulse stretchers for asynchronous Eurorack transport inputs:
    //   - Why 2-FF synchronizers (`*_ff0`, `*_ff1`): `ui_in[0]`, `ui_in[7]`, and `uio_in[0]` come
    //     from external Eurorack clock/trigger jacks asynchronous to `clk`; 2-FF syncing prevents
    //     metastability and inconsistent fanout sampling inside `u_megabytebeat`.
    //   - Why /64 pulse stretchers (`*_edge_pend`): `u_megabytebeat` only samples inputs when
    //     `tick_en` fires (every 64 clocks = 31.25 us), so a narrow external trigger pulse arriving
    //     between `tick_en` pulses would be missed unless latched until the next `tick_en`.
    //   - Pin mapping:
    //       * ui_in[0]  (step_in):   rising edge advances t[31:8] +1 when step_mode == 1
    //       * ui_in[7]  (step_mode): 0 = free-run, 1 = external step / in-place freeze
    //       * uio_in[0] (t_reset):   active-HIGH soft reset of t (t = 0 while asserted)
    reg step_ff0, step_ff1, step_prev, step_edge_pend;
    reg mode_ff0, mode_ff1;
    reg trst_ff0, trst_ff1, trst_prev, trst_edge_pend;
    always @(posedge clk) begin
        if (rst) begin
            step_ff0       <= 1'b0;
            step_ff1       <= 1'b0;
            step_prev      <= 1'b0;
            step_edge_pend <= 1'b0;
            mode_ff0       <= 1'b0;
            mode_ff1       <= 1'b0;
            trst_ff0       <= 1'b0;
            trst_ff1       <= 1'b0;
            trst_prev      <= 1'b0;
            trst_edge_pend <= 1'b0;
        end else begin
            step_ff0  <= ui_in[0];
            step_ff1  <= step_ff0;
            step_prev <= step_ff1;
            if (step_ff1 && !step_prev) step_edge_pend <= 1'b1;
            else if (tick_en)           step_edge_pend <= 1'b0;

            mode_ff0  <= ui_in[7];
            mode_ff1  <= mode_ff0;

            trst_ff0  <= uio_in[0];
            trst_ff1  <= trst_ff0;
            trst_prev <= trst_ff1;
            if (trst_ff1 && !trst_prev) trst_edge_pend <= 1'b1;
            else if (tick_en)           trst_edge_pend <= 1'b0;
        end
    end
    wire step_in_sync   = step_ff1 || step_edge_pend;
    wire step_mode_sync = mode_ff1;
    wire t_rst_sync     = trst_ff1 || trst_edge_pend;

    // Fused XLS core: 4x sc_adc_ramp_1ch_4b -> step_sync -> 5-track synth -> 2x sc_r2r_dac_8bit
    wire [15:0] adc_in_packed = {3'b0, ua[3], 3'b0, ua[2], 3'b0, ua[1], 3'b0, ua[0]};
    wire [39:0] pcm_bus;

    megabytebeat u_megabytebeat (
        .clk(clk),
        .reset(rst),
        ._en_r(analog_en),
        ._en_r_vld(tick_en),
        ._en_r_rdy(),
        ._step_r(step_in_sync),
        ._step_r_vld(tick_en),
        ._step_r_rdy(),
        ._step_mode_r(step_mode_sync),
        ._step_mode_r_vld(tick_en),
        ._step_mode_r_rdy(),
        ._t_rst_r(t_rst_sync),
        ._t_rst_r_vld(tick_en),
        ._t_rst_r_rdy(),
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
        ._dac_s_rdy(1'b1)
    );

    // 5x 8-bit PWM audio outputs on uo_out[{7,3,2,1,0}] directly from registered State.pcm
    pwm_audio u_pwm0 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[7:0]),   .pwm(uo_out[0]));
    pwm_audio u_pwm1 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[15:8]),  .pwm(uo_out[1]));
    pwm_audio u_pwm2 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[23:16]), .pwm(uo_out[2]));
    pwm_audio u_pwm3 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[31:24]), .pwm(uo_out[3]));
    assign uo_out[6:4] = 3'b000;
    pwm_audio u_pwm7 (.clk(clk), .rst_n(rst_n), .sample(pcm_bus[39:32]), .pwm(uo_out[7]));

    assign uio_out = 8'h00;
    assign uio_oe  = 8'h00;

    wire _unused = &{uio_in[7:1], 1'b0};
endmodule

`default_nettype wire
