// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin Verilator d_cosim testbench wrapper around the actual ISHI-KAI macro
// (`ishikai/megabytebeat_macro.sv`) for closed-loop Eurorack SPICE co-simulation
// (`ishikai/test_cosim.spice` and 8-bit ADC decks). Feeds the 4x 4-bit SPICE ADC
// comparators into `ua[3:0]` and 4x 8-bit SPICE ADC comparators into `ua[15:12]`,
// taps the real XLS ramp steps and 8-track DAC codes out to SPICE, and exposes
// passive ADC-latch debug probes for pytest assertions.

`default_nettype none

module test_cosim_tb (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire       bpm_in,
    input  wire       adc_mode_0,
    input  wire       adc_mode_1,
    input  wire       cmp_0,
    input  wire       cmp_1,
    input  wire       cmp_2,
    input  wire       cmp_3,
    input  wire       cmp8_0,
    input  wire       cmp8_1,
    input  wire       cmp8_2,
    input  wire       cmp8_3,
    output wire [3:0] adc_step,
    output wire [7:0] adc8_step,
    output wire [3:0] dbg_a,
    output wire [3:0] dbg_b,
    output wire [3:0] dbg_c,
    output wire [3:0] dbg_d,
    output wire       dbg_sample_tick,
    output wire [7:0] dbg_p0,
    output wire [7:0] dbg_p1,
    output wire [7:0] dbg_p2,
    output wire [7:0] dbg_p3,
    output wire [7:0] dac_d_0,
    output wire [7:0] dac_d_1,
    output wire [7:0] dac_d_2,
    output wire [7:0] dac_d_3,
    output wire [7:0] dac_d_4,
    output wire [7:0] dac_d_5,
    output wire [7:0] dac_d_6,
    output wire [7:0] dac_d_7,
    output wire       dbg_gclk,
    output wire       dbg_gclk_adc
);
    // Instantiate the real 4x 4b ADC + 4x 8b ADC + 8x 8b DAC ISHI-KAI macro
    // (`ishikai/megabytebeat_macro.sv`), driving SPICE comparator outputs onto
    // `ua[3:0]` and `ua[15:12]` (`r2r_ladder_{4,8}bit_sum` forwards `sum_in` under -DSIM).
    wire [15:0] ua;
    wire        vdd_bb_hi_s, vss_lo_s;
    assign ua[3:0]   = {cmp_3, cmp_2, cmp_1, cmp_0};
    assign ua[15:12] = {cmp8_3, cmp8_2, cmp8_1, cmp8_0};
    megabytebeat_macro u_dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .ena        (ena),
        .step_in    (bpm_in),
        .step_mode  (1'b0),
        .t_reset    (1'b0),
        .grain_up   (1'b0),
        .grain_down (1'b0),
        .side       (2'b00),
        .adc_mode   ({adc_mode_1, adc_mode_0}),
        .ua         (ua),
        .vdd_bb_hi_s(vdd_bb_hi_s),
        .vss_lo_s   (vss_lo_s)
    );
    wire _unused_macro = &{ua[11:4], vdd_bb_hi_s, vss_lo_s, 1'b0};

    // Tap the real XLS ramp-ADC steps and actual East DAC `.d` ports directly
    // (instance paths auto-discovered by test_ishikai_ngspice.py via stuff/chip.py, independent of
    // whether `adc_mode == 2'b11` loopback routes through `pcm_bus` or `dac_codes`).
    assign adc_step  = `COSIM_ADC0_INST.step;
    assign adc8_step = `COSIM_ADC8_0_INST.step;
    assign dac_d_0   = `COSIM_DAC0_INST.d;
    assign dac_d_1   = `COSIM_DAC1_INST.d;
    assign dac_d_2   = `COSIM_DAC2_INST.d;
    assign dac_d_3   = `COSIM_DAC3_INST.d;
    assign dac_d_4   = `COSIM_DAC4_INST.d;
    assign dac_d_5   = `COSIM_DAC5_INST.d;
    assign dac_d_6   = `COSIM_DAC6_INST.d;
    assign dac_d_7   = `COSIM_DAC7_INST.d;

    // Passive debug monitor mirroring 1-tick pipelined 4-bit `AdcState` on `u_dut.gclk`.
    reg [3:0]  adc_cmp_q   = 4'd0;
    reg        adc_primed  = 1'b0;
    reg [3:0]  adc_done    = 4'd0;
    reg [3:0]  adc_v0      = 4'ha;
    reg [3:0]  adc_v1      = 4'h2;
    reg [3:0]  adc_v2      = 4'ha;
    reg [3:0]  adc_v3      = 4'h0;
    reg [15:0] held_params = 16'h0a2a;
    reg        tick_r      = 1'b0;

    wire [3:0] cmp_vec   = {cmp_3, cmp_2, cmp_1, cmp_0};
    wire [3:0] eval_step = adc_step - 4'd1;
    wire       is_zero   = (eval_step == 4'd0);
    wire       is_last   = adc_primed && (eval_step == 4'd15);
    wire [3:0] d_prev    = is_zero ? 4'd0 : adc_done;
    wire [3:0] trig      = ~d_prev & (~adc_cmp_q | {4{is_last}});
    wire [3:0] nv0       = trig[0] ? eval_step : adc_v0;
    wire [3:0] nv1       = trig[1] ? eval_step : adc_v1;
    wire [3:0] nv2       = trig[2] ? eval_step : adc_v2;
    wire [3:0] nv3       = trig[3] ? eval_step : adc_v3;

    always @(posedge u_dut.gclk) begin
        if (u_dut.rst) begin
            adc_cmp_q   <= 4'd0;
            adc_primed  <= 1'b0;
            adc_done    <= 4'd0;
            adc_v0      <= 4'ha;
            adc_v1      <= 4'h2;
            adc_v2      <= 4'ha;
            adc_v3      <= 4'h0;
            held_params <= 16'h0a2a;
            tick_r      <= 1'b0;
        end else begin
            adc_cmp_q  <= cmp_vec;
            adc_primed <= 1'b1;
            if (adc_primed) begin
                adc_done <= d_prev | trig;
                adc_v0   <= nv0;
                adc_v1   <= nv1;
                adc_v2   <= nv2;
                adc_v3   <= nv3;
                if (is_last) held_params <= {nv3, nv2, nv1, nv0};
            end
            tick_r <= (adc_step[1:0] == 2'b11);
        end
    end

    assign dbg_a           = held_params[3:0];
    assign dbg_b           = held_params[7:4];
    assign dbg_c           = held_params[11:8];
    assign dbg_d           = held_params[15:12];
    assign dbg_sample_tick = tick_r;

    // Passive debug monitor mirroring 1-tick pipelined 8-bit `AdcRamp8b` on `u_dut.gclk_adc`.
    // When `COSIM_ADC8_INST` is defined, tap `_en_r` directly for exact standby/re-clamp
    // fidelity (eliminating `count == 255` ambiguity); otherwise fall back to the step heuristic.
    reg [3:0]  adc8_cmp_q     = 4'd0;
    reg        adc8_primed    = 1'b0;
`ifndef COSIM_ADC8_INST
    reg [7:0]  adc8_prev_step = 8'hFF;
`endif
    reg [3:0]  adc8_done      = 4'd0;
    reg [7:0]  adc8_v0        = 8'd0;
    reg [7:0]  adc8_v1        = 8'd0;
    reg [7:0]  adc8_v2        = 8'd0;
    reg [7:0]  adc8_v3        = 8'd0;
    reg [31:0] held_params_8b = 32'd0;

    wire [3:0] cmp8_vec     = {cmp8_3, cmp8_2, cmp8_1, cmp8_0};
`ifdef COSIM_ADC8_INST
    wire       adc8_clamped = !`COSIM_ADC8_INST._en_r;
`else
    wire       adc8_clamped = (adc8_step == 8'hFF) && (!adc8_primed || (adc8_prev_step != 8'hFE));
`endif
    wire [7:0] eval_step8   = adc8_step - 8'd1;
    wire       is_zero8     = (eval_step8 == 8'd0);
    wire       is_last8     = adc8_primed && (eval_step8 == 8'd255);
    wire [3:0] d_prev8      = is_zero8 ? 4'd0 : adc8_done;
    wire [3:0] trig8        = ~d_prev8 & (~adc8_cmp_q | {4{is_last8}});
    wire [7:0] nv8_0        = trig8[0] ? eval_step8 : adc8_v0;
    wire [7:0] nv8_1        = trig8[1] ? eval_step8 : adc8_v1;
    wire [7:0] nv8_2        = trig8[2] ? eval_step8 : adc8_v2;
    wire [7:0] nv8_3        = trig8[3] ? eval_step8 : adc8_v3;

    always @(posedge u_dut.gclk_adc) begin
        if (u_dut.rst || adc8_clamped) begin
            adc8_cmp_q     <= 4'd0;
            adc8_primed    <= 1'b0;
`ifndef COSIM_ADC8_INST
            adc8_prev_step <= 8'hFF;
`endif
            adc8_done      <= 4'd0;
            adc8_v0        <= 8'd0;
            adc8_v1        <= 8'd0;
            adc8_v2        <= 8'd0;
            adc8_v3        <= 8'd0;
            held_params_8b <= 32'd0;
        end else begin
            adc8_cmp_q     <= cmp8_vec;
            adc8_primed    <= 1'b1;
`ifndef COSIM_ADC8_INST
            adc8_prev_step <= adc8_step;
`endif
            if (adc8_primed) begin
                adc8_done <= d_prev8 | trig8;
                adc8_v0   <= nv8_0;
                adc8_v1   <= nv8_1;
                adc8_v2   <= nv8_2;
                adc8_v3   <= nv8_3;
                if (is_last8) held_params_8b <= {nv8_3, nv8_2, nv8_1, nv8_0};
            end
        end
    end

    assign dbg_p0       = held_params_8b[7:0];
    assign dbg_p1       = held_params_8b[15:8];
    assign dbg_p2       = held_params_8b[23:16];
    assign dbg_p3       = held_params_8b[31:24];
    assign dbg_gclk     = u_dut.gclk;
    assign dbg_gclk_adc = u_dut.gclk_adc;
endmodule

`default_nettype wire
