// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin Verilator d_cosim testbench wrapper around the actual Tiny Tapeout top
// (`ttgf/tt_um_proppy_megabytebeat.v`) for closed-loop 3.3 V SPICE co-simulation
// (`ttgf/test_cosim.spice`). Feeds the 4x 4-bit SPICE ADC comparators into `ua[3:0]`,
// taps the real XLS ramp steps and 2x 8-bit DAC codes out to SPICE, exposes digital
// `uo_out` and `uio_oe_any`, and provides passive ADC-latch debug probes for pytest.

`default_nettype none

module test_ttgf_cosim_tb (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire       step_in,
    input  wire       step_mode,
    input  wire       t_reset,
    input  wire       dac0_sel_0,
    input  wire       dac0_sel_1,
    input  wire       dac0_sel_2,
    input  wire       dac1_sel_0,
    input  wire       dac1_sel_1,
    input  wire       dac1_sel_2,
    input  wire       cmp_0,
    input  wire       cmp_1,
    input  wire       cmp_2,
    input  wire       cmp_3,
    output wire [3:0] adc_step,
    output wire [3:0] dbg_a,
    output wire [3:0] dbg_b,
    output wire [3:0] dbg_c,
    output wire [3:0] dbg_d,
    output wire       dbg_sample_tick,
    output wire [7:0] dac_d_0,
    output wire [7:0] dac_d_1,
    output wire [7:0] uo_out,
    output wire       uio_oe_any
);
    wire [7:0] ui_in  = {dac1_sel_2, dac1_sel_1, dac1_sel_0, dac0_sel_2, dac0_sel_1, dac0_sel_0, step_mode, step_in};
    wire [7:0] uio_in = {7'b0, t_reset};
    wire [7:0] uio_out;
    wire [7:0] uio_oe;
    wire [7:0] ua;
    assign ua[3:0] = {cmp_3, cmp_2, cmp_1, cmp_0};

    tt_um_proppy_megabytebeat u_dut (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ua     (ua),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );
    assign uio_oe_any = |uio_oe;
    wire _unused_tt = &{ua[7:4], uio_out, 1'b0};

    // Tap the real XLS 4-bit ramp-ADC step and 2x 8-bit R-2R DAC `.d` ports directly
    // (instance paths auto-discovered by ttgf/test_ttgf_ngspice.py via stuff/chip.py).
    assign adc_step = `COSIM_ADC0_INST.step;
    assign dac_d_0  = `COSIM_DAC0_INST.d;
    assign dac_d_1  = `COSIM_DAC1_INST.d;

    // Passive debug monitor mirroring 1-tick pipelined 4-bit `AdcState` on `clk`.
    reg [3:0]  adc_cmp_q   = 4'd0;
    reg        adc_primed  = 1'b0;
    reg [3:0]  adc_done    = 4'd0;
    reg [3:0]  adc_v0      = 4'ha;
    reg [3:0]  adc_v1      = 4'h2;
    reg [3:0]  adc_v2      = 4'ha;
    reg [3:0]  adc_v3      = 4'h0;
    reg [15:0] held_params = 16'h0a2a;
    reg        tick_r      = 1'b0;

    wire       eff_rst   = !(rst_n && ena);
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

    always @(posedge clk) begin
        if (eff_rst) begin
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
endmodule

`default_nettype wire
