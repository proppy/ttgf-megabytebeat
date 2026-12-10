// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin Verilator d_cosim testbench wrapper around the actual ISHI-KAI macro
// (`ishikai/megabytebeat_macro.sv`) for closed-loop Eurorack SPICE co-simulation
// (`test/test_cosim.spice`). Feeds the 4 SPICE ADC comparators into `ua[3:0]`,
// taps the real XLS ramp step and registered 5-track DAC codes out to SPICE,
// and exposes passive ADC-latch debug probes for pytest assertions.

`default_nettype none

module test_cosim_tb (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       bpm_in,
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
    output wire [7:0] dac_d_2,
    output wire [7:0] dac_d_3,
    output wire [7:0] dac_d_4,
    output wire [7:0] dac_d_5,
    output wire [7:0] dac_d_6,
    output wire [7:0] dac_d_7
);
    // Instantiate the real 8-DAC ISHI-KAI macro (`ishikai/megabytebeat_macro.sv`), driving SPICE
    // comparator outputs onto `ua[3:0]` (`r2r_ladder_4bit_sum` forwards `sum_in` under -DSIM)
    // and feeding the Eurorack Schmitt-trigger pad (`bpm_in`) into `step_in` (free-run Side A).
    wire [11:0] ua;
    wire        vdd_bb_hi_s, vss_lo_s;
    assign ua[3:0] = {cmp_3, cmp_2, cmp_1, cmp_0};
    megabytebeat_macro u_dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .ena        (1'b1),
        .step_in    (bpm_in),
        .step_mode  (1'b0),
        .t_reset    (1'b0),
        .side       (2'b00),
        .ua         (ua),
        .vdd_bb_hi_s(vdd_bb_hi_s),
        .vss_lo_s   (vss_lo_s)
    );
    wire _unused_macro = &{ua[11:4], vdd_bb_hi_s, vss_lo_s, 1'b0};

    // Tap the real XLS ramp-ADC step (path auto-discovered by test_ishikai_ngspice.py via chip.py)
    // and registered 8-track Side A DAC codes straight from `u_dut`.
    assign adc_step = `COSIM_ADC0_INST.step;
    assign dac_d_0  = u_dut.analog_en ? u_dut.pcm_bus[7:0]   : 8'h00;
    assign dac_d_1  = u_dut.analog_en ? u_dut.pcm_bus[15:8]  : 8'h00;
    assign dac_d_2  = u_dut.analog_en ? u_dut.pcm_bus[23:16] : 8'h00;
    assign dac_d_3  = u_dut.analog_en ? u_dut.pcm_bus[31:24] : 8'h00;
    assign dac_d_4  = u_dut.analog_en ? u_dut.pcm_bus[39:32] : 8'h00;
    assign dac_d_5  = u_dut.analog_en ? u_dut.pcm_bus[47:40] : 8'h00;
    assign dac_d_6  = u_dut.analog_en ? u_dut.pcm_bus[55:48] : 8'h00;
    assign dac_d_7  = u_dut.analog_en ? u_dut.pcm_bus[63:56] : 8'h00;

    // Passive debug monitor mirroring 1-tick pipelined `AdcState` (`cmp_q` + `primed`) on `u_dut.gclk`.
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
endmodule

`default_nettype wire
