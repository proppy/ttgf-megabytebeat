// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin TB wrapper so `ua[3:0]` (ADC in) is driven cleanly without contending on `ua[11:4]` (8x DAC out).

`default_nettype none

module ishikai_macro_tb (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire       step_in,
    input  wire       step_mode,
    input  wire       t_reset,
    input  wire [1:0] side,
    input  wire [3:0] ua_in,
    output wire       vdd_bb_hi_s,
    output wire       vss_lo_s
);
    wire [11:0] ua;
    assign ua[3:0] = ua_in;
    megabytebeat_macro u_dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .ena        (ena),
        .step_in    (step_in),
        .step_mode  (step_mode),
        .t_reset    (t_reset),
        .side       (side),
        .ua         (ua),
        .vdd_bb_hi_s(vdd_bb_hi_s),
        .vss_lo_s   (vss_lo_s)
    );
    wire _unused = &{ua[11:4], 1'b0};
endmodule

`default_nettype wire
