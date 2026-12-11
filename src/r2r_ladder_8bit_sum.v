// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
/// sta-blackbox

`default_nettype none
`ifndef SIM
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNDRIVEN */
(* blackbox, keep *)
`endif
module r2r_ladder_8bit_sum (
    input  wire       term,
    input  wire [7:0] in,
    output wire       out,
    input  wire       sum_in
);
`ifdef SIM
    // In GL cocotb sim, testbench drives comparator output on adc_in -> sum_in -> out -> aoi21_1 -> inv_1 -> buf_2
    assign out = sum_in;
    wire _unused = &{term, in, 1'b0};
`endif
endmodule
`ifndef SIM
/* verilator lint_on UNDRIVEN */
/* verilator lint_on UNUSEDSIGNAL */
`endif
`default_nettype wire
