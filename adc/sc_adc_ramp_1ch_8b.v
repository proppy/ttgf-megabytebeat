// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
/// sta-blackbox

// Self-contained 8-bit resistive-summing ramp ADC channel macro (`sc_adc_ramp_1ch_8b`):
// integrates tiel + 8x clkinv_4 + 9x clkbuf_20 drivers, 8-bit summing ppolyf_u_1k_6p0 R-2R ladder,
// and tiel + aoi21_1 + inv_1 + buf_2 comparator inside one hardened kfactory GDS/LEF/SPICE macro.

`default_nettype none
`ifndef SIM
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNDRIVEN */
(* blackbox, keep *)
`endif
module sc_adc_ramp_1ch_8b (
`ifdef USE_POWER_PINS
    inout  wire       VDD,
    inout  wire       VSS,
`endif
    input  wire [7:0] step,
    input  wire       adc_in,
    output wire       cmp
);
`ifdef SIM
    // In RTL and GL cocotb / d_cosim simulation, analog models watch `step` and drive the
    // comparator decision onto `adc_in` (`ua[ch]`).
    assign cmp = adc_in;
    wire _unused = &{step, 1'b0};
`endif
endmodule
`ifndef SIM
/* verilator lint_on UNDRIVEN */
/* verilator lint_on UNUSEDSIGNAL */
`endif
`default_nettype wire
