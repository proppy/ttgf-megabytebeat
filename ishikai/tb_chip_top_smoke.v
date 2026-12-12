// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Lightweight mock `chip_top` instantiation wrapper used by `ishikai/test_chip_top_smoke.py`
// to verify drop-in `.vh`, `.nl.v`, and `.pnl.v` compilation with Verilator and Icarus Verilog.

`default_nettype none

module chip_top_smoke (
`ifdef USE_POWER_PINS
    inout  wire        VDD_BB,
    inout  wire        VSS,
`endif
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire        step_in,
    input  wire        step_mode,
    input  wire        t_reset,
    input  wire        grain_up,
    input  wire        grain_down,
    input  wire [1:0]  side,
    input  wire [1:0]  adc_mode,
    inout  wire [15:0] ua,
    output wire        vdd_bb_hi_s,
    output wire        vss_lo_s
);
    megabytebeat_macro u_megabytebeat_macro (
`ifdef USE_POWER_PINS
        .VDD_BB     (VDD_BB),
        .VSS        (VSS),
`endif
        .clk        (clk),
        .rst_n      (rst_n),
        .ena        (ena),
        .step_in    (step_in),
        .step_mode  (step_mode),
        .t_reset    (t_reset),
        .grain_up   (grain_up),
        .grain_down (grain_down),
        .side       (side),
        .adc_mode   (adc_mode),
        .ua         (ua),
        .vdd_bb_hi_s(vdd_bb_hi_s),
        .vss_lo_s   (vss_lo_s)
    );
endmodule

`default_nettype wire
