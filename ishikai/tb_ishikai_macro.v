// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin TB wrapper so `ua[3:0]` (4b ADC in) and `ua[15:12]` (8b ADC in) are driven cleanly
// without contending on `ua[11:4]` (8x DAC out).

`default_nettype none
`timescale 1ns / 1ps

module ishikai_macro_tb (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire       step_in,
    input  wire       step_mode,
    input  wire       t_reset,
    input  wire       grain_up,
    input  wire       grain_down,
    input  wire [1:0] side,
    input  wire [1:0] adc_mode,
    input  wire [3:0] ua_in,
    input  wire [3:0] ua_in_8b,
    output wire       vdd_bb_hi_s,
    output wire       vss_lo_s
);
    wire [15:0] ua;
    assign ua[3:0]   = ua_in;
    assign ua[15:12] = ua_in_8b;
`ifdef USE_POWER_PINS
    wire VDD_BB = 1'b1;
    wire VSS    = 1'b0;
`endif

    megabytebeat_macro u_dut (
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
    wire _unused = &{ua[11:4], 1'b0};

`ifdef SDF_ANNOTATE
    // SDF file existence and `(DELAYFILE` header are validated by `stuff/runner.py` before launch.
    string sdf_file;
    initial begin
        if (!$value$plusargs("sdf_file=%s", sdf_file)) begin
            $fatal(1, "SDF_ANNOTATE enabled but +sdf_file=<path> was not provided");
        end
        $display("SDF_ANNOTATE: loading %s into %m.u_dut", sdf_file);
        $sdf_annotate(sdf_file, u_dut);
    end
`endif
endmodule

`default_nettype wire
