// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin TB wrapper so `ua[3:0]` (ADC in) is driven cleanly without contending on `ua[11:4]` (8x DAC out).

`default_nettype none
`timescale 1ns / 1ps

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
        .side       (side),
        .ua         (ua),
        .vdd_bb_hi_s(vdd_bb_hi_s),
        .vss_lo_s   (vss_lo_s)
    );
    wire _unused = &{ua[11:4], 1'b0};

`ifdef SDF_ANNOTATE
    string sdf_file;
    integer sdf_fd;
    integer sdf_ch;
    integer sdf_next;
    integer sdf_idx;
    reg [8*10-1:0] sdf_hdr;
    reg sdf_has_header;
    reg sdf_scan_done;
    reg sdf_in_comment;
    initial begin
        if (!$value$plusargs("sdf_file=%s", sdf_file)) begin
            $fatal(1, "SDF_ANNOTATE enabled but +sdf_file=<path> was not provided");
        end
        sdf_fd = $fopen(sdf_file, "r");
        if (sdf_fd == 0) begin
            $fatal(1, "SDF_ANNOTATE failed: cannot open SDF file '%s'", sdf_file);
        end
        // Verify the SDF file is non-empty and starts with a `(DELAYFILE` header before
        // calling $sdf_annotate (Icarus Verilog 12.0 silently falls back to unannotated
        // specify delays with exit status 0 on empty or malformed SDF files).
        sdf_has_header = 1'b0;
        sdf_scan_done = 1'b0;
        sdf_hdr = 80'b0;
        sdf_ch = $fgetc(sdf_fd);
        while (sdf_ch >= 0 && !sdf_scan_done) begin
            if (sdf_ch == 8'h20 || sdf_ch == 8'h09 || sdf_ch == 8'h0d || sdf_ch == 8'h0a) begin
                sdf_ch = $fgetc(sdf_fd);
            end else if (sdf_ch == "/") begin
                sdf_next = $fgetc(sdf_fd);
                if (sdf_next == "/") begin
                    sdf_ch = $fgetc(sdf_fd);
                    while (sdf_ch >= 0 && sdf_ch != 8'h0a) begin
                        sdf_ch = $fgetc(sdf_fd);
                    end
                    if (sdf_ch >= 0) sdf_ch = $fgetc(sdf_fd);
                end else if (sdf_next == "*") begin
                    sdf_in_comment = 1'b1;
                    sdf_ch = $fgetc(sdf_fd);
                    while (sdf_ch >= 0 && sdf_in_comment) begin
                        if (sdf_ch == "*") begin
                            sdf_next = $fgetc(sdf_fd);
                            if (sdf_next == "/") begin
                                sdf_in_comment = 1'b0;
                                sdf_ch = $fgetc(sdf_fd);
                            end else begin
                                sdf_ch = sdf_next;
                            end
                        end else begin
                            sdf_ch = $fgetc(sdf_fd);
                        end
                    end
                end else begin
                    sdf_scan_done = 1'b1;
                end
            end else begin
                sdf_hdr = {sdf_hdr[71:0], sdf_ch[7:0]};
                for (sdf_idx = 1; sdf_idx < 10; sdf_idx = sdf_idx + 1) begin
                    if (sdf_ch >= 0) begin
                        sdf_ch = $fgetc(sdf_fd);
                        if (sdf_ch >= 0) begin
                            sdf_hdr = {sdf_hdr[71:0], sdf_ch[7:0]};
                        end
                    end
                end
                if (sdf_ch >= 0 && sdf_hdr == "(DELAYFILE") begin
                    sdf_next = $fgetc(sdf_fd);
                    if (sdf_next == 8'h20 || sdf_next == 8'h09 || sdf_next == 8'h0d ||
                        sdf_next == 8'h0a || sdf_next == "(" || sdf_next == "/" || sdf_next == ")") begin
                        sdf_has_header = 1'b1;
                    end
                end
                sdf_scan_done = 1'b1;
            end
        end
        $fclose(sdf_fd);
        if (!sdf_has_header) begin
            $fatal(1, "SDF_ANNOTATE failed: '%s' is empty or missing (DELAYFILE header", sdf_file);
        end
        $display("SDF_ANNOTATE: loading %s into %m.u_dut", sdf_file);
        $sdf_annotate(sdf_file, u_dut);
    end
`endif
endmodule

`default_nettype wire
