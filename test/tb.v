`default_nettype none
`timescale 1ns / 1ps

/* This testbench instantiates the module and exposes digital + analog DAC wires
   that can be driven / tested by `test_top_cocotb.py`, `test_tt_cocotb.py`, and
   `test_top_cocotb_extams.py`.
*/
module tb ();

`ifndef VERILATOR
  // Dump the signals to a FST file (Verilator tracing is driven via cocotb --trace-fst).
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end
`endif

  // Wire up the inputs and outputs:
  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  reg [3:0] ua_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] ua;
  assign ua[3:0] = ua_in;
`ifdef USE_POWER_PINS
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  tt_um_proppy_megabytebeat tt_um_proppy_megabytebeat0 (

      // Include power ports for the Gate Level test:
`ifdef USE_POWER_PINS
      .VPWR(VPWR),
      .VGND(VGND),
`endif

      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (uio_in),   // IOs: Input path
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ua     (ua),       // Analog pins (ua[3:0]=ADC in, ua[5:4]=DAC out)
      .ena    (ena),      // enable - goes high when design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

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
    $display("SDF_ANNOTATE: loading %s into %m.tt_um_proppy_megabytebeat0", sdf_file);
    $sdf_annotate(sdf_file, tt_um_proppy_megabytebeat0);
  end
`endif

endmodule

`default_nettype wire
