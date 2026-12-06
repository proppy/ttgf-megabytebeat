`default_nettype none
`timescale 1ns / 1ps

/* This testbench instantiates the module and exposes digital + analog DAC wires
   that can be driven / tested by the cocotb test.py.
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
`ifdef GL_TEST
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  tt_um_proppy_megabytebeat tt_um_proppy_megabytebeat0 (

      // Include power ports for the Gate Level test:
`ifdef GL_TEST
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
  initial begin
    if (!$value$plusargs("sdf_file=%s", sdf_file)) begin
      $fatal(1, "SDF_ANNOTATE enabled but +sdf_file=<path> was not provided");
    end
    sdf_fd = $fopen(sdf_file, "r");
    if (sdf_fd == 0) begin
      $fatal(1, "SDF_ANNOTATE failed: cannot open SDF file '%s'", sdf_file);
    end
    $fclose(sdf_fd);
    $display("SDF_ANNOTATE: loading %s into %m.tt_um_proppy_megabytebeat0", sdf_file);
    $sdf_annotate(sdf_file, tt_um_proppy_megabytebeat0);
  end
`endif

endmodule

`default_nettype wire
