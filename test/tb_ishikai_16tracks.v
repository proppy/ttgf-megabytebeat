// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Cocotb testbench wrapper for 16-track 8-DAC A/B-side `megabytebeat16` (`MegaBytebeatIshikai16`).

`default_nettype none

module ishikai16_tb (
    input  wire         clk,
    input  wire         rst,
    input  wire         en,
    input  wire         step_in,
    input  wire         step_mode,
    input  wire         t_rst,
    input  wire [3:0]   ua_in,
    input  wire         side,
    output wire [127:0] pcm_bus,
    output wire [7:0]   dac_out
);
    wire [15:0] adc_in_packed = {
        3'b0, ua_in[3], 3'b0, ua_in[2], 3'b0, ua_in[1], 3'b0, ua_in[0]
    };
    wire en_rdy, step_rdy, step_mode_rdy, t_rst_rdy, adc_rdy, side_rdy, dac_ext_rdy;
    wire pcm_vld, dac_vld;
    wire [7:0] uo_unused, uio_unused;
    wire uo_vld, uio_vld;

    megabytebeat16 u_dut (
        .clk             (clk),
        .reset           (rst),
        ._side_r         (side),
        ._side_r_vld     (1'b1),
        ._side_r_rdy     (side_rdy),
        ._en_r           (en),
        ._en_r_vld       (1'b1),
        ._en_r_rdy       (en_rdy),
        ._step_r         (step_in),
        ._step_r_vld     (1'b1),
        ._step_r_rdy     (step_rdy),
        ._step_mode_r    (step_mode),
        ._step_mode_r_vld(1'b1),
        ._step_mode_r_rdy(step_mode_rdy),
        ._t_rst_r        (t_rst),
        ._t_rst_r_vld    (1'b1),
        ._t_rst_r_rdy    (t_rst_rdy),
        ._adc_in_r       (adc_in_packed),
        ._adc_in_r_vld   (1'b1),
        ._adc_in_r_rdy   (adc_rdy),
        // Unused: MegaBytebeatIshikai16 (DEBUG_MODE=false) folds these to zero gates.
        ._dac_ext_r      (8'd0),
        ._dac_ext_r_vld  (1'b0),
        ._dac_ext_r_rdy  (dac_ext_rdy),
        ._pcm_s          (pcm_bus),
        ._pcm_s_vld      (pcm_vld),
        ._pcm_s_rdy      (1'b1),
        ._dac_s          (dac_out),
        ._dac_s_vld      (dac_vld),
        ._dac_s_rdy      (1'b1),
        ._uo_s           (uo_unused),
        ._uo_s_vld       (uo_vld),
        ._uo_s_rdy       (1'b1),
        ._uio_s          (uio_unused),
        ._uio_s_vld      (uio_vld),
        ._uio_s_rdy      (1'b1)
    );

    wire _unused = &{
        en_rdy, step_rdy, step_mode_rdy, t_rst_rdy, adc_rdy, side_rdy, dac_ext_rdy,
        pcm_vld, dac_vld, uo_unused, uo_vld, uio_unused, uio_vld, 1'b0
    };
endmodule

`default_nettype wire
