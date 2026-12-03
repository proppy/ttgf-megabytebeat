// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Thin Verilator d_cosim wrapper around the XLS-generated `megabytebeat` core.
// Exposes the 4-bit ramp step, 5x 8-bit DAC codes, and synced debug probes to ngspice
// while running the actual XLS RTL closed-loop with the BSIM3v3 SPICE ADC/DAC ladders
// and GF180MCU foundry I/O pads (`src/eurorack_cosim.spice`).

`default_nettype none

module cosim_digital_core (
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
    output wire [7:0] dac_d_4
);
    wire reset = !rst_n;

    // 2-FF synchronizer on the Eurorack Schmitt-trigger pad input (preserves port in d_cosim)
    reg bpm_ff0 = 1'b0;
    /* verilator lint_off UNUSEDSIGNAL */
    reg bpm_ff1 = 1'b0;
    /* verilator lint_on UNUSEDSIGNAL */
    always @(posedge clk) begin
        if (reset) begin
            bpm_ff0 <= 1'b0;
            bpm_ff1 <= 1'b0;
        end else begin
            bpm_ff0 <= bpm_in;
            bpm_ff1 <= bpm_ff0;
        end
    end

    wire [15:0] cmp_packed = {3'b0, cmp_3, 3'b0, cmp_2, 3'b0, cmp_1, 3'b0, cmp_0};
    wire [39:0] pcm_bus;

    megabytebeat u_core (
        .clk(clk),
        .reset(reset),
        ._en_r(rst_n),
        ._en_r_vld(1'b1),
        ._en_r_rdy(),
        ._adc_in_r(cmp_packed),
        ._adc_in_r_vld(1'b1),
        ._adc_in_r_rdy(),
`ifdef COSIM_HAS_DAC_SEL
        ._dac_sel_r(6'd0),
        ._dac_sel_r_vld(1'b1),
        ._dac_sel_r_rdy(),
`endif
        ._pcm_s(pcm_bus),
        ._pcm_s_vld(),
        ._pcm_s_rdy(1'b1),
        ._dac_s(),
        ._dac_s_vld(),
        ._dac_s_rdy(1'b1)
    );

    // Cycle-exact mirror of adc_ramp::AdcState::step for SPICE ramp drive and debug probes.
    // While reset=1 (rst_n=0), adc_step clamps to 4'hF so clkinv_12 drivers hold ladders at 0 V.
    reg [3:0]  step_cnt    = 4'd0;
    reg [3:0]  adc_done    = 4'd0;
    reg [3:0]  adc_v0      = 4'ha;
    reg [3:0]  adc_v1      = 4'h2;
    reg [3:0]  adc_v2      = 4'ha;
    reg [3:0]  adc_v3      = 4'h0;
    reg [15:0] held_params = 16'h0a2a;
    reg        tick_r      = 1'b0;

    wire [3:0] cmp_vec = {cmp_3, cmp_2, cmp_1, cmp_0};
    wire       is_zero = (step_cnt == 4'd0);
    wire       is_last = (step_cnt == 4'd15);
    wire [3:0] d_prev  = is_zero ? 4'd0 : adc_done;
    wire [3:0] trig    = ~d_prev & (~cmp_vec | {4{is_last}});
    wire [3:0] nv0     = trig[0] ? step_cnt : adc_v0;
    wire [3:0] nv1     = trig[1] ? step_cnt : adc_v1;
    wire [3:0] nv2     = trig[2] ? step_cnt : adc_v2;
    wire [3:0] nv3     = trig[3] ? step_cnt : adc_v3;

    always @(posedge clk) begin
        if (reset) begin
            step_cnt    <= 4'd0;
            adc_done    <= 4'd0;
            adc_v0      <= 4'ha;
            adc_v1      <= 4'h2;
            adc_v2      <= 4'ha;
            adc_v3      <= 4'h0;
            held_params <= 16'h0a2a;
            tick_r      <= 1'b0;
        end else begin
            step_cnt <= step_cnt + 4'd1;
            adc_done <= d_prev | trig;
            adc_v0   <= nv0;
            adc_v1   <= nv1;
            adc_v2   <= nv2;
            adc_v3   <= nv3;
            if (is_last) held_params <= {nv3, nv2, nv1, nv0};
            tick_r <= (step_cnt[1:0] == 2'b11);
        end
    end

    assign adc_step        = reset ? 4'hF : step_cnt;
    assign dbg_a           = held_params[3:0];
    assign dbg_b           = held_params[7:4];
    assign dbg_c           = held_params[11:8];
    assign dbg_d           = held_params[15:12];
    assign dbg_sample_tick = tick_r;
    assign dac_d_0         = reset ? 8'h00 : pcm_bus[7:0];
    assign dac_d_1         = reset ? 8'h00 : pcm_bus[15:8];
    assign dac_d_2         = reset ? 8'h00 : pcm_bus[23:16];
    assign dac_d_3         = reset ? 8'h00 : pcm_bus[31:24];
    assign dac_d_4         = reset ? 8'h00 : pcm_bus[39:32];
endmodule

`default_nettype wire
