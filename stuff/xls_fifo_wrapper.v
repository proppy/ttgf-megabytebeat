// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Parameterized ready/valid FIFO wrapper implementing the Google XLS
// `--fifo_module=xls_fifo_wrapper` contract (see XLS Codegen Options docs):
//   - Width:               positive integer datapath width in bits
//   - Depth:               non-negative entry capacity
//                            * Depth == 0: zero-FF combinational cut-through
//                              pass-through (EnableBypass == 1)
//                            * Depth == 1: single-slot storage register
//                            * Depth >= 2: circular ring buffer (any Depth >= 2)
//   - EnableBypass:        when 1 and empty, a simultaneous push & pop cuts
//                          through combinationally with zero-cycle latency
//   - RegisterPushOutputs: when 1 (Depth >= 1), `push_ready` is driven directly
//                          from a register (breaks ready-side comb path)
//   - RegisterPopOutputs:  when 1 (Depth >= 2), `pop_valid` and `pop_data` are
//                          driven directly from registers (breaks valid/data path)
//
// Written in strict Verilog-2001 for clean Yosys, Slang, Verilator (-Wall),
// and Icarus Verilog compilation.

`default_nettype none

module xls_fifo_wrapper #(
    parameter integer Width               = 1,
    parameter integer Depth               = 0,
    parameter [0:0]   EnableBypass        = 1'b1,
    parameter [0:0]   RegisterPushOutputs = 1'b0,
    parameter [0:0]   RegisterPopOutputs  = 1'b0
) (
    input  wire             clk,
    input  wire             rst,
    output wire             push_ready,
    input  wire             push_valid,
    input  wire [Width-1:0] push_data,
    input  wire             pop_ready,
    output wire             pop_valid,
    output wire [Width-1:0] pop_data
);

    generate
        if (Depth == 0) begin : gen_depth0
            // Zero-depth cut-through channel: pure combinational wires, 0 FFs.
            assign push_ready = pop_ready;
            assign pop_valid  = push_valid;
            assign pop_data   = push_data;

            wire _unused_d0 = &{clk, rst, 1'b0};
        end else if (Depth == 1) begin : gen_depth1
            reg             full_q;
            reg [Width-1:0] data_q;

            if (RegisterPushOutputs != 0) begin : gen_reg_push
                assign push_ready = ~full_q;
            end else begin : gen_comb_push
                assign push_ready = ~full_q | pop_ready;
            end

            if (EnableBypass != 0) begin : gen_bypass
                assign pop_valid = full_q | push_valid;
                assign pop_data  = full_q ? data_q : push_data;
            end else begin : gen_no_bypass
                assign pop_valid = full_q;
                assign pop_data  = data_q;
            end

            wire do_push    = push_valid & push_ready;
            wire do_pop     = pop_valid  & pop_ready;
            wire bypass_hit = (EnableBypass != 0) ? (~full_q & do_push & do_pop) : 1'b0;
            wire write_en   = do_push & ~bypass_hit;
            wire drain_only = full_q & do_pop & ~do_push;

            always @(posedge clk) begin
                if (rst) begin
                    full_q <= 1'b0;
                    data_q <= {Width{1'b0}};
                end else begin
                    if (write_en) begin
                        full_q <= 1'b1;
                        data_q <= push_data;
                    end else if (drain_only) begin
                        full_q <= 1'b0;
                    end
                end
            end
        end else begin : gen_depth_n
            localparam integer PtrW = (Depth <= 2) ? 1 : $clog2(Depth);
            localparam integer CntW = $clog2(Depth + 1);
            localparam integer OneInt = 1;
            localparam integer LastIdxInt = Depth - 1;
            localparam [PtrW-1:0] PtrOne   = OneInt[PtrW-1:0];
            localparam [CntW-1:0] CntOne   = OneInt[CntW-1:0];
            localparam [PtrW-1:0] LastIdx  = LastIdxInt[PtrW-1:0];
            localparam [CntW-1:0] DepthCnt = Depth[CntW-1:0];

            reg [Width-1:0] mem [0:Depth-1];
            reg [PtrW-1:0]  wr_ptr_q;
            reg [PtrW-1:0]  rd_ptr_q;
            reg [CntW-1:0]  count_q;
            reg             not_full_q;
            reg             not_empty_q;

            wire empty = ~not_empty_q;

            if (RegisterPushOutputs != 0) begin : gen_reg_push
                assign push_ready = not_full_q;
            end else begin : gen_comb_push
                assign push_ready = not_full_q | pop_ready;
            end

            wire do_push    = push_valid & push_ready;
            wire do_pop     = pop_valid  & pop_ready;
            wire bypass_hit = (EnableBypass != 0) ? (empty & do_push & do_pop) : 1'b0;
            wire mem_push   = do_push & ~bypass_hit;
            wire mem_pop    = do_pop  & ~bypass_hit;

            wire [PtrW-1:0] wr_ptr_next = (wr_ptr_q == LastIdx) ? {PtrW{1'b0}} : (wr_ptr_q + PtrOne);
            wire [PtrW-1:0] rd_ptr_next = (rd_ptr_q == LastIdx) ? {PtrW{1'b0}} : (rd_ptr_q + PtrOne);

            wire [CntW-1:0] count_next =
                (mem_push & ~mem_pop) ? (count_q + CntOne) :
                (~mem_push & mem_pop) ? (count_q - CntOne) :
                count_q;

            if (RegisterPopOutputs != 0) begin : gen_reg_pop
                reg [Width-1:0] head_data_q;

                always @(posedge clk) begin
                    if (rst) begin
                        head_data_q <= {Width{1'b0}};
                    end else if (empty && mem_push) begin
                        head_data_q <= push_data;
                    end else if (mem_pop) begin
                        if (count_q == CntOne) begin
                            if (mem_push) begin
                                head_data_q <= push_data;
                            end
                        end else begin
                            head_data_q <= mem[rd_ptr_next];
                        end
                    end
                end

                if (EnableBypass != 0) begin : gen_reg_pop_bypass
                    assign pop_valid = not_empty_q | push_valid;
                    assign pop_data  = not_empty_q ? head_data_q : push_data;
                end else begin : gen_reg_pop_nobypass
                    assign pop_valid = not_empty_q;
                    assign pop_data  = head_data_q;
                end
            end else begin : gen_comb_pop
                if (EnableBypass != 0) begin : gen_comb_pop_bypass
                    assign pop_valid = not_empty_q | push_valid;
                    assign pop_data  = not_empty_q ? mem[rd_ptr_q] : push_data;
                end else begin : gen_comb_pop_nobypass
                    assign pop_valid = not_empty_q;
                    assign pop_data  = mem[rd_ptr_q];
                end
            end

            integer idx;
            always @(posedge clk) begin
                if (rst) begin
                    wr_ptr_q    <= {PtrW{1'b0}};
                    rd_ptr_q    <= {PtrW{1'b0}};
                    count_q     <= {CntW{1'b0}};
                    not_full_q  <= 1'b1;
                    not_empty_q <= 1'b0;
                    for (idx = 0; idx < Depth; idx = idx + 1) begin
                        mem[idx] <= {Width{1'b0}};
                    end
                end else begin
                    if (mem_push) begin
                        mem[wr_ptr_q] <= push_data;
                        wr_ptr_q      <= wr_ptr_next;
                    end
                    if (mem_pop) begin
                        rd_ptr_q <= rd_ptr_next;
                    end
                    count_q     <= count_next;
                    not_full_q  <= (count_next != DepthCnt);
                    not_empty_q <= (count_next != {CntW{1'b0}});
                end
            end
        end
    endgenerate

endmodule

`default_nettype wire
