// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// 2-FF asynchronous input synchronizer with optional /N-tick rising-edge pulse
// stretcher (`PULSE_STRETCH = 1`): captures narrow external Eurorack triggers
// arriving between `tick_en` pulses without double-firing on held-HIGH inputs.
//
//                    2-FF CDC            Edge detect & /N-tick stretch (PULSE_STRETCH=1)
//                 +-----+  +-----+
//   async_in ---->| ff0 |->| ff1 |---+--------------------------------------> sync_level
//                 +-----+  +-----+   |
//                                    +--> +------+   rising = ff1 & !prev
//                                    |    | prev |-> (+)----+--> (|) -------> sync_edge
//                                    |    +------+          |     ^
//                                    |                      v     |
//                                    |                  +------+  |
//                                    |                  | pend |--+ (set on rising,
//                                    |                  +------+  |  clr on tick_en)
//                                    +-----------------------(|)--+---------> sync_stretched
//
//   Narrow pulse:      __|-|_____________________   Held HIGH:  __|------------|_____
//   tick_en:           ______________|_______|___               _________|_______|___
//   sync_edge:         ____|---------|___________               ____|----|___________
//   sync_stretched:    ____|---------|___________               ____|------------|___

`default_nettype none

module input_sync #(
    parameter PULSE_STRETCH = 1
) (
    input  wire clk,
    input  wire rst,
    input  wire tick_en,
    input  wire async_in,
    output wire sync_level,
    output wire sync_edge,
    output wire sync_stretched
);
    (* keep *) reg ff0, ff1;
    always @(posedge clk) begin
        if (rst) begin
            ff0 <= 1'b0;
            ff1 <= 1'b0;
        end else begin
            ff0 <= async_in;
            ff1 <= ff0;
        end
    end
    assign sync_level = ff1;

    generate
        if (PULSE_STRETCH != 0) begin : gen_stretch
            reg prev, pend;
            wire rising = ff1 && !prev;
            always @(posedge clk) begin
                if (rst) begin
                    prev <= 1'b0;
                    pend <= 1'b0;
                end else begin
                    prev <= ff1;
                    if (tick_en)     pend <= 1'b0;
                    else if (rising) pend <= 1'b1;
                end
            end
            assign sync_edge      = rising || pend;
            assign sync_stretched = ff1    || pend;
        end else begin : gen_level_only
            wire _unused = &{tick_en, 1'b0};
            assign sync_edge      = 1'b0;
            assign sync_stretched = ff1;
        end
    endgenerate
endmodule

`default_nettype wire
