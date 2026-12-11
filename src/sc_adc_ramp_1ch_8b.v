// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0
//
// Structural 8-bit resistive-summing ramp ADC channel wrapper: 9x (* keep *) clkbuf_20
// drivers (tiel -> u_term + 8x clkinv_4 -> clkbuf_20 inverting step[7:0]), passive
// `r2r_ladder_8bit_sum` macro, and 3-stage comparator (`tiel` -> `aoi21_1` -> `inv_1` -> `buf_2`).

`default_nettype none

module sc_adc_ramp_1ch_8b (
    input  wire [7:0] step,
    input  wire       adc_in,
    output wire       cmp
);
`ifdef SIM
    r2r_ladder_8bit_sum u_r2r (
        .term(1'b0),
        .in(~step),
        .out(cmp),
        .sum_in(adc_in)
    );
`else
    wire       term_tie;
    wire       term_drv;
    wire [7:0] pre_drv;
    wire [7:0] in_drv;
    wire       vsum;
    wire       cmp_lo;
    wire       cmp_raw;
    wire       cmp_mid;

    /* verilator lint_off PINMISSING */
    (* keep *)
    gf180mcu_fd_sc_mcu7t5v0__tiel u_tiel (
        .ZN(term_tie)
    );

    (* keep *)
    gf180mcu_fd_sc_mcu7t5v0__clkbuf_20 u_term (
        .I(term_tie),
        .Z(term_drv)
    );

    genvar b;
    generate
        for (b = 0; b < 8; b = b + 1) begin : gen_drv
            // Non-dont_touch pre-inverter lets OpenROAD Resizer freely buffer upstream digital nets.
            (* keep *)
            gf180mcu_fd_sc_mcu7t5v0__clkinv_4 u_pre (
                .I(step[b]),
                .ZN(pre_drv[b])
            );

            (* keep *)
            gf180mcu_fd_sc_mcu7t5v0__clkbuf_20 u_buf (
                .I(pre_drv[b]),
                .Z(in_drv[b])
            );
        end
    endgenerate

    r2r_ladder_8bit_sum u_r2r (
        .term(term_drv),
        .in(in_drv),
        .out(vsum),
        .sum_in(adc_in)
    );

    (* keep *)
    gf180mcu_fd_sc_mcu7t5v0__tiel u_tiel_cmp (
        .ZN(cmp_lo)
    );

    (* keep *)
    gf180mcu_fd_sc_mcu7t5v0__aoi21_1 u_cmp (
        .A1(vsum),
        .A2(vsum),
        .B(cmp_lo),
        .ZN(cmp_raw)
    );

    (* keep *)
    gf180mcu_fd_sc_mcu7t5v0__inv_1 u_inv_cmp (
        .I(cmp_raw),
        .ZN(cmp_mid)
    );

    // Non-dont_touch post-buffer restores rail-to-rail swing and isolates u_inv_cmp from fanout.
    (* keep *)
    gf180mcu_fd_sc_mcu7t5v0__buf_2 u_post (
        .I(cmp_mid),
        .Z(cmp)
    );
    /* verilator lint_on PINMISSING */
`endif
endmodule
`default_nettype wire
