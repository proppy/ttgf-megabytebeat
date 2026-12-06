# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for `src/check_sdc_multicycle.py` (positive & negative coverage)."""

from __future__ import annotations

from pathlib import Path
import sys
import textwrap

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

import check_sdc_multicycle as csm  # noqa: E402


def _make_sdc(
    tmp_path: Path, setup: int = 4, hold: int | None = None, name: str = "test.sdc"
) -> Path:
    if hold is None:
        hold = setup - 1
    content = textwrap.dedent(
        f"""\
        # Synthetic test SDC
        set u_megabytebeat_regs {{}}
        foreach pin [all_registers -output_pins] {{
            set net [get_nets -quiet -of_objects $pin]
            if {{ $net ne "" }} {{
                set net_name [get_full_name [lindex $net 0]]
                if {{ [string match "*u_megabytebeat.*" $net_name] || [string match "*pcm_bus*" $net_name] }} {{
                    set cell [lindex [get_cells -quiet -of_objects $pin] 0]
                    if {{ $cell ne "" && [lsearch -exact $u_megabytebeat_regs $cell] < 0 }} {{
                        lappend u_megabytebeat_regs $cell
                    }}
                }}
            }}
        }}
        set_multicycle_path -setup {setup} -from $u_megabytebeat_regs -to $u_megabytebeat_regs
        set_multicycle_path -hold  {hold} -from $u_megabytebeat_regs -to $u_megabytebeat_regs
        """
    )
    p = tmp_path / name
    p.write_text(content, encoding="utf-8")
    return p


def _make_signoff_sdc(
    tmp_path: Path,
    cells: list[str],
    setup: int = 4,
    hold: int | None = None,
    *,
    to_cells: list[str] | None = None,
    name: str = "signoff.sdc",
) -> Path:
    if hold is None:
        hold = setup - 1
    from_list = " \\\n      ".join(f"[get_cells {{{c}}}]" for c in cells)
    to_list = " \\\n      ".join(
        f"[get_cells {{{c}}}]" for c in (cells if to_cells is None else to_cells)
    )
    content = textwrap.dedent(
        f"""\
        set_multicycle_path -setup\\
            -from [list {from_list}]\\
            -to [list {to_list}] {setup}
        set_multicycle_path -hold\\
            -from [list {from_list}]\\
            -to [list {to_list}] {hold}
        """
    )
    p = tmp_path / name
    p.write_text(content, encoding="utf-8")
    return p


def _mod4_enable_netlist(
    *,
    wrap_at_3: bool = False,
    extra_cells: str = "",
    extra_matched_count: int = 0,
    leak_on_c2: bool = False,
    unknown_cell_in_cone: bool = False,
    stuck_held: bool = False,
    bad_async_rn: bool = False,
    comb_cycle: bool = False,
) -> str:
    """Build a synthetic GF180MCU `.pnl.v` netlist with modulo-4 `u_clk_div` (or mod-3 if `wrap_at_3`)."""
    # cnt[1:0] modulo-4 next-state (when rst_n=1):
    #   next0 = rst_n & ~cnt0
    #   next1 = rst_n & (cnt0 ^ cnt1)
    # If wrap_at_3 (modulo-3: 0->1->2->0):
    #   at cnt=2 (10): next0=0, next1=0  =>  next0 = rst_n & ~cnt0 & ~cnt1, next1 = rst_n & cnt0 & ~cnt1
    if wrap_at_3:
        cnt_logic = """\
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_inv_c0 (.I(cnt0), .ZN(cnt0_n), .VDD(VPWR), .VSS(VGND));
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_inv_c1 (.I(cnt1), .ZN(cnt1_n), .VDD(VPWR), .VSS(VGND));
          gf180mcu_fd_sc_mcu7t5v0__and3_1 u_c0_d (.A1(rst_n), .A2(cnt0_n), .A3(cnt1_n), .Z(cnt0_d));
          gf180mcu_fd_sc_mcu7t5v0__and3_1 u_c1_d (.A1(rst_n), .A2(cnt0), .A3(cnt1_n), .Z(cnt1_d));
        """
    else:
        cnt_logic = """\
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_inv_c0 (.I(cnt0), .ZN(cnt0_n), .VDD(VPWR), .VSS(VGND));
          gf180mcu_fd_sc_mcu7t5v0__and2_1 u_c0_d (.A1(rst_n), .A2(cnt0_n), .Z(cnt0_d));
          gf180mcu_fd_sc_mcu7t5v0__xor2_1 u_c1_x (.A1(cnt0), .A2(cnt1), .Z(cnt1_x));
          gf180mcu_fd_sc_mcu7t5v0__and2_1 u_c1_d (.A1(rst_n), .A2(cnt1_x), .Z(cnt1_d));
        """

    # tick_en = cnt0 & cnt1 (fires only on cnt == 3); if leak_on_c2, tick_en = cnt1 (fires on cnt == 2 and 3!)
    if leak_on_c2:
        tick_logic = "  gf180mcu_fd_sc_mcu7t5v0__buf_1 u_tick (.I(cnt1), .Z(tick_en));\n"
    elif unknown_cell_in_cone:
        tick_logic = (
            "  gf180mcu_fd_sc_mcu7t5v0__mystery_1 u_tick (.A1(cnt0), .A2(cnt1), .Z(tick_en));\n"
        )
    elif comb_cycle:
        tick_logic = (
            "  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_tick (.A1(cnt0), .A2(cyc_b), .Z(tick_en));\n"
            "  gf180mcu_fd_sc_mcu7t5v0__inv_1 u_cyc (.I(tick_en), .ZN(cyc_b));\n"
        )
    else:
        tick_logic = (
            "  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_tick (.A1(cnt0), .A2(cnt1), .Z(tick_en));\n"
        )

    # FF 1: \u_megabytebeat.state[0]  uses AOI22 + INV hold-feedback cone (no mux2!)
    #   D = ~((~tick_en & ~Q) | (tick_en & ~next_data)) = (~tick_en & Q) | (tick_en & next_data)
    #   Actually simpler exact De Morgan:
    #   hold_n = ~((~tick_en & Q) | (tick_en & ui_in[0]))  via aoi22
    #   D = ~hold_n  via inv  => when tick_en=0: D = Q; when tick_en=1: D = ui_in[0]
    #   If stuck_held: D = Q directly (ignores tick_en!)
    if stuck_held:
        ff1_d = "  gf180mcu_fd_sc_mcu7t5v0__buf_1 u_ff1_d (.I(\\u_megabytebeat.state[0] ), .Z(st0_d));\n"
    else:
        ff1_d = """\
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_tick_n (.I(tick_en), .ZN(tick_en_n));
          gf180mcu_fd_sc_mcu7t5v0__aoi22_1 u_st0_aoi (
            .A1(tick_en_n), .A2(\\u_megabytebeat.state[0] ),
            .B1(tick_en), .B2(ui_in[0]),
            .ZN(st0_d_n)
          );
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_st0_inv (.I(st0_d_n), .ZN(st0_d));
        """

    if bad_async_rn:
        ff1_inst = """\
          gf180mcu_fd_sc_mcu7t5v0__dffrnq_1 _ff_st0_ (
            .CLK(clk_leaf), .D(st0_d), .RN(ui_in[1]), .Q(\\u_megabytebeat.state[0] ),
            .VDD(VPWR), .VNW(VPWR), .VPW(VGND), .VSS(VGND)
          );
        """
    else:
        ff1_inst = """\
          gf180mcu_fd_sc_mcu7t5v0__dffrnq_1 _ff_st0_ (
            .CLK(clk_leaf), .D(st0_d), .RN(rst_n), .Q(\\u_megabytebeat.state[0] ),
            .VDD(VPWR), .VNW(VPWR), .VPW(VGND), .VSS(VGND)
          );
        """

    extra_matched = []
    for idx in range(extra_matched_count):
        extra_matched.append(
            f"""\
          gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_ext_mux_{idx} (
            .I0(\\u_megabytebeat.extra[{idx}] ), .I1(ui_in[2]), .S(tick_en), .Z(ext_d_{idx})
          );
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_ext_{idx}_ (
            .CLK(clk_leaf), .D(ext_d_{idx}), .Q(\\u_megabytebeat.extra[{idx}] )
          );
            """
        )

    return textwrap.dedent(
        f"""\
        module tt_synth (VPWR, VGND, clk, rst_n, ena, ui_in, uo_out);
          inout VPWR;
          inout VGND;
          input clk;
          input rst_n;
          input ena;
          input [7:0] ui_in;
          output [7:0] uo_out;

          // Clock tree + load-only clkbuf (no Z pin) + physical filler/analog cells
          gf180mcu_fd_sc_mcu7t5v0__clkbuf_4 u_clkbuf_root (.I(clk), .Z(clk_mid));
          gf180mcu_fd_sc_mcu7t5v0__clkbuf_2 u_clkbuf_leaf (.I(clk_mid), .Z(clk_leaf));
          gf180mcu_fd_sc_mcu7t5v0__clkbuf_1 u_clkbuf_load_only (.I(clk_leaf));
          gf180mcu_fd_sc_mcu7t5v0__fill_1 u_fill0 (.VDD(VPWR), .VSS(VGND));
          gf180mcu_fd_sc_mcu7t5v0__fillcap_4 u_fcap0 (.VDD(VPWR), .VSS(VGND));
          gf180mcu_fd_sc_mcu7t5v0__filltie u_ftie0 (.VDD(VPWR), .VSS(VGND));
          gf180mcu_fd_sc_mcu7t5v0__endcap u_ec0 (.VDD(VPWR), .VSS(VGND));
          gf180mcu_fd_sc_mcu7t5v0__antenna u_ant0 (.I(clk_leaf));
          r2r_ladder_8bit u_dac0 (.in({{ui_in[7:0]}}), .out(uo_out[0]));

          // u_clk_div 2-bit counter (unmatched)
          assign cnt0 = \\u_clk_div.cnt[0] ;
          assign cnt1 = \\u_clk_div.cnt[1] ;
        {cnt_logic}
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_cnt0_ (.CLK(clk_leaf), .D(cnt0_d), .Q(\\u_clk_div.cnt[0] ));
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_cnt1_ (.CLK(clk_leaf), .D(cnt1_d), .Q(\\u_clk_div.cnt[1] ));

        {tick_logic}

          // Matched FF 1: AOI22 + INV hold-feedback cone (escaped name)
        {ff1_d}
        {ff1_inst}

          // Matched FF 2: pcm_bus[0] using OAI21 + MUX2 + DLYA
          gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_pcm_mux (
            .I0(pcm_bus_alias), .I1(ui_in[1]), .S(tick_en), .Z(pcm0_pre)
          );
          gf180mcu_fd_sc_mcu7t5v0__dlya_1 u_pcm_dly (.I(pcm0_pre), .Z(pcm0_d));
          assign pcm_bus_alias = pcm_bus[0];
          gf180mcu_fd_sc_mcu7t5v0__dffq_2 _ff_pcm0_ (.CLK(clk_leaf), .D(pcm0_d), .Q(pcm_bus[0]));

          // Matched FF 3: QN-only FF (exercises QN output pin matching and inverted feedback)
          //   QN = ~Q => Q = ~QN => when tick_en=0, D = ~QN = Q!
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_qn_inv (.I(\\u_megabytebeat.qn_reg ), .ZN(qn_reg_q));
          gf180mcu_fd_sc_mcu7t5v0__oai21_1 u_qn_oai1 (.A1(tick_en), .A2(qn_reg_q), .B(1'b1), .ZN(qn_p1));
          gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_qn_mux (.I0(qn_reg_q), .I1(ui_in[3]), .S(tick_en), .Z(qn_d));
          gf180mcu_fd_sc_mcu7t5v0__dff_1 _ff_qn_ (.CLK(clk_leaf), .D(qn_d), .QN(\\u_megabytebeat.qn_reg ));

          // Unmatched 1-cycle FFs: u_pwm0 and u_sync_step
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_pwm_inv (.I(\\u_pwm0.count[0] ), .ZN(pwm_d));
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_pwm0_ (.CLK(clk_leaf), .D(pwm_d), .Q(\\u_pwm0.count[0] ));
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_sync0_ (.CLK(clk_leaf), .D(ui_in[4]), .Q(\\u_sync_step.ff0 ));

        {"".join(extra_matched)}
        {extra_cells}
        endmodule
        """
    )


def _mod4_icg_netlist(
    *,
    te_high: bool = False,
    e_leak_c2: bool = False,
    standby_leak: bool = False,
    extra_cells: str = "",
) -> str:
    """Build a synthetic GF180MCU ISHI-KAI `.nl.v` netlist with `u_icg` (`icgtp_4`)."""
    te_cell = (
        "  gf180mcu_fd_sc_mcu7t5v0__tieh u_te (.Z(icg_te));\n"
        if te_high
        else "  gf180mcu_fd_sc_mcu7t5v0__tiel u_te (.ZN(icg_te));\n"
    )
    if e_leak_c2:
        # Leaks HIGH on c==2 (cnt1=1, cnt0=0) in addition to c==3
        tick_expr = "  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_tick (.A1(ena), .A2(cnt1), .Z(tick_en));\n"
    elif standby_leak:
        # Forgets to gate tick_en with ena -> leaks when ena=0 and cnt=X!
        tick_expr = (
            "  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_tick (.A1(cnt0), .A2(cnt1), .Z(tick_en));\n"
        )
    else:
        tick_expr = "  gf180mcu_fd_sc_mcu7t5v0__and3_1 u_tick (.A1(ena), .A2(cnt0), .A3(cnt1), .Z(tick_en));\n"

    return textwrap.dedent(
        f"""\
        module ishikai_synth (clk, rst_n, ena, din, uo);
          input clk;
          input rst_n;
          input ena;
          input din;
          output uo;

          gf180mcu_fd_sc_mcu7t5v0__clkbuf_4 u_clk_buf (.I(clk), .Z(clk_tree));

          // u_clk_div (modulo-4 when ena=1 & rst_n=1; resets to 0 when !ena)
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_c0n (.I(\\u_clk_div.cnt[0] ), .ZN(cnt0_n));
          gf180mcu_fd_sc_mcu7t5v0__and3_1 u_c0d (.A1(rst_n), .A2(ena), .A3(cnt0_n), .Z(cnt0_d));
          gf180mcu_fd_sc_mcu7t5v0__xor2_1 u_c1x (.A1(\\u_clk_div.cnt[0] ), .A2(\\u_clk_div.cnt[1] ), .Z(cnt1_x));
          gf180mcu_fd_sc_mcu7t5v0__and3_1 u_c1d (.A1(rst_n), .A2(ena), .A3(cnt1_x), .Z(cnt1_d));
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_cnt0_ (.CLK(clk_tree), .D(cnt0_d), .Q(\\u_clk_div.cnt[0] ));
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_cnt1_ (.CLK(clk_tree), .D(cnt1_d), .Q(\\u_clk_div.cnt[1] ));

          // ena_q 1-cycle FF on clk
          gf180mcu_fd_sc_mcu7t5v0__dffrnq_1 _ff_ena_q_ (.CLK(clk_tree), .D(ena), .RN(rst_n), .Q(ena_q));

          assign cnt0 = \\u_clk_div.cnt[0] ;
          assign cnt1 = \\u_clk_div.cnt[1] ;
        {tick_expr}
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_rst_inv (.I(rst_n), .ZN(rst));
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_ena_inv (.I(ena), .ZN(ena_n));
          gf180mcu_fd_sc_mcu7t5v0__and2_1 u_flush (.A1(ena_q), .A2(ena_n), .Z(ena_fall));
          gf180mcu_fd_sc_mcu7t5v0__or3_1 u_clk_en (.A1(tick_en), .A2(rst), .A3(ena_fall), .Z(clk_en));

        {te_cell}
          gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (.CLK(clk_tree), .E(clk_en), .TE(icg_te), .Q(gclk));
          gf180mcu_fd_sc_mcu7t5v0__clkbuf_4 u_gclk_buf (.I(gclk), .Z(gclk_leaf));

          // Matched FFs on gclk
          gf180mcu_fd_sc_mcu7t5v0__inv_1 u_st_inv (.I(\\u_megabytebeat.t[0] ), .ZN(t0_d));
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_t0_ (.CLK(gclk_leaf), .D(t0_d), .Q(\\u_megabytebeat.t[0] ));
          gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_pcm0_ (.CLK(gclk_leaf), .D(\\u_megabytebeat.t[0] ), .Q(pcm_bus[0]));
        {extra_cells}
        endmodule
        """
    )


# ---------------------------------------------------------------------------
# 1. Real repository SDC parsing tests
# ---------------------------------------------------------------------------


def test_parse_real_repo_sdcs() -> None:
    for rel in ("src/tt_um_proppy_megabytebeat.sdc", "ishikai/megabytebeat_macro.sdc"):
        rules = csm.parse_source_sdc(REPO_ROOT / rel)
        assert rules.patterns == ("*u_megabytebeat.*", "*pcm_bus*")
        assert rules.setup == 250
        assert rules.hold == 249
        assert rules.reg_var == "$u_megabytebeat_regs"


def test_parse_source_sdc_rejects_bad_hold(tmp_path: Path) -> None:
    bad_sdc = _make_sdc(tmp_path, setup=250, hold=250)
    with pytest.raises(csm.AuditError, match="hold == setup - 1"):
        csm.parse_source_sdc(bad_sdc)


# ---------------------------------------------------------------------------
# 2. TT `enable` mode positive & negative tests
# ---------------------------------------------------------------------------


def test_enable_mode_pass_and_signoff(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "tt.pnl.v"
    nl.write_text(_mod4_enable_netlist(), encoding="utf-8")
    signoff = _make_signoff_sdc(tmp_path, ["_ff_st0_", "_ff_pcm0_", "_ff_qn_"], setup=4)

    report = csm.audit_sdc_multicycle(nl, sdc, mode="auto", signoff_sdc_path=signoff)
    assert report.mode == "enable"
    assert report.clk_div_modulus == 4
    assert report.clk_div_bits == 2
    assert report.matched_count == 3
    assert report.unmatched_count == 4
    assert report.signoff_checked is True


def test_enable_mode_rejects_1cycle_ff_matching_megabytebeat(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    rogue = """\
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_rogue_ (
        .CLK(clk_leaf), .D(ui_in[5]), .Q(\\u_megabytebeat.accidental_1cyc )
      );
    """
    nl = tmp_path / "rogue.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=rogue), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="_ff_rogue_.*fails D==Q hold proof"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_enable_mode_rejects_1cycle_ff_matching_pcm_bus(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    rogue = """\
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_rogue_pcm_ (
        .CLK(clk_leaf), .D(ui_in[6]), .Q(pcm_bus[7])
      );
    """
    nl = tmp_path / "rogue_pcm.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=rogue), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="_ff_rogue_pcm_.*fails D==Q hold proof"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_enable_mode_rejects_single_cycle_leak_on_c_eq_n_minus_2(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "leak_c2.v"
    nl.write_text(_mod4_enable_netlist(leak_on_c2=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match=r"non-tick counter states \[2\]"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_enable_mode_rejects_missed_renamed_tick_gated_ff(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    renamed = """\
      gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_ren_mux (.I0(net999), .I1(ui_in[7]), .S(tick_en), .Z(ren_d));
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_renamed_ (.CLK(clk_leaf), .D(ren_d), .Q(net999));
    """
    nl = tmp_path / "missed.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=renamed), encoding="utf-8")

    with pytest.raises(csm.AuditError, match=r"unmatched non-clk_div FF.*_ff_renamed_.*net999"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_enable_mode_rejects_divider_modulus_mismatch(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "mod3.v"
    nl.write_text(_mod4_enable_netlist(wrap_at_3=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="u_clk_div modulus mismatch at cnt=2"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_enable_mode_rejects_unknown_logic_cell_in_cone(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "unknown.v"
    nl.write_text(_mod4_enable_netlist(unknown_cell_in_cone=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="Unknown logic cell.*mystery_1"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_enable_mode_rejects_combinational_cycle(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "cycle.v"
    nl.write_text(_mod4_enable_netlist(comb_cycle=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="Combinational cycle detected"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_enable_mode_rejects_stuck_held_matched_ff(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "stuck.v"
    nl.write_text(_mod4_enable_netlist(stuck_held=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="remain stuck-held.*cnt=3"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_enable_mode_rejects_active_async_reset_on_non_tick(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "bad_rn.v"
    nl.write_text(_mod4_enable_netlist(bad_async_rn=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="async RN can assert"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


# ---------------------------------------------------------------------------
# 3. ISHI-KAI `icg` mode positive & negative tests
# ---------------------------------------------------------------------------


def test_icg_mode_pass_and_auto_detect(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "ishikai.nl.v"
    nl.write_text(_mod4_icg_netlist(), encoding="utf-8")
    signoff = _make_signoff_sdc(tmp_path, ["_ff_t0_", "_ff_pcm0_"], setup=4)

    report = csm.audit_sdc_multicycle(nl, sdc, mode="auto", signoff_sdc_path=signoff)
    assert report.mode == "icg"
    assert report.icg_count == 1
    assert report.matched_count == 2
    assert report.unmatched_count == 3
    assert report.signoff_checked is True


def test_icg_mode_rejects_1cycle_ff_on_clk_matched_by_sdc(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    rogue = """\
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_bad_clk_ (
        .CLK(clk_tree), .D(ena), .Q(\\u_megabytebeat.on_fast_clk )
      );
    """
    nl = tmp_path / "icg_bad_matched.nl.v"
    nl.write_text(_mod4_icg_netlist(extra_cells=rogue), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="NOT clocked by ICG 'u_icg'.*_ff_bad_clk_"):
        csm.audit_sdc_multicycle(nl, sdc, mode="icg")


def test_icg_mode_rejects_gclk_ff_missed_by_sdc(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    missed = """\
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_missed_gclk_ (
        .CLK(gclk_leaf), .D(ena), .Q(net999)
      );
    """
    nl = tmp_path / "icg_missed.nl.v"
    nl.write_text(_mod4_icg_netlist(extra_cells=missed), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="NOT clocked by primary port 'clk'.*_ff_missed_gclk_"):
        csm.audit_sdc_multicycle(nl, sdc, mode="icg")


def test_icg_mode_rejects_te_tied_high(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "icg_te1.nl.v"
    nl.write_text(_mod4_icg_netlist(te_high=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="TE pin is not deterministically 0"):
        csm.audit_sdc_multicycle(nl, sdc, mode="icg")


def test_icg_mode_rejects_e_leak_on_non_tick(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "icg_eleak.nl.v"
    nl.write_text(_mod4_icg_netlist(e_leak_c2=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match=r"E pin violates tick-gating.*\[2\]"):
        csm.audit_sdc_multicycle(nl, sdc, mode="icg")


def test_icg_mode_rejects_standby_ena0_leak(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "icg_standby.nl.v"
    nl.write_text(_mod4_icg_netlist(standby_leak=True), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="E pin leaks in standby"):
        csm.audit_sdc_multicycle(nl, sdc, mode="icg")


# ---------------------------------------------------------------------------
# 4. Signoff SDC drift, variable FF count invariance, and CLI exit codes
# ---------------------------------------------------------------------------


def test_signoff_sdc_drift_missing_extra_and_wrong_multiplier(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    nl = tmp_path / "tt.pnl.v"
    nl.write_text(_mod4_enable_netlist(), encoding="utf-8")

    missing = _make_signoff_sdc(tmp_path, ["_ff_st0_", "_ff_pcm0_"], setup=4, name="missing.sdc")
    with pytest.raises(csm.AuditError, match="cell set drift.*missing=.*_ff_qn_"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable", signoff_sdc_path=missing)

    extra = _make_signoff_sdc(
        tmp_path, ["_ff_st0_", "_ff_pcm0_", "_ff_qn_", "_ff_phantom_"], setup=4, name="extra.sdc"
    )
    with pytest.raises(csm.AuditError, match="cell set drift.*extra=.*_ff_phantom_"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable", signoff_sdc_path=extra)

    wrong_mult = _make_signoff_sdc(
        tmp_path, ["_ff_st0_", "_ff_pcm0_", "_ff_qn_"], setup=8, hold=7, name="wrong_mult.sdc"
    )
    with pytest.raises(csm.AuditError, match="Signoff SDC multiplier mismatch"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable", signoff_sdc_path=wrong_mult)


def test_variable_ff_count_invariance(tmp_path: Path) -> None:
    """Audit must not hardcode FF counts — works identically for arbitrary matched FF counts."""
    sdc = _make_sdc(tmp_path, setup=4)
    for extra in (0, 5):
        nl = tmp_path / f"tt_{extra}.pnl.v"
        nl.write_text(_mod4_enable_netlist(extra_matched_count=extra), encoding="utf-8")
        report = csm.audit_sdc_multicycle(nl, sdc, mode="enable")
        assert report.matched_count == 3 + extra


def test_cli_exit_codes(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    good = tmp_path / "good.v"
    good.write_text(_mod4_enable_netlist(), encoding="utf-8")
    bad = tmp_path / "bad.v"
    bad.write_text(_mod4_enable_netlist(leak_on_c2=True), encoding="utf-8")

    rc_ok = csm.main(["--netlist", str(good), "--sdc", str(sdc), "--mode", "enable"])
    out_ok = capsys.readouterr()
    assert rc_ok == 0
    assert "SDC Multicycle Audit PASS" in out_ok.out

    rc_fail = csm.main(["--netlist", str(bad), "--sdc", str(sdc), "--mode", "enable"])
    out_fail = capsys.readouterr()
    assert rc_fail == 1
    assert "SDC Multicycle Audit FAIL" in out_fail.err


# ---------------------------------------------------------------------------
# 5. Soundness & evaluator edge-case tests
# ---------------------------------------------------------------------------


def test_rejects_duplicate_combinational_drivers_on_same_net(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    dup = """\
      gf180mcu_fd_sc_mcu7t5v0__tieh u_bad_short (.Z(tick_en));
    """
    nl = tmp_path / "dup_comb.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=dup), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="Multiple drivers on net 'tick_en'"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_rejects_duplicate_dff_and_comb_driver_on_same_net(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    dup = """\
      gf180mcu_fd_sc_mcu7t5v0__tieh u_short_q (.Z(pcm_bus[0]));
    """
    nl = tmp_path / "dup_dff_comb.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=dup), encoding="utf-8")

    with pytest.raises(csm.AuditError, match=r"Multiple drivers on net 'pcm_bus\[0\]'"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_rejects_internal_driver_on_input_only_port(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    drv_in = """\
      gf180mcu_fd_sc_mcu7t5v0__tieh u_drive_input (.Z(ui_in[0]));
    """
    nl = tmp_path / "drv_input.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=drv_in), encoding="utf-8")

    with pytest.raises(csm.AuditError, match=r"drives input-only port 'ui_in\[0\]'"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_rejects_odd_clkinv_inversion_on_matched_ff(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    inv_ff = """\
      gf180mcu_fd_sc_mcu7t5v0__clkinv_1 u_bad_clkinv (.I(clk_leaf), .ZN(clk_inv));
      gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_inv_mux (
        .I0(\\u_megabytebeat.inv_reg ), .I1(ui_in[2]), .S(tick_en), .Z(inv_reg_d)
      );
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_inv_clk_ (
        .CLK(clk_inv), .D(inv_reg_d), .Q(\\u_megabytebeat.inv_reg )
      );
    """
    nl = tmp_path / "odd_clkinv.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=inv_ff), encoding="utf-8")

    with pytest.raises(csm.AuditError, match=r"_ff_inv_clk_.*clock polarity/root invalid.*True"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_accepts_even_clkinv_pair_on_matched_ff(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    even_ff = """\
      gf180mcu_fd_sc_mcu7t5v0__clkinv_1 u_clkinv1 (.I(clk_leaf), .ZN(clk_inv1));
      gf180mcu_fd_sc_mcu7t5v0__clkinv_1 u_clkinv2 (.I(clk_inv1), .ZN(clk_inv2));
      gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_even_mux (
        .I0(\\u_megabytebeat.even_reg ), .I1(ui_in[2]), .S(tick_en), .Z(even_reg_d)
      );
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_even_clk_ (
        .CLK(clk_inv2), .D(even_reg_d), .Q(\\u_megabytebeat.even_reg )
      );
    """
    nl = tmp_path / "even_clkinv.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=even_ff), encoding="utf-8")

    report = csm.audit_sdc_multicycle(nl, sdc, mode="enable")
    assert report.matched_count == 4


def test_rejects_falling_edge_clkn_dff_as_matched_ff(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    clkn_ff = """\
      gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_clkn_mux (
        .I0(\\u_megabytebeat.neg_reg ), .I1(ui_in[2]), .S(tick_en), .Z(neg_reg_d)
      );
      gf180mcu_fd_sc_mcu7t5v0__dffnrnq_1 _ff_neg_clk_ (
        .CLKN(clk_leaf), .D(neg_reg_d), .RN(rst_n), .Q(\\u_megabytebeat.neg_reg )
      );
    """
    nl = tmp_path / "clkn_dff.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=clkn_ff), encoding="utf-8")

    with pytest.raises(csm.AuditError, match=r"_ff_neg_clk_.*clock polarity/root invalid.*CLKN"):
        csm.audit_sdc_multicycle(nl, sdc, mode="enable")


def test_icg_mode_rejects_inverted_clock_on_icg_and_dff(tmp_path: Path) -> None:
    sdc = _make_sdc(tmp_path, setup=4)
    inv_matched = """\
      gf180mcu_fd_sc_mcu7t5v0__clkinv_1 u_bad_gclk_inv (.I(gclk_leaf), .ZN(gclk_inv));
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_gclk_inv_ (
        .CLK(gclk_inv), .D(ena), .Q(\\u_megabytebeat.inv_gclk )
      );
    """
    nl = tmp_path / "icg_inv.nl.v"
    nl.write_text(_mod4_icg_netlist(extra_cells=inv_matched), encoding="utf-8")

    with pytest.raises(csm.AuditError, match="NOT clocked by ICG 'u_icg'.*_ff_gclk_inv_"):
        csm.audit_sdc_multicycle(nl, sdc, mode="icg")


def test_driven_output_port_with_internal_fanout_passes(tmp_path: Path) -> None:
    """Output port driven by comb gate and read internally must evaluate via its driver, not X."""
    sdc = _make_sdc(tmp_path, setup=4)
    # Drive output port uo_out[1] from tick_en, then feed uo_out[1] as the mux select of a matched FF.
    out_fanout = """\
      // /* ensure line-comment containing block-comment opener does not swallow following cells
      gf180mcu_fd_sc_mcu7t5v0__buf_1 u_out_tick (.I(tick_en), .Z(uo_out[1]));
      gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_out_mux (
        .I0(\\u_megabytebeat.out_fan ), .I1(ui_in[2]), .S(uo_out[1]), .Z(out_fan_d)
      );
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_out_fan_ (
        .CLK(clk_leaf), .D(out_fan_d), .Q(\\u_megabytebeat.out_fan )
      );
    """
    nl = tmp_path / "out_fanout.v"
    nl.write_text(_mod4_enable_netlist(extra_cells=out_fanout), encoding="utf-8")

    report = csm.audit_sdc_multicycle(nl, sdc, mode="enable")
    assert report.matched_count == 4


def test_icg_mode_rejects_matched_ff_async_rn_and_setn_leak(tmp_path: Path) -> None:
    """Async RN/SETN bypass gclk: matched FFs in ICG mode must keep RN/SETN inactive under rst_n=1, ena=1."""
    sdc = _make_sdc(tmp_path, setup=4)

    bad_rn = """\
      gf180mcu_fd_sc_mcu7t5v0__dffrnq_1 _ff_bad_rn_ (
        .CLK(gclk_leaf), .D(\\u_megabytebeat.t[0] ), .RN(din), .Q(\\u_megabytebeat.bad_rn )
      );
    """
    nl_rn = tmp_path / "icg_bad_rn.nl.v"
    nl_rn.write_text(_mod4_icg_netlist(extra_cells=bad_rn), encoding="utf-8")
    with pytest.raises(csm.AuditError, match=r"_ff_bad_rn_.*async RN can assert.*\[0, 1, 2, 3\]"):
        csm.audit_sdc_multicycle(nl_rn, sdc, mode="icg")

    bad_setn = """\
      gf180mcu_fd_sc_mcu7t5v0__dffsnq_1 _ff_bad_setn_ (
        .CLK(gclk_leaf), .D(\\u_megabytebeat.t[0] ), .SETN(din), .Q(\\u_megabytebeat.bad_setn )
      );
    """
    nl_setn = tmp_path / "icg_bad_setn.nl.v"
    nl_setn.write_text(_mod4_icg_netlist(extra_cells=bad_setn), encoding="utf-8")
    with pytest.raises(
        csm.AuditError, match=r"_ff_bad_setn_.*async SETN can assert.*\[0, 1, 2, 3\]"
    ):
        csm.audit_sdc_multicycle(nl_setn, sdc, mode="icg")

    good_rn = """\
      gf180mcu_fd_sc_mcu7t5v0__dffrnq_1 _ff_good_rn_ (
        .CLK(gclk_leaf), .D(\\u_megabytebeat.t[0] ), .RN(rst_n), .Q(\\u_megabytebeat.good_rn )
      );
    """
    nl_ok = tmp_path / "icg_good_rn.nl.v"
    nl_ok.write_text(_mod4_icg_netlist(extra_cells=good_rn), encoding="utf-8")
    report = csm.audit_sdc_multicycle(nl_ok, sdc, mode="icg")
    assert report.matched_count == 3


def test_attribute_with_slashes_cannot_hide_rogue_ff(tmp_path: Path) -> None:
    """`//` or `/*` inside `(* ... *)` string attributes must not swallow following cells."""
    sdc = _make_sdc(tmp_path, setup=4)

    slash_attr = """\
      (* src = "src//top.v:10" *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_rogue_slash_ (
        .CLK(clk_leaf), .D(ui_in[5]), .Q(\\u_megabytebeat.rogue_slash )
      );
      (* src = "src/top.v:20" *)
    """
    nl_slash = tmp_path / "attr_slash.v"
    nl_slash.write_text(_mod4_enable_netlist(extra_cells=slash_attr), encoding="utf-8")
    with pytest.raises(csm.AuditError, match="_ff_rogue_slash_.*fails D==Q hold proof"):
        csm.audit_sdc_multicycle(nl_slash, sdc, mode="enable")

    block_attr = """\
      (* src = "foo/*bar" *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_rogue_block_ (
        .CLK(clk_leaf), .D(ui_in[5]), .Q(\\u_megabytebeat.rogue_block )
      );
      (* src = "baz*/qux" *)
    """
    nl_block = tmp_path / "attr_block.v"
    nl_block.write_text(_mod4_enable_netlist(extra_cells=block_attr), encoding="utf-8")
    with pytest.raises(csm.AuditError, match="_ff_rogue_block_.*fails D==Q hold proof"):
        csm.audit_sdc_multicycle(nl_block, sdc, mode="enable")


def test_rejects_internal_digital_driver_on_inout_port(tmp_path: Path) -> None:
    """Internal digital stdcell drivers on `inout` ports must be rejected (external contention)."""
    sdc = _make_sdc(tmp_path, setup=4)

    # Case 1 (ICG mode): inout sneaky_te driven by tiel (also declared after driver to cover sweep)
    icg_inout = """\
      gf180mcu_fd_sc_mcu7t5v0__tiel u_sneaky_te (.ZN(sneaky_te));
      inout sneaky_te;
    """
    nl_icg = tmp_path / "inout_icg.nl.v"
    nl_icg.write_text(_mod4_icg_netlist(extra_cells=icg_inout), encoding="utf-8")
    with pytest.raises(csm.AuditError, match="drives inout port 'sneaky_te'"):
        csm.audit_sdc_multicycle(nl_icg, sdc, mode="icg")

    # Case 2 (enable mode): inout io_tick driven by buf feeding a matched FF mux select
    enable_inout = """\
      inout io_tick;
      gf180mcu_fd_sc_mcu7t5v0__buf_1 u_iob (.I(tick_en), .Z(io_tick));
      gf180mcu_fd_sc_mcu7t5v0__mux2_1 u_io_mux (
        .I0(\\u_megabytebeat.io_reg ), .I1(ui_in[2]), .S(io_tick), .Z(io_reg_d)
      );
      gf180mcu_fd_sc_mcu7t5v0__dffq_1 _ff_io_reg_ (
        .CLK(clk_leaf), .D(io_reg_d), .Q(\\u_megabytebeat.io_reg )
      );
    """
    nl_en = tmp_path / "inout_enable.v"
    nl_en.write_text(_mod4_enable_netlist(extra_cells=enable_inout), encoding="utf-8")
    with pytest.raises(csm.AuditError, match="drives inout port 'io_tick'"):
        csm.audit_sdc_multicycle(nl_en, sdc, mode="enable")
