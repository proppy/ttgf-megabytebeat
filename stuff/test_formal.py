# Copyright 2025-2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0

"""Unit and Kepler Formal LEC/SEC tests for ``stuff.formal``."""

from __future__ import annotations

import os
from pathlib import Path
import time

import pytest

from stuff import formal

# Minimal GF180MCU-schema Liberty library for fast, PDK-independent Kepler Formal tests.
MOCK_STDCELL_LIB = """\
library(mock_gf180mcu) {
  delay_model : table_lookup;
  cell(gf180mcu_fd_sc_mcu7t5v0__inv_1) {
    pin(I) { direction : input; }
    pin(ZN) { direction : output; function : "!I"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__buf_1) {
    pin(I) { direction : input; }
    pin(Z) { direction : output; function : "I"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__buf_4) {
    pin(I) { direction : input; }
    pin(Z) { direction : output; function : "I"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__clkbuf_4) {
    pin(I) { direction : input; }
    pin(Z) { direction : output; function : "I"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__and2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(Z) { direction : output; function : "(A1 & A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__or2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(Z) { direction : output; function : "(A1 | A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__xor2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(Z) { direction : output; function : "(A1 ^ A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__nand2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(ZN) { direction : output; function : "!(A1 & A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__nor2_1) {
    pin(A1) { direction : input; }
    pin(A2) { direction : input; }
    pin(ZN) { direction : output; function : "!(A1 | A2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__tiel) {
    pin(ZN) { direction : output; function : "0"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__tieh) {
    pin(Z) { direction : output; function : "1"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__dffq_1) {
    ff("IQ", "IQN") {
      clocked_on : "CLK";
      next_state : "D";
    }
    pin(CLK) { direction : input; clock : true; }
    pin(D) { direction : input; }
    pin(Q) { direction : output; function : "IQ"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__dffq_2) {
    ff("IQ", "IQN") {
      clocked_on : "CLK";
      next_state : "D";
    }
    pin(CLK) { direction : input; clock : true; }
    pin(D) { direction : input; }
    pin(Q) { direction : output; function : "IQ"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__latq_1) {
    latch("IQ", "IQN") {
      enable : "E";
      data_in : "D";
    }
    pin(E) { direction : input; }
    pin(D) { direction : input; }
    pin(Q) { direction : output; function : "IQ"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__icgtp_2) {
    statetable("CLK E TE", "IQ2 IQN2") {
      table : "L L L : - - : L H, L H - : - - : H L, L - H : - - : H L, H - - : - - : N N";
    }
    pin(CLK) { direction : input; clock : true; }
    pin(E) { direction : input; }
    pin(TE) { direction : input; }
    pin(Q) { direction : output; state_function : "(CLK & IQ2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__icgtp_4) {
    statetable("CLK E TE", "IQ2 IQN2") {
      table : "L L L : - - : L H, L H - : - - : H L, L - H : - - : H L, H - - : - - : N N";
    }
    pin(CLK) { direction : input; clock : true; }
    pin(E) { direction : input; }
    pin(TE) { direction : input; }
    pin(Q) { direction : output; state_function : "(CLK & IQ2)"; }
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__fill_1) {
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__endcap) {
  }
  cell(gf180mcu_fd_sc_mcu7t5v0__antenna) {
    pin(I) { direction : input; }
  }
}
"""

MOCK_MACRO_LIB = """\
library(mock_r2r_macros) {
  delay_model : table_lookup;
  type(bus4) {
    base_type : array;
    data_type : bit;
    bit_width : 4;
    bit_from : 3;
    bit_to : 0;
    downto : true;
  }
  cell(sc_adc_ramp_1ch_4b) {
    bus(step) { bus_type : bus4; direction : input; }
    pin(adc_in) { direction : input; }
    pin(cmp) { direction : output; }
  }
  cell(r2r_ladder_8bit) {
    pin(term) { direction : input; }
    bus(in) { bus_type : bus4; direction : input; }
    pin(out) { direction : output; }
  }
}
"""

POSTSYNTH_MIXED_V = """\
module mixed_top (clk, en, a, b, y, hi, ua);
  input clk;
  input en;
  input a;
  input b;
  output y;
  output hi;
  inout [7:0] ua;

  wire gclk, comb, q0, q1, vsum;

  gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (.CLK(clk), .E(en), .TE(1'b0), .Q(gclk));
  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_and (.A1(a), .A2(b), .Z(comb));
  gf180mcu_fd_sc_mcu7t5v0__dffq_1 _100_ (.CLK(gclk), .D(comb), .Q(q0));
  gf180mcu_fd_sc_mcu7t5v0__dffq_1 _101_ (.CLK(clk), .D(vsum), .Q(q1));

  sc_adc_ramp_1ch_4b u_adc_4b (
    .step({q0, q0, a, b}),
    .adc_in(ua[0]),
    .cmp(vsum)
  );
  r2r_ladder_8bit u_dac_r2r (
    .term(1'b0),
    .in({q1, q0, a, b}),
    .out(ua[4])
  );

  assign y = q1;
  assign hi = 1'b1;
endmodule
"""

POSTPNR_MIXED_PNL_V = """\
module mixed_top (clk, en, a, b, y, hi, VDD_BB, VSS, ua);
  input clk;
  input en;
  input a;
  input b;
  output y;
  output hi;
  inout VDD_BB;
  inout VSS;
  inout [7:0] ua;

  wire clk_cts, gclk, comb, comb_buf, q0, q1, vsum, t0, t1;

  gf180mcu_fd_sc_mcu7t5v0__clkbuf_4 u_cts (.I(clk), .Z(clk_cts), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__tiel u_tiel (.ZN(t0), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__tieh u_tieh (.Z(t1), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__icgtp_2 u_icg (.CLK(clk_cts), .E(en), .TE(t0), .Q(gclk), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__and2_1 u_and (.A1(a), .A2(b), .Z(comb), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__buf_4 u_rep (.I(comb), .Z(comb_buf), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__dffq_2 _100_ (.CLK(gclk), .D(comb_buf), .Q(q0), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__dffq_1 _101_ (.CLK(clk_cts), .D(vsum), .Q(q1), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__buf_1 u_out_y (.I(q1), .Z(y), .VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__buf_1 u_out_hi (.I(t1), .Z(hi), .VDD(VDD_BB), .VSS(VSS));

  gf180mcu_fd_sc_mcu7t5v0__fill_1 FILL_0 (.VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__endcap ENDCAP_0 (.VDD(VDD_BB), .VSS(VSS));
  gf180mcu_fd_sc_mcu7t5v0__antenna ANT_0 (.I(comb), .VDD(VDD_BB), .VSS(VSS));

  sc_adc_ramp_1ch_4b u_adc_4b (
    .step({q0, q0, a, b}),
    .adc_in(ua[0]),
    .cmp(vsum),
    .VDD(VDD_BB),
    .VSS(VSS)
  );
  r2r_ladder_8bit u_dac_r2r (
    .term(t0),
    .in({q1, q0, a, b}),
    .out(ua[4])
  );
endmodule
"""


def _write_mock_libs(tmp_path: Path) -> tuple[Path, Path]:
    pdk = tmp_path / "mock_stdcell.lib"
    mac = tmp_path / "mock_macros.lib"
    pdk.write_text(MOCK_STDCELL_LIB)
    mac.write_text(MOCK_MACRO_LIB)
    return pdk, mac


def test_strip_pg_verilog_removes_ports_and_connections() -> None:
    stripped = formal.strip_pg_verilog(POSTPNR_MIXED_PNL_V)
    assert "VDD_BB" not in stripped
    assert "VSS" not in stripped
    assert ".VDD(" not in stripped
    assert ".VSS(" not in stripped
    assert "module mixed_top (clk, en, a, b, y, hi, ua);" in stripped
    assert "gf180mcu_fd_sc_mcu7t5v0__fill_1 FILL_0 ();" in stripped


def test_strip_liberty_cells_preserves_neighbors() -> None:
    stripped = formal.strip_liberty_cells(MOCK_STDCELL_LIB, {"gf180mcu_fd_sc_mcu7t5v0__icgtp_4"})
    assert "icgtp_4" not in stripped
    assert "icgtp_2" in stripped
    assert "latq_1" in stripped
    assert "fill_1" in stripped


def test_find_postsynth_netlist_picks_newest_run(tmp_path: Path) -> None:
    older = tmp_path / "RUN_2026-01-01_00-00-00" / "06-yosys-synthesis" / "top.nl.v"
    newer = tmp_path / "RUN_2026-01-02_00-00-00" / "05-yosys-synthesis" / "top.nl.v"
    older.parent.mkdir(parents=True)
    newer.parent.mkdir(parents=True)
    older.write_text("module top; endmodule\n")
    newer.write_text("module top; endmodule\n")
    now = time.time()
    os.utime(older, (now - 100, now - 100))
    os.utime(newer, (now, now))
    assert formal.find_postsynth_netlist(tmp_path, "top") == newer.resolve()


def test_gate_lec_mixed_signal_equiv_and_nonvacuous(tmp_path: Path) -> None:
    pdk, mac = _write_mock_libs(tmp_path)
    ref = tmp_path / "mixed_top.postsynth.nl.v"
    impl = tmp_path / "mixed_top.pnl.v"
    mutated = tmp_path / "mixed_top.mutated.pnl.v"
    ref.write_text(POSTSYNTH_MIXED_V)
    impl.write_text(POSTPNR_MIXED_PNL_V)
    mutated.write_text(
        POSTPNR_MIXED_PNL_V.replace(
            "gf180mcu_fd_sc_mcu7t5v0__and2_1 u_and",
            "gf180mcu_fd_sc_mcu7t5v0__or2_1 u_and",
        )
    )

    res_ok = formal.verify_gate_lec(
        ref,
        impl,
        pdk,
        macro_libs=[mac],
        ua_in_bits=(0,),
        ua_out_bits=(4,),
        expected_boundaries=2,
        min_dffs=2,
    )
    assert res_ok.equivalent is True
    assert res_ok.status == "EQUIVALENT"
    assert res_ok.boundary_count == 2
    assert res_ok.dff_count == 2
    assert res_ok.removed_physical_cells == (0, 3)

    # Non-vacuity: flipping one gate (and2_1 -> or2_1) MUST fail LEC.
    res_bad = formal.verify_gate_lec(
        ref,
        mutated,
        pdk,
        macro_libs=[mac],
        ua_in_bits=(0,),
        ua_out_bits=(4,),
        expected_boundaries=2,
        min_dffs=2,
    )
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"


def test_gate_lec_cross_synth_dff_qnet_alignment(tmp_path: Path) -> None:
    pdk, mac = _write_mock_libs(tmp_path)
    ref = tmp_path / "ref.nl.v"
    impl = tmp_path / "impl.pnl.v"
    ref.write_text(POSTSYNTH_MIXED_V)
    impl.write_text(POSTPNR_MIXED_PNL_V.replace("_100_", "_900_").replace("_101_", "_901_"))

    res = formal.verify_gate_lec(
        ref,
        impl,
        pdk,
        macro_libs=[mac],
        ua_in_bits=(0,),
        ua_out_bits=(4,),
        expected_boundaries=2,
        min_dffs=2,
    )
    assert res.equivalent is True
    assert res.dff_count == 2


def test_gate_lec_rejects_missing_boundary(tmp_path: Path) -> None:
    pdk, mac = _write_mock_libs(tmp_path)
    ref = tmp_path / "ref.nl.v"
    impl = tmp_path / "impl.nl.v"
    ref.write_text(POSTSYNTH_MIXED_V)
    # Remove DAC boundary in impl
    impl.write_text(
        POSTSYNTH_MIXED_V.replace(
            "r2r_ladder_8bit u_dac_r2r (\n    .term(1'b0),\n    .in({q1, q0, a, b}),\n    .out(ua[4])\n  );",
            "assign ua[4] = q1;",
        )
    )
    with pytest.raises(ValueError, match="Passive boundary mismatch"):
        formal.verify_gate_lec(
            ref,
            impl,
            pdk,
            macro_libs=[mac],
            ua_in_bits=(0,),
            ua_out_bits=(4,),
        )


def test_icgtp_structural_model_sec_equiv(tmp_path: Path) -> None:
    pdk, _ = _write_mock_libs(tmp_path)
    rtl = tmp_path / "icg_ref.sv"
    rtl.write_text(
        "module icg_wrap (input logic clk, input logic en, input logic d, output logic q);\n"
        "  always_ff @(posedge clk) if (en) q <= d;\n"
        "endmodule\n"
    )
    gate = tmp_path / "icg_gate.nl.v"
    gate.write_text(
        "module icg_wrap (input clk, input en, input d, output q);\n"
        "  wire gclk;\n"
        "  gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (.CLK(clk), .E(en), .TE(1'b0), .Q(gclk));\n"
        "  gf180mcu_fd_sc_mcu7t5v0__dffq_1 u_ff (.CLK(gclk), .D(d), .Q(q));\n"
        "endmodule\n"
    )
    res_ok = formal.verify_rtl_sec([rtl], "icg_wrap", pdk, gate_netlist=gate)
    assert res_ok.equivalent is True
    assert res_ok.proven_outputs == 1
    assert res_ok.total_outputs == 1

    # Non-vacuity: inverting enable must fail SEC.
    gate_bad = tmp_path / "icg_gate_bad.nl.v"
    gate_bad.write_text(
        "module icg_wrap (input clk, input en, input d, output q);\n"
        "  wire en_n, gclk;\n"
        "  gf180mcu_fd_sc_mcu7t5v0__inv_1 u_inv (.I(en), .ZN(en_n));\n"
        "  gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_icg (.CLK(clk), .E(en_n), .TE(1'b0), .Q(gclk));\n"
        "  gf180mcu_fd_sc_mcu7t5v0__dffq_1 u_ff (.CLK(gclk), .D(d), .Q(q));\n"
        "endmodule\n"
    )
    res_bad = formal.verify_rtl_sec([rtl], "icg_wrap", pdk, gate_netlist=gate_bad)
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"


def test_rtl_sec_input_sync_equiv_and_nonvacuous(tmp_path: Path) -> None:
    pdk, _ = _write_mock_libs(tmp_path)
    repo_root = Path(__file__).resolve().parent.parent
    rtl = repo_root / "stuff" / "input_sync.v"
    synth = formal.synthesize_for_sec([rtl], "input_sync", pdk, tmp_path / "input_sync.nl.v")

    res_ok = formal.verify_rtl_sec(
        [rtl],
        "input_sync",
        pdk,
        gate_netlist=synth,
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res_ok.equivalent is True
    assert res_ok.total_outputs == 3
    assert res_ok.proven_outputs == 3

    # Non-vacuity: corrupt one combinational gate in the synthesized netlist.
    nl_text = synth.read_text()
    mutated = tmp_path / "input_sync_bad.nl.v"
    if "__and2_1" in nl_text:
        mutated.write_text(nl_text.replace("__and2_1", "__or2_1", 1))
    elif "__nand2_1" in nl_text:
        mutated.write_text(nl_text.replace("__nand2_1", "__nor2_1", 1))
    elif "__nor2_1" in nl_text:
        mutated.write_text(nl_text.replace("__nor2_1", "__nand2_1", 1))
    else:
        mutated.write_text(nl_text.replace("__inv_1", "__buf_1", 1))
    assert mutated.read_text() != nl_text

    res_bad = formal.verify_rtl_sec(
        [rtl],
        "input_sync",
        pdk,
        gate_netlist=mutated,
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res_bad.equivalent is False
    assert res_bad.status == "DIFFERENT"


def test_cli_lec_exit_codes_and_summary(tmp_path: Path) -> None:
    pdk, mac = _write_mock_libs(tmp_path)
    ref = tmp_path / "ref.nl.v"
    impl = tmp_path / "impl.pnl.v"
    bad = tmp_path / "bad.pnl.v"
    summary = tmp_path / "summary.md"
    ref.write_text(POSTSYNTH_MIXED_V)
    impl.write_text(POSTPNR_MIXED_PNL_V)
    bad.write_text(POSTPNR_MIXED_PNL_V.replace("__and2_1 u_and", "__or2_1 u_and"))

    rc_ok = formal.main(
        [
            "lec",
            "--top",
            "mixed_top",
            "--ref",
            str(ref),
            "--impl",
            str(impl),
            "--pdk-lib",
            str(pdk),
            "--macro-lib",
            str(mac),
            "--ua-in",
            "0",
            "--ua-out",
            "4",
            "--expected-boundaries",
            "2",
            "--min-dffs",
            "2",
            "--summary-file",
            str(summary),
        ]
    )
    assert rc_ok == 0
    summary_text = summary.read_text()
    assert "EQUIVALENT" in summary_text
    assert "mixed_top" in summary_text

    rc_bad = formal.main(
        [
            "lec",
            "--top",
            "mixed_top",
            "--ref",
            str(ref),
            "--impl",
            str(bad),
            "--pdk-lib",
            str(pdk),
            "--macro-lib",
            str(mac),
            "--ua-in",
            "0",
            "--ua-out",
            "4",
            "--expected-boundaries",
            "2",
            "--min-dffs",
            "2",
        ]
    )
    assert rc_bad == 1


def test_target_min_dffs_floors_and_sec_param_override(tmp_path: Path) -> None:
    """Verify hardened production `min_dffs` floors (100 TT / 350 ISHI-KAI) and `--param` SEC."""
    assert formal.TARGETS["tinytapeout"].min_dffs >= 100
    assert formal.TARGETS["ishikai"].min_dffs >= 350

    pdk, _ = _write_mock_libs(tmp_path)
    repo_root = Path(__file__).resolve().parent.parent
    rtl = repo_root / "stuff" / "input_sync.v"
    res = formal.verify_rtl_sec(
        [rtl],
        "input_sync",
        pdk,
        params=[("PULSE_STRETCH", "0")],
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res.equivalent is True
    assert res.total_outputs == 3
    assert res.proven_outputs == 3

    res_sre = formal.verify_rtl_sec(
        [rtl],
        "input_sync",
        pdk,
        params=[("PULSE_STRETCH", "1"), ("SUPPRESS_RESET_EDGE", "1")],
        reset_ports=[("rst", True)],
        reset_cycles=2,
    )
    assert res_sre.equivalent is True
    assert res_sre.total_outputs == 3
    assert res_sre.proven_outputs == 3
