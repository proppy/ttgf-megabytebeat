# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for dual-extractor Magic extresist PEX vs. KLayout LVS Netgen & ΔINL checks (#31)."""

from __future__ import annotations

import math
from pathlib import Path
import shutil
import subprocess
import sys

import klayout.db as kdb
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import adc  # noqa: E402
import dac  # noqa: E402
from stuff import analog, gf180  # noqa: E402


def _sample_klayout_cir() -> str:
    return "\n".join(
        [
            "* Extracted by KLayout with GF180MCU LVS runset",
            ".SUBCKT sc_adc_ramp_1ch_4b VSS VDD step[0] step[1] step[2] step[3]",
            "+ adc_in cmp",
            r"M$1 \$2 step[0] VDD VDD pfet_05v0 L=0.5U W=1.22U AS=0.5368P AD=0.5368P PS=3.32U",
            "+ PD=3.32U",
            r"M$2 \$2 step[0] VSS VSS nfet_05v0 L=0.6U W=0.82U AS=0.3608P AD=0.3608P PS=2.52U",
            "+ PD=2.52U",
            r"R$1 \$2 \$3 VSS 5820 ppolyf_u_1k_6p0 L=5.82U W=1U",
            r"R$2 \$3 \$4 VSS 5820 ppolyf_u_1k_6p0 W=1U L=5.82U",
            r"R$3 \$4 \$5 VSS 6000 ppolyf_u_1k_6p0 L=6U W=1U",
            r"R$4 \$5 adc_in VSS 6000 ppolyf_u_1k_6p0 L=6U W=1U",
            ".ENDS sc_adc_ramp_1ch_4b",
            "",
        ]
    )


def test_normalize_klayout_lvs_spice_rewrites_resistors_fets_pins_and_nets():
    """Verify KLayout `.cir` unfolds `+`, sanitizes `\\$N`, rewrites resistors & 05v0->06v0 FETs."""
    pins = list(adc.CANONICAL_PINS)
    norm = analog.normalize_klayout_lvs_spice(_sample_klayout_cir(), adc.CELL_NAME, pins)

    lines = norm.splitlines()
    assert f".SUBCKT {adc.CELL_NAME} {' '.join(pins)}" in lines
    assert "\n+" not in norm
    assert r"\$" not in norm
    assert (
        "XM_1 k_2 step[0] VDD VDD pfet_06v0 L=0.5U W=1.22U AS=0.5368P AD=0.5368P PS=3.32U PD=3.32U"
        in lines
    )
    assert (
        "XM_2 k_2 step[0] VSS VSS nfet_06v0 L=0.6U W=0.82U AS=0.3608P AD=0.3608P PS=2.52U PD=2.52U"
        in lines
    )
    assert "XR_1 k_2 k_3 VSS ppolyf_u_1k_6p0 r_width=1U r_length=5.82U" in lines
    assert "XR_2 k_3 k_4 VSS ppolyf_u_1k_6p0 r_width=1U r_length=5.82U" in lines
    assert "XR_3 k_4 k_5 VSS ppolyf_u_1k_6p0 r_width=1U r_length=6U" in lines
    assert "XR_4 k_5 adc_in VSS ppolyf_u_1k_6p0 r_width=1U r_length=6U" in lines


def test_normalize_klayout_lvs_spice_rejects_missing_header_or_pin_mismatch():
    """Verify KLayout `.cir` normalization fails loudly on wrong cell name or pin set."""
    with pytest.raises(ValueError, match="missing"):
        analog.normalize_klayout_lvs_spice(_sample_klayout_cir(), "wrong_cell", ["VSS"])

    with pytest.raises(ValueError, match="pin set mismatch"):
        analog.normalize_klayout_lvs_spice(
            _sample_klayout_cir(), adc.CELL_NAME, ["VDD", "VSS", "adc_in"]
        )


def test_extract_resistor_and_fet_bulk_nodes_handles_all_formats_and_detects_mismatches():
    """Verify resistor & MOSFET bulk extraction catches VSS/VDD, Nwell, and missing body nodes."""
    klayout_bulks = analog.extract_resistor_bulk_nodes(_sample_klayout_cir())
    assert klayout_bulks == ("VSS", "VSS", "VSS", "VSS")

    kl_nfet, kl_pfet = analog.extract_fet_bulk_nodes(_sample_klayout_cir())
    assert kl_nfet == ("VSS",)
    assert kl_pfet == ("VDD",)

    mixed_spice = "\n".join(
        [
            ".subckt r2r_test VDD VSS term in[0] out",
            "X0 term n1 VSS ppolyf_u_1k_6p0 r_width=1u r_length=20u",
            "X1 n1 out VDD ppolyf_u_1k_6p0",
            "+ r_width=1u r_length=20u",
            "X2 in[0] out w_10_20# ppolyf_u_1k_6p0 r_width=1u r_length=19.8u",
            "X3 in[0] out ppolyf_u_1k_6p0 r_width=1u r_length=19.8u",
            "RR_4 term out VSS ppolyf_u_1k_6p0 W=1e-6 L=20e-6",
            "XM0 out in[0] VSS VSS nfet_06v0 w=0.82u l=0.6u",
            "XM1 out in[0] VSS VDD nfet_06v0 w=0.82u l=0.6u",
            "XM2 out in[0] VDD VDD pfet_06v0 w=1.22u l=0.5u",
            "M$3 out in[0] VDD VSS pfet_05v0 W=1.22U L=0.5U",
            "XM4 out in[0] VDD pfet_06v0 w=1.22u l=0.5u",
            "R0 term term.t0 15.6395",
            ".ends",
        ]
    )
    assert analog.extract_resistor_bulk_nodes(mixed_spice) == (
        "VSS",
        "VDD",
        "w_10_20#",
        "",
        "VSS",
    )
    assert analog.extract_fet_bulk_nodes(mixed_spice) == (
        ("VSS", "VDD"),
        ("VDD", "VSS", ""),
    )

    ok_passive = analog.NetgenLvsResult(
        matched_uniquely=True,
        cell_name="r2r_test",
        report_path=Path("comp.out"),
        report="Circuits match uniquely.\n",
        log="",
        magic_bulk_nodes=("VSS", "VSS"),
        klayout_bulk_nodes=("VSS", "VSS"),
    )
    assert ok_passive.bulk_ok and ok_passive.ok

    ok_active = analog.NetgenLvsResult(
        matched_uniquely=True,
        cell_name="adc_test",
        report_path=Path("comp.out"),
        report="Circuits match uniquely.\n",
        log="",
        magic_bulk_nodes=("VSS", "VSS"),
        klayout_bulk_nodes=("VSS", "VSS"),
        magic_nfet_bulks=("VSS", "VSS"),
        klayout_nfet_bulks=("VSS", "VSS"),
        magic_pfet_bulks=("VDD", "VDD"),
        klayout_pfet_bulks=("VDD", "VDD"),
    )
    assert ok_active.bulk_ok and ok_active.ok

    bad_vdd = analog.NetgenLvsResult(
        matched_uniquely=True,
        cell_name="r2r_test",
        report_path=Path("comp.out"),
        report="Circuits match uniquely.\n",
        log="",
        magic_bulk_nodes=("VSS", "VDD"),
        klayout_bulk_nodes=("VSS", "VSS"),
    )
    assert not bad_vdd.bulk_ok and not bad_vdd.ok

    bad_empty = analog.NetgenLvsResult(
        matched_uniquely=True,
        cell_name="r2r_test",
        report_path=Path("comp.out"),
        report="Circuits match uniquely.\n",
        log="",
        magic_bulk_nodes=("VSS", ""),
        klayout_bulk_nodes=("VSS", "VSS"),
    )
    assert not bad_empty.bulk_ok and not bad_empty.ok

    bad_nfet_body = analog.NetgenLvsResult(
        matched_uniquely=True,
        cell_name="adc_test",
        report_path=Path("comp.out"),
        report="Circuits match uniquely.\n",
        log="",
        magic_bulk_nodes=("VSS",),
        klayout_bulk_nodes=("VSS",),
        magic_nfet_bulks=("VSS", "VDD"),
        klayout_nfet_bulks=("VSS", "VSS"),
        magic_pfet_bulks=("VDD",),
        klayout_pfet_bulks=("VDD",),
    )
    assert not bad_nfet_body.bulk_ok and not bad_nfet_body.ok

    bad_pfet_body = analog.NetgenLvsResult(
        matched_uniquely=True,
        cell_name="adc_test",
        report_path=Path("comp.out"),
        report="Circuits match uniquely.\n",
        log="",
        magic_bulk_nodes=("VSS",),
        klayout_bulk_nodes=("VSS",),
        magic_nfet_bulks=("VSS",),
        klayout_nfet_bulks=("VSS",),
        magic_pfet_bulks=("VDD",),
        klayout_pfet_bulks=("VSS",),
    )
    assert not bad_pfet_body.bulk_ok and not bad_pfet_body.ok

    bad_fet_count = analog.NetgenLvsResult(
        matched_uniquely=True,
        cell_name="adc_test",
        report_path=Path("comp.out"),
        report="Circuits match uniquely.\n",
        log="",
        magic_bulk_nodes=("VSS",),
        klayout_bulk_nodes=("VSS",),
        magic_nfet_bulks=("VSS", "VSS"),
        klayout_nfet_bulks=("VSS",),
    )
    assert not bad_fet_count.bulk_ok and not bad_fet_count.ok


def test_find_vsum_node_traverses_extresist_parasitic_resistor_chain():
    """Verify `_find_vsum_node` resolves the summing node across parasitic metal R hops."""
    extresist_spice = "\n".join(
        [
            ".subckt sc_adc_ramp_1ch_8b VDD VSS step[7] adc_in cmp",
            "R117 adc_in adc_in.t0 15.6395",
            "R118 adc_in.t0 adc_in.t1 2.4100",
            "R_FLT0 dummy_cap VSS 1T",
            "X103 a_1356_4056.t0 adc_in.t1 VSS.t0 ppolyf_u_1k_6p0 r_width=1u r_length=6u",
            "X104 n_ladder a_1356_4056.t0 VSS.t0 ppolyf_u_1k_6p0 r_width=1u r_length=6u",
            ".ends",
        ]
    )
    assert adc.macro._find_vsum_node(extresist_spice) == "a_1356_4056.t0"

    direct_spice = "\n".join(
        [
            ".subckt sc_adc_ramp_1ch_8b VDD VSS step[7] adc_in cmp",
            "XR_146 k_62 adc_in VSS ppolyf_u_1k_6p0 r_width=1U r_length=6U",
            ".ends",
        ]
    )
    assert adc.macro._find_vsum_node(direct_spice) == "k_62"


def test_compare_inl_per_code_delta_catches_sign_flip_and_enforces_limit():
    """Verify per-code ΔINL catches opposite-sign INL even when scalar max|INL| values match."""
    # Exact identical curves -> 0.0 LSB discrepancy.
    ref = [0.0, 1.0, 2.0, 3.0, 4.0]
    same = analog.compare_inl(ref, ref)
    assert same.ok
    assert math.isclose(same.max_delta_inl, 0.0)
    assert same.n_points == 5

    # Small realistic PEX shift (~0.02 LSB < 0.10 LSB) -> passes.
    pex_ok = [0.0, 1.02, 1.99, 3.01, 4.0]
    small = analog.compare_inl(pex_ok, ref)
    assert small.ok
    assert math.isclose(small.max_delta_inl, 0.02, abs_tol=1e-9)
    assert small.worst_code == 1

    # Opposite-sign +0.08 LSB vs -0.08 LSB: scalar |max_inl_pex - max_inl_ref| == 0,
    # but per-code max|INL_pex[k] - INL_ref[k]| == 0.16 LSB >= 0.10 LSB -> MUST fail!
    curve_pos = [0.0, 1.0, 2.08, 3.0, 4.0]
    curve_neg = [0.0, 1.0, 1.92, 3.0, 4.0]
    flipped = analog.compare_inl(curve_pos, curve_neg)
    assert math.isclose(flipped.max_inl_diff, 0.0, abs_tol=1e-9)
    assert math.isclose(flipped.max_delta_inl, 0.16, abs_tol=1e-9)
    assert flipped.worst_code == 2
    assert not flipped.ok

    # Non-positive LSB returns inf and fails.
    collapsed = analog.compare_inl([1.0, 1.0, 1.0], [0.0, 1.0, 2.0])
    assert not collapsed.ok
    assert math.isinf(collapsed.max_delta_inl)

    with pytest.raises(ValueError, match="length mismatch"):
        analog.compare_inl([0.0, 1.0], [0.0, 1.0, 2.0])


def test_compare_dac_and_adc_corners_pairing_and_mismatch():
    """Verify DAC & ADC corner-pairing helpers enforce matching keys and compute ΔINL."""
    ref_samples = tuple(float(k) for k in range(16))
    pex_samples_ok = tuple(float(k) + (0.03 if k == 8 else 0.0) for k in range(16))
    pex_samples_bad = tuple(float(k) + (0.15 if k == 8 else 0.0) for k in range(16))

    dac_ref = [
        dac.DacCornerResult(
            corner="typical",
            rcorner="res_typical",
            vdd=3.3,
            temp=27.0,
            v_min=0.0,
            v_max=15.0,
            linearity=analog.measure_linearity(list(ref_samples)),
            max_dnl_limit=0.5,
            max_inl_limit=0.5,
            i_off_na=0.1,
            samples=ref_samples,
        )
    ]
    dac_pex_ok = [
        dac.DacCornerResult(
            corner="typical",
            rcorner="res_typical",
            vdd=3.3,
            temp=27.0,
            v_min=0.0,
            v_max=15.0,
            linearity=analog.measure_linearity(list(pex_samples_ok)),
            max_dnl_limit=0.5,
            max_inl_limit=0.5,
            i_off_na=0.1,
            samples=pex_samples_ok,
        )
    ]
    paired_dac = dac.compare_dac_corners(dac_pex_ok, dac_ref)
    assert len(paired_dac) == 1
    assert paired_dac[0][1].ok
    assert math.isclose(paired_dac[0][1].max_delta_inl, 0.03, abs_tol=1e-9)

    adc_ref = [
        adc.AdcCornerResult(
            corner="typical",
            rcorner="res_typical",
            vdd=5.0,
            temp=27.0,
            trips=ref_samples[1:],
            linearity=analog.measure_linearity(list(ref_samples[1:])),
            max_dnl_limit=0.5,
            max_inl_limit=0.5,
            bits=4,
        )
    ]
    adc_pex_bad = [
        adc.AdcCornerResult(
            corner="typical",
            rcorner="res_typical",
            vdd=5.0,
            temp=27.0,
            trips=pex_samples_bad[1:],
            linearity=analog.measure_linearity(list(pex_samples_bad[1:])),
            max_dnl_limit=0.5,
            max_inl_limit=0.5,
            bits=4,
        )
    ]
    paired_adc = adc.compare_adc_corners(adc_pex_bad, adc_ref)
    assert not paired_adc[0][1].ok
    assert math.isclose(paired_adc[0][1].max_delta_inl, 0.15, abs_tol=1e-9)

    with pytest.raises(ValueError, match="Missing KLayout reference corner"):
        dac.compare_dac_corners(
            [
                dac.DacCornerResult(
                    corner="ss",
                    rcorner="res_ss",
                    vdd=3.0,
                    temp=125.0,
                    v_min=0.0,
                    v_max=15.0,
                    linearity=analog.measure_linearity(list(pex_samples_ok)),
                    max_dnl_limit=0.5,
                    max_inl_limit=0.5,
                    i_off_na=0.1,
                    samples=pex_samples_ok,
                )
            ],
            dac_ref,
        )


def test_strip_duplicate_m1_labels_preserves_m2_m3_and_unique_m1(tmp_path: Path):
    """Verify M1/M2/M3 pin-label dedup removes M1 duplicates of M2 & M3 while keeping unique M1."""
    # Passive 8-bit R-2R DAC (M2 pins only, no M3 rails).
    s, cell, pins = dac.build_dac()
    analog.add_label(cell, "unique_m1_only", 1.0, 1.0, gf180.LAYER.metal1_label)
    gds, _, _, _ = analog.emit_macro(s, cell, pins, tmp_path / cell.name)
    dedup = analog.strip_duplicate_m1_labels(gds, tmp_path / f"{cell.name}.magic_in.gds")

    ly = kdb.Layout()
    ly.read(str(dedup))
    top = ly.top_cell()
    m1_lbl = ly.find_layer(34, 10)
    m2_lbl = ly.find_layer(36, 10)
    m1_names = {sh.text.string for sh in top.shapes(m1_lbl).each() if sh.is_text()}
    m2_names = {sh.text.string for sh in top.shapes(m2_lbl).each() if sh.is_text()}
    assert m2_names == {"term", "out", *(f"in[{b}]" for b in range(8))}
    assert m1_names == {"unique_m1_only"}

    # Active self-contained 4b and 8b ramp ADC macros (M2 signal pins + M3 VDD/VSS rails).
    for bits in (4, 8):
        spice_text, cell, pins = adc.build_adc(bits=bits, name=f"sc_adc_ramp_1ch_{bits}b_dedup")
        analog.add_label(cell, "unique_m1_only", 1.0, 1.0, gf180.LAYER.metal1_label)
        gds, _, _, _ = analog.emit_macro(
            None, cell, pins, tmp_path / cell.name, spice_text=spice_text
        )
        dedup = analog.strip_duplicate_m1_labels(gds, tmp_path / f"{cell.name}.magic_in.gds")

        ly = kdb.Layout()
        ly.read(str(dedup))
        top = ly.top_cell()
        m1_lbl = ly.find_layer(34, 10)
        m2_lbl = ly.find_layer(36, 10)
        m3_lbl = ly.find_layer(42, 10)
        m1_names = {sh.text.string for sh in top.shapes(m1_lbl).each() if sh.is_text()}
        m2_names = {sh.text.string for sh in top.shapes(m2_lbl).each() if sh.is_text()}
        m3_names = {sh.text.string for sh in top.shapes(m3_lbl).each() if sh.is_text()}
        assert m2_names == {"adc_in", "cmp", *(f"step[{b}]" for b in range(bits))}
        assert m3_names == {"VDD", "VSS"}
        assert m1_names == {"unique_m1_only"}


def test_run_magic_pex_emits_extresist_tcl_and_lvs_netlist(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    """Verify `run_magic_pex` invokes `extresist`, emits LVS SPICE, and counts parasitic R's."""
    fake_pdk = tmp_path / "pdk"
    magicrc = fake_pdk / "gf180mcuD/libs.tech/magic/gf180mcuD.magicrc"
    magicrc.parent.mkdir(parents=True)
    magicrc.write_text("# mock magicrc\n")

    spice_text, cell, pins = adc.build_adc(bits=4, name="sc_adc_ramp_1ch_4b_pex_test")
    gds, _, _, _ = analog.emit_macro(None, cell, pins, tmp_path / "build", spice_text=spice_text)

    recorded_cmds: list[list[str]] = []

    def _fake_run(cmd, cwd, env, capture_output, text):
        recorded_cmds.append(list(cmd))
        tcl_text = Path(cmd[-1]).read_text()
        assert "ext2spice lvs" in tcl_text
        assert "ext2sim labels on" in tcl_text
        assert "extresist simplify off" in tcl_text
        assert "extresist threshold 0" in tcl_text
        assert "extresist all" in tcl_text
        assert "ext2spice extresist on" in tcl_text
        run_dir = Path(cwd)
        pin_hdr = " ".join(pins)
        (run_dir / f"{cell.name}.raw.lvs.spice").write_text(
            "\n".join(
                [
                    f".subckt {cell.name} {pin_hdr}",
                    "X0 adc_in n1 VSUBS ppolyf_u_1k_6p0 r_width=1u r_length=6u",
                    "X1 cmp step[0] VSUBS VSUBS nfet_06v0 w=0.82u l=0.6u",
                    "X2 cmp step[0] VDD VDD pfet_06v0 w=1.22u l=0.5u",
                    ".ends",
                    "",
                ]
            )
        )
        (run_dir / f"{cell.name}.raw.pex.spice").write_text(
            "\n".join(
                [
                    f".subckt {cell.name} {pin_hdr}",
                    "X0 adc_in.t0 n1 VSUBS ppolyf_u_1k_6p0 r_width=1u r_length=6u",
                    "X1 cmp step[0] VSUBS VSUBS nfet_06v0 w=0.82u l=0.6u",
                    "X2 cmp step[0] VDD VDD pfet_06v0 w=1.22u l=0.5u",
                    "R0 adc_in adc_in.t0 15.6395",
                    "R1 cmp cmp.n0 4.5005",
                    "C0 n1 VSUBS 1.2f",
                    "C1 dummy_endcap VSUBS 0.3f",
                    ".ends",
                    "",
                ]
            )
        )
        return subprocess.CompletedProcess(cmd, 0, stdout="ok", stderr="")

    monkeypatch.setattr(shutil, "which", lambda name: "/usr/bin/magic" if name == "magic" else None)
    monkeypatch.setattr(subprocess, "run", _fake_run)

    out_pex = tmp_path / "out" / f"{cell.name}.pex.spice"
    res = analog.run_magic_pex(
        gds,
        cell.name,
        pins,
        out_pex,
        tmp_path / "pex_run",
        pdk_root=fake_pdk,
    )
    assert len(recorded_cmds) == 1
    assert res.ok and res.has_extresist
    assert res.n_par_res == 2
    assert res.n_float_bleed == 1  # R_FLT0 excluded from n_par_res
    assert res.n_cap == 2
    assert res.lvs_spice_path is not None and res.lvs_spice_path.is_file()
    lvs_text = res.lvs_spice_path.read_text()
    assert analog.extract_resistor_bulk_nodes(lvs_text) == ("VSS",)
    assert analog.extract_fet_bulk_nodes(lvs_text) == (("VSS",), ("VDD",))


def test_run_netgen_lvs_live_match_and_mismatch_detection(tmp_path: Path):
    """Run real `netgen` / `netgen-lvs` when installed + PDK present to verify match & mismatch."""
    if not (shutil.which("netgen") or shutil.which("netgen-lvs")):
        pytest.skip("netgen / netgen-lvs not installed in this environment")
    if not gf180.NETGEN_SETUP.is_file():
        pytest.skip(f"GF180MCU Netgen setup file not present: {gf180.NETGEN_SETUP}")

    cell = "r2r_mini"
    pins = ["VDD", "VSS", "term", "in[0]", "out"]
    magic_ok = tmp_path / "magic_ok.spice"
    klayout_ok = tmp_path / "klayout_ok.spice"
    magic_ok.write_text(
        "\n".join(
            [
                f".subckt {cell} {' '.join(pins)}",
                "X0 term n1 VSS ppolyf_u_1k_6p0 r_width=1u r_length=19.8u",
                "X1 n1 out VSS ppolyf_u_1k_6p0 r_width=1u r_length=19.8u",
                "X2 in[0] out VSS ppolyf_u_1k_6p0 r_width=1u r_length=20u",
                "X3 out in[0] VSS VSS nfet_06v0 w=0.82u l=0.6u",
                "X4 out in[0] VDD VDD pfet_06v0 w=1.22u l=0.5u",
                ".ends",
                "",
            ]
        )
    )
    klayout_ok.write_text(
        analog.normalize_klayout_lvs_spice(
            "\n".join(
                [
                    f".SUBCKT {cell} VDD VSS in[0] out term",
                    r"R$1 term \$1 VSS 19800 ppolyf_u_1k_6p0 L=19.8U W=1U",
                    r"R$2 \$1 out VSS 19800 ppolyf_u_1k_6p0 L=19.8U W=1U",
                    r"R$3 in[0] out VSS 20000 ppolyf_u_1k_6p0 L=20U W=1U",
                    "M$4 out in[0] VSS VSS nfet_05v0 L=0.6U W=0.82U",
                    "M$5 out in[0] VDD VDD pfet_05v0 L=0.5U W=1.22U",
                    f".ENDS {cell}",
                    "",
                ]
            ),
            cell,
            pins,
        )
    )

    res_ok = analog.run_netgen_lvs(magic_ok, klayout_ok, cell, tmp_path / "run_ok")
    assert res_ok.ok, res_ok.report
    assert res_ok.matched_uniquely
    assert res_ok.bulk_ok
    assert len(res_ok.magic_bulk_nodes) == 3
    assert res_ok.magic_nfet_bulks == ("VSS",)
    assert res_ok.magic_pfet_bulks == ("VDD",)

    # Negative 1: resistor bulk terminal mismatch (VDD instead of VSS on X2)
    magic_bad_bulk = tmp_path / "magic_bad_bulk.spice"
    magic_bad_bulk.write_text(magic_ok.read_text().replace("X2 in[0] out VSS", "X2 in[0] out VDD"))
    res_bad_bulk = analog.run_netgen_lvs(magic_bad_bulk, klayout_ok, cell, tmp_path / "run_bulk")
    assert not res_bad_bulk.bulk_ok
    assert not res_bad_bulk.matched_uniquely
    assert not res_bad_bulk.ok

    # Negative 2: resistor length property mismatch (+5% > 1% gf180mcuD_setup.tcl tolerance)
    magic_bad_len = tmp_path / "magic_bad_len.spice"
    magic_bad_len.write_text(magic_ok.read_text().replace("r_length=20u", "r_length=21u"))
    res_bad_len = analog.run_netgen_lvs(magic_bad_len, klayout_ok, cell, tmp_path / "run_len")
    assert res_bad_len.bulk_ok
    assert not res_bad_len.matched_uniquely
    assert not res_bad_len.ok

    # Negative 3: NFET body tied to VDD instead of VSS
    magic_bad_fet_body = tmp_path / "magic_bad_fet_body.spice"
    magic_bad_fet_body.write_text(
        magic_ok.read_text().replace(
            "X3 out in[0] VSS VSS nfet_06v0", "X3 out in[0] VSS VDD nfet_06v0"
        )
    )
    res_bad_fet = analog.run_netgen_lvs(
        magic_bad_fet_body, klayout_ok, cell, tmp_path / "run_fet_body"
    )
    assert not res_bad_fet.bulk_ok
    assert not res_bad_fet.matched_uniquely
    assert not res_bad_fet.ok


def test_reduce_pex_rc_exact_thevenin_series_parallel_and_wheatstone_bridge():
    """Verify `_solve_thevenin_resistance` computes exact DC Thevenin R on series/parallel/bridge meshes."""
    # Series: 10 + 20 = 30 Ohm
    r_series, v_series = analog._solve_thevenin_resistance(
        [("src.t1", "src.n0", 10.0), ("src.n0", "src.t0", 20.0)],
        {"src.t1"},
        "src.t0",
    )
    assert math.isclose(r_series, 30.0, rel_tol=1e-12)
    assert math.isclose(v_series["src.n0"], 20.0 / 30.0, rel_tol=1e-12)

    # Parallel: 10 || 30 = 7.5 Ohm across multi-terminal shorted source cluster
    r_par, _ = analog._solve_thevenin_resistance(
        [("src.t1", "src.t0", 10.0), ("src.t2", "src.t0", 30.0)],
        {"src.t1", "src.t2"},
        "src.t0",
    )
    assert math.isclose(r_par, 7.5, rel_tol=1e-12)

    # Unbalanced Wheatstone bridge (R1=10, R2=20, R3=30, R4=40, R5=50)
    r1, r2, r3, r4, r5 = 10.0, 20.0, 30.0, 40.0, 50.0
    expected_bridge = (r1 * r3 * (r2 + r4) + r2 * r4 * (r1 + r3) + r5 * (r1 + r3) * (r2 + r4)) / (
        (r1 + r2) * (r3 + r4) + r5 * (r1 + r2 + r3 + r4)
    )
    r_bridge, _ = analog._solve_thevenin_resistance(
        [
            ("d.t1", "d.n1", r1),
            ("d.t2", "d.n2", r2),
            ("d.n1", "d.t0", r3),
            ("d.n2", "d.t0", r4),
            ("d.n1", "d.n2", r5),
        ],
        {"d.t1", "d.t2"},
        "d.t0",
    )
    assert math.isclose(r_bridge, expected_bridge, rel_tol=1e-12)


def test_reduce_pex_rc_conserves_capacitance_preserves_ladder_and_folds_fets():
    """Verify `reduce_pex_rc` preserves passive ladder R verbatim, exact R_EQ, 100% non-self C, and m=N folding."""
    # 1. Purely passive R-2R ladder (0 FETs) must be an exact verbatim no-op.
    passive_pex = "\n".join(
        [
            "* Passive R-2R PEX",
            ".subckt r2r_passive VSS in[0] out",
            "X0 in[0].t0 tap.t0 VSS ppolyf_u_1k_6p0 r_width=1u r_length=19.8u",
            "X1 tap.t1 out.t0 VSS ppolyf_u_1k_6p0 r_width=1u r_length=20u",
            "R0 in[0] in[0].t0 15.6395",
            "R1 tap.t0 tap.t1 22.612",
            "R2 out out.t0 11.1395",
            "C0 tap.t0 VSS 0.25f",
            "C1 out.t0 VSS 0.50f",
            "R_FLT0 dummy# VSS 1T",
            ".ends",
            "",
        ]
    )
    assert analog.reduce_pex_rc(passive_pex) == passive_pex

    # 2. Active ADC PEX with 4 parallel NFET + 4 parallel PFET driver fingers, driver M1 bar,
    #    passive ladder tap, summing node `vsum`, `adc_in`, negative adjust C, and self-C.
    active_pex = "\n".join(
        [
            "* Active ADC extresist PEX",
            ".subckt adc_mini VDD VSS step[0] adc_in cmp",
            # 4 parallel NFET fingers + 4 parallel PFET fingers driving `drv`
            "X0 drv.t1 step[0].t1 VSS.t1 VSS.t11 nfet_06v0 ad=0.12p pd=1u as=0.12p ps=1u w=0.48u l=0.6u",
            "X1 drv.t2 step[0].t2 VSS.t2 VSS.t12 nfet_06v0 ad=0.12p pd=1u as=0.12p ps=1u w=0.48u l=0.6u",
            "X2 drv.t3 step[0].t3 VSS.t3 VSS.t13 nfet_06v0 ad=0.12p pd=1u as=0.12p ps=1u w=0.48u l=0.6u",
            "X3 drv.t4 step[0].t4 VSS.t4 VSS.t14 nfet_06v0 ad=0.12p pd=1u as=0.12p ps=1u w=0.48u l=0.6u",
            "X4 drv.t5 step[0].t5 VDD.t1 VDD.t11 pfet_06v0 ad=0.38p pd=1.8u as=0.38p ps=1.8u w=1.22u l=0.5u",
            "X5 drv.t6 step[0].t6 VDD.t2 VDD.t12 pfet_06v0 ad=0.38p pd=1.8u as=0.38p ps=1.8u w=1.22u l=0.5u",
            "X6 drv.t7 step[0].t7 VDD.t3 VDD.t13 pfet_06v0 ad=0.38p pd=1.8u as=0.38p ps=1.8u w=1.22u l=0.5u",
            "X7 drv.t8 step[0].t8 VDD.t4 VDD.t14 pfet_06v0 ad=0.38p pd=1.8u as=0.38p ps=1.8u w=1.22u l=0.5u",
            # Comparator FET on `vsum`
            "X8 cmp.t0 vsum.t2 VSS.t5 VSS.t15 nfet_06v0 ad=0.36p pd=2.5u as=0.36p ps=2.5u w=0.82u l=0.6u",
            # Poly resistors: drv.t0 -> tap.t0, tap.t1 -> vsum.t0, vsum.t1 -> adc_in.t0
            "X10 drv.t0 tap.t0 VSS.t0 ppolyf_u_1k_6p0 r_width=1u r_length=5.82u",
            "X11 tap.t1 vsum.t0 VSS.t0 ppolyf_u_1k_6p0 r_width=1u r_length=6u",
            "X12 vsum.t1 adc_in.t0 VSS.t0 ppolyf_u_1k_6p0 r_width=1u r_length=6u",
            # Kept-verbatim passive & summing net parasitic resistors
            "R_TAP tap.t0 tap.t1 22.612",
            "R_VSUM1 vsum.t0 vsum.t1 11.4",
            "R_VSUM2 vsum.t1 vsum.t2 4.2",
            "R_ADCIN adc_in adc_in.t0 15.6395",
            # Driver M1 finger bar: 2 parallel 40 Ohm paths into 10 Ohm trunk -> exact R_eff = 20 || 40? Wait: 40||40 + 10 = 30 Ohm
            "R_DRV1 drv.t1 drv.n0 40.0",
            "R_DRV2 drv.t5 drv.n0 40.0",
            "R_DRV3 drv.t2 drv.t1 2.0",
            "R_DRV4 drv.t3 drv.t2 2.0",
            "R_DRV5 drv.t4 drv.t3 2.0",
            "R_DRV6 drv.t6 drv.t5 2.0",
            "R_DRV7 drv.t7 drv.t6 2.0",
            "R_DRV8 drv.t8 drv.t7 2.0",
            "R_DRV_TRUNK drv.n0 drv.t0 10.0",
            # Collapsed intra-stdcell & power/ground meshes
            "R_VDD1 VDD VDD.t1 1.5",
            "R_VSS1 VSS VSS.t1 1.5",
            "R_STEP1 step[0] step[0].t1 3.0",
            "R_CMP1 cmp cmp.t0 2.0",
            # Parasitic caps: non-self caps (incl. negative adjust C on step[0]) + 1 self-cap (drv.t1 <-> drv.t2)
            "C0 step[0].t1 VSS.t1 2.0f",
            "C1 step[0].t2 VSS.t2 -0.48f",
            "C2 drv.n0 VSS.t1 1.5f",
            "C3 drv.t0 VSS.t0 0.5f",
            "C4 tap.t0 vsum.t0 0.25f",
            "C_SELF drv.t1 drv.t2 0.77f",
            "R_FLT0 guard# VSS.t0 1T",
            ".ends",
            "",
        ]
    )
    red = analog.reduce_pex_rc(active_pex)
    red_lines = red.splitlines()

    # Passive ladder (`tap`), summing (`vsum`), and `adc_in` resistors must remain verbatim.
    assert "R_TAP tap.t0 tap.t1 22.612" in red_lines
    assert "R_VSUM1 vsum.t0 vsum.t1 11.4" in red_lines
    assert "R_VSUM2 vsum.t1 vsum.t2 4.2" in red_lines
    assert "R_ADCIN adc_in adc_in.t0 15.6395" in red_lines

    # Driver M1 finger bar must be replaced by single exact R_EQ_drv = (40 || 40) + 10 = 30 Ohm.
    req_lines = [ln for ln in red_lines if ln.startswith("R_EQ_drv ")]
    assert len(req_lines) == 1
    req_toks = req_lines[0].split()
    assert req_toks[1] == "drv" and req_toks[2] == "drv.t0"
    assert math.isclose(float(req_toks[3]), 30.0, rel_tol=1e-6)

    # Power/ground/step/cmp raw meshes replaced (VDD/VSS Kron-reduced to 1.5 Ohm per driver row).
    assert not any(
        ln.startswith(("R_VDD", "R_VSS", "R_STEP", "R_CMP", "R_DRV")) for ln in red_lines
    )
    assert "R_KRON_VDD_0 VDD VDD__drv 1.5" in red_lines
    assert "R_KRON_VSS_0 VSS VSS__drv 1.5" in red_lines
    assert "R_FLT0 guard# VSS 1T" in red_lines

    # Parallel driver FETs folded: 4 NFETs -> 1 (m=4), 4 PFETs -> 1 (m=4), plus 1 comparator NFET = 3 total.
    fet_lines = [ln for ln in red_lines if analog._FOLDABLE_FET_RE.match(ln)]
    assert len(fet_lines) == 3
    assert sum(" m=4" in ln for ln in fet_lines) == 2

    # Exact total non-self capacitance conservation: 2.0 - 0.48 + 1.5 + 0.5 + 0.25 = 3.77 fF (C_SELF dropped).
    cap_vals = [
        analog._parse_spice_value(ln.split()[3]) for ln in red_lines if ln.startswith("C_RED_")
    ]
    assert all(v is not None and v > 0 for v in cap_vals)
    c_total_ff = sum(v for v in cap_vals if v is not None) * 1e15
    assert math.isclose(c_total_ff, 3.77, rel_tol=1e-9)

    # 3. Multi-port Y-to-Delta Kron reduction (exact Schur complement on shared rail star node):
    #    R_a=10, R_b=20, R_c=30 connected to internal star node `n` -> Delta resistances:
    #    R_ab = (10*20 + 20*30 + 30*10) / 30 = 1100/30, R_bc = 1100/10 = 110, R_ac = 1100/20 = 55.
    kron_delta = analog._kron_reduce_network(
        [("p0", "n", 10.0), ("p1", "n", 20.0), ("p2", "n", 30.0)],
        [("p0", {"p0"}), ("p1", {"p1"}), ("p2", {"p2"})],
    )
    assert kron_delta is not None
    by_pair = {(a, b): r for a, b, r in kron_delta}
    assert math.isclose(by_pair[("p0", "p1")], 1100.0 / 30.0, rel_tol=1e-12)
    assert math.isclose(by_pair[("p0", "p2")], 55.0, rel_tol=1e-12)
    assert math.isclose(by_pair[("p1", "p2")], 110.0, rel_tol=1e-12)


def test_reduce_pex_rc_comparator_kron_excludes_signal_pin_and_reties_bulks():
    """Verify M-15 (`A-03`): no `R_KRON_cmp*` on signal pin `cmp`, split u_cmp/u_post, bulk re-tie."""
    pex = "\n".join(
        [
            ".subckt adc_cmp_kron VDD VSS step[0] adc_in cmp",
            # Driver row driving `drv`
            "X0 drv.t1 step[0].t1 VSS.t1 VSS.t11 nfet_06v0 w=0.48u l=0.6u",
            "X1 drv.t2 step[0].t2 VDD.t1 VDD.t11 pfet_06v0 w=1.22u l=0.5u",
            # Input comparator stage (`u_cmp`, gated by `vsum`) -> `cmp_raw`
            "X2 cmp_raw.t0 vsum.t1 VSS.t2 VSS.t20 nfet_06v0 w=0.82u l=0.6u",
            "X3 cmp_raw.t1 vsum.t1 VDD.t2 VDD.t20 pfet_06v0 w=1.22u l=0.5u",
            # Downstream post-inverter stage (`u_post`, gated by `cmp_raw`) -> signal pin `cmp`
            "X4 cmp.t0 cmp_raw.t2 VSS.t3 VSS.t30 nfet_06v0 w=0.82u l=0.6u",
            "X5 cmp.t1 cmp_raw.t2 VDD.t3 VDD.t30 pfet_06v0 w=1.22u l=0.5u",
            # Poly ladder resistors (`drv` -> `vsum` -> `adc_in`)
            "X10 drv.t0 vsum.t0 VSS.t0 ppolyf_u_1k_6p0 r_width=1u r_length=6u",
            "X11 vsum.t2 adc_in.t0 VSS.t0 ppolyf_u_1k_6p0 r_width=1u r_length=6u",
            # Driver M1 bar + signal pin `cmp` parasitic R (must NOT produce R_KRON_cmp!)
            "R_DRV drv.t1 drv.t0 15.0",
            "R_DRV2 drv.t2 drv.t1 1.0",
            "R_CMP_SIG cmp cmp.t0 7.0",
            "R_CMP_SIG2 cmp.t0 cmp.t1 1.0",
            # Power/ground rail & substrate meshes
            "R_VDD_D VDD VDD.t1 2.0",
            "R_VDD_C VDD VDD.t2 5.0",
            "R_VDD_CB VDD VDD.t20 40.0",
            "R_VDD_P VDD VDD.t3 3.0",
            "R_VSS_D VSS VSS.t1 2.0",
            "R_VSS_C VSS VSS.t2 4.0",
            "R_VSS_CB VSS VSS.t20 2000.0",
            "R_VSS_P VSS VSS.t3 3.0",
            ".ends",
            "",
        ]
    )
    red = analog.reduce_pex_rc(pex)
    red_lines = red.splitlines()

    # 1. Signal pin `cmp` must NEVER be Kron-reduced.
    assert not any(ln.startswith("R_KRON_cmp") for ln in red_lines), red
    assert not any("cmp__cmp" in ln for ln in red_lines), red

    # 2. Input comparator (`__cmp`) and post stage (`__cmp_post`) and comparator bulk (`__cmp_bulk`)
    #    must receive distinct Kron rail ports on VDD/VSS.
    assert any(
        "VDD__cmp " in ln or ln.endswith("VDD__cmp") or " VDD__cmp " in ln for ln in red_lines
    )
    assert any("VDD__cmp_post" in ln for ln in red_lines)
    assert any("VSS__cmp_bulk" in ln for ln in red_lines)

    # 3. Comparator FETs must NOT have ideal `VDD`/`VSS` bulks (must use local Kron rail ports).
    for ln in red_lines:
        if "nfet_06v0" in ln or "pfet_06v0" in ln:
            toks = ln.split()
            d_nd, _g_nd, s_nd, b_nd = toks[1:5]
            if "__cmp" in s_nd or "__cmp" in d_nd:
                assert b_nd not in ("VDD", "VSS"), f"Comparator FET bulk left on ideal rail: {ln}"


def test_run_netgen_lvs_rejects_pin_swap_mismatch_unit_and_live(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    """Verify M-06 (`V5-C3`): `run_netgen_lvs` rejects `**Mismatch**` pin swaps even on rc=0."""
    cell = "r2r_pin_swap"
    pins = ["VDD", "VSS", "term", "in[0]", "out"]
    m_path = tmp_path / "m.spice"
    k_path = tmp_path / "k.spice"
    body = "\n".join(
        [
            f".subckt {cell} {' '.join(pins)}",
            "X0 term n1 VSS ppolyf_u_1k_6p0 r_width=1u r_length=19.8u",
            "X1 n1 out VSS ppolyf_u_1k_6p0 r_width=1u r_length=19.8u",
            "X2 in[0] out VSS ppolyf_u_1k_6p0 r_width=1u r_length=20u",
            ".ends",
            "",
        ]
    )
    m_path.write_text(body)
    # Swap `term` <-> `in[0]` inside body while keeping identical `.subckt` header.
    k_body = (
        "\n".join(
            line
            if line.startswith(".subckt")
            else line.replace("term", "__TMP__")
            .replace("in[0]", "term")
            .replace("__TMP__", "in[0]")
            for line in body.splitlines()
        )
        + "\n"
    )
    k_path.write_text(k_body)

    # 1. Deterministic unit test (always runs even without netgen/PDK): Netgen prints
    #    `Circuits match uniquely.` + rc=0 while flagging `**Mismatch**` in Subcircuit pins.
    fake_pdk = tmp_path / "pdk"
    setup_tcl = fake_pdk / "gf180mcuD/libs.tech/netgen/gf180mcuD_setup.tcl"
    setup_tcl.parent.mkdir(parents=True)
    setup_tcl.write_text("# mock\n")

    def _fake_netgen(cmd, cwd, capture_output, text):
        Path(cmd[-1]).write_text(
            "Subcircuit pins:\n"
            "  term | in[0] **Mismatch**\n"
            "  in[0] | term **Mismatch**\n"
            "Circuits match uniquely.\n"
        )
        return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

    with monkeypatch.context() as mp:
        mp.setattr(shutil, "which", lambda n: "/usr/bin/netgen" if n == "netgen" else None)
        mp.setattr(subprocess, "run", _fake_netgen)
        res_mock = analog.run_netgen_lvs(
            m_path, k_path, cell, tmp_path / "mock_run", pdk_root=fake_pdk
        )
        assert not res_mock.matched_uniquely
        assert not res_mock.ok

    # 2. Live `netgen-lvs` regression test when installed + GF180MCU PDK mounted.
    if (shutil.which("netgen") or shutil.which("netgen-lvs")) and gf180.NETGEN_SETUP.is_file():
        res_live = analog.run_netgen_lvs(m_path, k_path, cell, tmp_path / "live_run")
        assert "**Mismatch**" in res_live.report or "Pin matching failed" in res_live.report
        assert not res_live.matched_uniquely
        assert not res_live.ok
