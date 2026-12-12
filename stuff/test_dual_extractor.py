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
