# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for GF180MCU Monte Carlo local-mismatch SPICE injection & statistics (#49)."""

from __future__ import annotations

import inspect
import math
from pathlib import Path
import random
import statistics
import sys

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import adc  # noqa: E402
import dac  # noqa: E402
from stuff import analog, gf180  # noqa: E402


def test_parse_spice_length_m():
    assert math.isclose(analog.parse_spice_length_m("1.00u"), 1e-6, rel_tol=1e-9)
    assert math.isclose(analog.parse_spice_length_m("20.00um"), 20e-6, rel_tol=1e-9)
    assert math.isclose(analog.parse_spice_length_m("600n"), 6e-7, rel_tol=1e-9)
    assert math.isclose(analog.parse_spice_length_m("1.22e-06"), 1.22e-6, rel_tol=1e-9)
    with pytest.raises(ValueError):
        analog.parse_spice_length_m("bad_unit")


def test_inject_resistor_mismatch_pelgrom_sigma():
    """Verify per-finger perturbation works on both KLayout & Magic syntax and matches Pelgrom sigma."""
    sample = "\n".join(
        [
            ".subckt r2r_ladder_8bit VSS term in[7] out",
            f"XRR_0 n0 n1 VSS {gf180.RES_MODEL} r_width=1.00u r_length=20.00u",
            f"XRR_1 n1 n2 VSS {gf180.RES_MODEL}",
            "+ w=1.00u l=20.00u",
            ".ends",
        ]
    )
    ar = 2.1
    expected_sigma = (ar / 100.0) / math.sqrt(2.0 * 1.0 * 20.0)
    rng = random.Random(12345)

    rel_errors: list[float] = []
    for _ in range(400):
        perturbed, count = analog.inject_resistor_mismatch(sample, rng, ar_pct_um=ar)
        assert count == 2
        for line in perturbed.splitlines():
            if line.startswith("XRR_"):
                tok = [t for t in line.split() if t.startswith(("r_length=", "l="))][0]
                l_val = float(tok.split("=", 1)[1])
                rel_errors.append((l_val - 20e-6) / 20e-6)

    emp_sigma = statistics.stdev(rel_errors)
    assert math.isclose(emp_sigma, expected_sigma, rel_tol=0.15), (
        f"Empirical sigma {emp_sigma:.6f} vs expected Pelgrom {expected_sigma:.6f}"
    )


def test_inject_fet_mismatch_only_targets_selected_cells():
    """Verify GF180MCU fets_mm delvto injection hits only target cells for both M and X syntax."""
    sc_spice = "\n".join(
        [
            f".subckt {gf180.AOI21_1_CELL} A1 A2 B ZN VDD VNW VPW VSS",
            "M_n0 ZN A1 n1 VPW nmos_6p0",
            "+ w=8.2e-7 l=6e-7",
            "X0 ZN A1 VDD VNW pfet_05v0 ad=0.3782p pd=1.84u as=0.3782p ps=1.84u w=1.22u l=0.5u",
            "X1 ZN A2 VSS VPW nfet_05v0 ad=0.1222p pd=0.99u as=0.1222p ps=0.99u w=0.47u l=0.6u",
            ".ends",
            ".subckt unrelated_cell A Z VDD VNW VPW VSS",
            "X_u0 Z A VSS VPW nfet_05v0 w=0.82u l=0.6u",
            ".ends",
        ]
    )
    perturbed, count = analog.inject_fet_mismatch(sc_spice, [gf180.AOI21_1_CELL], random.Random(7))
    assert count == 3
    lines = perturbed.splitlines()
    assert lines[1].startswith("M_n0 ") and "delvto=" in lines[1]
    assert lines[2].startswith("M0 ") and " pfet_06v0 " in lines[2] and "delvto=" in lines[2]
    assert lines[3].startswith("M1 ") and " nfet_06v0 " in lines[3] and "delvto=" in lines[3]
    assert lines[6].startswith("X_u0 ") and "delvto=" not in lines[6]


def test_measure_linearity_signed_min_dnl():
    """Verify signed min_dnl distinguishes positive widening, monotonic shrinking, and reversals."""
    # Positive widening step (+1.2 LSB) balanced by slightly smaller neighbors (-0.4 LSB): monotonic.
    widened = analog.measure_linearity([0.0, 0.6, 2.8, 3.4, 4.0])
    assert widened.monotonic is True
    assert math.isclose(widened.lsb, 1.0)
    assert math.isclose(widened.max_dnl, 1.2)
    assert math.isclose(widened.min_dnl, -0.4)

    # Shrinking step (-0.75 LSB) balanced by modest widening (+0.25 LSB): still strictly monotonic.
    shrunk = analog.measure_linearity([0.0, 1.25, 2.50, 2.75, 4.0])
    assert shrunk.monotonic is True
    assert math.isclose(shrunk.lsb, 1.0)
    assert math.isclose(shrunk.max_dnl, 0.75)
    assert math.isclose(shrunk.min_dnl, -0.75)

    # Non-monotonic code reversal (step = -0.2 -> DNL = -1.2 LSB <= -1.0): monotonic is False.
    reversed_curve = analog.measure_linearity([0.0, 1.4, 1.2, 2.6, 4.0])
    assert reversed_curve.monotonic is False
    assert math.isclose(reversed_curve.lsb, 1.0)
    assert math.isclose(reversed_curve.max_dnl, 1.2)
    assert math.isclose(reversed_curve.min_dnl, -1.2)


def test_summarize_mc_stats():
    trials = [
        analog.LinearityResult(
            lsb=0.013, monotonic=True, max_dnl=0.20, max_inl=0.30, min_dnl=-0.15
        ),
        analog.LinearityResult(
            lsb=0.013, monotonic=True, max_dnl=0.40, max_inl=0.50, min_dnl=-0.35
        ),
        analog.LinearityResult(
            lsb=0.013, monotonic=False, max_dnl=1.10, max_inl=0.80, min_dnl=-1.10
        ),
    ]
    summary = analog.summarize_mc(
        trials,
        vdd=3.3,
        temp=27.0,
        ar_pct_um=2.1,
        include_global=False,
        mid_voltages=[1.60, 1.62, 1.64],
    )
    assert summary.n_trials == 3
    assert summary.monotonic_count == 2
    assert math.isclose(summary.monotonic_yield, 2 / 3)
    assert math.isclose(summary.dnl_max, 1.10)
    expected_min_dnl_mean = statistics.mean([-0.15, -0.35, -1.10])
    expected_min_dnl_std = statistics.stdev([-0.15, -0.35, -1.10])
    assert math.isclose(summary.min_dnl_min, -1.10)
    assert math.isclose(summary.min_dnl_mean, expected_min_dnl_mean)
    assert math.isclose(summary.min_dnl_std, expected_min_dnl_std)
    assert math.isclose(summary.min_dnl_m3sigma, summary.min_dnl_mean - 3.0 * summary.min_dnl_std)
    assert summary.min_dnl_m3sigma < summary.min_dnl_mean
    assert math.isclose(summary.inl_max, 0.80)
    assert summary.dnl_p3sigma > summary.dnl_mean
    assert summary.offset_mv_std is not None and math.isclose(summary.offset_mv_std, 20.0)


def test_mc_defaults_to_local_mismatch():
    """Default DAC/ADC Monte Carlo sweeps run pure local mismatch (global PVT is covered separately)."""
    dac_param = inspect.signature(dac.simulate_dac_mc).parameters["include_global"]
    adc_param = inspect.signature(adc.simulate_adc_mc).parameters["include_global"]
    assert dac_param.default is False
    assert adc_param.default is False


def test_summarize_mc_handles_non_finite_trial():
    """Verify summarize_mc does not crash in Python 3.12 when a trial has inf/nan metrics."""
    trials = [
        analog.measure_linearity([0.0, 1.0, 2.0, 3.0]),
        analog.measure_linearity([1.65, 1.65, 1.65, 1.65]),
    ]
    summary = analog.summarize_mc(
        trials,
        vdd=3.3,
        temp=27.0,
        ar_pct_um=2.1,
        include_global=False,
        mid_voltages=[1.65, float("inf")],
    )
    assert summary.n_trials == 2
    assert summary.monotonic_count == 1
    assert math.isinf(summary.dnl_std) and summary.dnl_std > 0
    assert math.isinf(summary.dnl_p3sigma) and summary.dnl_p3sigma > 0
    assert math.isinf(summary.inl_std) and summary.inl_std > 0
    assert math.isinf(summary.inl_p3sigma) and summary.inl_p3sigma > 0
    assert summary.min_dnl_min == float("-inf")
    assert summary.min_dnl_m3sigma == float("-inf")
    assert not (summary.min_dnl_m3sigma > -1.0)
    assert summary.offset_mv_std == float("inf")

    nan_summary = analog.summarize_mc(
        [
            analog.LinearityResult(lsb=1.0, monotonic=True, max_dnl=0.1, max_inl=0.1, min_dnl=-0.1),
            analog.LinearityResult(
                lsb=1.0,
                monotonic=False,
                max_dnl=float("nan"),
                max_inl=0.2,
                min_dnl=float("nan"),
            ),
        ],
        vdd=3.3,
        temp=27.0,
        ar_pct_um=2.1,
        include_global=False,
        mid_voltages=[1.65, float("nan")],
    )
    assert math.isnan(nan_summary.dnl_std)
    assert math.isnan(nan_summary.min_dnl_m3sigma)
    assert not (nan_summary.min_dnl_m3sigma > -1.0)
    assert nan_summary.offset_mv_std is not None and math.isnan(nan_summary.offset_mv_std)


def test_measure_linearity_inverted_curve():
    """Verify decreasing (lsb < 0) curves report non-monotonic inf DNL/INL and -inf min_dnl."""
    for samples in (
        [3.3, 2.2, 1.1, 0.0],
        [3.3 * (255 - i) / 255 for i in range(256)],
    ):
        res = analog.measure_linearity(samples)
        assert res.lsb < 0.0
        assert res.monotonic is False
        assert res.max_dnl == float("inf")
        assert res.max_inl == float("inf")
        assert res.min_dnl == float("-inf")

    flat = analog.measure_linearity([1.65, 1.65, 1.65])
    assert flat.lsb == 0.0
    assert flat.monotonic is False
    assert flat.max_dnl == float("inf")
    assert flat.max_inl == float("inf")
    assert flat.min_dnl == float("-inf")


def test_inject_fet_mismatch_multiplicity_and_par_rewrite():
    """Verify par=N -> m=N rewrite preserves drive strength and scales Pelgrom sigma by 1/sqrt(mult)."""
    sc_spice = "\n".join(
        [
            ".subckt drv_cell A Z VDD VNW VPW VSS",
            "X0 Z A VSS VPW nfet_05v0 w=0.82u l=0.6u par=4",
            "X1 Z A VDD VNW pfet_05v0 w=1.22u l=0.5u par=1",
            "X2 Z A VSS VPW nfet_05v0 w=0.82u l=0.6u m=2 par=3",
            ".ends drv_cell",
        ]
    )
    perturbed, count = analog.inject_fet_mismatch(sc_spice, ["drv_cell"], random.Random(19))
    assert count == 3
    lines = perturbed.splitlines()
    assert lines[1].startswith("M0 ") and " nfet_06v0 " in lines[1]
    assert "par=" not in lines[1] and " m=4 " in lines[1] and "delvto=" in lines[1]
    assert lines[2].startswith("M1 ") and " pfet_06v0 " in lines[2]
    assert "par=" not in lines[2] and " m=" not in lines[2] and "delvto=" in lines[2]
    assert lines[3].startswith("M2 ") and " nfet_06v0 " in lines[3]
    assert "par=" not in lines[3] and " m=6 " in lines[3] and "delvto=" in lines[3]

    def _draw_delvto(device_line: str) -> float:
        text = f".subckt c A Z VDD VNW VPW VSS\n{device_line}\n.ends\n"
        out, n = analog.inject_fet_mismatch(text, ["c"], random.Random(99))
        assert n == 1
        tok = [t for t in out.splitlines()[1].split() if t.startswith("delvto=")][0]
        return float(tok.split("=", 1)[1])

    dv_m1 = _draw_delvto("X0 Z A VSS VPW nfet_05v0 w=0.82u l=0.6u")
    dv_m4 = _draw_delvto("M0 Z A VSS VPW nfet_06v0 w=0.82u l=0.6u m=4")
    dv_par4 = _draw_delvto("X0 Z A VSS VPW nfet_05v0 w=0.82u l=0.6u par=4")
    dv_nf4 = _draw_delvto("X0 Z A VSS VPW nfet_05v0 w=0.82u l=0.6u nf=4")
    dv_m2_par2 = _draw_delvto("X0 Z A VSS VPW nfet_05v0 w=0.82u l=0.6u m=2 par=2")
    assert dv_m1 != 0.0
    assert math.isclose(dv_m4, dv_m1 / 2.0, rel_tol=1e-5)
    assert math.isclose(dv_par4, dv_m1 / 2.0, rel_tol=1e-5)
    assert math.isclose(dv_nf4, dv_m1 / 2.0, rel_tol=1e-5)
    assert math.isclose(dv_m2_par2, dv_m1 / 2.0, rel_tol=1e-5)


def test_inject_resistor_mismatch_case_insensitive_model():
    """Verify uppercase SPICE resistor model names (e.g. PPOLYF_U_1K_6P0) are perturbed."""
    sample = f"XRR_UC a b VSS {gf180.RES_MODEL.upper()} r_width=1u r_length=20u\n"
    perturbed, count = analog.inject_resistor_mismatch(sample, random.Random(42))
    assert count == 1
    assert perturbed != sample
    assert gf180.RES_MODEL.upper() in perturbed


def test_simulate_mc_rejects_non_positive_trials():
    """Verify simulate_dac_mc and simulate_adc_mc reject trials < 1 before starting workers."""
    with pytest.raises(ValueError, match="trials >= 1"):
        dac.simulate_dac_mc(Path("unused.spice"), trials=0)
    with pytest.raises(ValueError, match="trials >= 1"):
        adc.simulate_adc_mc(Path("unused.spice"), trials=-1)
    with pytest.raises(ValueError, match="trials >= 1"):
        adc.simulate_adc_mc(Path("unused.spice"), trials=0, bits=8)


def test_adc8_mc_defaults_and_resistor_mismatch_26_fingers(tmp_path: Path):
    """Verify 8-bit ADC MC defaults stay backwards-compatible and perturb all 26 ladder fingers."""
    sig = inspect.signature(adc.simulate_adc_mc)
    assert sig.parameters["bits"].default == 4
    assert sig.parameters["include_global"].default is False

    spice_text, cell, _ = adc.build_adc(bits=8, name="sc_adc_ramp_1ch_8b_mc")
    spice_path = tmp_path / f"{cell.name}.spice"
    spice_path.write_text(spice_text, encoding="utf-8")
    ng_text = analog.spice_to_ngspice(spice_path)
    perturbed, count = analog.inject_resistor_mismatch(ng_text, random.Random(101))
    assert count == 26
    assert perturbed != ng_text


def test_adc8_fet_mismatch_3stage_comparator_and_drivers():
    """Verify FET mismatch targets all 6 8-bit ADC stdcells (including buf_2 & clkinv_4)."""
    sc_snippet = "\n".join(
        [
            f".subckt {gf180.TIEL_CELL} ZN VDD VNW VPW VSS",
            "X0 ZN n0 VSS VPW nfet_05v0 w=0.47u l=0.6u",
            "X1 n0 VDD VDD VNW pfet_05v0 w=0.82u l=0.5u",
            ".ends",
            f".subckt {adc.CLKINV_4_CELL} I ZN VDD VNW VPW VSS",
            *[f"X_n{i} ZN I VSS VPW nfet_05v0 w=0.82u l=0.6u" for i in range(4)],
            *[f"X_p{i} ZN I VDD VNW pfet_05v0 w=1.22u l=0.5u" for i in range(4)],
            ".ends",
            f".subckt {gf180.CLKBUF_20_CELL} I Z VDD VNW VPW VSS",
            "X0 Z I VSS VPW nfet_05v0 w=0.82u l=0.6u par=4",
            "X1 Z I VDD VNW pfet_05v0 w=1.22u l=0.5u par=4",
            ".ends",
            f".subckt {gf180.AOI21_1_CELL} A1 A2 B ZN VDD VNW VPW VSS",
            "X0 ZN A1 n1 VPW nfet_05v0 w=0.82u l=0.6u",
            "X1 ZN A2 VDD VNW pfet_05v0 w=1.22u l=0.5u",
            ".ends",
            f".subckt {gf180.INV_1_CELL} I ZN VDD VNW VPW VSS",
            "X0 ZN I VSS VPW nfet_05v0 w=0.82u l=0.6u",
            "X1 ZN I VDD VNW pfet_05v0 w=1.22u l=0.5u",
            ".ends",
            f".subckt {adc.BUF_2_CELL} I Z VDD VNW VPW VSS",
            *[f"X_bn{i} Z I VSS VPW nfet_05v0 w=0.82u l=0.6u" for i in range(3)],
            *[f"X_bp{i} Z I VDD VNW pfet_05v0 w=1.22u l=0.5u" for i in range(3)],
            ".ends",
            ".subckt unrelated_cell A Z VDD VNW VPW VSS",
            "X_u0 Z A VSS VPW nfet_05v0 w=0.82u l=0.6u",
            ".ends",
        ]
    )
    perturbed, count = analog.inject_fet_mismatch(
        sc_snippet, adc.ADC_8B_TARGET_CELLS, random.Random(202)
    )
    assert count == 2 + 8 + 2 + 2 + 2 + 6
    assert "X_u0 Z A VSS VPW nfet_05v0" in perturbed
    assert "M_bn0 " in perturbed and "M_bp2 " in perturbed
    assert "M_n0 " in perturbed and "M_p3 " in perturbed

    # When the GF180MCU PDK stdcell SPICE is installed, verify exact 82-FET count on real subcircuits.
    _, _, sc_pdk = gf180.ngspice_pdk_files()
    if sc_pdk.is_file():
        subset = gf180.extract_sc_subckts(
            sc_pdk.read_text(encoding="utf-8"), adc.ADC_8B_TARGET_CELLS
        )
        _, real_count = analog.inject_fet_mismatch(
            subset, adc.ADC_8B_TARGET_CELLS, random.Random(303)
        )
        assert real_count == 82


def test_adc8_corner_result_active_codes_and_standby():
    """Verify 8-bit AdcCornerResult checks 255 steps, active codes in [0, VDD], and standby I_off."""
    # Realistic 8-bit curve: Vtrip[-0.15 .. +4.81 V], 247/255 active codes in [0, 5.0 V].
    trips_ok = tuple(-0.15 + k * (4.96 / 254.0) for k in range(255))
    lin_ok = analog.measure_linearity(list(trips_ok))
    res_typ = adc.AdcCornerResult(
        corner="typical",
        rcorner="res_typical",
        vdd=5.0,
        temp=27.0,
        trips=trips_ok,
        linearity=lin_ok,
        max_dnl_limit=0.75,
        max_inl_limit=0.50,
        bits=8,
        vm_v=2.42,
        i_off_na=1.55,
    )
    assert res_typ.expected_steps == 255
    assert res_typ.active_codes == 247
    assert res_typ.trips_in_range is True
    assert res_typ.standby_ok is True
    assert res_typ.ok is True

    # ss 4.5 V 125 C at 2.005 nA passes (< 10.0 nA PVT gate), while typ 5.0 V 27 C > 2.0 nA fails.
    res_ss = adc.AdcCornerResult(
        corner="ss",
        rcorner="res_ss",
        vdd=4.5,
        temp=125.0,
        trips=tuple(-0.10 + k * (4.45 / 254.0) for k in range(255)),
        linearity=lin_ok,
        max_dnl_limit=0.75,
        max_inl_limit=0.50,
        bits=8,
        i_off_na=2.005,
    )
    assert res_ss.standby_ok is True
    assert res_ss.ok is True

    res_typ_leaky = adc.AdcCornerResult(
        corner="typical",
        rcorner="res_typical",
        vdd=5.0,
        temp=27.0,
        trips=trips_ok,
        linearity=lin_ok,
        max_dnl_limit=0.75,
        max_inl_limit=0.50,
        bits=8,
        i_off_na=2.50,
    )
    assert res_typ_leaky.standby_ok is False
    assert res_typ_leaky.ok is False

    # Collapsed curve with too few active codes (< 240 on typical) fails trips_in_range.
    trips_collapsed = tuple(-2.0 + k * (4.0 / 254.0) for k in range(255))
    res_collapsed = adc.AdcCornerResult(
        corner="typical",
        rcorner="res_typical",
        vdd=5.0,
        temp=27.0,
        trips=trips_collapsed,
        linearity=analog.measure_linearity(list(trips_collapsed)),
        max_dnl_limit=0.75,
        max_inl_limit=0.50,
        bits=8,
        i_off_na=1.55,
    )
    assert res_collapsed.active_codes < 240
    assert res_collapsed.trips_in_range is False
    assert res_collapsed.ok is False


def test_simulate_adc_corners_validates_bits_and_empty_corners():
    """Verify simulate_adc_corners rejects unsupported bits and handles empty corner tuples."""
    with pytest.raises(ValueError, match="Unsupported ADC resolution"):
        adc.simulate_adc_corners(Path("unused.spice"), bits=6)
    with pytest.raises(ValueError, match="Unsupported ADC resolution"):
        adc.simulate_adc_corners(Path("unused.spice"), corners=(), bits=6)
    assert adc.simulate_adc_corners(Path("unused.spice"), corners=(), bits=4) == []
    assert adc.simulate_adc_corners(Path("unused.spice"), corners=(), bits=8) == []
    assert adc.simulate_adc_8b_transient(Path("unused.spice"), corners=()) == []


def test_verify_rejects_unsupported_bits_before_tool_checks():
    """Verify adc.verify rejects unsupported resolutions before invoking native tool checks."""
    with pytest.raises(ValueError, match="Unsupported ADC resolution"):
        adc.verify(bits=6)


def test_fold_parallel_fets_preserves_totals_and_pelgrom_scaling():
    """Verify fold_parallel_fets merges identical parallel fingers losslessly and keeps Pelgrom scaling."""
    raw = "\n".join(
        [
            ".subckt drv A Z VDD VSS",
            "X0 Z A VSS VSS nfet_06v0 ad=0.2p pd=1.0u as=0.1p ps=0.8u w=0.47u l=0.6u",
            "X1 VSS A Z VSS nfet_06v0 ad=0.3p pd=1.2u as=0.4p ps=1.6u w=0.47u l=0.6u",
            "X2 Z A VSS VSS nfet_06v0 ad=0.1p pd=0.9u as=0.1p ps=0.9u w=0.82u l=0.6u",
            "X3 Z A VDD VDD pfet_06v0 ad=0.2p pd=1.0u as=0.2p ps=1.0u w=1.22u l=0.5u par=2",
            ".ends drv",
            "",
        ]
    )
    folded = analog.fold_parallel_fets(raw)
    body = [ln for ln in folded.splitlines() if ln.startswith("X")]
    # X0 + X1 (swapped d/s) merge into m=2; X2 (different w) and X3 (has par=) stay separate.
    assert len(body) == 3
    merged = body[0]
    assert " m=2" in merged and "w=0.47u l=0.6u" in merged
    # Canonical order has d=VSS < s=Z: X0 swapped (ad=0.1p, as=0.2p), X1 unswapped (ad=0.3p, as=0.4p)
    # -> average ad = 0.2p (2e-13), average as = 0.3p (3e-13).
    kv = dict(tok.split("=", 1) for tok in merged.split()[6:])
    assert math.isclose(float(kv["ad"]), 2.0e-13, rel_tol=1e-5)
    assert math.isclose(float(kv["as"]), 3.0e-13, rel_tol=1e-5)
    assert math.isclose(float(kv["pd"]), 1.0e-6, rel_tol=1e-5)
    assert math.isclose(float(kv["ps"]), 1.3e-6, rel_tol=1e-5)
    assert "par=2" in body[2]


def test_normalize_magic_pex_spice_implicit_vss_and_fail_closed():
    """Verify passive macros allow implicit VSUBS->VSS substrate pin while signal mismatches fail."""
    passive_raw = "\n".join(
        [
            ".subckt r2r_ladder_8bit in[0] out term",
            "X0 in[0] out VSUBS ppolyf_u_1k_6p0 r_width=1u r_length=20u",
            ".ends",
            "",
        ]
    )
    norm, n_res, _, _ = analog.normalize_magic_pex_spice(
        passive_raw, "r2r_ladder_8bit", ["term", "in[0]", "out", "VSS"]
    )
    assert ".subckt r2r_ladder_8bit term in[0] out VSS" in norm
    assert n_res == 1

    with pytest.raises(ValueError, match="Magic PEX pin mismatch"):
        analog.normalize_magic_pex_spice(
            passive_raw, "r2r_ladder_8bit", ["term", "in[0]", "in[1]", "out", "VSS"]
        )
