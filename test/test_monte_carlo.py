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

SRC_DIR = Path(__file__).resolve().parent.parent / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

import adc  # noqa: E402
import analog  # noqa: E402
import dac  # noqa: E402
import gf180  # noqa: E402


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
    assert math.isclose(summary.min_dnl_min, -1.10)
    assert math.isclose(summary.inl_max, 0.80)
    assert summary.dnl_p3sigma > summary.dnl_mean
    assert summary.offset_mv_std is not None and math.isclose(summary.offset_mv_std, 20.0)


def test_mc_defaults_to_local_mismatch():
    """Default DAC/ADC Monte Carlo sweeps run pure local mismatch (global PVT is covered separately)."""
    dac_param = inspect.signature(dac.simulate_dac_mc).parameters["include_global"]
    adc_param = inspect.signature(adc.simulate_adc_mc).parameters["include_global"]
    assert dac_param.default is False
    assert adc_param.default is False
