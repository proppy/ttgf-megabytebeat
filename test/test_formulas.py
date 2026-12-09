# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for shared bytebeat LUT reference models (`test/formulas.py`)."""

from __future__ import annotations

from pathlib import Path
import sys

TEST_DIR = Path(__file__).resolve().parent
if str(TEST_DIR) not in sys.path:
    sys.path.insert(0, str(TEST_DIR))

from formulas import (  # noqa: E402
    ATUNE_MASK_LUT,
    FRACTAL_M0_LUT,
    FRACTAL_M1_LUT,
    THE42_MASK_LUT,
    atunetoshare,
    eval_tracks,
    fractaltrees,
    sierpinskiharmony,
    the42melody,
    untitleddroid,
)


def test_lut_structural_invariants():
    """Verify length, strict ordering, width bounds, and canonical musical entries."""
    for name, lut, max_val in (
        ("THE42_MASK_LUT", THE42_MASK_LUT, 255),
        ("FRACTAL_M0_LUT", FRACTAL_M0_LUT, 255),
        ("FRACTAL_M1_LUT", FRACTAL_M1_LUT, 511),
        ("ATUNE_MASK_LUT", ATUNE_MASK_LUT, 255),
    ):
        assert len(lut) == 16, f"{name} must have 16 entries"
        assert all(lut[i] < lut[i + 1] for i in range(15)), f"{name} must be strictly ascending"
        assert all(1 <= v <= max_val for v in lut), f"{name} out of [1, {max_val}]"

    # Documented canonical constants at expected indices.
    assert THE42_MASK_LUT[10] == 42
    assert THE42_MASK_LUT[14] == 123
    assert THE42_MASK_LUT[15] == 255
    assert FRACTAL_M0_LUT[15] == 255
    assert FRACTAL_M1_LUT[10] == 257
    assert ATUNE_MASK_LUT[0] == 16
    assert ATUNE_MASK_LUT[10] == 123
    assert ATUNE_MASK_LUT[15] == 255

    # Per-table musical invariants.
    assert all((v & 0x3F).bit_count() >= 2 for v in THE42_MASK_LUT)
    for lut in (FRACTAL_M0_LUT, FRACTAL_M1_LUT):
        assert all((v & 1) == 1 for v in lut), "fractaltrees moduli must all be odd"
        assert all((v & (v - 1)) != 0 for v in lut), "fractaltrees moduli must never be powers of 2"
    assert all(v >= 16 for v in ATUNE_MASK_LUT)
    assert all(v >= 128 for v in ATUNE_MASK_LUT[12:])


def test_lut_zero_dead_zones():
    """Every 4-bit LUT index produces active, non-trivial output across all 3 LUT-backed tracks."""
    # the42melody: all 16 masks at shift=10 and all 16 shifts at mask=42 (even with d=15!).
    for idx in range(16):
        mask_samples = [eval_tracks(t, idx, 0, 10, 15)[0] for t in range(0, 8192, 7)]
        assert max(mask_samples) - min(mask_samples) >= 128, (
            f"the42melody dead zone at a={idx} (mask={THE42_MASK_LUT[idx]})"
        )
        # Ensure shift window reaches the first active beat of 42 (lowest set bit = 2) for idx=0..15.
        t_start = 2 << idx
        shift_samples = [eval_tracks(t_start + k * 5, 10, 0, idx, 15)[0] for k in range(256)]
        assert max(shift_samples) - min(shift_samples) >= 128, (
            f"the42melody dead zone at c={idx} (shift={idx})"
        )

    # fractaltrees: zero-safe at t=0 and non-trivial remainder for every m0 and m1 entry.
    for a in range(16):
        assert eval_tracks(0, a, 0, 10, 0)[1] == 0
        # At t=256 (low byte 0), r0 = 256 % m0 != 0 because m0 is odd <= 255.
        assert eval_tracks(256, a, 0, 10, 0)[1] != 0
        # Modifiers b and d are ignored in LUT mode.
        assert eval_tracks(2048, a, 0, 10, 0)[1] == eval_tracks(2048, a, 15, 10, 15)[1]
    for c in range(16):
        assert eval_tracks(0, 15, 0, c, 0)[1] == 0
        # At t=512, (512 % m1) & 0xFF != 0 because m1 is odd <= 511.
        assert (512 % FRACTAL_M1_LUT[c]) & 0xFF != 0
        assert eval_tracks(512, 15, 0, c, 0)[1] != 0

    # atunetoshare: every mask index c=0..15 produces non-zero dynamic output at canonical (a=9, b=13).
    for c in range(16):
        samples = [eval_tracks(t, 9, 13, c, 0)[3] for t in range(512, 4096)]
        assert max(samples) > 0, f"atunetoshare silent at c={c} (mask={ATUNE_MASK_LUT[c]})"
        assert max(samples) == ATUNE_MASK_LUT[c]
        assert eval_tracks(2048, 9, 13, c, 0)[3] == eval_tracks(2048, 9, 13, c, 15)[3]


def test_canonical_lut_and_raw_mode_parity():
    """Verify exact 2011 canonical formulas in LUT mode and legacy {b,a}/{d,c} parity in raw mode."""
    for t in (0, 1, 7, 42, 255, 256, 513, 2048, 12345, 0x12345678):
        # Canonical 2011 formulas in LUT mode:
        assert eval_tracks(t, 0xA, 0x2, 0xA, 0x0)[0] == (t * (42 & (t >> 10))) & 0xFF
        assert eval_tracks(t, 0xF, 0x0, 0xA, 0x0)[1] == (t | (t % 255) | (t % 257)) & 0xFF
        assert eval_tracks(t, 9, 13, 0x0, 0x0)[3] == (t * ((t >> 9) | (t >> 13)) & 16) & 0xFF
        assert eval_tracks(t, 9, 13, 0xA, 0x0)[3] == (t * ((t >> 9) | (t >> 13)) & 123) & 0xFF

        # Legacy raw mode parity:
        assert eval_tracks(t, 0xA, 0x2, 0xA, 0x0, raw_mode=True)[0] == (t * (42 & (t >> 10))) & 0xFF
        assert eval_tracks(t, 0xA, 0x2, 0x4, 0x2, raw_mode=True)[0] == 0  # d >= 2 -> shift >= 32
        assert (
            eval_tracks(t, 0x0, 0x0, 0x5, 0x1, raw_mode=True)[1] == (t | (t % 1) | (t % 23)) & 0xFF
        )
        assert (
            eval_tracks(t, 0xF, 0xF, 0xF, 0xF, raw_mode=True)[1]
            == (t | (t % 255) | (t % 257)) & 0xFF
        )
        assert eval_tracks(t, 9, 13, 0x0, 0x0, raw_mode=True)[3] == 0
        assert (
            eval_tracks(t, 9, 13, 0x0, 0x1, raw_mode=True)[3]
            == (t * ((t >> 9) | (t >> 13)) & 16) & 0xFF
        )

        # Pure formulas match eval_tracks in both modes:
        assert eval_tracks(t, 5, 1, 3, 2, raw_mode=False) == [
            the42melody(t, THE42_MASK_LUT[5], 3),
            fractaltrees(t, FRACTAL_M0_LUT[5], FRACTAL_M1_LUT[3]),
            untitleddroid(t, 5, 1, 3, 2),
            atunetoshare(t, 5, 1, ATUNE_MASK_LUT[3]),
            sierpinskiharmony(t, 5, 1, 3, 2),
        ]
        assert eval_tracks(t, 5, 1, 3, 2, raw_mode=True) == [
            the42melody(t, 0x15, 0x23),
            fractaltrees(t, 0x15, 0x25),
            untitleddroid(t, 5, 1, 3, 2),
            atunetoshare(t, 5, 1, 0x23),
            sierpinskiharmony(t, 5, 1, 3, 2),
        ]


def test_ci_ams_and_cosim_invariants():
    """Guard CI-only AMS invariants: test_dac_ams_pvt 127/128 carry & test_cosim >3.5 V step."""
    # 1. test_dac_ams_pvt: frames 124:132 for dac_sels=(2, 4) with ADC [5, 1, 3, 0] must include
    #    both 127 and 128 to exercise the R-2R MSB carry transition.
    seen_codes: set[int] = set()
    for t in range(124, 132):
        seen_codes.add(untitleddroid(t, 5, 1, 3, 0))
        seen_codes.add(sierpinskiharmony(t, 5, 1, 3, 0))
    assert 127 in seen_codes and 128 in seen_codes, f"Missing 127/128 carry: {sorted(seen_codes)}"

    # 2. test_cosim::test_eurorack_cable_settling_and_no_overshoot: within the first 14 samples
    #    (init params 0x0a2a for t=0..3, then [5, 1, 2, 0] for t=4..13), at least one of the 5
    #    tracks must produce a single-sample voltage step > 3.5 V on the 5 V Eurorack divider.
    euro_gain = 100_000.0 / (20_700.0 + 1_000.0 + 100_000.0)
    full_scale_v = 4.9803 * euro_gain
    prev = [0] * 5
    best_step_v = 0.0
    for t in range(14):
        params = (10, 2, 10, 0) if t < 4 else (5, 1, 2, 0)
        cur = eval_tracks(t, *params, raw_mode=False)
        for c0, c1 in zip(prev, cur, strict=True):
            best_step_v = max(best_step_v, abs(c1 - c0) / 255.0 * full_scale_v)
        prev = cur
    assert best_step_v > 3.5, (
        f"Expected Eurorack step > 3.5 V in first 14 samples, got {best_step_v:.2f} V"
    )
