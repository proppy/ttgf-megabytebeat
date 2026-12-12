# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for shared bytebeat LUT reference models (`bytebeat/formulas.py`)."""

from __future__ import annotations

from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from bytebeat.formulas import (  # noqa: E402
    ATUNE_MASK_LUT,
    DEFAULT_PARAMS_24,
    FRACTAL_M0_LUT,
    FRACTAL_M1_LUT,
    THE42_MASK_LUT,
    TRACK_NAMES_24,
    atunetoshare,
    eval_tracks,
    eval_tracks_24,
    fractaltrees,
    sierpinskiharmony,
    the42melody,
    unpack_params,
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


def test_canonical_lut_parity():
    """Verify exact 2011 canonical formulas and pure-formula parity in LUT-quantized mode."""
    for t in (0, 1, 7, 42, 255, 256, 513, 2048, 12345, 0x12345678):
        # Canonical 2011 formulas in LUT mode:
        assert eval_tracks(t, 0xA, 0x2, 0xA, 0x0)[0] == (t * (42 & (t >> 10))) & 0xFF
        assert eval_tracks(t, 0xF, 0x0, 0xA, 0x0)[1] == (t | (t % 255) | (t % 257)) & 0xFF
        assert eval_tracks(t, 9, 13, 0x0, 0x0)[3] == (t * ((t >> 9) | (t >> 13)) & 16) & 0xFF
        assert eval_tracks(t, 9, 13, 0xA, 0x0)[3] == (t * ((t >> 9) | (t >> 13)) & 123) & 0xFF

        # Zero-divisor guard in pure fractaltrees:
        assert fractaltrees(t, 0, 257) == (t | (t % 257)) & 0xFF
        assert fractaltrees(t, 255, 0) == (t | (t % 255)) & 0xFF

        # Pure formulas match eval_tracks:
        assert eval_tracks(t, 5, 1, 3, 2) == [
            the42melody(t, THE42_MASK_LUT[5], 3),
            fractaltrees(t, FRACTAL_M0_LUT[5], FRACTAL_M1_LUT[3]),
            untitleddroid(t, 5, 1, 3, 2),
            atunetoshare(t, 5, 1, ATUNE_MASK_LUT[3]),
            sierpinskiharmony(t, 5, 1, 3, 2),
        ]


def test_ci_ams_and_cosim_invariants():
    """Guard CI-only AMS invariants: `stuff/top_cocotb_extams.py::cocotb_dac_ams_pvt` 127/128 carry & `test_ishikai_ngspice` >3.5 V step."""
    # 1. stuff/top_cocotb_extams.py::cocotb_dac_ams_pvt: frames 124:132 for tracks 2 & 4 with ADC [5, 1, 3, 0]
    #    must include both 127 and 128 to exercise the R-2R MSB carry transition.
    seen_codes: set[int] = set()
    for t in range(124, 132):
        seen_codes.add(untitleddroid(t, 5, 1, 3, 0))
        seen_codes.add(sierpinskiharmony(t, 5, 1, 3, 0))
    assert 127 in seen_codes and 128 in seen_codes, f"Missing 127/128 carry: {sorted(seen_codes)}"

    # 2. test_ishikai_ngspice::test_eurorack_cable_settling_and_no_overshoot: within the first 14 samples
    #    (init params 0x0a2a for t=0..3, then [5, 1, 2, 0] for t=4..13), at least one of the 5
    #    tracks must produce a single-sample voltage step > 3.5 V on the 5 V Eurorack divider.
    euro_gain = 100_000.0 / (20_700.0 + 1_000.0 + 100_000.0)
    full_scale_v = 4.9803 * euro_gain
    prev = [0] * 5
    best_step_v = 0.0
    for t in range(14):
        params = (10, 2, 10, 0) if t < 4 else (5, 1, 2, 0)
        cur = eval_tracks(t, *params)
        for c0, c1 in zip(prev, cur, strict=True):
            best_step_v = max(best_step_v, abs(c1 - c0) / 255.0 * full_scale_v)
        prev = cur
    assert best_step_v > 3.5, (
        f"Expected Eurorack step > 3.5 V in first 14 samples, got {best_step_v:.2f} V"
    )


def test_eval_tracks_24_prefix_parity():
    """Tracks 0..4 of `eval_tracks_24` match 5-track `eval_tracks` bit-exact."""
    assert len(TRACK_NAMES_24) == 24
    assert len(DEFAULT_PARAMS_24) == 24
    for t in (0, 1, 255, 2048, 16384, 65535, 0x12345678, 0xFFFFFFFF):
        for packed in (0x0A2A, 0x0A0F, 0x0000, 0xFFFF, 0x73C9):
            params = unpack_params(packed)
            s24 = eval_tracks_24(t, *params)
            assert len(s24) == 24
            assert s24[:5] == eval_tracks(t, *params)


def test_all_24_tracks_canonical_values():
    """Verify all 24 tracks match canonical 32-bit C/JS formulas at `DEFAULT_PARAMS_24`."""
    for t in (0, 1, 255, 1024, 4096, 16384, 65535, 524288, 2100000, 0xFFFFFFFF):
        nt = (~t) & 0xFFFFFFFF
        neg_t = (-t) & 0xFFFFFFFF
        expected = [
            (t * (42 & (t >> 10))) & 0xFF,
            (t | (t % 255) | (t % 257)) & 0xFF,
            ((t >> 5) if ((t >> 6) & 1) else (neg_t >> 4)) & 0xFF,
            (t * ((t >> 9) | (t >> 13)) & 16) & 0xFF,
            (((t * 5) & (t >> 7)) | ((t * 3) & (t >> 10))) & 0xFF,
            (t * (((t >> 12) | (t >> 8)) & (63 & (t >> 4)))) & 0xFF,
            (((t * ((t >> 8) | (t >> 9))) & 46 & (t >> 8)) ^ ((t & (t >> 13)) | (t >> 6))) & 0xFF,
            (
                ((t * ((3 + (1 ^ ((t >> 10) & 5))) * (5 + (3 & (t >> 14))))) & 0xFFFFFFFF)
                >> ((t >> 8) & 3)
            )
            & 0xFF,
            ((t * ((0xCA98CA98 >> ((t >> 9) & 30)) & 15)) | (t >> 8)) & 0xFF,
            (
                ((((t * (t ^ (t % 255))) & 0xFFFFFFFF) | (t >> 4)) >> 1)
                if (t & 4096)
                else ((t >> 3) | (((t << 2) & 0xFFFFFFFF) if (t & 8192) else t))
            )
            & 0xFF,
            ((((t >> 7) | t | (t >> 6)) * 10) + (4 * ((t & (t >> 13)) | (t >> 6)))) & 0xFF,
            (
                ((((t * (4 | (7 & (t >> 13)))) & 0xFFFFFFFF) >> ((nt >> 11) & 1)) & 128)
                + ((t * ((t >> 11) & (t >> 13)) * ((nt >> 9) & 3)) & 127)
            )
            & 0xFF,
            (
                (((t << 1) & 0xFFFFFFFF) ^ ((((t << 1) + (t >> 7)) & 0xFFFFFFFF) & (t >> 12)))
                | (t >> ((4 - (1 ^ (7 & (t >> 19)))) & 31))
                | (t >> 7)
            )
            & 0xFF,
            (
                (
                    (
                        (
                            t
                            * (
                                ((7 if (t & 65535) < 59392 else (t & 7)) if (t & 4096) else 16)
                                + (1 & (t >> 14))
                            )
                        )
                        & 0xFFFFFFFF
                    )
                    >> (3 & (neg_t >> (2 if (t & 2048) else 10)))
                )
                | (t >> ((10 if (t & 4096) else 3) if (t & 16384) else 2))
            )
            & 0xFF,
            (
                (
                    ((t * (6 if (t & 16384) else 5) * (4 - (1 & (t >> 8)))) & 0xFFFFFFFF)
                    >> (3 & (t >> (2 if (t & 4096) else 9)))
                )
                | (t >> (3 if (t & 4096) else 4))
            )
            & 0xFF,
            (((t >> 9) & ((2 * t) & 0xFFFFFFFF) & ((10 * t) & 0xFFFFFFFF)) | ((t >> 5) & (6 * t)))
            & 0xFF,
            # Bonus + DMM (Tracks 16..23)
            ((((t * 9) & (t >> 4)) | ((t * 5) & (t >> 7)) | ((t * 3) & (t >> 10))) - 1) & 0xFF,
            (t * (((t >> 11) & (t >> 8)) & (123 & (t >> 3)))) & 0xFF,
            (((t - ((t >> 4) & (t >> 8))) & (t >> 12)) - 1) & 0xFF,
            (
                (
                    ((t * (7 if (t & 16384) else 5) * (5 - (3 & (t >> 8)))) & 0xFFFFFFFF)
                    >> (3 & (neg_t >> (2 if (t & 4096) else 16)))
                )
                | (t >> (4 if ((t & 16384) and not (t & 4096)) else 3))
            )
            & 0xFF,
            (((t * ((t >> 5) | (t >> 8))) & 0xFFFFFFFF) >> ((t >> 16) & 7)) & 0xFF,
            (t * (((t >> 9) | (t >> 13)) & 25 & (t >> 6))) & 0xFF,
            t & 0xFF,
            (t >> 8) & 0xFF,
        ]
        for idx in range(24):
            got = eval_tracks_24(t, *unpack_params(DEFAULT_PARAMS_24[idx]))[idx]
            assert got == expected[idx], (
                f"Track {idx} ({TRACK_NAMES_24[idx]}) mismatch at t={t}: "
                f"got 0x{got:02x}, expected 0x{expected[idx]:02x}"
            )


def test_all_24_tracks_nontrivial_dynamics_and_knob_sensitivity():
    """All 24 tracks produce non-trivial dynamics; musical Tracks 5..21 respond to all 4 knobs."""
    # Include Phrase A/B (t < 32768), mid-phrase (3*2^16 for `tejeez_1st`), and long-phrase (2^19 for `crowd`).
    window = (
        list(range(0, 32768, 17))
        + list(range(196608, 262144, 257))
        + list(range(524288, 540672, 37))
    )
    for idx in range(24):
        base_params = unpack_params(DEFAULT_PARAMS_24[idx])
        base_wave = [eval_tracks_24(t, *base_params)[idx] for t in window]
        assert len(set(base_wave)) >= 2, f"Track {idx} ({TRACK_NAMES_24[idx]}) is constant"
        assert max(base_wave) - min(base_wave) >= 16, (
            f"Track {idx} ({TRACK_NAMES_24[idx]}) dynamic range too small"
        )
        if 5 <= idx <= 21:
            for knob in range(4):
                alt = list(base_params)
                alt[knob] = (alt[knob] ^ 3) & 0xF
                alt_wave = [eval_tracks_24(t, *alt)[idx] for t in window]
                assert alt_wave != base_wave, (
                    f"Track {idx} ({TRACK_NAMES_24[idx]}) insensitive to knob {knob}"
                )
        elif idx == 22:
            # dmm_ramp responds to knob a (bit shift selector).
            alt_wave = [eval_tracks_24(t, 4, 0, 0, 0)[idx] for t in window]
            assert alt_wave != base_wave, "Track 22 (dmm_ramp) insensitive to knob a"


def test_eval_tracks_24_adc8b_orthogonal_modes():
    """Verify orthogonal `adc_mode[1:0]`: `00` 4b synth, `01` 8b synth (8 full-8b tracks), `10`/`11` mirrored loopback."""
    from bytebeat.formulas import eval_tracks_24_adc8b

    t = 0x123456
    p4 = (10, 2, 10, 5)
    p8 = (0x2A, 0x37, 0xA0, 0x81)

    # 00: 4-bit synth ignores p8 completely.
    assert eval_tracks_24_adc8b(t, 0b00, p4, p8) == eval_tracks_24(t, *p4)
    assert eval_tracks_24_adc8b(t, 0b00, p4, (0, 0, 0, 0)) == eval_tracks_24(t, *p4)

    # 01: 8-bit synth ignores p4; full 8-bit resolution on T0, T1, T3, T5, T6, T8, T17, T21,
    # targeted top 4 bits (p >> 4, 0..15) on shifts of the 13 affected overflow/silenced tracks (M-13),
    # and top 5 bits (p >> 3, 0..31) on unaffected tracks & non-shift multipliers.
    m01 = eval_tracks_24_adc8b(t, 0b01, (0, 0, 0, 0), p8)
    assert m01 == eval_tracks_24_adc8b(t, 0b01, (15, 15, 15, 15), p8)
    hi_base = eval_tracks_24(t, *(x >> 3 for x in p8))
    for idx in (2, 7, 10, 11, 13, 14, 16, 23):
        assert m01[idx] == hi_base[idx], f"Track {idx} should match top-5-bit u5 eval"
    # Verify targeted u4 shift clamp on DmmRamp (T22): p0=20<<3=160 -> p0>>4=10 (NOT 20).
    assert (
        eval_tracks_24_adc8b(0x12345678, 0b01, p4, (20 << 3, 0, 0, 0))[22]
        == (0x12345678 >> 10) & 0xFF
    )
    # T1 m0=0 divide-by-zero safety & boundary codes 0..255.
    for code in (0, 1, 127, 128, 254, 255):
        out = eval_tracks_24_adc8b(t, 0b01, p4, (code, code, code, code))
        assert all(0 <= v <= 255 for v in out)

    # 10: 4-bit mirrored loopback across all 8 Side A DACs.
    assert eval_tracks_24_adc8b(t, 0b10, p4, p8) == [0xA0, 0x20, 0xA0, 0x50] * 2 + [0] * 16

    # 11: 8-bit mirrored loopback across all 8 Side A DACs.
    assert eval_tracks_24_adc8b(t, 0b11, p4, p8) == list(p8) * 2 + [0] * 16


def test_m13_targeted_8b_shift_clamp_zero_silence_and_u5_retention():
    """Verify M-13: all 24 tracks are non-silent at p=255 over t in 0..65535 and unaffected u5 tracks retain 16..31 range."""
    from bytebeat.formulas import eval_tracks_24_adc8b

    # 1a. At p=135 (previous u5=16 upper-half cliff where 10/24 tracks went silent) and at
    #     max u4=15 shift with odd multiplier p=(255, 247, 255, 247): ZERO tracks stuck in 0..65535.
    for knobs in ((135, 135, 135, 135), (255, 247, 255, 247)):
        seen: list[set[int]] = [set() for _ in range(24)]
        for t in (*range(0, 65536, 17), 0, 1, 32768, 32769, 65535):
            out = eval_tracks_24_adc8b(t, 0b01, (0, 0, 0, 0), knobs)
            for idx, val in enumerate(out):
                seen[idx].add(val)
        silent = [(i, TRACK_NAMES_24[i], sorted(seen[i])) for i in range(24) if len(seen[i]) < 2]
        assert not silent, f"M-13 regression at p={knobs} over 0..65535: {silent}"

    # 1b. At full-scale p=255: 23/24 tracks are live in 0..65535 and all 24/24 are live including
    #     t=0x100001 (T15 has b+1=32 clearing bits 0..4, identical to 4b b=15 -> b+1=16).
    seen_max: list[set[int]] = [set() for _ in range(24)]
    for t in (*range(0, 65536, 17), 0, 1, 32768, 65535, 0x100001):
        out = eval_tracks_24_adc8b(t, 0b01, (0, 0, 0, 0), (255, 255, 255, 255))
        for idx, val in enumerate(out):
            seen_max[idx].add(val)
    silent_max = [
        (i, TRACK_NAMES_24[i], sorted(seen_max[i])) for i in range(24) if len(seen_max[i]) < 2
    ]
    assert not silent_max, f"M-13 regression: tracks permanently stuck at p=255: {silent_max}"

    # 2. Verify unaffected u5 tracks (T6, T7, T10, T11, T13, T14, T16) AND non-shift multipliers
    #    on clamped tracks (T4, T15, T18, T19) still respond distinctly to u5 in 16..31 vs 0..15.
    #    Specifically compare u5=20 (p=160, u4=10) vs u5=21 (p=168, u4=10): identical u4 nibble!
    p_u5_20 = (160, 160, 160, 160)  # >>3 == 20, >>4 == 10
    p_u5_21 = (168, 168, 168, 168)  # >>3 == 21, >>4 == 10
    probe_ts = (
        list(range(0, 32768, 31))
        + list(range(32768, 65536, 97))
        + [(1 << 20) + 7, (1 << 21) + 7, (1 << 22) + 13]
    )
    for idx in (4, 6, 7, 10, 11, 13, 14, 15, 16, 18, 19):
        w20 = [eval_tracks_24_adc8b(t, 0b01, (0, 0, 0, 0), p_u5_20)[idx] for t in probe_ts]
        w21 = [eval_tracks_24_adc8b(t, 0b01, (0, 0, 0, 0), p_u5_21)[idx] for t in probe_ts]
        assert w20 != w21, (
            f"Track {idx} ({TRACK_NAMES_24[idx]}) lost u5 (16..31) sensitivity between p=160 and p=168"
        )

    # 3. Verify smooth monotonic linear u4 shift mapping (0..15) with zero wrap/plateau on T22 (DmmRamp).
    t_probe = 0x80000001
    for nibble in range(16):
        lo_p = nibble << 4
        hi_p = lo_p | 0xF
        exp = (t_probe >> nibble) & 0xFF
        assert eval_tracks_24_adc8b(t_probe, 0b01, (0, 0, 0, 0), (lo_p, 0, 0, 0))[22] == exp
        assert eval_tracks_24_adc8b(t_probe, 0b01, (0, 0, 0, 0), (hi_p, 0, 0, 0))[22] == exp


def test_grain_size_table_and_advance_grain_golden():
    """Verify grain table invariants, saturating up/down/both reset, looping, and contiguous stepping."""
    from bytebeat.formulas import (
        GRAIN_LENS,
        GRAIN_SEL_DEFAULT,
        advance_grain,
        grain_len,
        update_grain_sel,
    )

    assert GRAIN_SEL_DEFAULT == 3
    assert GRAIN_LENS == (64, 96, 192, 256, 384, 768, 1280, 1792)
    assert grain_len(GRAIN_SEL_DEFAULT) == 256
    assert all(length % 32 == 0 for length in GRAIN_LENS)
    assert all(GRAIN_LENS[i] < GRAIN_LENS[i + 1] for i in range(7))

    # Saturating UP (3 -> 7 -> 7) and DOWN (7 -> 0 -> 0), plus both-high reset to 3.
    sel = GRAIN_SEL_DEFAULT
    for expected in (4, 5, 6, 7, 7):
        sel = update_grain_sel(sel, grain_up_rising=True)
        assert sel == expected
    for expected in (6, 5, 4, 3, 2, 1, 0, 0):
        sel = update_grain_sel(sel, grain_down_rising=True)
        assert sel == expected
    for start in range(8):
        assert update_grain_sel(start, grain_both_high=True) == GRAIN_SEL_DEFAULT
        assert (
            update_grain_sel(start, grain_up_rising=True, grain_down_rising=True)
            == GRAIN_SEL_DEFAULT
        )

    # Full loop wrap and contiguous slice step for all 8 grain lengths.
    for sel_i, length in enumerate(GRAIN_LENS):
        base, off, sel = 512, 0, sel_i
        for i in range(length + 3):
            assert base == 512 and off == i % length and sel == sel_i
            base, off, sel = advance_grain(
                base, off, sel, sample_tick=True, step_rising=False, step_mode=True, t_rst=False
            )
        base, off, sel = advance_grain(
            base, off, sel, sample_tick=False, step_rising=True, step_mode=True, t_rst=False
        )
        assert (base, off, sel) == (512 + length, 0, sel_i)

    # Shrinking grain size below current grain_off wraps grain_off immediately to 0.
    assert advance_grain(
        1024,
        200,
        3,
        sample_tick=False,
        step_rising=False,
        step_mode=True,
        t_rst=False,
        grain_down_rising=True,
    ) == (1024, 0, 2)

    # t_rst clears (grain_base, grain_off) to (0, 0) while preserving grain_sel.
    assert advance_grain(
        4096,
        50,
        6,
        sample_tick=True,
        step_rising=True,
        step_mode=True,
        t_rst=True,
    ) == (0, 0, 6)
