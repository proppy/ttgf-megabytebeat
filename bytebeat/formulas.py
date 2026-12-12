# Copyright 2025-2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared Python reference models for the 5-track and 24-track bytebeat formulas in `bytebeat/bytebeat.x`.

Imported by the converged cocotb/AMS suites (`stuff/top_cocotb.py`, `stuff/top_cocotb_extams.py`,
`ttgf/test_ttgf_cocotb*.py`, `ishikai/test_ishikai_cocotb*.py`) and ISHI-KAI `d_cosim` tests
(`ishikai/test_ishikai_ngspice.py`) so RTL, GL, AMS, and Eurorack co-sim never drift.
"""

from __future__ import annotations

THE42_MASK_LUT: tuple[int, ...] = (
    14,
    18,
    21,
    23,
    26,
    29,
    30,
    35,
    37,
    39,
    42,
    46,
    54,
    63,
    123,
    255,
)
FRACTAL_M0_LUT: tuple[int, ...] = (
    3,
    5,
    7,
    15,
    31,
    63,
    85,
    113,
    127,
    171,
    191,
    223,
    241,
    251,
    253,
    255,
)
FRACTAL_M1_LUT: tuple[int, ...] = (
    9,
    17,
    33,
    65,
    97,
    129,
    161,
    193,
    225,
    251,
    257,
    259,
    271,
    319,
    385,
    511,
)
ATUNE_MASK_LUT: tuple[int, ...] = (
    16,
    24,
    32,
    46,
    55,
    63,
    64,
    85,
    96,
    111,
    123,
    127,
    160,
    192,
    219,
    255,
)


def the42melody(t: int, mask: int, shift: int) -> int:
    t &= 0xFFFFFFFF
    return (t * (mask & (t >> shift))) & 0xFF


def fractaltrees(t: int, m0: int, m1: int) -> int:
    t &= 0xFFFFFFFF
    # Guard against modulo-by-zero when callers pass raw 0 (maps to mod 1 -> remainder 0).
    m0_nz = 1 if m0 == 0 else m0
    m1_nz = 1 if m1 == 0 else m1
    return (t | (t % m0_nz) | (t % m1_nz)) & 0xFF


def untitleddroid(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    cond = (t >> a) & b
    s = (t >> c) if cond != 0 else (((~t + 1) & 0xFFFFFFFF) >> d)
    return s & 0xFF


def atunetoshare(t: int, a: int, b: int, mask: int) -> int:
    t &= 0xFFFFFFFF
    return (t * ((t >> a) | (t >> b)) & mask) & 0xFF


def sierpinskiharmony(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    return (((t * a) & (t >> b)) | ((t * c) & (t >> d))) & 0xFF


def eval_tracks(t: int, a: int, b: int, c: int, d: int) -> list[int]:
    return [
        the42melody(t, THE42_MASK_LUT[a & 0xF], c),
        fractaltrees(t, FRACTAL_M0_LUT[a & 0xF], FRACTAL_M1_LUT[c & 0xF]),
        untitleddroid(t, a, b, c, d),
        atunetoshare(t, a, b, ATUNE_MASK_LUT[c & 0xF]),
        sierpinskiharmony(t, a, b, c, d),
    ]


def viznut_orig(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    m = (d << 2) | 3
    return (t * (((t >> a) | (t >> b)) & (m & (t >> c)))) & 0xFF


def lost_in_space(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    m = (d << 2) | 2
    return (((t * ((t >> a) | (t >> b))) & m & (t >> a)) ^ ((t & (t >> c)) | (t >> 6))) & 0xFF


def viznut_melody(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    m0 = (a + 1) + (1 ^ ((t >> b) & 5))
    m1 = (c + 1) + (3 & (t >> d))
    return (((t * (m0 * m1)) & 0xFFFFFFFF) >> ((t >> 8) & 3)) & 0xFF


def rrrola_ca98(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    pat16 = (d << 12) | (c << 8) | (b << 4) | a
    pat32 = (pat16 << 16) | pat16
    sh = (t >> 9) & 30
    return ((t * ((pat32 >> sh) & 15)) | (t >> 8)) & 0xFF


def street_surfer(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    gate0 = ((t >> (b + 4)) & 1) != 0
    gate1 = ((t >> (b + 5)) & 1) != 0
    if gate0:
        return ((((t * (t ^ (t % 255))) & 0xFFFFFFFF) | (t >> a)) >> 1) & 0xFF
    lo = ((t << (d & 3)) & 0xFFFFFFFF) if gate1 else t
    return ((t >> c) | lo) & 0xFF


def viznut_xpansive_varjo(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    return ((((t >> a) | t | (t >> b)) * (d + 1)) + (((t & (t >> c)) | (t >> b)) << 2)) & 0xFF


def stimmer_melody(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    ta = t >> a
    tb = t >> b
    nt = (~t) & 0xFFFFFFFF
    dm = 1 if d == 0 else d
    v0 = (((t * (4 | (7 & ta))) & 0xFFFFFFFF) >> ((nt >> b) & 1)) & 128
    v1 = (t * (tb & ta) * ((nt >> c) & dm)) & 127
    return (v0 + v1) & 0xFF


def crowd(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    ta = t >> a
    t1 = (t << 1) & 0xFFFFFFFF
    sh = (c - (1 ^ (7 & (t >> (d + 8))))) & 31
    return ((t1 ^ (((t1 + ta) & 0xFFFFFFFF) & (t >> b))) | (t >> sh) | ta) & 0xFF


def neurofunk(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    neg_t = (-t) & 0xFFFFFFFF
    if (t & 4096) != 0:
        base = (a + 1) if (t & 65535) < 59392 else (t & 7)
    else:
        base = b + 1
    mult = base + (1 & (t >> 14))
    sh0 = 3 & (neg_t >> (2 if (t & 2048) != 0 else c))
    if (t & 16384) != 0:
        sh1 = c if (t & 4096) != 0 else (d & 7)
    else:
        sh1 = 2
    return ((((t * mult) & 0xFFFFFFFF) >> sh0) | (t >> sh1)) & 0xFF


def aliens_encounter_drums(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    p = (a + 1) if (t & 16384) != 0 else (b + 1)
    env = 4 - (1 & (t >> c))
    sh = 3 & (t >> (2 if (t & 4096) != 0 else d))
    dr = t >> (3 if (t & 4096) != 0 else 4)
    return ((((t * p * env) & 0xFFFFFFFF) >> sh) | dr) & 0xFF


def child_swings(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    v0 = (t >> a) & ((t << 1) & 0xFFFFFFFF) & ((t * (b + 1)) & 0xFFFFFFFF)
    v1 = (t >> c) & ((t * (d + 1)) & 0xFFFFFFFF)
    return (v0 | v1) & 0xFF


def stephth_drums(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    v0 = ((t * (a + 1)) & (t >> 4)) & 0xFF
    v1 = ((t * (b + 1)) & (t >> 7)) & 0xFF
    v2 = ((t * (c + 1)) & (t >> d)) & 0xFF
    return ((v0 | v1 | v2) - 1) & 0xFF


def tejeez_123(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    m = (d << 3) | 3
    return (t * (((t >> a) & (t >> b)) & (m & (t >> c)))) & 0xFF


def eight_bit_echo(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    return (((t - ((t >> a) & (t >> b))) & (t >> c)) - (d + 1)) & 0xFF


def hard_level(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    neg_t = (-t) & 0xFFFFFFFF
    p = (a + 1) if (t & 16384) != 0 else (b + 1)
    env = 5 - (3 & (t >> c))
    sh = 3 & (neg_t >> (2 if (t & 4096) != 0 else (d + 8)))
    dr = t >> (4 if ((t & 16384) != 0 and (t & 4096) == 0) else 3)
    return ((((t * p * env) & 0xFFFFFFFF) >> sh) | dr) & 0xFF


def tejeez_1st(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    sh = (t >> (d + 12)) & (c & 7)
    return (((t * ((t >> a) | (t >> b))) & 0xFFFFFFFF) >> sh) & 0xFF


def visy_1st(t: int, a: int, b: int, c: int, d: int) -> int:
    t &= 0xFFFFFFFF
    m = (d << 2) | 1
    return (t * (((t >> a) | (t >> b)) & m & (t >> c))) & 0xFF


def dmm_ramp(t: int, a: int) -> int:
    return ((t & 0xFFFFFFFF) >> a) & 0xFF


def dmm_staircase(t: int) -> int:
    return ((t & 0xFFFFFFFF) >> 8) & 0xFF


TRACK_NAMES_24: tuple[str, ...] = (
    "the42melody",
    "fractaltrees",
    "untitleddroid",
    "atunetoshare",
    "sierpinskiharmony",
    "viznut_orig",
    "lost_in_space",
    "viznut_melody",
    "rrrola_ca98",
    "street_surfer",
    "viznut_xpansive_varjo",
    "stimmer_melody",
    "crowd",
    "neurofunk",
    "aliens_encounter_drums",
    "child_swings",
    "stephth_drums",
    "tejeez_123",
    "eight_bit_echo",
    "hard_level",
    "tejeez_1st",
    "visy_1st",
    "dmm_ramp",
    "dmm_staircase",
)

# Canonical default parameter presets packed LSB-first as `{d, c, b, a}` (`u16`) matching `bytebeat/bytebeat.x`.
DEFAULT_PARAMS_24: tuple[int, ...] = (
    0x0A2A,  # 0:  the42melody            (a=10->42, b=2,  c=10, d=0)
    0x0A0F,  # 1:  fractaltrees           (a=15->255, b=0, c=10->257, d=0)
    0x4516,  # 2:  untitleddroid          (a=6,  b=1,  c=5,  d=4)
    0x00D9,  # 3:  atunetoshare           (a=9,  b=13, c=0->16, d=0)
    0xA375,  # 4:  sierpinskiharmony      (a=5,  b=7,  c=3,  d=10)
    0xF48C,  # 5:  viznut_orig            (a=12, b=8,  c=4,  d=15)
    0xBD98,  # 6:  lost_in_space          (a=8,  b=9,  c=13, d=11)
    0xE4A2,  # 7:  viznut_melody          (a=2,  b=10, c=4,  d=14)
    0xCA98,  # 8:  rrrola_ca98            (a=8,  b=9,  c=10, d=12)
    0x2384,  # 9:  street_surfer          (a=4,  b=8,  c=3,  d=2)
    0x9D67,  # 10: viznut_xpansive_varjo  (a=7,  b=6,  c=13, d=9)
    0x39BD,  # 11: stimmer_melody         (a=13, b=11, c=9,  d=3)
    0xB4C7,  # 12: crowd                  (a=7,  b=12, c=4,  d=11)
    0x3AF6,  # 13: neurofunk              (a=6,  b=15, c=10, d=3)
    0x9845,  # 14: aliens_encounter_drums (a=5,  b=4,  c=8,  d=9)
    0x5599,  # 15: child_swings           (a=9,  b=9,  c=5,  d=5)
    0xA248,  # 16: stephth_drums          (a=8,  b=4,  c=2,  d=10)
    0xF38B,  # 17: tejeez_123             (a=11, b=8,  c=3,  d=15)
    0x0C84,  # 18: eight_bit_echo         (a=4,  b=8,  c=12, d=0)
    0x8846,  # 19: hard_level             (a=6,  b=4,  c=8,  d=8)
    0x4785,  # 20: tejeez_1st             (a=5,  b=8,  c=7,  d=4)
    0x66D9,  # 21: visy_1st               (a=9,  b=13, c=6,  d=6)
    0x0000,  # 22: dmm_ramp               (a=0 -> t as u8; a=1..15 -> t >> a)
    0x0000,  # 23: dmm_staircase          (t[8+:u8] grain-stepped DMM DC staircase)
)


def unpack_params(packed: int) -> tuple[int, int, int, int]:
    return (packed & 0xF, (packed >> 4) & 0xF, (packed >> 8) & 0xF, (packed >> 12) & 0xF)


def eval_tracks_24(t: int, a: int, b: int, c: int, d: int) -> list[int]:
    return [
        *eval_tracks(t, a, b, c, d),
        viznut_orig(t, a, b, c, d),
        lost_in_space(t, a, b, c, d),
        viznut_melody(t, a, b, c, d),
        rrrola_ca98(t, a, b, c, d),
        street_surfer(t, a, b, c, d),
        viznut_xpansive_varjo(t, a, b, c, d),
        stimmer_melody(t, a, b, c, d),
        crowd(t, a, b, c, d),
        neurofunk(t, a, b, c, d),
        aliens_encounter_drums(t, a, b, c, d),
        child_swings(t, a, b, c, d),
        stephth_drums(t, a, b, c, d),
        tejeez_123(t, a, b, c, d),
        eight_bit_echo(t, a, b, c, d),
        hard_level(t, a, b, c, d),
        tejeez_1st(t, a, b, c, d),
        visy_1st(t, a, b, c, d),
        dmm_ramp(t, a),
        dmm_staircase(t),
    ]


def eval_tracks_24_adc8b(
    t: int,
    adc_mode: int,
    params_4b: tuple[int, int, int, int],
    params_8b: tuple[int, int, int, int],
) -> list[int]:
    """Exact 24-track bytebeat/loopback reference matching `MegaBytebeat::samples_8b`."""
    a, b, c, d = (x & 0xF for x in params_4b)
    p0, p1, p2, p3 = (x & 0xFF for x in params_8b)

    if adc_mode == 0b00:
        return eval_tracks_24(t, a, b, c, d)
    if adc_mode == 0b01:
        a8, b8, c8, d8 = p0 >> 3, p1 >> 3, p2 >> 3, p3 >> 3
        sa, sb, sc, sd = p0 >> 4, p1 >> 4, p2 >> 4, p3 >> 4
        tracks = eval_tracks_24(t, a8, b8, c8, d8)
        # 8 full-8-bit mask/modulus/pattern tracks (u4 shift clamp on affected T0, T3, T5, T17, T21):
        tracks[0] = the42melody(t, p0, sc)
        tracks[1] = fractaltrees(t, p0, p2 + 2)
        tracks[3] = atunetoshare(t, sa, sb, p2)
        ta4, tb4, tc4 = (t >> sa) & 0xFF, (t >> sb) & 0xFF, (t >> sc) & 0xFF
        ta5, tb5, tc5 = (t >> a8) & 0xFF, (t >> b8) & 0xFF, (t >> c8) & 0xFF
        t0 = t & 0xFF
        tracks[5] = (t0 * ((ta4 | tb4) & (p3 & tc4))) & 0xFF
        tracks[6] = (((t0 * (ta5 | tb5)) & p3 & ta5) ^ ((t0 & tc5) | ((t >> 6) & 0xFF))) & 0xFF
        pat32 = p0 | (p1 << 8) | (p2 << 16) | (p3 << 24)
        note = (pat32 >> ((t >> 9) & 30)) & 15
        tracks[8] = ((t0 * note) | ((t >> 8) & 0xFF)) & 0xFF
        tracks[17] = (t0 * ((ta4 & tb4) & (p3 & tc4))) & 0xFF
        tracks[21] = (t0 * ((ta4 | tb4) & p3 & tc4)) & 0xFF
        # Targeted u4 (0..15) shift clamp on the remaining 8 affected overflow/silenced tracks
        # (non-shift multipliers/offsets/masks stay at full u5 0..31):
        tracks[4] = sierpinskiharmony(t, a8, sb, c8, sd)
        tracks[9] = street_surfer(t, sa, sb, sc, d8)
        tracks[12] = crowd(t, sa, sb, sc, sd)
        tracks[15] = child_swings(t, sa, b8, sc, d8)
        tracks[18] = eight_bit_echo(t, sa, sb, sc, d8)
        tracks[19] = hard_level(t, a8, b8, sc, sd)
        tracks[20] = tejeez_1st(t, sa, sb, c8, sd)
        tracks[22] = dmm_ramp(t, sa)
        return tracks
    if adc_mode == 0b10:
        lb = [a << 4, b << 4, c << 4, d << 4]
        return lb + lb + [0] * 16
    if adc_mode == 0b11:
        lb = [p0, p1, p2, p3]
        return lb + lb + [0] * 16
    raise ValueError(f"Invalid adc_mode: {adc_mode}")


def select_side_dacs(pcm_24: list[int], side: int) -> list[int]:
    """Select the 8 DAC bytes driven by `Side` (`0=SIDE_A`, `1=SIDE_B`, `2=BONUS`, `3=DMM`)."""
    if side == 0:
        return pcm_24[0:8]
    if side == 1:
        return pcm_24[8:16]
    if side == 2:
        return pcm_24[16:24]
    return [pcm_24[23]] * 8


# Variable grain-size table for ISHI-KAI `step_mode == 1` (samples @ 8 kHz; all multiples of 32).
# Matching `GRAIN_SEL_DEFAULT` and `GRAIN_LENS` in `bytebeat/megabytebeat.x`.
GRAIN_SEL_DEFAULT: int = 3
GRAIN_LENS: tuple[int, ...] = (64, 96, 192, 256, 384, 768, 1280, 1792)


def grain_len(grain_sel: int) -> int:
    """Return the grain length in 8 kHz samples for 3-bit `grain_sel` (0..7)."""
    return GRAIN_LENS[grain_sel & 0x7]


def update_grain_sel(
    grain_sel: int,
    *,
    grain_up_rising: bool = False,
    grain_down_rising: bool = False,
    grain_both_high: bool = False,
) -> int:
    """Update 3-bit saturating `grain_sel` (`0..7`), snapping to `3` when both inputs are high."""
    sel = grain_sel & 0x7
    if grain_both_high or (grain_up_rising and grain_down_rising):
        return GRAIN_SEL_DEFAULT
    if grain_up_rising:
        return min(sel + 1, 7)
    if grain_down_rising:
        return max(sel - 1, 0)
    return sel


def advance_grain(
    grain_base: int,
    grain_off: int,
    grain_sel: int,
    *,
    sample_tick: bool,
    step_rising: bool,
    step_mode: bool,
    t_rst: bool,
    grain_up_rising: bool = False,
    grain_down_rising: bool = False,
    grain_both_high: bool = False,
) -> tuple[int, int, int]:
    """Exact golden model matching `MegaBytebeatState::advance_grain` (`GRAIN_CTRL == true`)."""
    next_sel = update_grain_sel(
        grain_sel,
        grain_up_rising=grain_up_rising,
        grain_down_rising=grain_down_rising,
        grain_both_high=grain_both_high,
    )
    length = grain_len(next_sel)
    base = grain_base & 0xFFFFFFFF
    off = grain_off & 0x7FF
    t_eff = (base + off) & 0xFFFFFFFF

    if t_rst:
        return (0, 0, next_sel)
    if step_mode:
        if step_rising:
            return ((base + length) & 0xFFFFFFFF, 0, next_sel)
        if sample_tick:
            next_off = 0 if (off + 1) >= length else (off + 1)
            return (base, next_off, next_sel)
        next_off = 0 if off >= length else off
        return (base, next_off, next_sel)
    return ((t_eff + (1 if sample_tick else 0)) & 0xFFFFFFFF, 0, next_sel)
