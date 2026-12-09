# Copyright 2025-2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared Python reference models for the 5 bytebeat tracks in `src/bytebeat.x`.

Imported by both Tiny Tapeout cocotb tests (`test/test.py`) and ISHI-KAI `d_cosim`
tests (`test/test_cosim.py`) so RTL, GL, AMS, and Eurorack co-sim never drift.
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


def the42melody(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> int:
    t &= 0xFFFFFFFF
    mask = ((b << 4) | a) if raw_mode else THE42_MASK_LUT[a]
    shift = ((d << 4) | c) if raw_mode else c
    return (t * (mask & (t >> shift))) & 0xFF


def fractaltrees(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> int:
    t &= 0xFFFFFFFF
    if raw_mode:
        ab = (b << 4) | a
        m0 = 1 if ab == 0 else ab
        m1 = ((d << 4) | c) + 2
    else:
        m0 = FRACTAL_M0_LUT[a]
        m1 = FRACTAL_M1_LUT[c]
    return (t | (t % m0) | (t % m1)) & 0xFF


def untitleddroid(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> int:
    del raw_mode
    t &= 0xFFFFFFFF
    cond = (t >> a) & b
    s = (t >> c) if cond != 0 else (((~t + 1) & 0xFFFFFFFF) >> d)
    return s & 0xFF


def atunetoshare(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> int:
    t &= 0xFFFFFFFF
    mask = ((d << 4) | c) if raw_mode else ATUNE_MASK_LUT[c]
    return (t * ((t >> a) | (t >> b)) & mask) & 0xFF


def sierpinskiharmony(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> int:
    del raw_mode
    t &= 0xFFFFFFFF
    return (((t * a) & (t >> b)) | ((t * c) & (t >> d))) & 0xFF


FORMULAS = (
    the42melody,
    fractaltrees,
    untitleddroid,
    atunetoshare,
    sierpinskiharmony,
)


def eval_tracks(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> list[int]:
    return [fn(t, a, b, c, d, raw_mode=raw_mode) for fn in FORMULAS]
