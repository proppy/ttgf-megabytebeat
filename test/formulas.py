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


def eval_tracks(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> list[int]:
    ab = (b << 4) | a
    cd = (d << 4) | c
    return [
        the42melody(t, ab if raw_mode else THE42_MASK_LUT[a], cd if raw_mode else c),
        fractaltrees(
            t, ab if raw_mode else FRACTAL_M0_LUT[a], (cd + 2) if raw_mode else FRACTAL_M1_LUT[c]
        ),
        untitleddroid(t, a, b, c, d),
        atunetoshare(t, a, b, cd if raw_mode else ATUNE_MASK_LUT[c]),
        sierpinskiharmony(t, a, b, c, d),
    ]
