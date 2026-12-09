// Copyright 2025 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Canonical 8-bit bytebeat synthesizer formulas shared across tracks.

import std;

// Per-formula 16-entry LUTs mapping 4-bit ADC knobs cleanly to musical 8/9-bit constants
// (strictly ascending, zero dead zones, canonical 2011 values at documented indices).
pub const THE42_MASK_LUT: u8[16] = u8[16]:[
    14, 18, 21, 23, 26, 29, 30, 35, 37, 39, 42, 46, 54, 63, 123, 255,
];
pub const FRACTAL_M0_LUT: u8[16] = u8[16]:[
    3, 5, 7, 15, 31, 63, 85, 113, 127, 171, 191, 223, 241, 251, 253, 255,
];
pub const FRACTAL_M1_LUT: u9[16] = u9[16]:[
    9, 17, 33, 65, 97, 129, 161, 193, 225, 251, 257, 259, 271, 319, 385, 511,
];
pub const ATUNE_MASK_LUT: u8[16] = u8[16]:[
    16, 24, 32, 46, 55, 63, 64, 85, 96, 111, 123, 127, 160, 192, 219, 255,
];

pub fn the42melody(t: u32, mask: u8, shift: u8) -> u8 {
    let s = t * ((mask as u32) & (t >> (shift as u32)));
    s as u8
}

pub fn fractaltrees(t: u32, m0: u8, m1: u9) -> u8 {
    // Guard against divide-by-zero when callers pass raw 0 (maps to mod 1 -> remainder 0;
    // XLS constant-folds this away when callers pass strictly non-zero LUT entries).
    let m0_nz = if m0 == u8:0 { u8:1 } else { m0 };
    let m1_nz = if m1 == u9:0 { u9:1 } else { m1 };
    let (_, r0) = std::iterative_div_mod(t, m0_nz);
    let (_, r1) = std::iterative_div_mod(t, m1_nz);
    let s = t | (r0 as u32) | (r1 as u32);
    s as u8
}

pub fn untitleddroid(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let cond0 = t >> (a as u32) & (b as u32);
    let p0 = t >> (c as u32);
    let p1 = ((!t) + u32:1) >> (d as u32);
    let s = if cond0 != u32:0 { p0 } else { p1 };
    s as u8
}

pub fn atunetoshare(t: u32, a: u4, b: u4, mask: u8) -> u8 {
    let s = (t * ((t >> (a as u32)) | (t >> (b as u32)))) & (mask as u32);
    s as u8
}

pub fn sierpinskiharmony(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let s = ((t * a as u32) & (t >> b as u32)) | ((t * c as u32) & (t >> d as u32));
    s as u8
}

#[test]
fn lut_invariants_test() {
    // Canonical entries at documented indices.
    assert_eq(THE42_MASK_LUT[10], u8:42);
    assert_eq(THE42_MASK_LUT[14], u8:123);
    assert_eq(THE42_MASK_LUT[15], u8:255);
    assert_eq(FRACTAL_M0_LUT[15], u8:255);
    assert_eq(FRACTAL_M1_LUT[10], u9:257);
    assert_eq(ATUNE_MASK_LUT[0], u8:16);
    assert_eq(ATUNE_MASK_LUT[10], u8:123);
    assert_eq(ATUNE_MASK_LUT[15], u8:255);

    for (i, _): (u32, ()) in u32:0..u32:16 {
        let m42 = THE42_MASK_LUT[i];
        let fm0 = FRACTAL_M0_LUT[i];
        let fm1 = FRACTAL_M1_LUT[i];
        let mat = ATUNE_MASK_LUT[i];

        // Non-zero, odd/non-pow2 for fractaltrees, >= 16 for atunetoshare, >= 2 bits in [5:0] for the42melody.
        assert_eq(m42 != u8:0, true);
        assert_eq(std::popcount(m42 & u8:0x3f) >= u8:2, true);
        assert_eq(fm0 >= u8:3, true);
        assert_eq((fm0 & u8:1) == u8:1, true);
        assert_eq((fm0 & (fm0 - u8:1)) != u8:0, true);
        assert_eq(fm1 >= u9:9, true);
        assert_eq((fm1 & u9:1) == u9:1, true);
        assert_eq((fm1 & (fm1 - u9:1)) != u9:0, true);
        assert_eq(mat >= u8:16, true);

        // Strictly ascending across all 4 tables.
        if i > u32:0 {
            assert_eq(THE42_MASK_LUT[i - u32:1] < m42, true);
            assert_eq(FRACTAL_M0_LUT[i - u32:1] < fm0, true);
            assert_eq(FRACTAL_M1_LUT[i - u32:1] < fm1, true);
            assert_eq(ATUNE_MASK_LUT[i - u32:1] < mat, true);
        };
    }(());
}

#[test]
fn fractaltrees_mod_test() {
    // Verify zero-guards (m0 == 0 -> 1, m1 == 0 -> 1) and iterative_div_mod parity with %.
    for (t, _): (u32, ()) in u32:0..u32:64 {
        for (m0, _): (u8, ()) in u8:0..u8:8 {
            let m0_nz = if m0 == u8:0 { u32:1 } else { m0 as u32 };
            let expected = (t | (t % m0_nz) | (t % u32:257)) as u8;
            assert_eq(fractaltrees(t, m0, u9:257), expected);
        }(());
        assert_eq(fractaltrees(t, u8:255, u9:0), (t | (t % u32:255)) as u8);
    }(());
    // Large t with canonical divisors (255, 257).
    let t_hi = u32:0x12345678;
    let canon_hi = (t_hi | (t_hi % u32:255) | (t_hi % u32:257)) as u8;
    assert_eq(fractaltrees(t_hi, FRACTAL_M0_LUT[15], FRACTAL_M1_LUT[10]), canon_hi);
}

#[test]
fn canonical_lut_parity_test() {
    // Sweep t across multiple time scales to confirm exact 2011 canonical formula parity with LUT entries.
    for (k, _): (u32, ()) in u32:0..u32:128 {
        let t = k * u32:37;
        let exp_42 = (t * (u32:42 & (t >> u32:10))) as u8;
        assert_eq(the42melody(t, THE42_MASK_LUT[10], u8:10), exp_42);
        let exp_ft = (t | (t % u32:255) | (t % u32:257)) as u8;
        assert_eq(fractaltrees(t, FRACTAL_M0_LUT[15], FRACTAL_M1_LUT[10]), exp_ft);
        let exp_at16 = ((t * ((t >> u32:9) | (t >> u32:13))) & u32:16) as u8;
        let exp_at123 = ((t * ((t >> u32:9) | (t >> u32:13))) & u32:123) as u8;
        assert_eq(atunetoshare(t, u4:9, u4:13, ATUNE_MASK_LUT[0]), exp_at16);
        assert_eq(atunetoshare(t, u4:9, u4:13, ATUNE_MASK_LUT[10]), exp_at123);
    }(());
}

#[test]
fn lut_zero_dead_zones_test() {
    // All 16 LUT indices on all 3 LUT-backed formulas are live (non-silent / non-trivial).
    for (idx, _): (u32, ()) in u32:0..u32:16 {
        let t42_mask = (u32:0x3f << u32:10) | u32:1;
        assert_eq(the42melody(t42_mask, THE42_MASK_LUT[idx], u8:10) != u8:0, true);
        let t42_shift = (u32:0x3f << idx) | u32:1;
        assert_eq(the42melody(t42_shift, THE42_MASK_LUT[10], idx as u8) != u8:0, true);

        // fractaltrees: t=0 -> 0; t=256 has low byte 0 so non-zero output proves r0 != 0;
        // t=512 proves (t % m1) as u8 != 0 for every m1 entry (since m1 is odd <= 511).
        assert_eq(fractaltrees(u32:0, FRACTAL_M0_LUT[idx], FRACTAL_M1_LUT[idx]), u8:0);
        assert_eq(fractaltrees(u32:256, FRACTAL_M0_LUT[idx], FRACTAL_M1_LUT[10]) != u8:0, true);
        assert_eq(((u32:512 % (FRACTAL_M1_LUT[idx] as u32)) as u8) != u8:0, true);
        assert_eq(fractaltrees(u32:512, FRACTAL_M0_LUT[15], FRACTAL_M1_LUT[idx]) != u8:0, true);

        // atunetoshare: for every LUT mask, mask >= 16 produces non-zero output.
        let mask_at = ATUNE_MASK_LUT[idx];
        let tat = (u32:1 << u32:9) | (mask_at as u32);
        assert_eq(atunetoshare(tat, u4:9, u4:13, mask_at), mask_at);
    }(());
}
