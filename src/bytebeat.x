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

pub fn the42melody(t: u32, a: u4, b: u4, c: u4, d: u4, raw_mode: bool) -> u8 {
    let mask = if raw_mode { (b ++ a) as u32 } else { THE42_MASK_LUT[a] as u32 };
    let shift = if raw_mode { (d ++ c) as u32 } else { c as u32 };
    let s = t * (mask & (t >> shift));
    s as u8
}

pub fn fractaltrees(t: u32, a: u4, b: u4, c: u4, d: u4, raw_mode: bool) -> u8 {
    let ab = b ++ a;
    let ab_nz = if ab == u8:0 { u8:1 } else { ab };
    let m0 = if raw_mode { ab_nz } else { FRACTAL_M0_LUT[a] };
    let m1 = if raw_mode { ((d ++ c) as u9) + u9:2 } else { FRACTAL_M1_LUT[c] };
    let (_, r0) = std::iterative_div_mod(t, m0);
    let (_, r1) = std::iterative_div_mod(t, m1);
    (t as u8) | r0 | (r1 as u8)
}

pub fn untitleddroid(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let cond0 = t >> (a as u32) & (b as u32);
    let p0 = t >> (c as u32);
    let p1 = ((!t) + u32:1) >> (d as u32);
    let s = if cond0 != u32:0 { p0 } else { p1 };
    s as u8
}

pub fn atunetoshare(t: u32, a: u4, b: u4, c: u4, d: u4, raw_mode: bool) -> u8 {
    let mask = if raw_mode { (d ++ c) as u32 } else { ATUNE_MASK_LUT[c] as u32 };
    let s = (t * ((t >> (a as u32)) | (t >> (b as u32)))) & mask;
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
    // Raw mode: verify zero-guard ab == 0 -> 1 and iterative_div_mod parity with %.
    for (t, _): (u32, ()) in u32:0..u32:64 {
        for (ab, _): (u8, ()) in u8:0..u8:8 {
            let a = ab[0+:u4];
            let b = ab[4+:u4];
            let c = u4:0xf;
            let d = u4:0xf;
            let ab_nz = if ab == u8:0 { u32:1 } else { ab as u32 };
            let cd_257 = ((d ++ c) as u32) + u32:2;
            let expected = (t | (t % ab_nz) | (t % cd_257)) as u8;
            assert_eq(fractaltrees(t, a, b, c, d, true), expected);
        }(());
    }(());
    // Large t with canonical raw divisors (ab=255, cd+2=257) and LUT divisors (a=0xf->255, c=0xa->257).
    let t_hi = u32:0x12345678;
    let canon_hi = (t_hi | (t_hi % u32:255) | (t_hi % u32:257)) as u8;
    assert_eq(fractaltrees(t_hi, u4:0xf, u4:0xf, u4:0xf, u4:0xf, true), canon_hi);
    assert_eq(fractaltrees(t_hi, u4:0xf, u4:0x0, u4:0xa, u4:0x0, false), canon_hi);
    // LUT mode ignores b and d.
    assert_eq(fractaltrees(t_hi, u4:0xf, u4:0x5, u4:0xa, u4:0xd, false), canon_hi);
}

#[test]
fn canonical_lut_parity_test() {
    // Sweep t across multiple time scales to confirm exact 2011 canonical formula parity in LUT mode.
    for (k, _): (u32, ()) in u32:0..u32:128 {
        let t = k * u32:37;
        // the42melody: t * (42 & t >> 10) at a=0xa (42), c=0xa (10) (matches preset 0x0a2a!).
        let exp_42 = (t * (u32:42 & (t >> u32:10))) as u8;
        assert_eq(the42melody(t, u4:0xa, u4:0x2, u4:0xa, u4:0x0, false), exp_42);
        assert_eq(the42melody(t, u4:0xa, u4:0xf, u4:0xa, u4:0xf, false), exp_42);
        // fractaltrees: t | (t % 255) | (t % 257) at a=0xf (255), c=0xa (257).
        let exp_ft = (t | (t % u32:255) | (t % u32:257)) as u8;
        assert_eq(fractaltrees(t, u4:0xf, u4:0x0, u4:0xa, u4:0x0, false), exp_ft);
        // atunetoshare: t * (t>>9 | t>>13) & 16 at (9, 13, c=0x0) and mask=123 at (9, 13, c=0xa).
        let exp_at16 = ((t * ((t >> u32:9) | (t >> u32:13))) & u32:16) as u8;
        let exp_at123 = ((t * ((t >> u32:9) | (t >> u32:13))) & u32:123) as u8;
        assert_eq(atunetoshare(t, u4:9, u4:13, u4:0x0, u4:0x0, false), exp_at16);
        assert_eq(atunetoshare(t, u4:9, u4:13, u4:0x0, u4:0xf, false), exp_at16);
        assert_eq(atunetoshare(t, u4:9, u4:13, u4:0xa, u4:0x0, false), exp_at123);
    }(());
}

#[test]
fn lut_zero_dead_zones_test() {
    // All 16 LUT indices on all 3 LUT-backed formulas are live (non-silent / non-trivial).
    for (idx, _): (u32, ()) in u32:0..u32:16 {
        let i = idx as u4;
        // the42melody: test all 16 masks at shift=10 (t=2048..3072) AND all 16 shifts at mask=42.
        let t42_mask = (u32:0x3f << u32:10) | u32:1;
        assert_eq(the42melody(t42_mask, i, u4:0, u4:10, u4:15, false) != u8:0, true);
        let t42_shift = (u32:0x3f << idx) | u32:1;
        assert_eq(the42melody(t42_shift, u4:10, u4:0, i, u4:15, false) != u8:0, true);

        // fractaltrees: t=0 -> 0; t=256 has low byte 0 so non-zero output proves r0 != 0;
        // t=512 proves (t % m1) as u8 != 0 for every m1 entry (since m1 is odd <= 511).
        assert_eq(fractaltrees(u32:0, i, u4:0, i, u4:0, false), u8:0);
        assert_eq(fractaltrees(u32:256, i, u4:0, u4:10, u4:0, false) != u8:0, true);
        assert_eq(((u32:512 % (FRACTAL_M1_LUT[idx] as u32)) as u8) != u8:0, true);
        assert_eq(fractaltrees(u32:512, u4:15, u4:0, i, u4:0, false) != u8:0, true);

        // atunetoshare: for every c in 0..15, mask >= 16 produces non-zero output.
        let mask_at = ATUNE_MASK_LUT[idx] as u32;
        let tat = (u32:1 << u32:9) | mask_at;
        assert_eq(atunetoshare(tat, u4:9, u4:13, i, u4:0, false), mask_at as u8);
    }(());
}

#[test]
fn raw_mode_parity_test() {
    // Raw mode recovers legacy {b,a}/{d,c} semantics including the42melody d >= 2 silence
    // and fractaltrees ab == 0 -> 1 guard.
    let t = u32:0x0000_1234;
    // the42melody: raw d >= 2 -> shift >= 32 -> 0; LUT ignores d so remains active.
    assert_eq(the42melody(t, u4:0xa, u4:0x2, u4:0x4, u4:0x2, true), u8:0);
    assert_eq(
        the42melody(t, u4:0xa, u4:0x2, u4:0x4, u4:0x2, false),
        (t * (u32:42 & (t >> u32:4))) as u8,
    );
    // the42melody: raw {b=2, a=10} = 42, {d=0, c=10} = 10 matches canonical.
    assert_eq(
        the42melody(t, u4:0xa, u4:0x2, u4:0xa, u4:0x0, true),
        (t * (u32:42 & (t >> u32:10))) as u8,
    );
    // fractaltrees: raw ab == 0 -> guarded to 1, m1 = {d,c} + 2.
    assert_eq(
        fractaltrees(t, u4:0x0, u4:0x0, u4:0x5, u4:0x1, true),
        (t | (t % u32:1) | (t % u32:23)) as u8,
    );
    // atunetoshare: raw mask = {d,c}.
    assert_eq(
        atunetoshare(t, u4:9, u4:13, u4:0x0, u4:0x0, true),
        u8:0,
    );
    assert_eq(
        atunetoshare(t, u4:9, u4:13, u4:0x0, u4:0x1, true),
        ((t * ((t >> u32:9) | (t >> u32:13))) & u32:16) as u8,
    );
}
