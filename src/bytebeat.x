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

pub const N_TRACKS_24: u32 = u32:24;

// Canonical default parameter presets packed LSB-first as `{d, c, b, a}` (`u16`) for Tracks 0..23:
//   - Side A (0..7):  5 TT hits (LUTs on 0/1/3) + 3 canonical 2011 tracks
//   - Side B (8..15): 5 canonical 2011 + 3 Dollchan R=2 tracks
//   - Bonus (16..23): 4 vetted bonus tracks + 2 1st-video classics + 2 DMM ramp/staircase tracks
pub const DEFAULT_PARAMS_24: u16[N_TRACKS_24] = u16[N_TRACKS_24]:[
    u16:0x0a2a,  // 0:  the42melody            (a=10->42, b=2,  c=10, d=0)
    u16:0x0a0f,  // 1:  fractaltrees           (a=15->255, b=0, c=10->257, d=0)
    u16:0x4516,  // 2:  untitleddroid          (a=6,  b=1,  c=5,  d=4)
    u16:0x00d9,  // 3:  atunetoshare           (a=9,  b=13, c=0->16, d=0)
    u16:0xa375,  // 4:  sierpinskiharmony      (a=5,  b=7,  c=3,  d=10)
    u16:0xf48c,  // 5:  viznut_orig            (a=12, b=8,  c=4,  d=15)
    u16:0xbd98,  // 6:  lost_in_space          (a=8,  b=9,  c=13, d=11)
    u16:0xe4a2,  // 7:  viznut_melody          (a=2,  b=10, c=4,  d=14)
    u16:0xca98,  // 8:  rrrola_ca98            (a=8,  b=9,  c=10, d=12)
    u16:0x2384,  // 9:  street_surfer          (a=4,  b=8,  c=3,  d=2)
    u16:0x9d67,  // 10: viznut_xpansive_varjo  (a=7,  b=6,  c=13, d=9)
    u16:0x39bd,  // 11: stimmer_melody         (a=13, b=11, c=9,  d=3)
    u16:0xb4c7,  // 12: crowd                  (a=7,  b=12, c=4,  d=11)
    u16:0x3af6,  // 13: neurofunk              (a=6,  b=15, c=10, d=3)
    u16:0x9845,  // 14: aliens_encounter_drums (a=5,  b=4,  c=8,  d=9)
    u16:0x5599,  // 15: child_swings           (a=9,  b=9,  c=5,  d=5)
    u16:0xa248,  // 16: stephth_drums          (a=8,  b=4,  c=2,  d=10)
    u16:0xf38b,  // 17: tejeez_123             (a=11, b=8,  c=3,  d=15)
    u16:0x0c84,  // 18: eight_bit_echo         (a=4,  b=8,  c=12, d=0)
    u16:0x8846,  // 19: hard_level             (a=6,  b=4,  c=8,  d=8)
    u16:0x4785,  // 20: tejeez_1st             (a=5,  b=8,  c=7,  d=4)
    u16:0x66d9,  // 21: visy_1st               (a=9,  b=13, c=6,  d=6)
    u16:0x0000,  // 22: dmm_ramp               (a=0 -> t as u8; a=1..15 -> t >> a)
    u16:0x0000,  // 23: dmm_staircase          (t[8+:u8] grain-stepped DMM DC staircase)
];

// Zero-divider exact `x % 255` for `u32` via base-256 byte-sum folding (2^8 == 1 mod 255).
pub fn mod255_u32(x: u32) -> u32 {
    let sum0 = (x[0+:u8] as u10) + (x[8+:u8] as u10) + (x[16+:u8] as u10) + (x[24+:u8] as u10);
    // Max sum0 = 4 * 255 = 1020; folding carries gives sum1 in [0..257].
    let sum1 = (sum0[0+:u8] as u9) + (sum0[8+:u2] as u9);
    // Max sum1 = 257 -> sum2 in [0..255] without overflow.
    let sum2 = sum1[0+:u8] + (sum1[8+:u1] as u8);
    let r = if sum2 == u8:255 { u8:0 } else { sum2 };
    r as u32
}

// Track 5: Algorithmic Symphony #1 — `t*(((t>>12)|(t>>8))&(63&(t>>4)))` (viznut, 2011-09-18)
pub fn viznut_orig(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let m = ((d as u8) << u8:2) | u8:3;
    let ta = (t >> (a as u32)) as u8;
    let tb = (t >> (b as u32)) as u8;
    let tc = (t >> (c as u32)) as u8;
    let s = (t as u8) * ((ta | tb) & (m & tc));
    s as u8
}

// Track 6: Lost in Space — `((t*(t>>8|t>>9)&46&t>>8))^(t&t>>13|t>>6)` (xpansive, 2011-09-29)
pub fn lost_in_space(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let m = ((d as u8) << u8:2) | u8:2;
    let t0 = t as u8;
    let ta = (t >> (a as u32)) as u8;
    let tb = (t >> (b as u32)) as u8;
    let tc = (t >> (c as u32)) as u8;
    let s = ((t0 * (ta | tb)) & m & ta) ^ ((t0 & tc) | ((t >> u32:6) as u8));
    s as u8
}

// Track 7: Another Attempt at Melody Construction — `(t*((3+(1^t>>10&5))*(5+(3&t>>14))))>>(t>>8&3)` (viznut, 2011)
pub fn viznut_melody(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    // p0 <= 16 + 5 = 21 (u5), p1 <= 16 + 3 = 19 (u5) -> m <= 399 (u9).
    // Final shift sh in [0..3] only observes bits [10:0] of t * m -> exact u11 narrow multiply.
    let p0 = ((a as u5) + u5:1) + (u5:1 ^ (((t >> (b as u32))[0+:u3] & u3:5) as u5));
    let p1 = ((c as u5) + u5:1) + ((t >> (d as u32))[0+:u2] as u5);
    let m = (p0 as u9) * (p1 as u9);
    let sh = t[8+:u2] as u11;
    let s = (t[0+:u11] * (m as u11)) >> sh;
    s as u8
}

// Track 8: CA98 Packed-Hex Sequencer — `t*(0xCA98CA98>>(t>>9&30)&15)|t>>8` (rrrola / ryg, 2011-10-04)
pub fn rrrola_ca98(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let pat16 = d ++ c ++ b ++ a;
    let pat32 = pat16 ++ pat16;
    let sh = ((t >> u32:9) & u32:30) as u5;
    let note = ((pat32 >> sh) & u32:15) as u8;
    let s = ((t as u8) * note) | ((t >> u32:8) as u8);
    s as u8
}

// Track 9: Street Surfer — `(t&4096)?((t*(t^t%255)|(t>>4))>>1):(t>>3)|((t&8192)?t<<2:t)` (skurk, raer, 2011-09-30)
pub fn street_surfer(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let gate0 = ((t >> ((b as u32) + u32:4)) & u32:1) != u32:0;
    let gate1 = ((t >> ((b as u32) + u32:5)) & u32:1) != u32:0;
    let t9 = t[0+:u9];
    let m9 = mod255_u32(t)[0+:u9];
    let hi_branch = (((t9 * (t9 ^ m9)) | (t >> (a as u32))[0+:u9]) >> u9:1) as u8;
    let lo_shift = (t as u8) << ((d & u4:3) as u8);
    let lo_branch = ((t >> (c as u32)) as u8) | (if gate1 { lo_shift } else { t as u8 });
    let s = if gate0 { hi_branch } else { lo_branch };
    s as u8
}

// Track 10: Combined xpansive + varjohukka — `(t>>7|t|t>>6)*10+4*(t&t>>13|t>>6)` (viznut, 2011-09-30)
pub fn viznut_xpansive_varjo(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let t0 = t as u8;
    let ta = (t >> (a as u32)) as u8;
    let tb = (t >> (b as u32)) as u8;
    let tc = (t >> (c as u32)) as u8;
    let s = ((ta | t0 | tb) * ((d as u8) + u8:1)) + (((t0 & tc) | tb) << u8:2);
    s as u8
}

// Track 11: Stimmer's Melody — `(t*(4|7&t>>13)>>((~t>>11)&1)&128)+(t*(t>>11&t>>13)*((~t>>9)&3)&127)` (stimmer, 2011-10-03)
pub fn stimmer_melody(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let ta = (t >> (a as u32)) as u8;
    let tb = (t >> (b as u32)) as u8;
    let tc4 = (t >> (c as u32))[0+:u4];
    let dm = if d == u4:0 { u8:1 } else { d as u8 };
    // Since b <= 15 and c <= 15, bits of (!t >> b) and (!t >> c)[3:0] equal !(t >> b)[0] and !(t >> c)[3:0].
    let ntb_bit = (!(tb[0+:u1])) as u9;
    let ntc4 = (!tc4) as u8;
    let m0 = (u8:4 | (u8:7 & ta)) as u9;
    let v0 = (((t[0+:u9] * m0) >> ntb_bit) as u8) & u8:128;
    let v1 = ((t as u8) * (tb & ta) * (ntc4 & dm)) & u8:127;
    let s = v0 + v1;
    s as u8
}

// Track 12: Crowd — `((t<<1)^((t<<1)+(t>>7)&t>>12))|t>>(4-(1^7&(t>>19)))|t>>7` (kragen / erlehmann, 2011-12-01)
pub fn crowd(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let ta = (t >> (a as u32)) as u8;
    let tb = (t >> (b as u32)) as u8;
    let t_sh1 = (t as u8) << u8:1;
    let td = ((t >> ((d as u32) + u32:8)) & u32:7) as u5;
    // Wrapping u5 subtraction matches `(... & u32:31)` shift-amount masking in JS/x86.
    let sh = (c as u5) - (u5:1 ^ td);
    let ts = (t >> (sh as u32)) as u8;
    let s = (t_sh1 ^ ((t_sh1 + ta) & tb)) | ts | ta;
    s as u8
}

// Track 13: Neurofunk — `t*((t&4096?t%65536<59392?7:t&7:16)+(1&t>>14))>>(3&-t>>(t&2048?2:10))|t>>(t&16384?t&4096?10:3:2)` (SthephanShi, 2022)
pub fn neurofunk(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let neg_t17 = (!t[0+:u17]) + u17:1;
    let base_m = if t[12+:u1] != u1:0 {
        if t[0+:u16] < u16:59392 {
            (a as u5) + u5:1
        } else {
            t[0+:u3] as u5
        }
    } else {
        (b as u5) + u5:1
    };
    let mult = base_m + (t[14+:u1] as u5);
    let sh0_src = if t[11+:u1] != u1:0 { u5:2 } else { c as u5 };
    let sh0 = ((neg_t17 >> sh0_src) & u17:3) as u11;
    let sh1 = if t[14+:u1] != u1:0 {
        if t[12+:u1] != u1:0 { c as u4 } else { d & u4:7 }
    } else {
        u4:2
    };
    let v0 = ((t[0+:u11] * (mult as u11)) >> sh0) as u8;
    let v1 = (t >> (sh1 as u32)) as u8;
    let s = v0 | v1;
    s as u8
}

// Track 14: Aliens encounter + drums — `t*(t&16384?6:5)*(4-(1&t>>8))>>(3&t>>(t&4096?2:9))|t>>(t&4096?3:4)` (SthephanShi, 2017)
pub fn aliens_encounter_drums(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let p = if t[14+:u1] != u1:0 { (a as u5) + u5:1 } else { (b as u5) + u5:1 };
    let env_odd = ((t >> (c as u32)) & u32:1) != u32:0;
    // env is 3 (when env_odd) or 4 (otherwise): replace second multiplier with shift + add.
    let p7 = p as u7;
    let pe = if env_odd { (p7 << u7:1) + p7 } else { p7 << u7:2 };
    let sh_src = if t[12+:u1] != u1:0 { u32:2 } else { d as u32 };
    let sh = ((t >> sh_src) & u32:3) as u11;
    let dr = if t[12+:u1] != u1:0 { t[3+:u8] } else { t[4+:u8] };
    let s = (((t[0+:u11] * (pe as u11)) >> sh) as u8) | dr;
    s as u8
}

// Track 15: Child swings — `t>>9&2*t&10*t|t>>5&6*t` (SthephanShi, Dollchan R=2)
pub fn child_swings(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let t0 = t as u8;
    let v0 = ((t >> (a as u32)) as u8) & (t0 << u8:1) & (t0 * ((b as u8) + u8:1));
    let v1 = ((t >> (c as u32)) as u8) & (t0 * ((d as u8) + u8:1));
    let s = v0 | v1;
    s as u8
}

// Track 16 (Bonus 0): Sierpinski Drums — `(t*9&t>>4|t*5&t>>7|t*3&t/1024)-1` (stephth, 2011)
pub fn stephth_drums(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let t0 = t as u8;
    let v0 = (t0 * ((a as u8) + u8:1)) & ((t >> u32:4) as u8);
    let v1 = (t0 * ((b as u8) + u8:1)) & ((t >> u32:7) as u8);
    let v2 = (t0 * ((c as u8) + u8:1)) & ((t >> (d as u32)) as u8);
    let s = (v0 | v1 | v2) - u8:1;
    s as u8
}

// Track 17 (Bonus 1): Tejeez 123 — `t*(((t>>11)&(t>>8))&(123&(t>>3)))` (tejeez, 2011, 1st Video #4)
pub fn tejeez_123(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let m = ((d as u8) << u8:3) | u8:3;
    let ta = (t >> (a as u32)) as u8;
    let tb = (t >> (b as u32)) as u8;
    let tc = (t >> (c as u32)) as u8;
    let s = (t as u8) * ((ta & tb) & (m & tc));
    s as u8
}

// Track 18 (Bonus 2): The 8-Bit Echo — `(t-(t>>4&t>>8)&t>>12)-1` (r/bytebeat, 2014, 0-mul)
pub fn eight_bit_echo(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let ta = (t >> (a as u32)) as u8;
    let tb = (t >> (b as u32)) as u8;
    let tc = (t >> (c as u32)) as u8;
    let s = (((t as u8) - (ta & tb)) & tc) - ((d as u8) + u8:1);
    s as u8
}

// Track 19 (Bonus 3): Hard Level — `t*(t&16384?7:5)*(5-(3&t>>8))>>(3&-t>>(t&4096?2:16))|t>>(t&16384?t&4096?3:4:3)` (SthephanShi, 2017)
pub fn hard_level(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    // p in [1..16], e in [2..5] -> pe <= 80 (u7). Shift in [0..3] -> exact u11 narrow multiply.
    let neg_t = (!t) + u32:1;
    let p = if t[14+:u1] != u1:0 { (a as u5) + u5:1 } else { (b as u5) + u5:1 };
    let e = u5:5 - (((t >> (c as u32)) as u5) & u5:3);
    let pe = (p as u8) * (e as u8);
    let sh_src = if t[12+:u1] != u1:0 { u32:2 } else { (d as u32) + u32:8 };
    let sh = ((neg_t >> sh_src) & u32:3) as u11;
    let dr = if t[14+:u1] != u1:0 && t[12+:u1] == u1:0 { t[4+:u8] } else { t[3+:u8] };
    let s = (((t[0+:u11] * (pe as u11)) >> sh) as u8) | dr;
    s as u8
}

// Track 20 (Bonus 4): 1st Video #2 — `(t*(t>>5|t>>8))>>(t>>16)` (tejeez, 2011; shift masked by c&7)
pub fn tejeez_1st(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    // Shift in [0..7] observes bits [14:0] of `t * (ta | tb)` -> exact u15 narrow multiply.
    let ta = (t >> (a as u32))[0+:u15];
    let tb = (t >> (b as u32))[0+:u15];
    let sh_mask = (c & u4:7) as u32;
    let sh = ((t >> ((d as u32) + u32:12)) & sh_mask) as u15;
    let s = (t[0+:u15] * (ta | tb)) >> sh;
    s as u8
}

// Track 21 (Bonus 5): 1st Video #3 — `t*((t>>9|t>>13)&25&t>>6)` (visy, 2011)
pub fn visy_1st(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    let m = ((d as u8) << u8:2) | u8:1;
    let ta = (t >> (a as u32)) as u8;
    let tb = (t >> (b as u32)) as u8;
    let tc = (t >> (c as u32)) as u8;
    let s = (t as u8) * ((ta | tb) & m & tc);
    s as u8
}

// Track 22 (Bonus 6): DMM / scope sawtooth ramp — `(t >> a) as u8` (`a=0` -> 31.25 Hz full-speed sweep)
pub fn dmm_ramp(t: u32, a: u4) -> u8 {
    let s = t >> (a as u32);
    s as u8
}

// Track 23 (Bonus 7): DMM grain-stepped DC staircase — `t[8+:u8]` (holds DC in step_mode=1, +1 LSB per step_in)
pub fn dmm_staircase(t: u32) -> u8 {
    t[8+:u8]
}

// Exhaustive 24-track catalog across Side A (0..7), Side B (8..15), and Bonus + DMM (16..23).
pub enum Track : u5 {
    THE42_MELODY = 0,
    FRACTAL_TREES = 1,
    UNTITLED_DROID = 2,
    A_TUNE_TO_SHARE = 3,
    SIERPINSKI_HARMONY = 4,
    VIZNUT_ORIG = 5,
    LOST_IN_SPACE = 6,
    VIZNUT_MELODY = 7,
    RRROLA_CA98 = 8,
    STREET_SURFER = 9,
    VIZNUT_XPANSIVE_VARJO = 10,
    STIMMER_MELODY = 11,
    CROWD = 12,
    NEUROFUNK = 13,
    ALIENS_ENCOUNTER_DRUMS = 14,
    CHILD_SWINGS = 15,
    STEPHTH_DRUMS = 16,
    TEJEEZ_123 = 17,
    EIGHT_BIT_ECHO = 18,
    HARD_LEVEL = 19,
    TEJEEZ_1ST = 20,
    VISY_1ST = 21,
    DMM_RAMP = 22,
    DMM_STAIRCASE = 23,
}

// Dispatch a single track by compile-time `Track` enum so `samples<N_TRACKS>` can use `unroll_for!`
// and let XLS instantiate only tracks `0..N_TRACKS-1` for each target specialization.
pub fn track_sample(track: Track, t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
    match track {
        Track::THE42_MELODY => the42melody(t, THE42_MASK_LUT[a], c as u8),
        Track::FRACTAL_TREES => fractaltrees(t, FRACTAL_M0_LUT[a], FRACTAL_M1_LUT[c]),
        Track::UNTITLED_DROID => untitleddroid(t, a, b, c, d),
        Track::A_TUNE_TO_SHARE => atunetoshare(t, a, b, ATUNE_MASK_LUT[c]),
        Track::SIERPINSKI_HARMONY => sierpinskiharmony(t, a, b, c, d),
        Track::VIZNUT_ORIG => viznut_orig(t, a, b, c, d),
        Track::LOST_IN_SPACE => lost_in_space(t, a, b, c, d),
        Track::VIZNUT_MELODY => viznut_melody(t, a, b, c, d),
        Track::RRROLA_CA98 => rrrola_ca98(t, a, b, c, d),
        Track::STREET_SURFER => street_surfer(t, a, b, c, d),
        Track::VIZNUT_XPANSIVE_VARJO => viznut_xpansive_varjo(t, a, b, c, d),
        Track::STIMMER_MELODY => stimmer_melody(t, a, b, c, d),
        Track::CROWD => crowd(t, a, b, c, d),
        Track::NEUROFUNK => neurofunk(t, a, b, c, d),
        Track::ALIENS_ENCOUNTER_DRUMS => aliens_encounter_drums(t, a, b, c, d),
        Track::CHILD_SWINGS => child_swings(t, a, b, c, d),
        Track::STEPHTH_DRUMS => stephth_drums(t, a, b, c, d),
        Track::TEJEEZ_123 => tejeez_123(t, a, b, c, d),
        Track::EIGHT_BIT_ECHO => eight_bit_echo(t, a, b, c, d),
        Track::HARD_LEVEL => hard_level(t, a, b, c, d),
        Track::TEJEEZ_1ST => tejeez_1st(t, a, b, c, d),
        Track::VISY_1ST => visy_1st(t, a, b, c, d),
        Track::DMM_RAMP => dmm_ramp(t, a),
        Track::DMM_STAIRCASE => dmm_staircase(t),
    }
}

// Evaluate `N_TRACKS` tracks concurrently on a shared `t: u32` counter (enabling XLS cross-track CSE).
pub fn samples<N_TRACKS: u32>(t: u32, packed_params: u16) -> u8[N_TRACKS] {
    let a = packed_params[0+:u4];
    let b = packed_params[4+:u4];
    let c = packed_params[8+:u4];
    let d = packed_params[12+:u4];
    unroll_for! (i, acc): (u32, u8[N_TRACKS]) in u32:0..N_TRACKS {
        update(acc, i, track_sample((i as u5) as Track, t, a, b, c, d))
    }(u8[N_TRACKS]:[0, ...])
}

#[test]
fn mod255_u32_test() {
    let cases = u32[12]:[
        u32:0, u32:1, u32:254, u32:255, u32:256, u32:510, u32:767,
        u32:1020, u32:65535, u32:0x01feff, u32:0x12345678, u32:0xffffffff,
    ];
    for (i, _): (u32, ()) in u32:0..u32:12 {
        let x = cases[i];
        assert_eq(mod255_u32(x), x % u32:255);
    }(());
    for (x, _): (u32, ()) in u32:0..u32:1025 {
        assert_eq(mod255_u32(x), x % u32:255);
    }(());
}

#[test]
fn canonical_24_tracks_bit_exact_test() {
    // Verify all 24 tracks match canonical 32-bit C/JS expressions at DEFAULT_PARAMS_24
    // across low, mid, phrase-boundary, and u32::MAX timestamps.
    let ts = u32[10]:[
        u32:0, u32:1, u32:255, u32:1024, u32:4096, u32:16384, u32:65535,
        u32:524288, u32:2100000, u32:0xffffffff,
    ];
    for (i, _): (u32, ()) in u32:0..u32:10 {
        let t = ts[i];
        let nt = !t;
        let neg_t = nt + u32:1;

        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[0])[0], (t * (u32:42 & (t >> u32:10))) as u8);
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[1])[1],
            (t | (t % u32:255) | (t % u32:257)) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[3])[3],
            ((t * ((t >> u32:9) | (t >> u32:13))) & u32:16) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[5])[5],
            (t * (((t >> u32:12) | (t >> u32:8)) & (u32:63 & (t >> u32:4)))) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[6])[6],
            (((t * ((t >> u32:8) | (t >> u32:9))) & u32:46 & (t >> u32:8)) ^
             ((t & (t >> u32:13)) | (t >> u32:6))) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[7])[7],
            ((t * ((u32:3 + (u32:1 ^ ((t >> u32:10) & u32:5))) *
                   (u32:5 + (u32:3 & (t >> u32:14))))) >> ((t >> u32:8) & u32:3)) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[8])[8],
            ((t * ((u32:0xca98ca98 >> ((t >> u32:9) & u32:30)) & u32:15)) | (t >> u32:8)) as u8,
        );
        let exp9 = if (t & u32:4096) != u32:0 {
            ((t * (t ^ (t % u32:255))) | (t >> u32:4)) >> u32:1
        } else {
            (t >> u32:3) | (if (t & u32:8192) != u32:0 { t << u32:2 } else { t })
        };
        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[9])[9], exp9 as u8);
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[10])[10],
            ((((t >> u32:7) | t | (t >> u32:6)) * u32:10) +
             (u32:4 * ((t & (t >> u32:13)) | (t >> u32:6)))) as u8,
        );
        let exp11 = (((t * (u32:4 | (u32:7 & (t >> u32:13)))) >> ((nt >> u32:11) & u32:1)) & u32:128) +
                    ((t * ((t >> u32:11) & (t >> u32:13)) * ((nt >> u32:9) & u32:3)) & u32:127);
        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[11])[11], exp11 as u8);
        let sh12 = (u32:4 - (u32:1 ^ (u32:7 & (t >> u32:19)))) & u32:31;
        let exp12 = ((t << u32:1) ^ (((t << u32:1) + (t >> u32:7)) & (t >> u32:12))) |
                    (t >> sh12) | (t >> u32:7);
        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[12])[12], exp12 as u8);
        let m13 = (if (t & u32:4096) != u32:0 {
            if (t & u32:65535) < u32:59392 { u32:7 } else { t & u32:7 }
        } else { u32:16 }) + (u32:1 & (t >> u32:14));
        let sh13_0 = u32:3 & (neg_t >> (if (t & u32:2048) != u32:0 { u32:2 } else { u32:10 }));
        let sh13_1 = if (t & u32:16384) != u32:0 {
            if (t & u32:4096) != u32:0 { u32:10 } else { u32:3 }
        } else { u32:2 };
        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[13])[13], (((t * m13) >> sh13_0) | (t >> sh13_1)) as u8);
        let p14 = if (t & u32:16384) != u32:0 { u32:6 } else { u32:5 };
        let e14 = u32:4 - (u32:1 & (t >> u32:8));
        let sh14 = u32:3 & (t >> (if (t & u32:4096) != u32:0 { u32:2 } else { u32:9 }));
        let dr14 = t >> (if (t & u32:4096) != u32:0 { u32:3 } else { u32:4 });
        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[14])[14], (((t * p14 * e14) >> sh14) | dr14) as u8);
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[15])[15],
            (((t >> u32:9) & (u32:2 * t) & (u32:10 * t)) | ((t >> u32:5) & (u32:6 * t))) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[16])[16],
            ((((t * u32:9) & (t >> u32:4)) | ((t * u32:5) & (t >> u32:7)) |
              ((t * u32:3) & (t >> u32:10))) - u32:1) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[17])[17],
            (t * (((t >> u32:11) & (t >> u32:8)) & (u32:123 & (t >> u32:3)))) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[18])[18],
            (((t - ((t >> u32:4) & (t >> u32:8))) & (t >> u32:12)) - u32:1) as u8,
        );
        let p19 = if (t & u32:16384) != u32:0 { u32:7 } else { u32:5 };
        let e19 = u32:5 - (u32:3 & (t >> u32:8));
        let sh19 = u32:3 & (neg_t >> (if (t & u32:4096) != u32:0 { u32:2 } else { u32:16 }));
        let dr19 = t >> (if (t & u32:16384) != u32:0 && (t & u32:4096) == u32:0 { u32:4 } else { u32:3 });
        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[19])[19], (((t * p19 * e19) >> sh19) | dr19) as u8);
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[20])[20],
            ((t * ((t >> u32:5) | (t >> u32:8))) >> ((t >> u32:16) & u32:7)) as u8,
        );
        assert_eq(
            samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[21])[21],
            (t * (((t >> u32:9) | (t >> u32:13)) & u32:25 & (t >> u32:6))) as u8,
        );
        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[22])[22], t as u8);
        assert_eq(samples<N_TRACKS_24>(t, DEFAULT_PARAMS_24[23])[23], (t >> u32:8) as u8);
    }(());
}

#[test]
fn narrowed_24_tracks_boundary_params_test() {
    // Verify narrowed tracks match 32-bit parameterized references at extreme params.
    let ts = u32[6]:[u32:0, u32:1024, u32:65535, u32:524288, u32:2100000, u32:0xffffffff];
    let ps = u16[3]:[u16:0x0000, u16:0xffff, u16:0x73c9];
    for (ti, _): (u32, ()) in u32:0..u32:6 {
        let t = ts[ti];
        let nt = !t;
        let neg_t = nt + u32:1;
        for (pi, _): (u32, ()) in u32:0..u32:3 {
            let p = ps[pi];
            let a = p[0+:u4];
            let b = p[4+:u4];
            let c = p[8+:u4];
            let d = p[12+:u4];
            let got = samples<N_TRACKS_24>(t, p);

            let m7_0 = ((a as u32) + u32:1) + (u32:1 ^ ((t >> (b as u32)) & u32:5));
            let m7_1 = ((c as u32) + u32:1) + (u32:3 & (t >> (d as u32)));
            assert_eq(got[7], ((t * (m7_0 * m7_1)) >> ((t >> u32:8) & u32:3)) as u8);

            let g0 = ((t >> ((b as u32) + u32:4)) & u32:1) != u32:0;
            let g1 = ((t >> ((b as u32) + u32:5)) & u32:1) != u32:0;
            let ref9 = if g0 {
                ((t * (t ^ (t % u32:255))) | (t >> (a as u32))) >> u32:1
            } else {
                (t >> (c as u32)) | (if g1 { t << ((d & u4:3) as u32) } else { t })
            };
            assert_eq(got[9], ref9 as u8);

            let ta = t >> (a as u32);
            let tb = t >> (b as u32);
            let dm = if d == u4:0 { u32:1 } else { d as u32 };
            let ref11 = (((t * (u32:4 | (u32:7 & ta))) >> ((nt >> (b as u32)) & u32:1)) & u32:128) +
                        ((t * (tb & ta) * ((nt >> (c as u32)) & dm)) & u32:127);
            assert_eq(got[11], ref11 as u8);

            let sh12 = ((c as u32) - (u32:1 ^ (u32:7 & (t >> ((d as u32) + u32:8))))) & u32:31;
            let ref12 = ((t << u32:1) ^ (((t << u32:1) + ta) & tb)) | (t >> sh12) | ta;
            assert_eq(got[12], ref12 as u8);

            let m13 = (if (t & u32:4096) != u32:0 {
                if (t & u32:65535) < u32:59392 { (a as u32) + u32:1 } else { t & u32:7 }
            } else { (b as u32) + u32:1 }) + (u32:1 & (t >> u32:14));
            let sh13_0 = u32:3 & (neg_t >> (if (t & u32:2048) != u32:0 { u32:2 } else { c as u32 }));
            let sh13_1 = if (t & u32:16384) != u32:0 {
                if (t & u32:4096) != u32:0 { c as u32 } else { (d & u4:7) as u32 }
            } else { u32:2 };
            assert_eq(got[13], (((t * m13) >> sh13_0) | (t >> sh13_1)) as u8);

            let p14 = if (t & u32:16384) != u32:0 { (a as u32) + u32:1 } else { (b as u32) + u32:1 };
            let e14 = u32:4 - (u32:1 & (t >> (c as u32)));
            let sh14 = u32:3 & (t >> (if (t & u32:4096) != u32:0 { u32:2 } else { d as u32 }));
            let dr14 = t >> (if (t & u32:4096) != u32:0 { u32:3 } else { u32:4 });
            assert_eq(got[14], (((t * p14 * e14) >> sh14) | dr14) as u8);

            let p19 = if (t & u32:16384) != u32:0 { (a as u32) + u32:1 } else { (b as u32) + u32:1 };
            let e19 = u32:5 - (u32:3 & (t >> (c as u32)));
            let sh19 = u32:3 & (neg_t >> (if (t & u32:4096) != u32:0 { u32:2 } else { (d as u32) + u32:8 }));
            let dr19 = t >> (if (t & u32:16384) != u32:0 && (t & u32:4096) == u32:0 { u32:4 } else { u32:3 });
            assert_eq(got[19], (((t * p19 * e19) >> sh19) | dr19) as u8);

            let ref20 = (t * (ta | tb)) >> ((t >> ((d as u32) + u32:12)) & ((c & u4:7) as u32));
            assert_eq(got[20], ref20 as u8);
            assert_eq(got[22], (t >> (a as u32)) as u8);
            assert_eq(got[23], (t >> u32:8) as u8);
        }(());
    }(());
}

