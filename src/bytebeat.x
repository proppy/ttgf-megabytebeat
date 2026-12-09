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

pub const N_TRACKS_16: u32 = u32:16;

// Canonical default parameter presets packed LSB-first as `{d, c, b, a}` (`u16`) for Tracks 0..15.
// Tracks 0, 1, and 3 use the LUT indices from `THE42_MASK_LUT`, `FRACTAL_M0_LUT`/`FRACTAL_M1_LUT`,
// and `ATUNE_MASK_LUT`.
pub const DEFAULT_PARAMS_16: u16[N_TRACKS_16] = u16[N_TRACKS_16]:[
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

// 16-stage restoring-division remainder step: advances `rem_in` (< divisor <= 511) across 16 MSB-first
// bits of `chunk` using a `u10` intermediate (max `r_shift = 2*510 + 1 = 1021 < 1024`, never overflows).
// Zero-guard: `divisor == 0` maps to `1` (remainder 0); XLS constant-folds this away when called with
// strictly non-zero `FRACTAL_M0_LUT` / `FRACTAL_M1_LUT` entries.
pub fn div_mod_step16(rem_in: u9, chunk: u16, divisor: u9) -> u9 {
    let div_nz = if divisor == u9:0 { u9:1 } else { divisor };
    let div10 = div_nz as u10;
    let (rem, _) = for (_, (r, c)): (u32, (u9, u16)) in u32:0..u32:16 {
        let r_shift = r ++ c[15+:u1];
        let r_next = if r_shift >= div10 { (r_shift - div10) as u9 } else { r_shift as u9 };
        (r_next, c << u16:1)
    }((rem_in, chunk));
    rem
}

pub struct FractalDivState {
    rem: u9,
    r0: u8,
}

// One phase of the 4-cycle time-shared restoring divider for `fractaltrees(t, m0, m1)`:
//   - phase 0: `m0` high 16 bits (`t[31:16]`) -> `state.rem`
//   - phase 1: `m0` low 16 bits (`t[15:0]`)  -> `state.r0`, clears `state.rem`
//   - phase 2: `m1` high 16 bits (`t[31:16]`) -> `state.rem`
//   - phase 3: `m1` low 16 bits (`t[15:0]`)  -> returns complete `(t as u8) | r0 | (r1 as u8)`
// Callers keep `t`, `m0`, and `m1` invariant across phases 0..3 (or assert `rst` to clear state).
pub fn fractaltrees_step(
    state: FractalDivState,
    t: u32,
    m0: u8,
    m1: u9,
    phase: u2,
    rst: bool,
) -> (FractalDivState, u8) {
    let rem_in = if phase[0+:u1] == u1:0 { u9:0 } else { state.rem };
    let chunk = if phase[0+:u1] == u1:0 { t[16+:u16] } else { t[0+:u16] };
    let divisor = if phase[1+:u1] == u1:0 { m0 as u9 } else { m1 };
    let rem_out = div_mod_step16(rem_in, chunk, divisor);

    let next_rem = if rst || (phase[0+:u1] == u1:1) { u9:0 } else { rem_out };
    let next_r0 = if rst {
        u8:0
    } else if phase == u2:1 {
        rem_out as u8
    } else {
        state.r0
    };
    let sample = if t == u32:0 { u8:0 } else { (t as u8) | state.r0 | (rem_out as u8) };
    (FractalDivState { rem: next_rem, r0: next_r0 }, sample)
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

// Evaluate all 16 tracks concurrently on a shared `t: u32` counter using an externally supplied
// Track 1 (`fractaltrees`) sample so `MegaBytebeat16` can time-share a single 16-stage restoring
// divider across the 4 clocks of each 8 kHz audio sample instead of instantiating 64 stages.
pub fn samples_16_with_ft(t: u32, packed_params: u16, ft_sample: u8) -> u8[N_TRACKS_16] {
    let a = packed_params[0+:u4];
    let b = packed_params[4+:u4];
    let c = packed_params[8+:u4];
    let d = packed_params[12+:u4];
    u8[N_TRACKS_16]:[
        the42melody(t, THE42_MASK_LUT[a], c as u8),
        ft_sample,
        untitleddroid(t, a, b, c, d),
        atunetoshare(t, a, b, ATUNE_MASK_LUT[c]),
        sierpinskiharmony(t, a, b, c, d),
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
    ]
}

// Evaluate all 16 tracks concurrently on a shared `t: u32` counter (enabling XLS cross-track CSE).
pub fn samples_16(t: u32, packed_params: u16) -> u8[N_TRACKS_16] {
    let a = packed_params[0+:u4];
    let c = packed_params[8+:u4];
    samples_16_with_ft(t, packed_params, fractaltrees(t, FRACTAL_M0_LUT[a], FRACTAL_M1_LUT[c]))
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
fn fractaltrees_step_4cycle_parity_test() {
    // Verify 4-cycle time-shared divider matches `fractaltrees(t, m0, m1)` bit-exact across
    // all 16 LUT entries (including m1=511), zero-guards, and u32::MAX.
    let ts = u32[8]:[
        u32:0, u32:1, u32:255, u32:256, u32:512, u32:65535, u32:0x12345678, u32:0xffffffff,
    ];
    for (idx, _): (u32, ()) in u32:0..u32:16 {
        let m0 = FRACTAL_M0_LUT[idx];
        let m1 = FRACTAL_M1_LUT[idx];
        for (ti, _): (u32, ()) in u32:0..u32:8 {
            let t = ts[ti];
            let (st0, _) = fractaltrees_step(FractalDivState { rem: u9:0, r0: u8:0 }, t, m0, m1, u2:0, false);
            let (st1, _) = fractaltrees_step(st0, t, m0, m1, u2:1, false);
            let (st2, _) = fractaltrees_step(st1, t, m0, m1, u2:2, false);
            let (_, got) = fractaltrees_step(st2, t, m0, m1, u2:3, false);
            assert_eq(got, fractaltrees(t, m0, m1));
        }(());
    }(());
    // Zero-guard parity when raw 0 divisor is passed directly.
    let t_z = u32:0x12345678;
    let (z0, _) = fractaltrees_step(FractalDivState { rem: u9:0, r0: u8:0 }, t_z, u8:0, u9:0, u2:0, false);
    let (z1, _) = fractaltrees_step(z0, t_z, u8:0, u9:0, u2:1, false);
    let (z2, _) = fractaltrees_step(z1, t_z, u8:0, u9:0, u2:2, false);
    let (_, got_z) = fractaltrees_step(z2, t_z, u8:0, u9:0, u2:3, false);
    assert_eq(got_z, fractaltrees(t_z, u8:0, u9:0));
}

#[test]
fn canonical_16_tracks_bit_exact_test() {
    // Verify all 16 tracks match canonical 32-bit C/JS expressions at DEFAULT_PARAMS_16
    // across low, mid, phrase-boundary, and u32::MAX timestamps.
    let ts = u32[10]:[
        u32:0, u32:1, u32:255, u32:1024, u32:4096, u32:16384, u32:65535,
        u32:524288, u32:2100000, u32:0xffffffff,
    ];
    for (i, _): (u32, ()) in u32:0..u32:10 {
        let t = ts[i];
        let nt = !t;
        let neg_t = nt + u32:1;

        assert_eq(samples_16(t, DEFAULT_PARAMS_16[0])[0], (t * (u32:42 & (t >> u32:10))) as u8);
        assert_eq(
            samples_16(t, DEFAULT_PARAMS_16[1])[1],
            (t | (t % u32:255) | (t % u32:257)) as u8,
        );
        assert_eq(
            samples_16(t, DEFAULT_PARAMS_16[3])[3],
            ((t * ((t >> u32:9) | (t >> u32:13))) & u32:16) as u8,
        );
        assert_eq(
            samples_16(t, DEFAULT_PARAMS_16[5])[5],
            (t * (((t >> u32:12) | (t >> u32:8)) & (u32:63 & (t >> u32:4)))) as u8,
        );
        assert_eq(
            samples_16(t, DEFAULT_PARAMS_16[6])[6],
            (((t * ((t >> u32:8) | (t >> u32:9))) & u32:46 & (t >> u32:8)) ^
             ((t & (t >> u32:13)) | (t >> u32:6))) as u8,
        );
        assert_eq(
            samples_16(t, DEFAULT_PARAMS_16[7])[7],
            ((t * ((u32:3 + (u32:1 ^ ((t >> u32:10) & u32:5))) *
                   (u32:5 + (u32:3 & (t >> u32:14))))) >> ((t >> u32:8) & u32:3)) as u8,
        );
        assert_eq(
            samples_16(t, DEFAULT_PARAMS_16[8])[8],
            ((t * ((u32:0xca98ca98 >> ((t >> u32:9) & u32:30)) & u32:15)) | (t >> u32:8)) as u8,
        );
        let exp9 = if (t & u32:4096) != u32:0 {
            ((t * (t ^ (t % u32:255))) | (t >> u32:4)) >> u32:1
        } else {
            (t >> u32:3) | (if (t & u32:8192) != u32:0 { t << u32:2 } else { t })
        };
        assert_eq(samples_16(t, DEFAULT_PARAMS_16[9])[9], exp9 as u8);
        assert_eq(
            samples_16(t, DEFAULT_PARAMS_16[10])[10],
            ((((t >> u32:7) | t | (t >> u32:6)) * u32:10) +
             (u32:4 * ((t & (t >> u32:13)) | (t >> u32:6)))) as u8,
        );
        let exp11 = (((t * (u32:4 | (u32:7 & (t >> u32:13)))) >> ((nt >> u32:11) & u32:1)) & u32:128) +
                    ((t * ((t >> u32:11) & (t >> u32:13)) * ((nt >> u32:9) & u32:3)) & u32:127);
        assert_eq(samples_16(t, DEFAULT_PARAMS_16[11])[11], exp11 as u8);
        let sh12 = (u32:4 - (u32:1 ^ (u32:7 & (t >> u32:19)))) & u32:31;
        let exp12 = ((t << u32:1) ^ (((t << u32:1) + (t >> u32:7)) & (t >> u32:12))) |
                    (t >> sh12) | (t >> u32:7);
        assert_eq(samples_16(t, DEFAULT_PARAMS_16[12])[12], exp12 as u8);
        let m13 = (if (t & u32:4096) != u32:0 {
            if (t & u32:65535) < u32:59392 { u32:7 } else { t & u32:7 }
        } else { u32:16 }) + (u32:1 & (t >> u32:14));
        let sh13_0 = u32:3 & (neg_t >> (if (t & u32:2048) != u32:0 { u32:2 } else { u32:10 }));
        let sh13_1 = if (t & u32:16384) != u32:0 {
            if (t & u32:4096) != u32:0 { u32:10 } else { u32:3 }
        } else { u32:2 };
        assert_eq(samples_16(t, DEFAULT_PARAMS_16[13])[13], (((t * m13) >> sh13_0) | (t >> sh13_1)) as u8);
        let p14 = if (t & u32:16384) != u32:0 { u32:6 } else { u32:5 };
        let e14 = u32:4 - (u32:1 & (t >> u32:8));
        let sh14 = u32:3 & (t >> (if (t & u32:4096) != u32:0 { u32:2 } else { u32:9 }));
        let dr14 = t >> (if (t & u32:4096) != u32:0 { u32:3 } else { u32:4 });
        assert_eq(samples_16(t, DEFAULT_PARAMS_16[14])[14], (((t * p14 * e14) >> sh14) | dr14) as u8);
        assert_eq(
            samples_16(t, DEFAULT_PARAMS_16[15])[15],
            (((t >> u32:9) & (u32:2 * t) & (u32:10 * t)) | ((t >> u32:5) & (u32:6 * t))) as u8,
        );
    }(());
}

#[test]
fn narrowed_16_tracks_boundary_params_test() {
    // Verify narrowed Tracks 7, 9, 11, 12, 13, 14 match 32-bit parameterized references at extreme params.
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
            let got = samples_16(t, p);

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
        }(());
    }(());
}

