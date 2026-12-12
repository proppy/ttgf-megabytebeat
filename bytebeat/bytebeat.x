// Copyright 2025 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Canonical 8-bit bytebeat synthesizer formulas shared across tracks.
//
// Each track is a self-contained struct + `impl` owning its `DEFAULT_PARAMS`,
// optional 16-entry parameter LUT(s), and `sample(t: u32, p: Params) -> u8`.
// `samples<N_TRACKS>` slices `all_samples(t, Params::unpack(packed_params))`;
// XLS `opt_main` dead-code-eliminates tracks `>= N_TRACKS` (e.g. TT `N_TRACKS = 5`).

import std;

pub const N_TRACKS_24: u32 = u32:24;

// Four 5-bit CV parameters (0..15 in 4-bit ADC mode via `unpack`; 0..31 in 8-bit ADC mode via `unpack_8b_hi`).
pub struct Params {
    a: u5,
    b: u5,
    c: u5,
    d: u5,
}

impl Params {
    pub fn unpack(packed: u16) -> Params {
        Params {
            a: packed[0+:u4] as u5,
            b: packed[4+:u4] as u5,
            c: packed[8+:u4] as u5,
            d: packed[12+:u4] as u5,
        }
    }

    pub fn unpack_8b_hi(params_8b: u32) -> Params {
        Params {
            a: params_8b[3+:u5],
            b: params_8b[11+:u5],
            c: params_8b[19+:u5],
            d: params_8b[27+:u5],
        }
    }
}

// Four 4-bit shift parameters (0..15 in both 4-bit and 8-bit ADC modes via top nibble) used on the
// 13 tracks whose right-shifts would otherwise overflow >= 32 or silence the upper 50% CV travel.
pub struct Params4b {
    a: u4,
    b: u4,
    c: u4,
    d: u4,
}

impl Params4b {
    pub fn unpack(packed: u16) -> Params4b {
        Params4b {
            a: packed[0+:u4],
            b: packed[4+:u4],
            c: packed[8+:u4],
            d: packed[12+:u4],
        }
    }

    pub fn unpack_8b_hi(params_8b: u32) -> Params4b {
        Params4b {
            a: params_8b[4+:u4],
            b: params_8b[12+:u4],
            c: params_8b[20+:u4],
            d: params_8b[28+:u4],
        }
    }
}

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

// -----------------------------------------------------------------------------
// Side A (Tracks 0..7): 5 Tiny Tapeout hits (LUTs on 0/1/3) + 3 canonical 2011
// -----------------------------------------------------------------------------

// Track 0: the 42 melody — `t*(42&t>>10)` (people on irc, 2011)
pub struct The42Melody {}

impl The42Melody {
    pub const DEFAULT_PARAMS: u16 = u16:0x0a2a;  // a=10->42, b=2, c=10, d=0
    // Strictly ascending 16-entry mask LUT, zero dead zones, canonical 42 at index 10.
    pub const MASK_LUT: u8[16] = u8[16]:[
        14, 18, 21, 23, 26, 29, 30, 35, 37, 39, 42, 46, 54, 63, 123, 255,
    ];

    pub fn eval(t: u32, mask: u8, shift: u4) -> u8 {
        let s = t * ((mask as u32) & (t >> (shift as u32)));
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        The42Melody::eval(t, The42Melody::MASK_LUT[p.a as u4], p.c as u4)
    }
}

// Track 1: fractal trees — `t|t%255|t%257` (danharaj, 2011)
pub struct FractalTrees {}

impl FractalTrees {
    pub const DEFAULT_PARAMS: u16 = u16:0x0a0f;  // a=15->255, b=0, c=10->257, d=0
    // Strictly ascending odd non-pow2 moduli, canonical (255, 257) at (15, 10).
    pub const M0_LUT: u8[16] = u8[16]:[
        3, 5, 7, 15, 31, 63, 85, 113, 127, 171, 191, 223, 241, 251, 253, 255,
    ];
    pub const M1_LUT: u9[16] = u9[16]:[
        9, 17, 33, 65, 97, 129, 161, 193, 225, 251, 257, 259, 271, 319, 385, 511,
    ];

    pub fn eval(t: u32, m0: u8, m1: u9) -> u8 {
        // Guard against divide-by-zero when callers pass raw 0 (maps to mod 1 -> remainder 0;
        // XLS constant-folds this away when callers pass strictly non-zero LUT entries).
        let m0_nz = if m0 == u8:0 { u8:1 } else { m0 };
        let m1_nz = if m1 == u9:0 { u9:1 } else { m1 };
        let (_, r0) = std::iterative_div_mod(t, m0_nz);
        let (_, r1) = std::iterative_div_mod(t, m1_nz);
        let s = t | (r0 as u32) | (r1 as u32);
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        FractalTrees::eval(t, FractalTrees::M0_LUT[p.a as u4], FractalTrees::M1_LUT[p.c as u4])
    }
}

// Track 2: untitled — `t>>6&1?t>>5:-t>>4` (droid, 2011)
pub struct UntitledDroid {}

impl UntitledDroid {
    pub const DEFAULT_PARAMS: u16 = u16:0x4516;  // a=6, b=1, c=5, d=4

    pub fn sample(t: u32, p: Params) -> u8 {
        let cond0 = (t >> (p.a as u32)) & (p.b as u32);
        let p0 = t >> (p.c as u32);
        let p1 = ((!t) + u32:1) >> (p.d as u32);
        let s = if cond0 != u32:0 { p0 } else { p1 };
        s as u8
    }
}

// Track 3: a tune to share — `t*(t>>9|t>>13)&16` (Niklas_Roy, 2011)
pub struct ATuneToShare {}

impl ATuneToShare {
    pub const DEFAULT_PARAMS: u16 = u16:0x00d9;  // a=9, b=13, c=0->16, d=0
    // Strictly ascending 16-entry mask LUT, canonical 16 at index 0 and 123 at index 10.
    pub const MASK_LUT: u8[16] = u8[16]:[
        16, 24, 32, 46, 55, 63, 64, 85, 96, 111, 123, 127, 160, 192, 219, 255,
    ];

    pub fn eval(t: u32, a: u4, b: u4, mask: u8) -> u8 {
        let s = (t * ((t >> (a as u32)) | (t >> (b as u32)))) & (mask as u32);
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        ATuneToShare::eval(t, p.a as u4, p.b as u4, ATuneToShare::MASK_LUT[p.c as u4])
    }
}

// Track 4: sierpinski harmony — `(t*5&t>>7)|(t*3&t>>10)` (miiro / viznut, 2011)
pub struct SierpinskiHarmony {}

impl SierpinskiHarmony {
    pub const DEFAULT_PARAMS: u16 = u16:0xa375;  // a=5, b=7, c=3, d=10

    pub fn eval(t: u32, a: u5, b: u4, c: u5, d: u4) -> u8 {
        let s = ((t * (a as u32)) & (t >> (b as u32))) |
                ((t * (c as u32)) & (t >> (d as u32)));
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        SierpinskiHarmony::eval(t, p.a, p.b as u4, p.c, p.d as u4)
    }
}

// Track 5: Algorithmic Symphony #1 — `t*(((t>>12)|(t>>8))&(63&(t>>4)))` (viznut, 2011-09-18)
pub struct ViznutOrig {}

impl ViznutOrig {
    pub const DEFAULT_PARAMS: u16 = u16:0xf48c;  // a=12, b=8, c=4, d=15

    pub fn eval(t: u32, a: u4, b: u4, c: u4, mask: u8) -> u8 {
        let ta = (t >> (a as u32)) as u8;
        let tb = (t >> (b as u32)) as u8;
        let tc = (t >> (c as u32)) as u8;
        let s = (t as u8) * ((ta | tb) & (mask & tc));
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        ViznutOrig::eval(t, p.a as u4, p.b as u4, p.c as u4, (((p.d as u4) as u8) << u8:2) | u8:3)
    }
}

// Track 6: Lost in Space — `((t*(t>>8|t>>9)&46&t>>8))^(t&t>>13|t>>6)` (xpansive, 2011-09-29)
pub struct LostInSpace {}

impl LostInSpace {
    pub const DEFAULT_PARAMS: u16 = u16:0xbd98;  // a=8, b=9, c=13, d=11

    pub fn eval(t: u32, a: u5, b: u5, c: u5, mask: u8) -> u8 {
        let t0 = t as u8;
        let ta = (t >> (a as u32)) as u8;
        let tb = (t >> (b as u32)) as u8;
        let tc = (t >> (c as u32)) as u8;
        let s = ((t0 * (ta | tb)) & mask & ta) ^ ((t0 & tc) | ((t >> u32:6) as u8));
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        LostInSpace::eval(t, p.a, p.b, p.c, (((p.d as u4) as u8) << u8:2) | u8:2)
    }
}

// Track 7: Another Attempt at Melody Construction — `(t*((3+(1^t>>10&5))*(5+(3&t>>14))))>>(t>>8&3)` (viznut, 2011)
pub struct ViznutMelody {}

impl ViznutMelody {
    pub const DEFAULT_PARAMS: u16 = u16:0xe4a2;  // a=2, b=10, c=4, d=14

    pub fn sample(t: u32, p: Params) -> u8 {
        // p0 <= 32 + 5 = 37 (u6), p1 <= 32 + 3 = 35 (u6) -> m <= 1295 (u11).
        // Final shift sh in [0..3] only observes bits [10:0] of t * m -> exact u11 narrow multiply.
        let p0 = ((p.a as u6) + u6:1) + (u6:1 ^ (((t >> (p.b as u32))[0+:u3] & u3:5) as u6));
        let p1 = ((p.c as u6) + u6:1) + ((t >> (p.d as u32))[0+:u2] as u6);
        let m = (p0 as u11) * (p1 as u11);
        let sh = t[8+:u2] as u11;
        let s = (t[0+:u11] * m) >> sh;
        s as u8
    }
}

// -----------------------------------------------------------------------------
// Side B (Tracks 8..15): 5 canonical 2011 + 3 Dollchan R=2 hits
// -----------------------------------------------------------------------------

// Track 8: CA98 Packed-Hex Sequencer — `t*(0xCA98CA98>>(t>>9&30)&15)|t>>8` (rrrola / ryg, 2011-10-04)
pub struct RrrolaCa98 {}

impl RrrolaCa98 {
    pub const DEFAULT_PARAMS: u16 = u16:0xca98;  // a=8, b=9, c=10, d=12

    pub fn eval(t: u32, pat32: u32) -> u8 {
        let sh = ((t >> u32:9) & u32:30) as u5;
        let note = ((pat32 >> sh) & u32:15) as u8;
        let s = ((t as u8) * note) | ((t >> u32:8) as u8);
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        let pat16 = (p.d as u4) ++ (p.c as u4) ++ (p.b as u4) ++ (p.a as u4);
        RrrolaCa98::eval(t, pat16 ++ pat16)
    }
}

// Track 9: Street Surfer — `(t&4096)?((t*(t^t%255)|(t>>4))>>1):(t>>3)|((t&8192)?t<<2:t)` (skurk, raer, 2011-09-30)
pub struct StreetSurfer {}

impl StreetSurfer {
    pub const DEFAULT_PARAMS: u16 = u16:0x2384;  // a=4, b=8, c=3, d=2

    pub fn eval(t: u32, a: u4, b: u4, c: u4, d: u5) -> u8 {
        let gate0 = ((t >> ((b as u32) + u32:4)) & u32:1) != u32:0;
        let gate1 = ((t >> ((b as u32) + u32:5)) & u32:1) != u32:0;
        let t9 = t[0+:u9];
        let m9 = mod255_u32(t)[0+:u9];
        let hi_branch = (((t9 * (t9 ^ m9)) | (t >> (a as u32))[0+:u9]) >> u9:1) as u8;
        let lo_shift = (t as u8) << ((d & u5:3) as u8);
        let lo_branch = ((t >> (c as u32)) as u8) | (if gate1 { lo_shift } else { t as u8 });
        let s = if gate0 { hi_branch } else { lo_branch };
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        StreetSurfer::eval(t, p.a as u4, p.b as u4, p.c as u4, p.d)
    }
}

// Track 10: Combined xpansive + varjohukka — `(t>>7|t|t>>6)*10+4*(t&t>>13|t>>6)` (viznut, 2011-09-30)
pub struct ViznutXpansiveVarjo {}

impl ViznutXpansiveVarjo {
    pub const DEFAULT_PARAMS: u16 = u16:0x9d67;  // a=7, b=6, c=13, d=9

    pub fn sample(t: u32, p: Params) -> u8 {
        let t0 = t as u8;
        let ta = (t >> (p.a as u32)) as u8;
        let tb = (t >> (p.b as u32)) as u8;
        let tc = (t >> (p.c as u32)) as u8;
        let s = ((ta | t0 | tb) * ((p.d as u8) + u8:1)) + (((t0 & tc) | tb) << u8:2);
        s as u8
    }
}

// Track 11: Stimmer's Melody — `(t*(4|7&t>>13)>>((~t>>11)&1)&128)+(t*(t>>11&t>>13)*((~t>>9)&3)&127)` (stimmer, 2011-10-03)
pub struct StimmerMelody {}

impl StimmerMelody {
    pub const DEFAULT_PARAMS: u16 = u16:0x39bd;  // a=13, b=11, c=9, d=3

    pub fn sample(t: u32, p: Params) -> u8 {
        let ta = (t >> (p.a as u32)) as u8;
        let tb = (t >> (p.b as u32)) as u8;
        let nt = !t;
        let dm = if p.d == u5:0 { u8:1 } else { p.d as u8 };
        let ntb_bit = ((nt >> (p.b as u32))[0+:u1]) as u9;
        let ntc5 = ((nt >> (p.c as u32))[0+:u5]) as u8;
        let m0 = (u8:4 | (u8:7 & ta)) as u9;
        let v0 = (((t[0+:u9] * m0) >> ntb_bit) as u8) & u8:128;
        let v1 = ((t as u8) * (tb & ta) * (ntc5 & dm)) & u8:127;
        let s = v0 + v1;
        s as u8
    }
}

// Track 12: Crowd — `((t<<1)^((t<<1)+(t>>7)&t>>12))|t>>(4-(1^7&(t>>19)))|t>>7` (kragen / erlehmann, 2011-12-01)
pub struct Crowd {}

impl Crowd {
    pub const DEFAULT_PARAMS: u16 = u16:0xb4c7;  // a=7, b=12, c=4, d=11

    pub fn eval(t: u32, a: u4, b: u4, c: u4, d: u4) -> u8 {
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

    pub fn sample(t: u32, p: Params) -> u8 {
        Crowd::eval(t, p.a as u4, p.b as u4, p.c as u4, p.d as u4)
    }
}

// Track 13: Neurofunk — `t*((t&4096?t%65536<59392?7:t&7:16)+(1&t>>14))>>(3&-t>>(t&2048?2:10))|t>>(t&16384?t&4096?10:3:2)` (SthephanShi, 2022)
pub struct Neurofunk {}

impl Neurofunk {
    pub const DEFAULT_PARAMS: u16 = u16:0x3af6;  // a=6, b=15, c=10, d=3

    pub fn sample(t: u32, p: Params) -> u8 {
        let neg_t = (!t) + u32:1;
        let base_m = if t[12+:u1] != u1:0 {
            if t[0+:u16] < u16:59392 {
                (p.a as u6) + u6:1
            } else {
                t[0+:u3] as u6
            }
        } else {
            (p.b as u6) + u6:1
        };
        let mult = base_m + (t[14+:u1] as u6);
        let sh0_src = if t[11+:u1] != u1:0 { u5:2 } else { p.c };
        let sh0 = ((neg_t >> (sh0_src as u32)) & u32:3) as u11;
        let sh1 = if t[14+:u1] != u1:0 {
            if t[12+:u1] != u1:0 { p.c } else { p.d & u5:7 }
        } else {
            u5:2
        };
        let v0 = ((t[0+:u11] * (mult as u11)) >> sh0) as u8;
        let v1 = (t >> (sh1 as u32)) as u8;
        let s = v0 | v1;
        s as u8
    }
}

// Track 14: Aliens encounter + drums — `t*(t&16384?6:5)*(4-(1&t>>8))>>(3&t>>(t&4096?2:9))|t>>(t&4096?3:4)` (SthephanShi, 2017)
pub struct AliensEncounterDrums {}

impl AliensEncounterDrums {
    pub const DEFAULT_PARAMS: u16 = u16:0x9845;  // a=5, b=4, c=8, d=9

    pub fn sample(t: u32, p: Params) -> u8 {
        let pitch = if t[14+:u1] != u1:0 { (p.a as u6) + u6:1 } else { (p.b as u6) + u6:1 };
        let env_odd = ((t >> (p.c as u32)) & u32:1) != u32:0;
        // env is 3 (when env_odd) or 4 (otherwise): pitch <= 32 -> pe <= 128 (u8).
        let p8 = pitch as u8;
        let pe = if env_odd { (p8 << u8:1) + p8 } else { p8 << u8:2 };
        let sh_src = if t[12+:u1] != u1:0 { u32:2 } else { p.d as u32 };
        let sh = ((t >> sh_src) & u32:3) as u11;
        let dr = if t[12+:u1] != u1:0 { t[3+:u8] } else { t[4+:u8] };
        let s = (((t[0+:u11] * (pe as u11)) >> sh) as u8) | dr;
        s as u8
    }
}

// Track 15: Child swings — `t>>9&2*t&10*t|t>>5&6*t` (SthephanShi, Dollchan R=2)
pub struct ChildSwings {}

impl ChildSwings {
    pub const DEFAULT_PARAMS: u16 = u16:0x5599;  // a=9, b=9, c=5, d=5

    pub fn eval(t: u32, a: u4, b: u5, c: u4, d: u5) -> u8 {
        let t0 = t as u8;
        let v0 = ((t >> (a as u32)) as u8) & (t0 << u8:1) & (t0 * ((b as u8) + u8:1));
        let v1 = ((t >> (c as u32)) as u8) & (t0 * ((d as u8) + u8:1));
        let s = v0 | v1;
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        ChildSwings::eval(t, p.a as u4, p.b, p.c as u4, p.d)
    }
}

// -----------------------------------------------------------------------------
// Bonus + DMM (Tracks 16..23): 4 vetted bonus + 2 1st-video classics + 2 DMM
// -----------------------------------------------------------------------------

// Track 16 (Bonus 0): Sierpinski Drums — `(t*9&t>>4|t*5&t>>7|t*3&t/1024)-1` (stephth, 2011)
pub struct StephthDrums {}

impl StephthDrums {
    pub const DEFAULT_PARAMS: u16 = u16:0xa248;  // a=8, b=4, c=2, d=10

    pub fn sample(t: u32, p: Params) -> u8 {
        let t0 = t as u8;
        let v0 = (t0 * ((p.a as u8) + u8:1)) & ((t >> u32:4) as u8);
        let v1 = (t0 * ((p.b as u8) + u8:1)) & ((t >> u32:7) as u8);
        let v2 = (t0 * ((p.c as u8) + u8:1)) & ((t >> (p.d as u32)) as u8);
        let s = (v0 | v1 | v2) - u8:1;
        s as u8
    }
}

// Track 17 (Bonus 1): Tejeez 123 — `t*(((t>>11)&(t>>8))&(123&(t>>3)))` (tejeez, 2011, 1st Video #4)
pub struct Tejeez123 {}

impl Tejeez123 {
    pub const DEFAULT_PARAMS: u16 = u16:0xf38b;  // a=11, b=8, c=3, d=15

    pub fn eval(t: u32, a: u4, b: u4, c: u4, mask: u8) -> u8 {
        let ta = (t >> (a as u32)) as u8;
        let tb = (t >> (b as u32)) as u8;
        let tc = (t >> (c as u32)) as u8;
        let s = (t as u8) * ((ta & tb) & (mask & tc));
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        Tejeez123::eval(t, p.a as u4, p.b as u4, p.c as u4, (((p.d as u4) as u8) << u8:3) | u8:3)
    }
}

// Track 18 (Bonus 2): The 8-Bit Echo — `(t-(t>>4&t>>8)&t>>12)-1` (r/bytebeat, 2014, 0-mul)
pub struct EightBitEcho {}

impl EightBitEcho {
    pub const DEFAULT_PARAMS: u16 = u16:0x0c84;  // a=4, b=8, c=12, d=0

    pub fn eval(t: u32, a: u4, b: u4, c: u4, d: u5) -> u8 {
        let ta = (t >> (a as u32)) as u8;
        let tb = (t >> (b as u32)) as u8;
        let tc = (t >> (c as u32)) as u8;
        let s = (((t as u8) - (ta & tb)) & tc) - ((d as u8) + u8:1);
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        EightBitEcho::eval(t, p.a as u4, p.b as u4, p.c as u4, p.d)
    }
}

// Track 19 (Bonus 3): Hard Level — `t*(t&16384?7:5)*(5-(3&t>>8))>>(3&-t>>(t&4096?2:16))|t>>(t&16384?t&4096?3:4:3)` (SthephanShi, 2017)
pub struct HardLevel {}

impl HardLevel {
    pub const DEFAULT_PARAMS: u16 = u16:0x8846;  // a=6, b=4, c=8, d=8

    pub fn eval(t: u32, a: u5, b: u5, c: u4, d: u4) -> u8 {
        // pitch in [1..32], e in [2..5] -> pe <= 160 (u8). Shift in [0..3] -> exact u11 narrow multiply.
        let neg_t = (!t) + u32:1;
        let pitch = if t[14+:u1] != u1:0 { (a as u6) + u6:1 } else { (b as u6) + u6:1 };
        let e = u5:5 - (((t >> (c as u32)) as u5) & u5:3);
        let pe = (pitch as u8) * (e as u8);
        let sh_src = if t[12+:u1] != u1:0 { u32:2 } else { (d as u32) + u32:8 };
        let sh = ((neg_t >> sh_src) & u32:3) as u11;
        let dr = if t[14+:u1] != u1:0 && t[12+:u1] == u1:0 { t[4+:u8] } else { t[3+:u8] };
        let s = (((t[0+:u11] * (pe as u11)) >> sh) as u8) | dr;
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        HardLevel::eval(t, p.a, p.b, p.c as u4, p.d as u4)
    }
}

// Track 20 (Bonus 4): 1st Video #2 — `(t*(t>>5|t>>8))>>(t>>16)` (tejeez, 2011; shift masked by c&7)
pub struct Tejeez1st {}

impl Tejeez1st {
    pub const DEFAULT_PARAMS: u16 = u16:0x4785;  // a=5, b=8, c=7, d=4

    pub fn eval(t: u32, a: u4, b: u4, c: u5, d: u4) -> u8 {
        // Shift in [0..7] observes bits [14:0] of `t * (ta | tb)` -> exact u15 narrow multiply.
        let ta = (t >> (a as u32))[0+:u15];
        let tb = (t >> (b as u32))[0+:u15];
        let sh_mask = (c & u5:7) as u32;
        let sh = ((t >> ((d as u32) + u32:12)) & sh_mask) as u15;
        let s = (t[0+:u15] * (ta | tb)) >> sh;
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        Tejeez1st::eval(t, p.a as u4, p.b as u4, p.c, p.d as u4)
    }
}

// Track 21 (Bonus 5): 1st Video #3 — `t*((t>>9|t>>13)&25&t>>6)` (visy, 2011)
pub struct Visy1st {}

impl Visy1st {
    pub const DEFAULT_PARAMS: u16 = u16:0x66d9;  // a=9, b=13, c=6, d=6

    pub fn eval(t: u32, a: u4, b: u4, c: u4, mask: u8) -> u8 {
        let ta = (t >> (a as u32)) as u8;
        let tb = (t >> (b as u32)) as u8;
        let tc = (t >> (c as u32)) as u8;
        let s = (t as u8) * ((ta | tb) & mask & tc);
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        Visy1st::eval(t, p.a as u4, p.b as u4, p.c as u4, (((p.d as u4) as u8) << u8:2) | u8:1)
    }
}

// Track 22 (Bonus 6): DMM / scope sawtooth ramp — `(t >> a) as u8` (`a=0` -> 31.25 Hz full-speed sweep)
pub struct DmmRamp {}

impl DmmRamp {
    pub const DEFAULT_PARAMS: u16 = u16:0x0000;  // a=0 -> t as u8; a=1..15 -> t >> a

    pub fn eval(t: u32, a: u4) -> u8 {
        let s = t >> (a as u32);
        s as u8
    }

    pub fn sample(t: u32, p: Params) -> u8 {
        DmmRamp::eval(t, p.a as u4)
    }
}

// Track 23 (Bonus 7): DMM grain-stepped DC staircase — `t[8+:u8]` (holds DC in step_mode=1, +1 LSB per step_in)
pub struct DmmStaircase {}

impl DmmStaircase {
    pub const DEFAULT_PARAMS: u16 = u16:0x0000;  // t[8+:u8] grain-stepped DMM DC staircase

    pub fn sample(t: u32, _p: Params) -> u8 {
        t[8+:u8]
    }
}

// -----------------------------------------------------------------------------
// Track catalog arrays & parametric slice entry point
// -----------------------------------------------------------------------------

pub const DEFAULT_PARAMS_24: u16[N_TRACKS_24] = u16[N_TRACKS_24]:[
    The42Melody::DEFAULT_PARAMS,
    FractalTrees::DEFAULT_PARAMS,
    UntitledDroid::DEFAULT_PARAMS,
    ATuneToShare::DEFAULT_PARAMS,
    SierpinskiHarmony::DEFAULT_PARAMS,
    ViznutOrig::DEFAULT_PARAMS,
    LostInSpace::DEFAULT_PARAMS,
    ViznutMelody::DEFAULT_PARAMS,
    RrrolaCa98::DEFAULT_PARAMS,
    StreetSurfer::DEFAULT_PARAMS,
    ViznutXpansiveVarjo::DEFAULT_PARAMS,
    StimmerMelody::DEFAULT_PARAMS,
    Crowd::DEFAULT_PARAMS,
    Neurofunk::DEFAULT_PARAMS,
    AliensEncounterDrums::DEFAULT_PARAMS,
    ChildSwings::DEFAULT_PARAMS,
    StephthDrums::DEFAULT_PARAMS,
    Tejeez123::DEFAULT_PARAMS,
    EightBitEcho::DEFAULT_PARAMS,
    HardLevel::DEFAULT_PARAMS,
    Tejeez1st::DEFAULT_PARAMS,
    Visy1st::DEFAULT_PARAMS,
    DmmRamp::DEFAULT_PARAMS,
    DmmStaircase::DEFAULT_PARAMS,
];

// Full 24-track sample array; `opt_main` dead-code-eliminates tracks >= `N_TRACKS` after slicing.
pub fn all_samples(t: u32, p: Params) -> u8[N_TRACKS_24] {
    [
        The42Melody::sample(t, p),
        FractalTrees::sample(t, p),
        UntitledDroid::sample(t, p),
        ATuneToShare::sample(t, p),
        SierpinskiHarmony::sample(t, p),
        ViznutOrig::sample(t, p),
        LostInSpace::sample(t, p),
        ViznutMelody::sample(t, p),
        RrrolaCa98::sample(t, p),
        StreetSurfer::sample(t, p),
        ViznutXpansiveVarjo::sample(t, p),
        StimmerMelody::sample(t, p),
        Crowd::sample(t, p),
        Neurofunk::sample(t, p),
        AliensEncounterDrums::sample(t, p),
        ChildSwings::sample(t, p),
        StephthDrums::sample(t, p),
        Tejeez123::sample(t, p),
        EightBitEcho::sample(t, p),
        HardLevel::sample(t, p),
        Tejeez1st::sample(t, p),
        Visy1st::sample(t, p),
        DmmRamp::sample(t, p),
        DmmStaircase::sample(t, p),
    ]
}

// Evaluate `N_TRACKS` tracks concurrently on a shared `t: u32` counter (enabling XLS cross-track CSE).
pub fn samples<N_TRACKS: u32>(t: u32, packed_params: u16) -> u8[N_TRACKS] {
    array_slice(all_samples(t, Params::unpack(packed_params)), u32:0, u8[N_TRACKS]:[u8:0, ...])
}

// Target-agnostic resolved bytebeat parameter bundle for all 24 tracks:
//   - `base`: 4x 5-bit parameters for unaffected tracks & non-shift multipliers (0..15 in 4b, 0..31 in 8b)
//   - `sh`: 4x 4-bit shift parameters (0..15 in both 4b and 8b) for the 13 tracks whose shifts would
//     otherwise overflow >= 32 (T9, T12, T19, T20) or silence the upper 50% CV travel (T0, T3, T4,
//     T5, T15, T17, T18, T20, T21, T22)
//   - Per-formula wide parameters (mask/modulus/pattern) for T0, T1, T3, T5, T6, T8, T17, T21.
pub struct SynthParams {
    base: Params,
    sh: Params4b,
    t0_mask: u8,
    t1_m0: u8,
    t1_m1: u9,
    t3_mask: u8,
    t5_d8: u8,
    t6_d8: u8,
    t8_pat32: u32,
    t17_d8: u8,
    t21_d8: u8,
}

impl SynthParams {
    pub fn from_4b(packed: u16) -> SynthParams {
        let base = Params::unpack(packed);
        let sh = Params4b::unpack(packed);
        SynthParams {
            base,
            sh,
            t0_mask: The42Melody::MASK_LUT[sh.a],
            t1_m0: FractalTrees::M0_LUT[sh.a],
            t1_m1: FractalTrees::M1_LUT[sh.c],
            t3_mask: ATuneToShare::MASK_LUT[sh.c],
            t5_d8: ((sh.d as u8) << u8:2) | u8:3,
            t6_d8: ((sh.d as u8) << u8:2) | u8:2,
            t8_pat32: packed ++ packed,
            t17_d8: ((sh.d as u8) << u8:3) | u8:3,
            t21_d8: ((sh.d as u8) << u8:2) | u8:1,
        }
    }

    pub fn from_8b(params_8b: u32) -> SynthParams {
        let p0 = params_8b[0+:u8];
        let p2 = params_8b[16+:u8];
        let p3 = params_8b[24+:u8];
        SynthParams {
            base: Params::unpack_8b_hi(params_8b),
            sh: Params4b::unpack_8b_hi(params_8b),
            t0_mask: p0,
            t1_m0: p0,
            t1_m1: (p2 as u9) + u9:2,
            t3_mask: p2,
            t5_d8: p3,
            t6_d8: p3,
            t8_pat32: params_8b,
            t17_d8: p3,
            t21_d8: p3,
        }
    }
}

// Evaluate all 24 tracks from a resolved `SynthParams` bundle (single shared datapath per track;
// `opt_main` dead-code-eliminates tracks >= `N_TRACKS` after slicing).
pub fn all_samples_with(t: u32, sp: SynthParams) -> u8[N_TRACKS_24] {
    [
        The42Melody::eval(t, sp.t0_mask, sp.sh.c),
        FractalTrees::eval(t, sp.t1_m0, sp.t1_m1),
        UntitledDroid::sample(t, sp.base),
        ATuneToShare::eval(t, sp.sh.a, sp.sh.b, sp.t3_mask),
        SierpinskiHarmony::eval(t, sp.base.a, sp.sh.b, sp.base.c, sp.sh.d),
        ViznutOrig::eval(t, sp.sh.a, sp.sh.b, sp.sh.c, sp.t5_d8),
        LostInSpace::eval(t, sp.base.a, sp.base.b, sp.base.c, sp.t6_d8),
        ViznutMelody::sample(t, sp.base),
        RrrolaCa98::eval(t, sp.t8_pat32),
        StreetSurfer::eval(t, sp.sh.a, sp.sh.b, sp.sh.c, sp.base.d),
        ViznutXpansiveVarjo::sample(t, sp.base),
        StimmerMelody::sample(t, sp.base),
        Crowd::eval(t, sp.sh.a, sp.sh.b, sp.sh.c, sp.sh.d),
        Neurofunk::sample(t, sp.base),
        AliensEncounterDrums::sample(t, sp.base),
        ChildSwings::eval(t, sp.sh.a, sp.base.b, sp.sh.c, sp.base.d),
        StephthDrums::sample(t, sp.base),
        Tejeez123::eval(t, sp.sh.a, sp.sh.b, sp.sh.c, sp.t17_d8),
        EightBitEcho::eval(t, sp.sh.a, sp.sh.b, sp.sh.c, sp.base.d),
        HardLevel::eval(t, sp.base.a, sp.base.b, sp.sh.c, sp.sh.d),
        Tejeez1st::eval(t, sp.sh.a, sp.sh.b, sp.base.c, sp.sh.d),
        Visy1st::eval(t, sp.sh.a, sp.sh.b, sp.sh.c, sp.t21_d8),
        DmmRamp::eval(t, sp.sh.a),
        DmmStaircase::sample(t, sp.base),
    ]
}

pub fn samples_with<N_TRACKS: u32>(t: u32, sp: SynthParams) -> u8[N_TRACKS] {
    array_slice(all_samples_with(t, sp), u32:0, u8[N_TRACKS]:[u8:0, ...])
}

// -----------------------------------------------------------------------------
// Unit tests
// -----------------------------------------------------------------------------

#[test]
fn fractaltrees_mod_test() {
    // Verify zero-guards (m0 == 0 -> 1, m1 == 0 -> 1) and iterative_div_mod parity with %.
    for (t, _): (u32, ()) in u32:0..u32:64 {
        for (m0, _): (u8, ()) in u8:0..u8:8 {
            let m0_nz = if m0 == u8:0 { u32:1 } else { m0 as u32 };
            let expected = (t | (t % m0_nz) | (t % u32:257)) as u8;
            assert_eq(FractalTrees::eval(t, m0, u9:257), expected);
        }(());
        assert_eq(FractalTrees::eval(t, u8:255, u9:0), (t | (t % u32:255)) as u8);
    }(());
    // Large t with canonical divisors (255, 257).
    let t_hi = u32:0x12345678;
    let canon_hi = (t_hi | (t_hi % u32:255) | (t_hi % u32:257)) as u8;
    assert_eq(FractalTrees::eval(t_hi, FractalTrees::M0_LUT[15], FractalTrees::M1_LUT[10]), canon_hi);
}

#[test]
fn lut_invariants_test() {
    // Canonical entries at documented indices.
    assert_eq(The42Melody::MASK_LUT[10], u8:42);
    assert_eq(The42Melody::MASK_LUT[14], u8:123);
    assert_eq(The42Melody::MASK_LUT[15], u8:255);
    assert_eq(FractalTrees::M0_LUT[15], u8:255);
    assert_eq(FractalTrees::M1_LUT[10], u9:257);
    assert_eq(ATuneToShare::MASK_LUT[0], u8:16);
    assert_eq(ATuneToShare::MASK_LUT[10], u8:123);
    assert_eq(ATuneToShare::MASK_LUT[15], u8:255);

    for (i, _): (u32, ()) in u32:0..u32:16 {
        let m42 = The42Melody::MASK_LUT[i];
        let fm0 = FractalTrees::M0_LUT[i];
        let fm1 = FractalTrees::M1_LUT[i];
        let mat = ATuneToShare::MASK_LUT[i];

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
            assert_eq(The42Melody::MASK_LUT[i - u32:1] < m42, true);
            assert_eq(FractalTrees::M0_LUT[i - u32:1] < fm0, true);
            assert_eq(FractalTrees::M1_LUT[i - u32:1] < fm1, true);
            assert_eq(ATuneToShare::MASK_LUT[i - u32:1] < mat, true);
        };
    }(());
}

#[test]
fn canonical_lut_parity_test() {
    // Sweep t across multiple time scales to confirm exact 2011 canonical formula parity with LUT entries.
    for (k, _): (u32, ()) in u32:0..u32:128 {
        let t = k * u32:37;
        let exp_42 = (t * (u32:42 & (t >> u32:10))) as u8;
        assert_eq(The42Melody::eval(t, The42Melody::MASK_LUT[10], u4:10), exp_42);
        let exp_ft = (t | (t % u32:255) | (t % u32:257)) as u8;
        assert_eq(FractalTrees::eval(t, FractalTrees::M0_LUT[15], FractalTrees::M1_LUT[10]), exp_ft);
        let exp_at16 = ((t * ((t >> u32:9) | (t >> u32:13))) & u32:16) as u8;
        let exp_at123 = ((t * ((t >> u32:9) | (t >> u32:13))) & u32:123) as u8;
        assert_eq(ATuneToShare::eval(t, u4:9, u4:13, ATuneToShare::MASK_LUT[0]), exp_at16);
        assert_eq(ATuneToShare::eval(t, u4:9, u4:13, ATuneToShare::MASK_LUT[10]), exp_at123);
    }(());
}

#[test]
fn lut_zero_dead_zones_test() {
    // All 16 LUT indices on all 3 LUT-backed formulas are live (non-silent / non-trivial).
    for (idx, _): (u32, ()) in u32:0..u32:16 {
        let t42_mask = (u32:0x3f << u32:10) | u32:1;
        assert_eq(The42Melody::eval(t42_mask, The42Melody::MASK_LUT[idx], u4:10) != u8:0, true);
        let t42_shift = (u32:0x3f << idx) | u32:1;
        assert_eq(The42Melody::eval(t42_shift, The42Melody::MASK_LUT[10], idx as u4) != u8:0, true);

        // fractaltrees: t=0 -> 0; t=256 has low byte 0 so non-zero output proves r0 != 0;
        // t=512 proves (t % m1) as u8 != 0 for every m1 entry (since m1 is odd <= 511).
        assert_eq(FractalTrees::eval(u32:0, FractalTrees::M0_LUT[idx], FractalTrees::M1_LUT[idx]), u8:0);
        assert_eq(FractalTrees::eval(u32:256, FractalTrees::M0_LUT[idx], FractalTrees::M1_LUT[10]) != u8:0, true);
        assert_eq(((u32:512 % (FractalTrees::M1_LUT[idx] as u32)) as u8) != u8:0, true);
        assert_eq(FractalTrees::eval(u32:512, FractalTrees::M0_LUT[15], FractalTrees::M1_LUT[idx]) != u8:0, true);

        // atunetoshare: for every LUT mask, mask >= 16 produces non-zero output.
        let mask_at = ATuneToShare::MASK_LUT[idx];
        let tat = (u32:1 << u32:9) | (mask_at as u32);
        assert_eq(ATuneToShare::eval(tat, u4:9, u4:13, mask_at), mask_at);
    }(());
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

#[test]
fn narrowed_24_tracks_u5_params_test() {
    // Verify narrowed tracks match 32-bit references across full u5 (0..31) range (including 16..31)
    // on unaffected tracks and non-shift multipliers, and u4 (0..15) on M-13 clamped shift inputs.
    let ts = u32[6]:[u32:0, u32:1024, u32:65535, u32:0x12345678, u32:0xdeadbeef, u32:0xffffffff];
    let ps = Params[4]:[
        Params { a: u5:16, b: u5:20, c: u5:25, d: u5:31 },
        Params { a: u5:31, b: u5:29, c: u5:30, d: u5:24 },
        Params { a: u5:23, b: u5:17, c: u5:19, d: u5:28 },
        Params { a: u5:0, b: u5:31, c: u5:31, d: u5:0 },
    ];
    for (ti, _): (u32, ()) in u32:0..u32:6 {
        let t = ts[ti];
        let nt = !t;
        let neg_t = nt + u32:1;
        for (pi, _): (u32, ()) in u32:0..u32:4 {
            let p = ps[pi];
            let a = p.a as u32;
            let b = p.b as u32;
            let c = p.c as u32;
            let d = p.d as u32;
            let a4 = (p.a as u4) as u32;
            let b4 = (p.b as u4) as u32;
            let c4 = (p.c as u4) as u32;
            let d4 = (p.d as u4) as u32;
            let got = all_samples(t, p);

            let m7_0 = (a + u32:1) + (u32:1 ^ ((t >> b) & u32:5));
            let m7_1 = (c + u32:1) + (u32:3 & (t >> d));
            assert_eq(got[7], ((t * (m7_0 * m7_1)) >> ((t >> u32:8) & u32:3)) as u8);

            let g0 = ((t >> (b4 + u32:4)) & u32:1) != u32:0;
            let g1 = ((t >> (b4 + u32:5)) & u32:1) != u32:0;
            let ref9 = if g0 {
                ((t * (t ^ (t % u32:255))) | (t >> a4)) >> u32:1
            } else {
                (t >> c4) | (if g1 { t << (d & u32:3) } else { t })
            };
            assert_eq(got[9], ref9 as u8);

            let ta = t >> a;
            let tb = t >> b;
            let dm = if d == u32:0 { u32:1 } else { d };
            let ref11 = (((t * (u32:4 | (u32:7 & ta))) >> ((nt >> b) & u32:1)) & u32:128) +
                        ((t * (tb & ta) * ((nt >> c) & dm)) & u32:127);
            assert_eq(got[11], ref11 as u8);

            let ta4 = t >> a4;
            let tb4 = t >> b4;
            let sh12 = (c4 - (u32:1 ^ (u32:7 & (t >> (d4 + u32:8))))) & u32:31;
            let ref12 = ((t << u32:1) ^ (((t << u32:1) + ta4) & tb4)) | (t >> sh12) | ta4;
            assert_eq(got[12], ref12 as u8);

            let m13 = (if (t & u32:4096) != u32:0 {
                if (t & u32:65535) < u32:59392 { a + u32:1 } else { t & u32:7 }
            } else { b + u32:1 }) + (u32:1 & (t >> u32:14));
            let sh13_0 = u32:3 & (neg_t >> (if (t & u32:2048) != u32:0 { u32:2 } else { c }));
            let sh13_1 = if (t & u32:16384) != u32:0 {
                if (t & u32:4096) != u32:0 { c } else { d & u32:7 }
            } else { u32:2 };
            assert_eq(got[13], (((t * m13) >> sh13_0) | (t >> sh13_1)) as u8);

            let p14 = if (t & u32:16384) != u32:0 { a + u32:1 } else { b + u32:1 };
            let e14 = u32:4 - (u32:1 & (t >> c));
            let sh14 = u32:3 & (t >> (if (t & u32:4096) != u32:0 { u32:2 } else { d }));
            let dr14 = t >> (if (t & u32:4096) != u32:0 { u32:3 } else { u32:4 });
            assert_eq(got[14], (((t * p14 * e14) >> sh14) | dr14) as u8);

            let p19 = if (t & u32:16384) != u32:0 { a + u32:1 } else { b + u32:1 };
            let e19 = u32:5 - (u32:3 & (t >> c4));
            let sh19 = u32:3 & (neg_t >> (if (t & u32:4096) != u32:0 { u32:2 } else { d4 + u32:8 }));
            let dr19 = t >> (if (t & u32:16384) != u32:0 && (t & u32:4096) == u32:0 { u32:4 } else { u32:3 });
            assert_eq(got[19], (((t * p19 * e19) >> sh19) | dr19) as u8);

            let ref20 = (t * (ta4 | tb4)) >> ((t >> (d4 + u32:12)) & (c & u32:7));
            assert_eq(got[20], ref20 as u8);
            assert_eq(got[22], (t >> a4) as u8);
            assert_eq(got[23], (t >> u32:8) as u8);
        }(());
    }(());
}

#[test]
fn synth_params_parity_test() {
    let packed_cases = u16[4]:[u16:0x0000, u16:0x0a2a, u16:0x2315, u16:0xffff];
    let t_cases = u32[4]:[u32:0, u32:42, u32:2048, u32:0x123456];
    for (pi, _): (u32, ()) in u32:0..u32:4 {
        let p16 = packed_cases[pi];
        let sp4 = SynthParams::from_4b(p16);
        for (ti, _): (u32, ()) in u32:0..u32:4 {
            let t = t_cases[ti];
            assert_eq(all_samples_with(t, sp4), all_samples(t, Params::unpack(p16)));
            assert_eq(samples_with<u32:5>(t, sp4), samples<u32:5>(t, p16));
        }(());
    }(());

    // 8-bit SynthParams::from_8b uses full 8-bit fields on all 8 wide-parameter tracks,
    // targeted u4 (top nibble, 0..15) on shifts of the 13 affected tracks, and u5 (0..31)
    // on unaffected tracks & non-shift multipliers, with divide-by-zero safety on T1.
    let t = u32:0x123456;
    let p8 = u32:0x81_a0_37_2a;  // u5=(5,6,20,16), u4=(2,3,10,8)
    let got8 = all_samples_with(t, SynthParams::from_8b(p8));
    assert_eq(got8[0], The42Melody::eval(t, u8:0x2a, u4:10));
    assert_eq(got8[1], FractalTrees::eval(t, u8:0x2a, u9:162));
    assert_eq(got8[3], ATuneToShare::eval(t, u4:2, u4:3, u8:0xa0));
    assert_eq(got8[4], SierpinskiHarmony::eval(t, u5:5, u4:3, u5:20, u4:8));
    assert_eq(got8[5], ViznutOrig::eval(t, u4:2, u4:3, u4:10, u8:0x81));
    assert_eq(got8[6], LostInSpace::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    assert_eq(got8[8], RrrolaCa98::eval(t, p8));
    assert_eq(got8[9], StreetSurfer::eval(t, u4:2, u4:3, u4:10, u5:16));
    assert_eq(got8[12], Crowd::eval(t, u4:2, u4:3, u4:10, u4:8));
    assert_eq(got8[15], ChildSwings::eval(t, u4:2, u5:6, u4:10, u5:16));
    assert_eq(got8[17], Tejeez123::eval(t, u4:2, u4:3, u4:10, u8:0x81));
    assert_eq(got8[18], EightBitEcho::eval(t, u4:2, u4:3, u4:10, u5:16));
    assert_eq(got8[19], HardLevel::eval(t, u5:5, u5:6, u4:10, u4:8));
    assert_eq(got8[20], Tejeez1st::eval(t, u4:2, u4:3, u5:20, u4:8));
    assert_eq(got8[21], Visy1st::eval(t, u4:2, u4:3, u4:10, u8:0x81));
    assert_eq(got8[22], DmmRamp::eval(t, u4:2));
    let p8_hi = all_samples(t, Params::unpack_8b_hi(p8));
    assert_eq(got8[2], p8_hi[2]);
    assert_eq(got8[7], p8_hi[7]);
    assert_eq(got8[10], p8_hi[10]);
    assert_eq(got8[11], p8_hi[11]);
    assert_eq(got8[13], p8_hi[13]);
    assert_eq(got8[14], p8_hi[14]);
    assert_eq(got8[16], p8_hi[16]);
    assert_eq(got8[23], p8_hi[23]);

    let got_zero = all_samples_with(t, SynthParams::from_8b(u32:0));
    assert_eq(got_zero[1], FractalTrees::eval(t, u8:0, u9:2));
}

#[test]
fn synth_params_8b_u4_shift_clamp_test() {
    // M-13: At p0=p1=p2=p3=255, all 13 clamped tracks remain live (max shift = 15, max offset shift = 27 < 32),
    // and unaffected u5 tracks / multipliers still distinguish u5=20 (0xa0) vs u5=21 (0xa8) at identical u4=10.
    let sp_max = SynthParams::from_8b(u32:0xffffffff);
    assert_eq(sp_max.sh, Params4b { a: u4:15, b: u4:15, c: u4:15, d: u4:15 });
    assert_eq(sp_max.base, Params { a: u5:31, b: u5:31, c: u5:31, d: u5:31 });
    let s_lo = all_samples_with(u32:0, sp_max);
    let s_hi = all_samples_with(u32:0x0000_8001, sp_max);
    assert_eq(s_hi[0] != s_lo[0], true);
    assert_eq(s_hi[3] != s_lo[3], true);
    assert_eq(s_hi[4] != s_lo[4], true);
    assert_eq(s_hi[5] != s_lo[5], true);
    // T15 at b=d=31 has (b+1)=32 (bits 0..4 == 0, matching 4b b=15 -> 16); live at t=0x100001 (t>>15 = 32),
    // and live within t<65536 whenever b+1 is odd (e.g. p1=p3=247 -> u4=15, u5=30 -> b+1=31).
    let s_t15_max = all_samples_with(u32:0x0010_0001, sp_max);
    assert_eq(s_t15_max[15] != s_lo[15], true);
    let sp_max_odd = SynthParams::from_8b(u32:0xf7_ff_f7_ff);
    assert_eq(all_samples_with(u32:0x0000_8001, sp_max_odd)[15] != u8:0, true);
    assert_eq(s_hi[17] != s_lo[17], true);
    let s_hi_even = all_samples_with(u32:0x0000_8002, sp_max);
    assert_eq(s_hi_even[18] != s_lo[18], true);
    assert_eq(s_hi[20] != s_lo[20], true);
    assert_eq(s_hi[21] != s_lo[21], true);
    assert_eq(s_hi[22] != s_lo[22], true);

    // Same u4=10 nibble (0xa0 vs 0xa8), different u5=20 vs u5=21 -> multipliers on T4/T15/T18/T19 respond!
    let sp_20 = SynthParams::from_8b(u32:0xa0_a0_a0_a0);
    let sp_21 = SynthParams::from_8b(u32:0xa8_a8_a8_a8);
    let t_mul = u32:0x0000_fc03;
    let out20 = all_samples_with(t_mul, sp_20);
    let out21 = all_samples_with(t_mul, sp_21);
    assert_eq(out20[4] != out21[4], true);
    assert_eq(out20[15] != out21[15], true);
    assert_eq(out20[18] != out21[18], true);
    assert_eq(out20[19] != out21[19], true);
}


