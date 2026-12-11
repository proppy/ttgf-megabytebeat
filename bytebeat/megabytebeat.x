// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Unified Mixed-Signal Multi-Track Bytebeat Synthesizer Proc (parametric on `N_TRACKS`, `N_DAC`,
// `DAC_SEL`, `DEBUG_MODE`, & `ADC_8B`).
// Composes 4x 4-bit ramp ADCs (`adc_ramp::AdcState::step` via #[extern_verilog]),
// `N_TRACKS` canonical bytebeat formulas from `bytebeat/bytebeat.x` (single shared `t: u32` counter
// enabling XLS cross-track CSE via `bytebeat::samples<N_TRACKS>`), and `N_DAC` 8-bit poly R-2R DACs
// (`dac::r2r_dac_bank<N_DAC>` via #[extern_verilog]) with combinational `en` standby power-gating.
//
// Specialized by thin target top wrappers:
//   - `ttgf/tt_megabytebeat.x` (`MegaBytebeatTT`): `MegaBytebeatState<N_TRACKS>::step<u32:2, true, true, false>`
//     (5 tracks, 2 muxed DACs + raw 8-bit parallel PCM on `uo_s` + zero-FF characterization modes on `dac0_sel = 5..7`)
//   - `ishikai/ishikai_megabytebeat.x` (`MegaBytebeatIshikai`): `MegaBytebeat<u32:24, u32:8, false, false, true>`
//     (24 tracks, 8 simultaneous DACs selected by `Side : u2` = `SIDE_A`/`SIDE_B`/`BONUS`/`DMM`,
//      plus 4x 8-bit ramp ADCs selected by `adc_mode[1:0]`; `DEBUG_MODE = false`)

#![feature(explicit_state_access)]

import std;

import adc_ramp;
import bytebeat;
import dac;

pub const N_TRACKS: u32 = u32:5;
pub const N_TRACKS_24: u32 = bytebeat::N_TRACKS_24;
pub type TrackSel = uN[std::clog2<u32:32>(N_TRACKS)];

// Exhaustive 2-bit LP bank selector for banked ISHI-KAI (`!DAC_SEL && N_TRACKS > N_DAC`):
//   - `SIDE_A` (0): Tracks 0..7   (5 TT hits + 3 canonical 2011)
//   - `SIDE_B` (1): Tracks 8..15  (5 canonical 2011 + 3 Dollchan R=2)
//   - `BONUS`  (2): Tracks 16..23 (4 bonus + 2 1st-video classics + DMM ramp & staircase)
//   - `DMM`    (3): Broadcasts Track 23 (`dmm_staircase = t[8+:u8]`) across all 8 DACs
pub enum Side : u2 {
    SIDE_A = 0,
    SIDE_B = 1,
    BONUS = 2,
    DMM = 3,
}

// Selector channel geometry derived from `(N_TRACKS, N_DAC, DAC_SEL)`:
//   - `DAC_SEL == true` (per-DAC mux, e.g. TT `<5, 2, true, true, false>`): `N_DAC` entries of `clog2(N_TRACKS)` bits.
//   - `!DAC_SEL && N_TRACKS > N_DAC` (banked `Side` enum, e.g. ISHI-KAI `<24, 8, false, false, true>`): `u2[1]`.
//   - `!DAC_SEL && N_TRACKS <= N_DAC` (direct 1:1): unused (`recv_if` false).
pub fn is_bank_sel(n_tracks: u32, n_dac: u32, dac_sel: bool) -> bool {
    !dac_sel && (n_tracks > n_dac)
}

pub fn sel_len(n_tracks: u32, n_dac: u32, dac_sel: bool) -> u32 {
    if is_bank_sel(n_tracks, n_dac, dac_sel) { u32:1 } else { n_dac }
}

pub fn sel_bits(n_tracks: u32, n_dac: u32, dac_sel: bool) -> u32 {
    if is_bank_sel(n_tracks, n_dac, dac_sel) { u32:2 } else { std::clog2(n_tracks) }
}

// Single parametric synth proc:
//   - `N_TRACKS`: number of bytebeat tracks evaluated concurrently via `bytebeat::samples<N_TRACKS>`
//   - `N_DAC`: number of 8-bit R-2R DAC channels instantiated via `dac::r2r_dac_bank<N_DAC>`
//   - `DAC_SEL`: when true, muxes each DAC independently via `dac_sel_r` across all `N_TRACKS`;
//     when false and `N_TRACKS > N_DAC`, switches banks of `N_DAC` tracks via `Side : u2`
//     (`SIDE_A`, `SIDE_B`, `BONUS`, `DMM`); when false and `N_TRACKS <= N_DAC`, wires tracks
//     0..N_DAC-1 directly and XLS folds `recv_if` & muxes to zero gates.
//   - `DEBUG_MODE`: when true, encodes 3 zero-FF modes on unused `dac0_sel` (`dac_sel[0]`) values:
//       * `0..4`: normal playback (live ADCs; `uo_s = dac_codes[0]`, `uio_s = 0`)
//       * `5`:    preset playback (ADC bypass, fixed `0x0a2a`; `dac1_sel` picks track for both DACs & `uo_s`)
//       * `6`:    DAC characterization (`dac_ext_r` (`uio_in`) drives DAC0/DAC1 directly; `uo_s = dac_ext`)
//       * `7`:    ADC + ADC->DAC loopback (`uo_s = {b,a}`, `uio_s = {d,c}`; DAC0/DAC1 mirror selected ADCs)
//   - `ADC_8B`: when true, enables orthogonal 2-bit `adc_mode_r` (`bit 0`: 0=4b / 1=8b bank; `bit 1`: 0=synth / 1=loopback):
//       * `2'b00`: 4-bit synth (untouched `bytebeat::samples<N_TRACKS>`, 8-bit ADCs gated off)
//       * `2'b01`: 8-bit synth (full 8-bit masks/moduli/pattern on T0, T1, T3, T5, T6, T8, T17, T21; top 5 bits u5 on shifts/small multipliers)
//       * `2'b10`: 4-bit ADC -> DAC mirrored loopback (`Side::SIDE_A` drives `[a<<4, b<<4, c<<4, d<<4] x2` across all 8 DACs; 8b ADCs gated off)
//       * `2'b11`: 8-bit ADC -> DAC mirrored loopback (`Side::SIDE_A` drives `[p0, p1, p2, p3] x2` across all 8 DACs)
//   - `ADC_HYST`: when true, enables 1-LSB digital hysteresis/deadband in the 4-bit `AdcState`
//     (zero overhead when false; committed state replaces `self.params` when true -> +9 FFs net).
pub struct MegaBytebeatState<N_TRACKS: u32, ADC_HYST: bool> {
    adc: adc_ramp::AdcState<u32:4, ADC_HYST>,
    params: u16,
    t: u32,
    pcm: u8[N_TRACKS],
}

impl MegaBytebeatState {
    pub fn new() -> Self {
        Self {
            adc: adc_ramp::AdcState<u32:4, ADC_HYST>::new(),
            params: u16:0x0a2a,  // a=0xa, b=0x2, c=0xa, d=0x0
            t: u32:0,
            pcm: u8[N_TRACKS]:[0, ...],
        }
    }

    pub fn samples(t: u32, packed_params: u16) -> u8[N_TRACKS] {
        bytebeat::samples<N_TRACKS>(t, packed_params)
    }

    pub fn samples_8b(
        t: u32,
        packed_params: u16,
        adc_mode: u2,
        params_8b: u32,
    ) -> u8[N_TRACKS] {
        let p4 = bytebeat::Params::unpack(packed_params);
        let p4_a = packed_params[0+:u4];
        let p4_c = packed_params[8+:u4];
        let p4_d = packed_params[12+:u4];
        let p0 = params_8b[0+:u8];
        let p1 = params_8b[8+:u8];
        let p2 = params_8b[16+:u8];
        let p3 = params_8b[24+:u8];
        let p8_hi = bytebeat::Params::unpack_8b_hi(params_8b);

        let use_8b = adc_mode[0+:u1] == u1:1;
        let base_p = if use_8b { p8_hi } else { p4 };
        let base_all = bytebeat::all_samples(t, base_p);

        // Single shared eval per full-8b track (XLS DCE eliminates base_all[0,1,3,5,6,8,17,21]).
        let t0 = bytebeat::The42Melody::eval(
            t,
            if use_8b { p0 } else { bytebeat::The42Melody::MASK_LUT[p4_a] },
            base_p.c,
        );
        let t1 = bytebeat::FractalTrees::eval(
            t,
            if use_8b { p0 } else { bytebeat::FractalTrees::M0_LUT[p4_a] },
            if use_8b { (p2 as u9) + u9:2 } else { bytebeat::FractalTrees::M1_LUT[p4_c] },
        );
        let t3 = bytebeat::ATuneToShare::eval(
            t,
            base_p.a,
            base_p.b,
            if use_8b { p2 } else { bytebeat::ATuneToShare::MASK_LUT[p4_c] },
        );
        let t5 = bytebeat::ViznutOrig::eval(
            t,
            base_p.a,
            base_p.b,
            base_p.c,
            if use_8b { p3 } else { ((p4_d as u8) << u8:2) | u8:3 },
        );
        let t6 = bytebeat::LostInSpace::eval(
            t,
            base_p.a,
            base_p.b,
            base_p.c,
            if use_8b { p3 } else { ((p4_d as u8) << u8:2) | u8:2 },
        );
        let t8 = bytebeat::RrrolaCa98::eval(
            t,
            if use_8b { params_8b } else { packed_params ++ packed_params },
        );
        let t17 = bytebeat::Tejeez123::eval(
            t,
            base_p.a,
            base_p.b,
            base_p.c,
            if use_8b { p3 } else { ((p4_d as u8) << u8:3) | u8:3 },
        );
        let t21 = bytebeat::Visy1st::eval(
            t,
            base_p.a,
            base_p.b,
            base_p.c,
            if use_8b { p3 } else { ((p4_d as u8) << u8:2) | u8:1 },
        );

        let overrides = (u32, u8)[8]:[
            (u32:0, t0),
            (u32:1, t1),
            (u32:3, t3),
            (u32:5, t5),
            (u32:6, t6),
            (u32:8, t8),
            (u32:17, t17),
            (u32:21, t21),
        ];
        let synth_all = for (i, acc): (u32, u8[N_TRACKS_24]) in u32:0..u32:8 {
            let (idx, val) = overrides[i];
            update(acc, idx, val)
        }(base_all);
        let synth = array_slice(synth_all, u32:0, u8[N_TRACKS]:[0, ...]);

        // Mirrored ADC -> DAC loopback (`adc_mode[1] == 1`): drives all 8 Side A DACs (`[0..3] x2`).
        let lb0 = if use_8b { p0 } else { (p4_a as u8) << u8:4 };
        let lb1 = if use_8b { p1 } else { (packed_params[4+:u4] as u8) << u8:4 };
        let lb2 = if use_8b { p2 } else { (p4_c as u8) << u8:4 };
        let lb3 = if use_8b { p3 } else { (p4_d as u8) << u8:4 };
        let lb_all = u8[N_TRACKS_24]:[lb0, lb1, lb2, lb3, lb0, lb1, lb2, lb3, u8:0, ...];
        let lb = array_slice(lb_all, u32:0, u8[N_TRACKS]:[0, ...]);

        if adc_mode[1+:u1] == u1:1 { lb } else { synth }
    }

    // Advance phase counter `t = t_grain: u24 ++ t_osc: u8`:
    //   - `t_rst`: active-HIGH soft reset (`t = 0`) without touching ADCs or DACs.
    //   - `step_mode == false` (free-run): natural `t + 1` on `sample_tick` (low-byte overflow carries into grain).
    //   - `step_mode == true` (external step / freeze): low byte `t[0+:u8]` wraps freely (in-place 256-sample
    //     grain drone) while upper 24-bit grain index `t[8+:u24]` advances `+1` on each `step_rising` pulse
    //     (edge-detected upstream in `input_sync`).
    pub fn advance_t(
        t: u32,
        sample_tick: bool,
        step_rising: bool,
        step_mode: bool,
        t_rst: bool,
    ) -> u32 {
        if t_rst {
            u32:0
        } else if step_mode {
            let grain = t[8+:u24] + (step_rising as u24);
            let osc = t[0+:u8] + (sample_tick as u8);
            grain ++ osc
        } else {
            t + (sample_tick as u32)
        }
    }

    pub fn step<N_DAC: u32, DAC_SEL: bool, DEBUG_MODE: bool, ADC_8B: bool>(
        self,
        en: bool,
        step_rising: bool,
        step_mode: bool,
        t_rst: bool,
        adc_in: u4[4],
        dac_sel: uN[sel_bits(N_TRACKS, N_DAC, DAC_SEL)][sel_len(N_TRACKS, N_DAC, DAC_SEL)],
        dac_ext: u8,
        adc_mode: u2,
        params_8b: u32,
    ) -> (Self, u8[N_TRACKS], u1[N_DAC], u8, u8) {
        let adc = self.adc;
        let params_reg = const if ADC_HYST { adc.packed_committed() } else { self.params };
        let t = self.t;
        let pcm = self.pcm;

        let bank_sel = is_bank_sel(N_TRACKS, N_DAC, DAC_SEL);
        let n_sel = sel_len(N_TRACKS, N_DAC, DAC_SEL);
        let sel0 = dac_sel[0];
        let sel1 = dac_sel[u32:1 % n_sel];
        let mode = if DEBUG_MODE && DAC_SEL { sel0 as u3 } else { u3:0 };
        let side = if bank_sel { (sel0 as u2) as Side } else { Side::SIDE_A };

        let (next_adc, _, adc_vld, adc_params) = adc.step(en, adc_in);
        // Live ADC sweep always updates `self.params` (or `adc.committed` when `ADC_HYST`) in the
        // background so switching out of preset mode (sel0 == 5) immediately restores live knobs.
        let params = if adc_vld { adc_params } else { params_reg };
        let params_eff = match mode {
            u3:5 => u16:0x0a2a,
            _ => params,
        };

        // Advance sample every 4 ticks (32.000 kHz / 4 -> exact 8000.000 Hz audio).
        let sample_tick = (adc.count & u4:3) == u4:3;
        let next_pcm = if sample_tick {
            if ADC_8B {
                MegaBytebeatState<N_TRACKS, ADC_HYST>::samples_8b(t, params_eff, adc_mode, params_8b)
            } else {
                MegaBytebeatState<N_TRACKS, ADC_HYST>::samples(t, params_eff)
            }
        } else {
            pcm
        };
        let next_t = MegaBytebeatState<N_TRACKS, ADC_HYST>::advance_t(
            t, sample_tick, step_rising, step_mode, t_rst);

        // Registered ADC nibbles for mode 7 readout & loopback (`a=params_reg[3:0]`, ..., `d=params_reg[15:12]`).
        let adc_nibbles = u4[4]:[
            params_reg[0+:u4],
            params_reg[4+:u4],
            params_reg[8+:u4],
            params_reg[12+:u4],
        ];
        let preset_track = if (sel1 as u32) < N_TRACKS {
            sel1 as uN[std::clog2(N_TRACKS)]
        } else {
            uN[std::clog2(N_TRACKS)]:0
        };
        let adc_bank = sel1[0+:u1];

        let dac_codes = for (i, acc): (u32, u8[N_DAC]) in u32:0..N_DAC {
            let code = match mode {
                // Mode 5: ADC-bypass preset playback on selected dac1_sel track.
                u3:5 => pcm[preset_track],
                // Mode 6: uio_in drives both DAC0 & DAC1 directly.
                u3:6 => dac_ext,
                // Mode 7: ADC->DAC loopback (ui[5]=0 -> adc[0,1]; ui[5]=1 -> adc[2,3]).
                u3:7 => adc_nibbles[adc_bank ++ (i as u1)] ++ u4:0,
                // Modes 0..4: normal playback (per-DAC mux, Side enum bank, or direct 1:1).
                _ => {
                    let sel_i = dac_sel[i % n_sel] as u32;
                    let idx = if DAC_SEL && (sel_i < N_TRACKS) {
                        sel_i
                    } else if bank_sel {
                        match side {
                            Side::SIDE_A => i % N_TRACKS,
                            Side::SIDE_B => (N_DAC + i) % N_TRACKS,
                            Side::BONUS => ((u32:2 * N_DAC) + i) % N_TRACKS,
                            Side::DMM => N_TRACKS - u32:1,
                        }
                    } else {
                        i % N_TRACKS
                    };
                    pcm[idx as uN[std::clog2(N_TRACKS)]]
                },
            };
            update(acc, i, code)
        }(u8[N_DAC]:[0, ...]);
        let dacs = dac::r2r_dac_bank<N_DAC>(en, dac_codes);

        // Digital outputs (clamped to 0 when !en):
        //   - Modes 0..6: uo_s = dac_codes[0] (raw 8-bit PCM in 0..5, dac_ext echo in 6), uio_s = 0
        //   - Mode 7:     uo_s = {b, a} (`params_reg[7:0]`), uio_s = {d, c} (`params_reg[15:8]`)
        let (uo_raw, uio_raw) = match mode {
            u3:7 => (params_reg[0+:u8], params_reg[8+:u8]),
            _ => (dac_codes[0], u8:0),
        };
        let uo_out = if en { uo_raw } else { u8:0 };
        let uio_out = if en { uio_raw } else { u8:0 };

        // When `ADC_HYST` is enabled, `adc.committed` already holds the committed 16-bit params;
        // keeping `self.params` constant lets XLS dead-state-eliminate the duplicate 16 FFs.
        let next_params = const if ADC_HYST { self.params } else { params };
        let next_state = Self { adc: next_adc, params: next_params, t: next_t, pcm: next_pcm };
        (next_state, pcm, dacs, uo_out, uio_out)
    }
}

// Single parametric synth proc with optional 4x 8-bit ramp ADC support (`ADC_8B`) and
// optional 1-LSB digital hysteresis/deadband on the 4-bit ramp ADC (`ADC_HYST`).
pub proc MegaBytebeat<
    N_TRACKS: u32,
    N_DAC: u32,
    DAC_SEL: bool,
    DEBUG_MODE: bool,
    ADC_8B: bool,
    ADC_HYST: bool = {false},
> {
    en_r: chan<bool> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    adc_in_r: chan<u4[4]> in,
    dac_sel_r: chan<uN[sel_bits(N_TRACKS, N_DAC, DAC_SEL)][sel_len(N_TRACKS, N_DAC, DAC_SEL)]> in,
    dac_ext_r: chan<u8> in,
    adc_mode_r: chan<u2> in,
    params_8b_r: chan<u32> in,
    pcm_s: chan<u8[N_TRACKS]> out,
    dac_s: chan<u1[N_DAC]> out,
    uo_s: chan<u8> out,
    uio_s: chan<u8> out,
    adc: adc_ramp::AdcState<u32:4, ADC_HYST>,
    params: u16,
    t: u32,
    pcm: u8[N_TRACKS],
}

impl MegaBytebeat {
    pub fn samples(t: u32, packed_params: u16) -> u8[N_TRACKS] {
        MegaBytebeatState<N_TRACKS, ADC_HYST>::samples(t, packed_params)
    }

    pub fn samples_8b(
        t: u32,
        packed_params: u16,
        adc_mode: u2,
        params_8b: u32,
    ) -> u8[N_TRACKS] {
        MegaBytebeatState<N_TRACKS, ADC_HYST>::samples_8b(t, packed_params, adc_mode, params_8b)
    }

    pub fn advance_t(
        t: u32,
        sample_tick: bool,
        step_rising: bool,
        step_mode: bool,
        t_rst: bool,
    ) -> u32 {
        MegaBytebeatState<N_TRACKS, ADC_HYST>::advance_t(t, sample_tick, step_rising, step_mode, t_rst)
    }

    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<uN[sel_bits(N_TRACKS, N_DAC, DAC_SEL)][sel_len(N_TRACKS, N_DAC, DAC_SEL)]> in,
        dac_ext_r: chan<u8> in,
        adc_mode_r: chan<u2> in,
        params_8b_r: chan<u32> in,
        pcm_s: chan<u8[N_TRACKS]> out,
        dac_s: chan<u1[N_DAC]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        let init = MegaBytebeatState<N_TRACKS, ADC_HYST>::new();
        Self {
            en_r,
            step_r,
            step_mode_r,
            t_rst_r,
            adc_in_r,
            dac_sel_r,
            dac_ext_r,
            adc_mode_r,
            params_8b_r,
            pcm_s,
            dac_s,
            uo_s,
            uio_s,
            adc: init.adc,
            params: init.params,
            t: init.t,
            pcm: init.pcm,
        }
    }

    fn next(self) {
        let state = MegaBytebeatState<N_TRACKS, ADC_HYST> {
            adc: read(self.adc),
            params: read(self.params),
            t: read(self.t),
            pcm: read(self.pcm),
        };
        let bank_sel = is_bank_sel(N_TRACKS, N_DAC, DAC_SEL);

        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_s, step_rising) = recv(join(), self.step_r);
        let (tok_m, step_mode) = recv(join(), self.step_mode_r);
        let (tok_r, t_rst) = recv(join(), self.t_rst_r);
        let (tok_a, adc_in) = recv(join(), self.adc_in_r);
        let (tok_d, dac_sel) = recv_if(
            join(), self.dac_sel_r, DAC_SEL || bank_sel,
            uN[sel_bits(N_TRACKS, N_DAC, DAC_SEL)][sel_len(N_TRACKS, N_DAC, DAC_SEL)]:[
                uN[sel_bits(N_TRACKS, N_DAC, DAC_SEL)]:0, ...
            ]);
        let (tok_x, dac_ext) = recv_if(join(), self.dac_ext_r, DEBUG_MODE, u8:0);
        let (tok_am, adc_mode) = recv_if(join(), self.adc_mode_r, ADC_8B, u2:0);
        let (tok_p8, params_8b) = recv_if(join(), self.params_8b_r, ADC_8B, u32:0);
        let tok = join(tok_e, tok_s, tok_m, tok_r, tok_a, tok_d, tok_x, tok_am, tok_p8);

        let (next_state, pcm_out, dacs, uo_out, uio_out) = state
            .step<N_DAC, DAC_SEL, DEBUG_MODE, ADC_8B>(
                en, step_rising, step_mode, t_rst, adc_in, dac_sel, dac_ext, adc_mode, params_8b);

        send(tok, self.pcm_s, pcm_out);
        send(tok, self.dac_s, dacs);
        send_if(tok, self.uo_s, DEBUG_MODE, uo_out);
        send_if(tok, self.uio_s, DEBUG_MODE, uio_out);
        write(self.adc, next_state.adc);
        write(self.params, next_state.params);
        write(self.t, next_state.t);
        write(self.pcm, next_state.pcm);
    }
}

#[test]
fn megabytebeat_advance_t_free_run_test() {
    // Free-run (step_mode=false): bit-exact sequential t = 0..512 via natural low-byte overflow.
    let t = for (i, t): (u32, u32) in u32:0..u32:512 {
        assert_eq(t, i);
        MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t, true, false, false, false)
    }(u32:0);
    assert_eq(t, u32:512);
    // Without sample_tick, free-run holds t unchanged even if step_rising is asserted.
    assert_eq(MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t, false, true, false, false), u32:512);
}

#[test]
fn megabytebeat_advance_t_freeze_test() {
    // Step mode (step_mode=true, step_rising=false): holds grain=2 while low byte loops 0..255.
    let t = for (i, t): (u32, u32) in u32:0..u32:300 {
        assert_eq(t, (u32:2 << u32:8) | (i & u32:0xff));
        MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t, true, false, true, false)
    }(u32:2 << u32:8);
    assert_eq(t[8+:u24], u24:2);
    assert_eq(t[0+:u8], u8:44);
}

#[test]
fn megabytebeat_advance_t_step_rising_test() {
    // Each step_rising pulse increments grain +1 independently of sample_tick.
    let t0 = (u32:2 << u32:8) | u32:44;
    let t1 = MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t0, false, true, true, false);
    assert_eq(t1[8+:u24], u24:3);
    assert_eq(t1[0+:u8], u8:44);

    let t2 = MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t1, true, false, true, false);
    assert_eq(t2[8+:u24], u24:3);
    assert_eq(t2[0+:u8], u8:45);

    let t3 = MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t2, true, true, true, false);
    assert_eq(t3[8+:u24], u24:4);
    assert_eq(t3[0+:u8], u8:46);
}

#[test]
fn megabytebeat_advance_t_reset_test() {
    // Active-HIGH t_rst resets t = 0 and holds t = 0 while asserted; release resumes from 0.
    let t0 = (u32:4 << u32:8) | u32:45;
    let t1 = MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t0, true, true, true, true);
    assert_eq(t1, u32:0);
    let t2 = MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t1, true, false, false, true);
    assert_eq(t2, u32:0);
    let t3 = MegaBytebeat<u32:5, u32:2, true, true, false>::advance_t(t2, true, false, false, false);
    assert_eq(t3, u32:1);
}

#[test]
fn megabytebeat_samples_test() {
    let params = u16:0x0a2a;  // a=0xa, b=0x2, c=0xa, d=0x0
    assert_eq(
        MegaBytebeat<u32:5, u32:2, true, true, false>::samples(u32:0, u16:0x0000),
        u8[5]:[0, 0, 0, 0, 0],
    );
    assert_eq(
        MegaBytebeat<u32:5, u32:2, true, true, false>::samples(u32:0, params),
        u8[5]:[0, 0, 0, 0, 0],
    );
    assert_eq(
        MegaBytebeat<u32:5, u32:2, true, true, false>::samples(u32:0, u16:0xffff),
        u8[5]:[0, 0, 0, 0, 0],
    );
    let got = MegaBytebeat<u32:5, u32:2, true, true, false>::samples(u32:2048, params);
    let p = bytebeat::Params::unpack(u16:0x0a2a);
    assert_eq(got[0], bytebeat::The42Melody::sample(u32:2048, p));
    assert_eq(got[1], bytebeat::FractalTrees::sample(u32:2048, p));
    assert_eq(got[2], bytebeat::UntitledDroid::sample(u32:2048, p));
    assert_eq(got[3], bytebeat::ATuneToShare::sample(u32:2048, p));
    assert_eq(got[4], bytebeat::SierpinskiHarmony::sample(u32:2048, p));
}

#[test]
proc MegaBytebeatDacSelAdcSweepTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    dac_ext_s: chan<u8> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    uo_r: chan<u8> in,
    uio_r: chan<u8> in,
}

impl MegaBytebeatDacSelAdcSweepTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (dac_ext_s, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (uo_s, uo_r) = chan<u8>("uo");
        let (uio_s, uio_r) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:5, u32:2, true, true, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            dac_sel_s,
            dac_ext_s,
            pcm_r,
            dac_r,
            uo_r,
            uio_r,
        }
    }

    fn next(self) {
        // 16-tick ADC sweep (ticks 0..15) latches knobs [5, 1, 3, 0] -> 0x0315 on tick 16
        // (1-tick cmp_q pipeline), sampled into pcm on tick 19 (t=4); DAC0=track 2, DAC1=track 1.
        let (tok, _, held_pcm) =
            for (i, (tok, t_cnt, held_pcm)): (u32, (token, u32, u8[5])) in u32:0..u32:20 {
                let tok = send(tok, self.en_s, true);
                let tok = send(tok, self.step_s, false);
                let tok = send(tok, self.step_mode_s, false);
                let tok = send(tok, self.t_rst_s, false);
                let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
                let tok = send(tok, self.dac_sel_s, u3[2]:[2, 1]);
                let tok = send(tok, self.dac_ext_s, u8:0);
                let (tok, got_pcm) = recv(tok, self.pcm_r);
                let (tok, got_dac) = recv(tok, self.dac_r);
                let (tok, got_uo) = recv(tok, self.uo_r);
                let (tok, got_uio) = recv(tok, self.uio_r);
                assert_eq(got_pcm, held_pcm);
                assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
                assert_eq(got_uo, held_pcm[2]);
                assert_eq(got_uio, u8:0);
                if (i % u32:4) == u32:3 {
                    let exp_params = if i >= u32:19 { u16:0x0315 } else { u16:0x0a2a };
                    (
                        tok, t_cnt + u32:1,
                        MegaBytebeat<u32:5, u32:2, true, true, false>::samples(t_cnt, exp_params),
                    )
                } else {
                    (tok, t_cnt, held_pcm)
                }
            }((join(), u32:0, u8[5]:[0, ...]));

        // Tick 20 observes the latched 0x0315 sweep result computed on tick 19 (t=4).
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 1]);
        let tok = send(tok, self.dac_ext_s, u8:0);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        let (tok, got_uo) = recv(tok, self.uo_r);
        let (tok, got_uio) = recv(tok, self.uio_r);
        assert_eq(got_pcm, held_pcm);
        assert_eq(got_pcm, MegaBytebeat<u32:5, u32:2, true, true, false>::samples(u32:4, u16:0x0315));
        assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
        assert_eq(got_uo, held_pcm[2]);
        assert_eq(got_uio, u8:0);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatDacSelectorFallbackTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    dac_ext_s: chan<u8> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    uo_r: chan<u8> in,
    uio_r: chan<u8> in,
}

impl MegaBytebeatDacSelectorFallbackTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (dac_ext_s, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (uo_s, uo_r) = chan<u8>("uo");
        let (uio_s, uio_r) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:5, u32:2, true, true, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            dac_sel_s,
            dac_ext_s,
            pcm_r,
            dac_r,
            uo_r,
            uio_r,
        }
    }

    fn next(self) {
        // Advance 20 ticks so pcm holds non-zero samples from the latched 0x0315 sweep (t=4).
        let tok = for (_, tok): (u32, token) in u32:0..u32:20 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 1]);
            let tok = send(tok, self.dac_ext_s, u8:0);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, _) = recv(tok, self.uo_r);
            let (tok, _) = recv(tok, self.uio_r);
            tok
        }(join());

        // In normal playback, out-of-range dac1_sel (6) falls back to track 1.
        let exp_pcm = MegaBytebeat<u32:5, u32:2, true, true, false>::samples(u32:4, u16:0x0315);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[0, 6]);
        let tok = send(tok, self.dac_ext_s, u8:0);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        let (tok, got_uo) = recv(tok, self.uo_r);
        let (tok, got_uio) = recv(tok, self.uio_r);
        assert_eq(got_pcm, exp_pcm);
        assert_eq(got_dac, u1[2]:[exp_pcm[0][7+:u1], exp_pcm[1][7+:u1]]);
        assert_eq(got_uo, exp_pcm[0]);
        assert_eq(got_uio, u8:0);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatDacSelStandbyGatingTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    dac_ext_s: chan<u8> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    uo_r: chan<u8> in,
    uio_r: chan<u8> in,
}

impl MegaBytebeatDacSelStandbyGatingTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (dac_ext_s, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (uo_s, uo_r) = chan<u8>("uo");
        let (uio_s, uio_r) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:5, u32:2, true, true, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            dac_sel_s,
            dac_ext_s,
            pcm_r,
            dac_r,
            uo_r,
            uio_r,
        }
    }

    fn next(self) {
        // Advance 12 ticks (to t=2 with init params 0x0a2a) so untitleddroid (track 2) has MSB=1.
        let tok = for (_, tok): (u32, token) in u32:0..u32:12 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
            let tok = send(tok, self.dac_ext_s, u8:0);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, _) = recv(tok, self.uo_r);
            let (tok, _) = recv(tok, self.uio_r);
            tok
        }(join());

        // Active en=true outputs track 2's MSB=1 on both DACs and full 8b on uo_s; en=false clamps all to 0.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
        let tok = send(tok, self.dac_ext_s, u8:0);
        let (tok, got_pcm_on) = recv(tok, self.pcm_r);
        let (tok, got_dac_on) = recv(tok, self.dac_r);
        let (tok, got_uo_on) = recv(tok, self.uo_r);
        let (tok, got_uio_on) = recv(tok, self.uio_r);
        assert_eq(got_dac_on, u1[2]:[1, 1]);
        assert_eq(got_uo_on, got_pcm_on[2]);
        assert_eq(got_uio_on, u8:0);

        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
        let tok = send(tok, self.dac_ext_s, u8:0);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        let (tok, got_uo_off) = recv(tok, self.uo_r);
        let (tok, got_uio_off) = recv(tok, self.uio_r);
        assert_eq(got_dac_off, u1[2]:[0, 0]);
        assert_eq(got_uo_off, u8:0);
        assert_eq(got_uio_off, u8:0);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatMode5PresetTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    dac_ext_s: chan<u8> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    uo_r: chan<u8> in,
    uio_r: chan<u8> in,
}

impl MegaBytebeatMode5PresetTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (dac_ext_s, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (uo_s, uo_r) = chan<u8>("uo");
        let (uio_s, uio_r) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:5, u32:2, true, true, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            dac_sel_s,
            dac_ext_s,
            pcm_r,
            dac_r,
            uo_r,
            uio_r,
        }
    }

    fn next(self) {
        // Mode 5 (preset 0x0a2a): drive extreme ADC inputs [15, 0, 12, 3] -> 0x3c0f, verify
        // synth ignores them and computes preset 0x0a2a on tick 19 (t=4), while background ADC
        // sweep still latches 0x3c0f into params_reg.
        let tok = for (_, tok): (u32, token) in u32:0..u32:20 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 3]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[5, 1]);  // preset mode, track 1
            let tok = send(tok, self.dac_ext_s, u8:0);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, _) = recv(tok, self.uo_r);
            let (tok, _) = recv(tok, self.uio_r);
            tok
        }(join());

        // Tick 20 in Mode 5: pcm == samples(t=4, 0x0a2a), uo == track 1, both DACs == track 1 MSB.
        let exp_preset = MegaBytebeat<u32:5, u32:2, true, true, false>::samples(u32:4, u16:0x0a2a);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 3]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[5, 1]);
        let tok = send(tok, self.dac_ext_s, u8:0);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        let (tok, got_uo) = recv(tok, self.uo_r);
        let (tok, got_uio) = recv(tok, self.uio_r);
        assert_eq(got_pcm, exp_preset);
        assert_eq(got_uo, exp_preset[1]);
        assert_eq(got_dac, u1[2]:[exp_preset[1][7+:u1], exp_preset[1][7+:u1]]);
        assert_eq(got_uio, u8:0);

        // Exiting Mode 5 back to normal mode 0..4 immediately uses the background-latched 0x3c0f
        // on the next sample tick (tick 23, t=5).
        let tok = for (_, tok): (u32, token) in u32:0..u32:3 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 3]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 1]);
            let tok = send(tok, self.dac_ext_s, u8:0);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, _) = recv(tok, self.uo_r);
            let (tok, _) = recv(tok, self.uio_r);
            tok
        }(tok);
        let exp_live = MegaBytebeat<u32:5, u32:2, true, true, false>::samples(u32:5, u16:0x3c0f);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 3]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[0, 1]);
        let tok = send(tok, self.dac_ext_s, u8:0);
        let (tok, got_live) = recv(tok, self.pcm_r);
        let (tok, _) = recv(tok, self.dac_r);
        let (tok, got_uo_live) = recv(tok, self.uo_r);
        let (tok, _) = recv(tok, self.uio_r);
        assert_eq(got_live, exp_live);
        assert_eq(got_uo_live, exp_live[0]);

        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatMode6DacCharTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    dac_ext_s: chan<u8> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    uo_r: chan<u8> in,
    uio_r: chan<u8> in,
}

impl MegaBytebeatMode6DacCharTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (dac_ext_s, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (uo_s, uo_r) = chan<u8>("uo");
        let (uio_s, uio_r) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:5, u32:2, true, true, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            dac_sel_s,
            dac_ext_s,
            pcm_r,
            dac_r,
            uo_r,
            uio_r,
        }
    }

    fn next(self) {
        // Mode 6 (DAC char): dac_ext drives both DACs directly and uo_s echoes dac_ext regardless of sel1.
        let tok = send(join(), self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[0, 0, 0, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[6, 0]);
        let tok = send(tok, self.dac_ext_s, u8:0xa5);  // MSB=1
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, dac_hi) = recv(tok, self.dac_r);
        let (tok, uo_echo) = recv(tok, self.uo_r);
        let (tok, uio_zero) = recv(tok, self.uio_r);
        assert_eq(dac_hi, u1[2]:[1, 1]);
        assert_eq(uo_echo, u8:0xa5);
        assert_eq(uio_zero, u8:0);

        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[0, 0, 0, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[6, 2]);  // sel1 ignored
        let tok = send(tok, self.dac_ext_s, u8:0x5a);       // MSB=0
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, dac_lo) = recv(tok, self.dac_r);
        let (tok, uo_echo2) = recv(tok, self.uo_r);
        let (tok, uio_zero2) = recv(tok, self.uio_r);
        assert_eq(dac_lo, u1[2]:[0, 0]);
        assert_eq(uo_echo2, u8:0x5a);
        assert_eq(uio_zero2, u8:0);

        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatMode7AdcLoopbackTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    dac_ext_s: chan<u8> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    uo_r: chan<u8> in,
    uio_r: chan<u8> in,
}

impl MegaBytebeatMode7AdcLoopbackTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (dac_ext_s, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (uo_s, uo_r) = chan<u8>("uo");
        let (uio_s, uio_r) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:5, u32:2, true, true, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            dac_sel_s,
            dac_ext_s,
            pcm_r,
            dac_r,
            uo_r,
            uio_r,
        }
    }

    fn next(self) {
        // Run 17 ticks so the 16-step ramp + 1-tick cmp_q pipeline latches [15, 0, 12, 9] -> 0x9c0f.
        let tok = for (_, tok): (u32, token) in u32:0..u32:17 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 9]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[7, 0]);
            let tok = send(tok, self.dac_ext_s, u8:0);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, _) = recv(tok, self.uo_r);
            let (tok, _) = recv(tok, self.uio_r);
            tok
        }(join());

        // Mode 7 (ADC + ADC->DAC loopback): params_reg holds 0x9c0f ({d=9, c=12, b=0, a=15}).
        // sel1[0] = 0 -> DAC0=a(15, MSB=1), DAC1=b(0, MSB=0); uo=0x0f, uio=0x9c.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 9]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[7, 0]);
        let tok = send(tok, self.dac_ext_s, u8:0);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, dac_lb01) = recv(tok, self.dac_r);
        let (tok, uo_adc) = recv(tok, self.uo_r);
        let (tok, uio_adc) = recv(tok, self.uio_r);
        assert_eq(uo_adc, u8:0x0f);
        assert_eq(uio_adc, u8:0x9c);
        assert_eq(dac_lb01, u1[2]:[1, 0]);

        // Mode 7 with sel1[0] = 1 -> DAC0=c(12, MSB=1), DAC1=d(9, MSB=1).
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 9]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[7, 1]);
        let tok = send(tok, self.dac_ext_s, u8:0);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, dac_lb23) = recv(tok, self.dac_r);
        let (tok, _) = recv(tok, self.uo_r);
        let (tok, _) = recv(tok, self.uio_r);
        assert_eq(dac_lb23, u1[2]:[1, 1]);

        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeat5DacTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[5]> in,
}

impl MegaBytebeat5DacTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (_, dac_sel_r) = chan<u3[5]>("dac_sel");
        let (_, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[5]>("dac");
        let (uo_s, _) = chan<u8>("uo");
        let (uio_s, _) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:5, u32:5, false, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self { terminator, en_s, step_s, step_mode_s, t_rst_s, adc_in_s, pcm_r, dac_r }
    }

    fn next(self) {
        // 16-tick ADC sweep latches knobs [5, 1, 3, 0] -> 0x0315 on tick 16 (sampled at tick 19, t=4).
        let tok = for (_, tok): (u32, token) in u32:0..u32:20 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        let exp_pcm = MegaBytebeat<u32:5, u32:5, false, false, false>::samples(u32:4, u16:0x0315);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac_on) = recv(tok, self.dac_r);
        assert_eq(got_pcm, exp_pcm);
        assert_eq(
            got_dac_on,
            u1[5]:[
                exp_pcm[0][7+:u1], exp_pcm[1][7+:u1], exp_pcm[2][7+:u1],
                exp_pcm[3][7+:u1], exp_pcm[4][7+:u1],
            ],
        );

        // Standby en=false clamps all 5 DACs to 0.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        assert_eq(got_dac_off, u1[5]:[0, ...]);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeat24SidesAndLutTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2[1]> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeat24SidesAndLutTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2[1]>("side");
        let (_, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        let (uo_s, _) = chan<u8>("uo");
        let (uio_s, _) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:24, u32:8, false, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self { terminator, en_s, step_s, step_mode_s, t_rst_s, adc_in_s, side_s, pcm_r, dac_r }
    }

    fn next(self) {
        // Run 8 frames (32 ticks): frames 0..3 use init params 0x0a2a, frames 4..7 use 0x2315.
        // Cycle Side::SIDE_A (0), SIDE_B (1), BONUS (2), DMM (3) across the 4 ticks of each frame.
        let (tok, _) = for (frame, (tok, held_pcm)): (u32, (token, u8[24])) in u32:0..u32:8 {
            let exp_params = if frame >= u32:4 { u16:0x2315 } else { u16:0x0a2a };
            let tok = for (cyc, tok): (u32, token) in u32:0..u32:4 {
                let side_val = cyc as u2;
                let tok = send(tok, self.en_s, true);
                let tok = send(tok, self.step_s, false);
                let tok = send(tok, self.step_mode_s, false);
                let tok = send(tok, self.t_rst_s, false);
                let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
                let tok = send(tok, self.side_s, u2[1]:[side_val]);
                let (tok, got_pcm) = recv(tok, self.pcm_r);
                let (tok, got_dac) = recv(tok, self.dac_r);
                assert_eq(got_pcm, held_pcm);
                let exp_dac = match side_val as Side {
                    Side::SIDE_A => u1[8]:[
                        held_pcm[0][7+:u1], held_pcm[1][7+:u1], held_pcm[2][7+:u1], held_pcm[3][7+:u1],
                        held_pcm[4][7+:u1], held_pcm[5][7+:u1], held_pcm[6][7+:u1], held_pcm[7][7+:u1],
                    ],
                    Side::SIDE_B => u1[8]:[
                        held_pcm[8][7+:u1], held_pcm[9][7+:u1], held_pcm[10][7+:u1], held_pcm[11][7+:u1],
                        held_pcm[12][7+:u1], held_pcm[13][7+:u1], held_pcm[14][7+:u1], held_pcm[15][7+:u1],
                    ],
                    Side::BONUS => u1[8]:[
                        held_pcm[16][7+:u1], held_pcm[17][7+:u1], held_pcm[18][7+:u1], held_pcm[19][7+:u1],
                        held_pcm[20][7+:u1], held_pcm[21][7+:u1], held_pcm[22][7+:u1], held_pcm[23][7+:u1],
                    ],
                    Side::DMM => u1[8]:[held_pcm[23][7+:u1], ...],
                };
                assert_eq(got_dac, exp_dac);
                tok
            }(tok);
            let next_held = MegaBytebeat<u32:24, u32:8, false, false, false>::samples(frame, exp_params);
            (tok, next_held)
        }((join(), u8[24]:[0, ...]));

        // Observe frame 7's latched outputs (all 24 tracks at t=7, params=0x2315) on BONUS side.
        let exp7 = MegaBytebeat<u32:24, u32:8, false, false, false>::samples(u32:7, u16:0x2315);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
        let tok = send(tok, self.side_s, u2[1]:[Side::BONUS as u2]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        assert_eq(got_pcm, exp7);
        assert_eq(
            got_dac,
            u1[8]:[
                exp7[16][7+:u1], exp7[17][7+:u1], exp7[18][7+:u1], exp7[19][7+:u1],
                exp7[20][7+:u1], exp7[21][7+:u1], exp7[22][7+:u1], exp7[23][7+:u1],
            ],
        );
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeat24TransportAndDmmTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2[1]> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeat24TransportAndDmmTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2[1]>("side");
        let (_, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        let (uo_s, _) = chan<u8>("uo");
        let (uio_s, _) = chan<u8>("uio");
        let (_, adc_mode_r) = chan<u2>("adc_mode");
        let (_, params_8b_r) = chan<u32>("params_8b");
        MegaBytebeat<u32:24, u32:8, false, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self { terminator, en_s, step_s, step_mode_s, t_rst_s, adc_in_s, side_s, pcm_r, dac_r }
    }

    fn next(self) {
        // Step grain to 0x80 (128 -> MSB=1 on dmm_staircase = t[8+:u8]) via step_mode=true,
        // checking Side::DMM broadcasts MSB=1 across all 8 DACs and t_rst clears back to 0.
        let tok = for (_, tok): (u32, token) in u32:0..u32:128 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, true);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.side_s, u2[1]:[Side::DMM as u2]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        // 4 more ticks latch grain=128 into pcm[23] = 0x80 (MSB=1).
        let tok = for (_, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.side_s, u2[1]:[Side::DMM as u2]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(tok);

        // Observe Side::DMM broadcast (all 8 DACs MSB=1) and assert t_rst=true.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, true);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.side_s, u2[1]:[Side::DMM as u2]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dmm_on) = recv(tok, self.dac_r);
        assert_eq(got_pcm[23], u8:0x80);
        assert_eq(got_dmm_on, u1[8]:[1, ...]);

        // Standby en=false clamps all 8 DACs to 0.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.side_s, u2[1]:[Side::DMM as u2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dmm_off) = recv(tok, self.dac_r);
        assert_eq(got_dmm_off, u1[8]:[0, ...]);
        send(tok, self.terminator, true);
    }
}

#[test]
fn megabytebeat_samples_8b_mode00_invariance_test() {
    // Mode 00 (4b synth): matches `samples(t, params)` bit-for-bit across all 24 tracks regardless of `params_8b`.
    let t0 = u32:0x12345;
    let p4 = u16:0x0a2a;
    let base = MegaBytebeat<N_TRACKS_24, u32:8, false, false, true>::samples(t0, p4);
    assert_eq(
        MegaBytebeat<N_TRACKS_24, u32:8, false, false, true>::samples_8b(
            t0, p4, u2:0, u32:0x00_00_00_00,
        ),
        base,
    );
    assert_eq(
        MegaBytebeat<N_TRACKS_24, u32:8, false, false, true>::samples_8b(
            t0, p4, u2:0, u32:0xff_aa_55_12,
        ),
        base,
    );
}

#[test]
fn megabytebeat_samples_8b_mode01_synth_test() {
    // Mode 01 (8b synth): independent of 4-bit `packed_params`; full 8-bit on all 8 mask/mod/pattern tracks,
    // and top 5 bits (`p[3+:u5]`, 0..31) on shift/small-multiplier parameters.
    let t = u32:0x123456;
    let p8 = u32:0x81_a0_37_2a;  // p0=0x2a (>>3=5), p1=0x37 (>>3=6), p2=0xa0 (>>3=20), p3=0x81 (>>3=16)
    let got_a = MegaBytebeat<N_TRACKS_24, u32:8, false, false, true>::samples_8b(
        t, u16:0x0000, u2:1, p8,
    );
    let got_b = MegaBytebeat<N_TRACKS_24, u32:8, false, false, true>::samples_8b(
        t, u16:0xffff, u2:1, p8,
    );
    assert_eq(got_a, got_b);
    // All 8 full-8b tracks across Side A, Side B, and Bonus:
    assert_eq(got_a[0], bytebeat::The42Melody::eval(t, u8:0x2a, u5:20));
    assert_eq(got_a[1], bytebeat::FractalTrees::eval(t, u8:0x2a, u9:162));
    assert_eq(got_a[3], bytebeat::ATuneToShare::eval(t, u5:5, u5:6, u8:0xa0));
    assert_eq(got_a[5], bytebeat::ViznutOrig::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    assert_eq(got_a[6], bytebeat::LostInSpace::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    assert_eq(got_a[8], bytebeat::RrrolaCa98::eval(t, p8));
    assert_eq(got_a[17], bytebeat::Tejeez123::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    assert_eq(got_a[21], bytebeat::Visy1st::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    // Shift/small-multiplier tracks use top 5 bits {a=5, b=6, c=20, d=16}:
    let p8_hi_all = bytebeat::all_samples(t, bytebeat::Params::unpack_8b_hi(p8));
    assert_eq(got_a[2], p8_hi_all[2]);
    assert_eq(got_a[4], p8_hi_all[4]);
    assert_eq(got_a[7], p8_hi_all[7]);
    assert_eq(got_a[15], p8_hi_all[15]);
    assert_eq(got_a[23], p8_hi_all[23]);

    // Divide-by-zero safety on T1 when p0 = 0 (m0 clamped to 1).
    let s_zero = MegaBytebeat<N_TRACKS_24, u32:8, false, false, true>::samples_8b(
        t, u16:0x0000, u2:1, u32:0x00_00_00_00,
    );
    assert_eq(s_zero[1], bytebeat::FractalTrees::eval(t, u8:0, u9:2));
}

#[test]
fn megabytebeat_samples_8b_mode10_4b_loopback_test() {
    // Mode 10 (4b ADC -> DAC mirrored loopback): [a<<4, b<<4, c<<4, d<<4] x2, independent of t & params_8b.
    let got = MegaBytebeat<N_TRACKS_24, u32:8, false, false, true>::samples_8b(
        u32:0x12345, u16:0xf951, u2:2, u32:0xff_aa_55_12,
    );
    assert_eq(
        got,
        u8[24]:[u8:0x10, u8:0x50, u8:0x90, u8:0xf0, u8:0x10, u8:0x50, u8:0x90, u8:0xf0, u8:0, ...],
    );
}

#[test]
fn megabytebeat_samples_8b_mode11_8b_loopback_test() {
    // Mode 11 (8b ADC -> DAC mirrored loopback): [p0, p1, p2, p3] x2, independent of t & params_4b.
    let got = MegaBytebeat<N_TRACKS_24, u32:8, false, false, true>::samples_8b(
        u32:0x12345, u16:0xffff, u2:3, u32:0xff_fe_80_01,
    );
    assert_eq(
        got,
        u8[24]:[u8:0x01, u8:0x80, u8:0xfe, u8:0xff, u8:0x01, u8:0x80, u8:0xfe, u8:0xff, u8:0, ...],
    );
}

#[test]
proc MegaBytebeat4bHysteresisProcTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2[1]> out,
    adc_mode_s: chan<u2> out,
    params_8b_s: chan<u32> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeat4bHysteresisProcTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2[1]>("side");
        let (_, dac_ext_r) = chan<u8>("dac_ext");
        let (adc_mode_s, adc_mode_r) = chan<u2>("adc_mode");
        let (params_8b_s, params_8b_r) = chan<u32>("params_8b");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        let (uo_s, _) = chan<u8>("uo");
        let (uio_s, _) = chan<u8>("uio");
        MegaBytebeat<N_TRACKS_24, u32:8, false, false, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            adc_mode_r, params_8b_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            side_s,
            adc_mode_s,
            params_8b_s,
            pcm_r,
            dac_r,
        }
    }

    fn next(self) {
        // Use mode 10 (4-bit ADC -> DAC mirrored loopback: [a<<4, b<<4, c<<4, d<<4] x2) to observe
        // 4-bit ADC hysteresis directly on `pcm_r`:
        //   Sweep 1 (ticks  0..15): [0, 1, 14, 15] -> cold-start commits [0, 1, 14, 15] at tick 16, sampled tick 19.
        //   Sweep 2 (ticks 16..31): [1, 0, 15, 14] -> ch0 holds 0, ch1 snaps 0, ch2 snaps 15, ch3 holds 15 at tick 32.
        //   Sweep 3 (ticks 32..47): [0, 1, 14, 15] -> dither suppressed: stays [0, 0, 15, 15] at tick 48.
        //   Sweep 4 (ticks 48..63): [1, 1, 14, 14] -> ch1/ch2 2nd consecutive -> [0, 1, 14, 15] at tick 64.
        //   Sweep 5 (ticks 64..79): [1, 1, 14, 14] -> ch0/ch3 2nd consecutive -> [1, 1, 14, 14] at tick 80.
        let sweeps = u4[4][5]:[
            u4[4]:[0, 1, 14, 15],
            u4[4]:[1, 0, 15, 14],
            u4[4]:[0, 1, 14, 15],
            u4[4]:[1, 1, 14, 14],
            u4[4]:[1, 1, 14, 14],
        ];
        let exp_lb = u8[4][5]:[
            u8[4]:[0x00, 0x10, 0xe0, 0xf0],
            u8[4]:[0x00, 0x00, 0xf0, 0xf0],
            u8[4]:[0x00, 0x00, 0xf0, 0xf0],
            u8[4]:[0x00, 0x10, 0xe0, 0xf0],
            u8[4]:[0x10, 0x10, 0xe0, 0xe0],
        ];
        let tok = for (tick, tok): (u32, token) in u32:0..u32:85 {
            let sw = tick >> u32:4;
            let cv = if sw < u32:5 { sweeps[sw] } else { sweeps[4] };
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, cv);
            let tok = send(tok, self.side_s, u2[1]:[u2:0]);
            let tok = send(tok, self.adc_mode_s, u2:2);
            let tok = send(tok, self.params_8b_s, u32:0);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            // Sample tick `16*k + 3` updates `pcm` from commit at `16*k`; visible at `16*k + 4`.
            if tick == u32:20 || tick == u32:36 || tick == u32:52 || tick == u32:68 || tick == u32:84 {
                let idx = (tick - u32:20) >> u32:4;
                let e = exp_lb[idx];
                assert_eq(got_pcm[0], e[0]);
                assert_eq(got_pcm[1], e[1]);
                assert_eq(got_pcm[2], e[2]);
                assert_eq(got_pcm[3], e[3]);
            } else {
                ()
            };
            tok
        }(join());
        send(tok, self.terminator, true);
    }
}
