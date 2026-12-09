// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Unified Mixed-Signal Multi-Track Bytebeat Synthesizer Proc (parametric on `N_TRACKS`, `N_DAC`,
// `DAC_SEL`, & `DEBUG_MODE`).
// Composes 4x 4-bit ramp ADCs (`adc_ramp::AdcState::step` via #[extern_verilog]),
// `N_TRACKS` canonical bytebeat formulas from `src/bytebeat.x` (single shared `t: u32` counter
// enabling XLS cross-track CSE via `unroll_for!`), and `N_DAC` 8-bit poly R-2R DACs
// (`dac::r2r_dac_bank<N_DAC>` via #[extern_verilog]) with combinational `en` standby power-gating.
//
// Specialized by thin target top wrappers:
//   - `src/tt_megabytebeat.x` (`MegaBytebeatTT`): `MegaBytebeat<u32:5, u32:2, true, true>`
//     (5 tracks, 2 muxed DACs + raw 8-bit parallel PCM on `uo_s` + zero-FF characterization modes on `dac0_sel = 5..7`)
//   - `ishikai/ishikai_megabytebeat.x` (`MegaBytebeatIshikai`): `MegaBytebeat<u32:24, u32:8, false, false>`
//     (24 tracks, 8 simultaneous DACs selected by `Side : u2` = `SIDE_A`/`SIDE_B`/`BONUS`/`DMM`; `DEBUG_MODE = false`)

#![feature(explicit_state_access)]

import std;

import adc_ramp;
import bytebeat;
import dac;

pub const N_TRACKS: u32 = u32:5;
pub const N_TRACKS_24: u32 = bytebeat::N_TRACKS_24;
pub type TrackSel = uN[std::clog2(N_TRACKS)];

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
//   - `DAC_SEL == true` (per-DAC mux, e.g. TT `<5, 2, true, true>`): `N_DAC` entries of `clog2(N_TRACKS)` bits.
//   - `!DAC_SEL && N_TRACKS > N_DAC` (banked `Side` enum, e.g. ISHI-KAI `<24, 8, false, false>`): `u2[1]`.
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
pub proc MegaBytebeat<
    N_TRACKS: u32,
    N_DAC: u32,
    DAC_SEL: bool,
    DEBUG_MODE: bool,
> {
    en_r: chan<bool> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    adc_in_r: chan<u4[4]> in,
    dac_sel_r: chan<uN[sel_bits(N_TRACKS, N_DAC, DAC_SEL)][sel_len(N_TRACKS, N_DAC, DAC_SEL)]> in,
    dac_ext_r: chan<u8> in,
    pcm_s: chan<u8[N_TRACKS]> out,
    dac_s: chan<u1[N_DAC]> out,
    uo_s: chan<u8> out,
    uio_s: chan<u8> out,
    // Flopped ramp-ADC state (`count`, `done`, `cmp_q`, and per-channel crossing latches `vals`):
    // each 4-bit conversion sweeps 16 ticks, and registering comparator results isolates
    // raw analog `sc_adc_ramp_1ch_4b` transitions from the bytebeat/DAC combinational
    // paths under `--flop_outputs=false`.
    adc: adc_ramp::AdcState,
    // Last completed 16-step ADC sweep, latched atomically on `adc_vld` so mid-sweep
    // updates to `adc.vals` never tear parameters across channels.
    params: u16,
    t: u32,
    // Registered N_TRACKS-track PCM frame for glitch-free R-2R DAC & parallel PCM drive under
    // `--flop_outputs=false`.
    pcm: u8[N_TRACKS],
}

impl MegaBytebeat {
    pub fn samples(t: u32, packed_params: u16) -> u8[N_TRACKS] {
        bytebeat::samples<N_TRACKS>(t, packed_params)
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

    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<uN[sel_bits(N_TRACKS, N_DAC, DAC_SEL)][sel_len(N_TRACKS, N_DAC, DAC_SEL)]> in,
        dac_ext_r: chan<u8> in,
        pcm_s: chan<u8[N_TRACKS]> out,
        dac_s: chan<u1[N_DAC]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        Self {
            en_r,
            step_r,
            step_mode_r,
            t_rst_r,
            adc_in_r,
            dac_sel_r,
            dac_ext_r,
            pcm_s,
            dac_s,
            uo_s,
            uio_s,
            adc: adc_ramp::AdcState::new(),
            params: u16:0x0a2a,  // a=0xa, b=0x2, c=0xa, d=0x0
            t: u32:0,
            pcm: u8[N_TRACKS]:[0, ...],
        }
    }

    fn next(self) {
        let adc = read(self.adc);
        let params_reg = read(self.params);
        let t = read(self.t);
        let pcm = read(self.pcm);

        let bank_sel = is_bank_sel(N_TRACKS, N_DAC, DAC_SEL);
        let n_sel = sel_len(N_TRACKS, N_DAC, DAC_SEL);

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
        let tok = join(tok_e, tok_s, tok_m, tok_r, tok_a, tok_d, tok_x);

        let sel0 = dac_sel[0];
        let sel1 = dac_sel[u32:1 % n_sel];
        let mode = if DEBUG_MODE && DAC_SEL { sel0 as u3 } else { u3:0 };
        let side = if bank_sel { (sel0 as u2) as Side } else { Side::SIDE_A };

        let (next_adc, _, adc_vld, adc_params) = adc.step(en, adc_in);
        // Live ADC sweep always updates `self.params` in the background so switching out of
        // preset mode (sel0 == 5) immediately restores live knobs without waiting 16 ticks.
        let params = if adc_vld { adc_params } else { params_reg };
        let params_eff = match mode {
            u3:5 => u16:0x0a2a,
            _ => params,
        };

        // Advance sample every 4 ticks (32.000 kHz / 4 -> exact 8000.000 Hz audio).
        let sample_tick = (adc.count & u4:3) == u4:3;
        let next_pcm = if sample_tick {
            MegaBytebeat<N_TRACKS, N_DAC, DAC_SEL, DEBUG_MODE>::samples(t, params_eff)
        } else {
            pcm
        };
        let next_t = MegaBytebeat<N_TRACKS, N_DAC, DAC_SEL, DEBUG_MODE>::advance_t(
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

        send(tok, self.pcm_s, pcm);
        send(tok, self.dac_s, dacs);
        send_if(tok, self.uo_s, DEBUG_MODE, uo_out);
        send_if(tok, self.uio_s, DEBUG_MODE, uio_out);
        write(self.adc, next_adc);
        write(self.params, params);
        write(self.t, next_t);
        write(self.pcm, next_pcm);
    }
}

#[test]
fn megabytebeat_advance_t_free_run_test() {
    // Free-run (step_mode=false): bit-exact sequential t = 0..512 via natural low-byte overflow.
    let t = for (i, t): (u32, u32) in u32:0..u32:512 {
        assert_eq(t, i);
        MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t, true, false, false, false)
    }(u32:0);
    assert_eq(t, u32:512);
    // Without sample_tick, free-run holds t unchanged even if step_rising is asserted.
    assert_eq(MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t, false, true, false, false), u32:512);
}

#[test]
fn megabytebeat_advance_t_freeze_test() {
    // Step mode (step_mode=true, step_rising=false): holds grain=2 while low byte loops 0..255.
    let t = for (i, t): (u32, u32) in u32:0..u32:300 {
        assert_eq(t, (u32:2 << u32:8) | (i & u32:0xff));
        MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t, true, false, true, false)
    }(u32:2 << u32:8);
    assert_eq(t[8+:u24], u24:2);
    assert_eq(t[0+:u8], u8:44);
}

#[test]
fn megabytebeat_advance_t_step_rising_test() {
    // Each step_rising pulse increments grain +1 independently of sample_tick.
    let t0 = (u32:2 << u32:8) | u32:44;
    let t1 = MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t0, false, true, true, false);
    assert_eq(t1[8+:u24], u24:3);
    assert_eq(t1[0+:u8], u8:44);

    let t2 = MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t1, true, false, true, false);
    assert_eq(t2[8+:u24], u24:3);
    assert_eq(t2[0+:u8], u8:45);

    let t3 = MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t2, true, true, true, false);
    assert_eq(t3[8+:u24], u24:4);
    assert_eq(t3[0+:u8], u8:46);
}

#[test]
fn megabytebeat_advance_t_reset_test() {
    // Active-HIGH t_rst resets t = 0 and holds t = 0 while asserted; release resumes from 0.
    let t0 = (u32:4 << u32:8) | u32:45;
    let t1 = MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t0, true, true, true, true);
    assert_eq(t1, u32:0);
    let t2 = MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t1, true, false, false, true);
    assert_eq(t2, u32:0);
    let t3 = MegaBytebeat<u32:5, u32:2, true, true>::advance_t(t2, true, false, false, false);
    assert_eq(t3, u32:1);
}

#[test]
fn megabytebeat_samples_test() {
    let params = u16:0x0a2a;  // a=0xa, b=0x2, c=0xa, d=0x0
    assert_eq(
        MegaBytebeat<u32:5, u32:2, true, true>::samples(u32:0, u16:0x0000),
        u8[5]:[0, 0, 0, 0, 0],
    );
    assert_eq(
        MegaBytebeat<u32:5, u32:2, true, true>::samples(u32:0, params),
        u8[5]:[0, 0, 0, 0, 0],
    );
    assert_eq(
        MegaBytebeat<u32:5, u32:2, true, true>::samples(u32:0, u16:0xffff),
        u8[5]:[0, 0, 0, 0, 0],
    );
    let got = MegaBytebeat<u32:5, u32:2, true, true>::samples(u32:2048, params);
    assert_eq(got[0], bytebeat::the42melody(u32:2048, bytebeat::THE42_MASK_LUT[10], u8:10));
    assert_eq(
        got[1],
        bytebeat::fractaltrees(u32:2048, bytebeat::FRACTAL_M0_LUT[10], bytebeat::FRACTAL_M1_LUT[10]),
    );
    assert_eq(got[2], bytebeat::untitleddroid(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(
        got[3],
        bytebeat::atunetoshare(u32:2048, u4:0xa, u4:0x2, bytebeat::ATUNE_MASK_LUT[10]),
    );
    assert_eq(got[4], bytebeat::sierpinskiharmony(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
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
        MegaBytebeat<u32:5, u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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
                        MegaBytebeat<u32:5, u32:2, true, true>::samples(t_cnt, exp_params),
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
        assert_eq(got_pcm, MegaBytebeat<u32:5, u32:2, true, true>::samples(u32:4, u16:0x0315));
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
        MegaBytebeat<u32:5, u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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
        let exp_pcm = MegaBytebeat<u32:5, u32:2, true, true>::samples(u32:4, u16:0x0315);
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
        MegaBytebeat<u32:5, u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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
        MegaBytebeat<u32:5, u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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
        let exp_preset = MegaBytebeat<u32:5, u32:2, true, true>::samples(u32:4, u16:0x0a2a);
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
        let exp_live = MegaBytebeat<u32:5, u32:2, true, true>::samples(u32:5, u16:0x3c0f);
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
        MegaBytebeat<u32:5, u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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
        MegaBytebeat<u32:5, u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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
        MegaBytebeat<u32:5, u32:5, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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

        let exp_pcm = MegaBytebeat<u32:5, u32:5, false, false>::samples(u32:4, u16:0x0315);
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
        MegaBytebeat<u32:24, u32:8, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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
            let next_held = MegaBytebeat<u32:24, u32:8, false, false>::samples(frame, exp_params);
            (tok, next_held)
        }((join(), u8[24]:[0, ...]));

        // Observe frame 7's latched outputs (all 24 tracks at t=7, params=0x2315) on BONUS side.
        let exp7 = MegaBytebeat<u32:24, u32:8, false, false>::samples(u32:7, u16:0x2315);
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
        MegaBytebeat<u32:24, u32:8, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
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

