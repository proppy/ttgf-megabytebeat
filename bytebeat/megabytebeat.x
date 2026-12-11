// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Target-Agnostic Mixed-Signal Multi-Track Bytebeat Synthesizer Core.
//
// Provides clean, composable XLS procs with zero target-specific modes or dead channels:
//   - `MegaBytebeatSynth<N_TRACKS>`: pure transport (`t: u32`) + multi-track bytebeat synthesizer
//     (`bytebeat::samples_with<N_TRACKS>`) emitting `SynthFrame<N_TRACKS> { sample_tick, pcm }` so
//     targets can mux pre-latch paths (e.g. frame-synchronous loopback) into one shared `pcm` bank.
//   - `MegaBytebeatCore<N_TRACKS>`: transport + multi-track synthesizer + registered `pcm` frame
//     output (`pcm: u8[N_TRACKS]`).
//   - `MegaBytebeat<N_TRACKS>`: direct 1:1 child-proc composition (`AdcRamp4b` ->
//     `DirectParamStage` -> `MegaBytebeatState<N_TRACKS>` -> `N_TRACKS` R-2R DACs)
//     connected via zero-depth cut-through channels (`chan<T, u32:0>` / `xls_fifo_wrapper`).
//
// Target specializations compose `adc_ramp::AdcRamp4b` and `MegaBytebeatCore`/`MegaBytebeatSynth`
// with their own front-end parameter adapters and back-end DAC/output mux procs:
//   - `ttgf/tt_megabytebeat.x` (`MegaBytebeatTT`): 5 tracks, 2 muxed DACs, `uo_s`/`uio_s`, Modes 5..7.
//   - `ishikai/ishikai_megabytebeat.x` (`MegaBytebeatIshikai`): 24 tracks, 8 DACs, `Side`, `AdcMode`.

#![feature(explicit_state_access)]

import std;

import adc_ramp;
import bytebeat;
import dac;

pub const N_TRACKS: u32 = u32:5;
pub const N_TRACKS_24: u32 = bytebeat::N_TRACKS_24;
pub type TrackSel = uN[std::clog2<u32:32>(N_TRACKS)];

// Per-tick input bundle to `MegaBytebeatSynth` / `MegaBytebeatCore`.
pub struct SynthTick {
    sample_tick: bool,
    params: bytebeat::SynthParams,
}

// Per-tick synthesizer output emitted by `MegaBytebeatSynth<N_TRACKS>` before frame latching.
pub struct SynthFrame<N_TRACKS: u32> {
    sample_tick: bool,
    pcm: u8[N_TRACKS],
}

// Evaluate `N_TRACKS` canonical 4-bit bytebeat formulas at phase `t` and packed knobs `packed_params`.
pub fn samples<N_TRACKS: u32>(t: u32, packed_params: u16) -> u8[N_TRACKS] {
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

// Target-agnostic bytebeat synthesizer state (phase counter `t` + registered `pcm` frame).
pub struct MegaBytebeatState<N_TRACKS: u32> {
    t: u32,
    pcm: u8[N_TRACKS],
}

impl MegaBytebeatState {
    pub fn new() -> Self {
        Self { t: u32:0, pcm: u8[N_TRACKS]:[0, ...] }
    }

    pub fn step(
        self,
        st: SynthTick,
        step_rising: bool,
        step_mode: bool,
        t_rst: bool,
    ) -> (Self, u8[N_TRACKS]) {
        let next_pcm = if st.sample_tick {
            bytebeat::samples_with<N_TRACKS>(self.t, st.params)
        } else {
            self.pcm
        };
        let next_t = advance_t(self.t, st.sample_tick, step_rising, step_mode, t_rst);
        (Self { t: next_t, pcm: next_pcm }, self.pcm)
    }
}

// Target-agnostic multi-track bytebeat synthesizer engine (transport phase `t: u32` +
// `N_TRACKS` pure formulas). Emits `SynthFrame<N_TRACKS>` before frame latching so targets can
// mux pre-latch paths (e.g. ISHI-KAI frame-synchronous loopback) into one shared `pcm` bank.
pub proc MegaBytebeatSynth<N_TRACKS: u32> {
    synth_tick_r: chan<SynthTick> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    frame_s: chan<SynthFrame<N_TRACKS>> out,
    t: u32,
}

impl MegaBytebeatSynth {
    pub fn new(
        synth_tick_r: chan<SynthTick> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        frame_s: chan<SynthFrame<N_TRACKS>> out,
    ) -> Self {
        Self { synth_tick_r, step_r, step_mode_r, t_rst_r, frame_s, t: u32:0 }
    }

    fn next(self) {
        let t = read(self.t);

        let (tok_st, st) = recv(join(), self.synth_tick_r);
        let (tok_s, step_rising) = recv(join(), self.step_r);
        let (tok_m, step_mode) = recv(join(), self.step_mode_r);
        let (tok_r, t_rst) = recv(join(), self.t_rst_r);
        let tok = join(tok_st, tok_s, tok_m, tok_r);

        let pcm = bytebeat::samples_with<N_TRACKS>(t, st.params);
        let next_t = advance_t(t, st.sample_tick, step_rising, step_mode, t_rst);

        send(tok, self.frame_s, SynthFrame<N_TRACKS> { sample_tick: st.sample_tick, pcm });
        write(self.t, next_t);
    }
}

// Target-agnostic multi-track bytebeat core proc (transport + formula engine + PCM register).
pub proc MegaBytebeatCore<N_TRACKS: u32> {
    synth_tick_r: chan<SynthTick> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    pcm_s: chan<u8[N_TRACKS]> out,
    t: u32,
    pcm: u8[N_TRACKS],
}

impl MegaBytebeatCore {
    pub fn new(
        synth_tick_r: chan<SynthTick> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        pcm_s: chan<u8[N_TRACKS]> out,
    ) -> Self {
        let init = MegaBytebeatState<N_TRACKS>::new();
        Self {
            synth_tick_r,
            step_r,
            step_mode_r,
            t_rst_r,
            pcm_s,
            t: init.t,
            pcm: init.pcm,
        }
    }

    fn next(self) {
        let state = MegaBytebeatState<N_TRACKS> { t: read(self.t), pcm: read(self.pcm) };

        let (tok_st, st) = recv(join(), self.synth_tick_r);
        let (tok_s, step_rising) = recv(join(), self.step_r);
        let (tok_m, step_mode) = recv(join(), self.step_mode_r);
        let (tok_r, t_rst) = recv(join(), self.t_rst_r);
        let tok = join(tok_st, tok_s, tok_m, tok_r);

        let (next_state, pcm_out) = state.step(st, step_rising, step_mode, t_rst);

        send(tok, self.pcm_s, pcm_out);
        write(self.t, next_state.t);
        write(self.pcm, next_state.pcm);
    }
}

// Stateless 0-FF adapter forwarding 4-bit ADC ticks to `MegaBytebeatCore` and downstream DAC gating.
proc DirectParamStage {
    adc_tick_r: chan<adc_ramp::Adc4bTick> in,
    synth_tick_s: chan<SynthTick> out,
    en_s: chan<bool> out,
}

impl DirectParamStage {
    fn new(
        adc_tick_r: chan<adc_ramp::Adc4bTick> in,
        synth_tick_s: chan<SynthTick> out,
        en_s: chan<bool> out,
    ) -> Self {
        Self { adc_tick_r, synth_tick_s, en_s }
    }

    fn next(self) {
        let (tok, tick) = recv(join(), self.adc_tick_r);
        let st = SynthTick {
            sample_tick: tick.sample_tick,
            params: bytebeat::SynthParams::from_4b(tick.params),
        };
        send(tok, self.synth_tick_s, st);
        send(tok, self.en_s, tick.en);
    }
}

// Target-agnostic direct 1:1 synthesizer composing `adc_ramp::AdcRamp4b`, `DirectParamStage`,
// `MegaBytebeatState<N_TRACKS>`, and `N_TRACKS` R-2R DACs over zero-depth cut-through internal
// channels (`chan<..., u32:0>`).
pub proc MegaBytebeat<N_TRACKS: u32> {
    synth_tick_r: chan<SynthTick> in,
    en_r: chan<bool> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    pcm_s: chan<u8[N_TRACKS]> out,
    dac_s: chan<u1[N_TRACKS]> out,
    t: u32,
    pcm: u8[N_TRACKS],
}

impl MegaBytebeat {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        pcm_s: chan<u8[N_TRACKS]> out,
        dac_s: chan<u1[N_TRACKS]> out,
    ) -> Self {
        let (adc_tick_s, adc_tick_r) = chan<adc_ramp::Adc4bTick, u32:0>("adc_tick");
        let (synth_tick_s, synth_tick_r) = chan<SynthTick, u32:0>("synth_tick");
        let (en_out_s, en_out_r) = chan<bool, u32:0>("en_out");

        adc_ramp::AdcRamp4b::new(en_r, adc_in_r, adc_tick_s).spawn();
        DirectParamStage::new(adc_tick_r, synth_tick_s, en_out_s).spawn();

        let init = MegaBytebeatState<N_TRACKS>::new();
        Self {
            synth_tick_r,
            en_r: en_out_r,
            step_r,
            step_mode_r,
            t_rst_r,
            pcm_s,
            dac_s,
            t: init.t,
            pcm: init.pcm,
        }
    }

    fn next(self) {
        let state = MegaBytebeatState<N_TRACKS> { t: read(self.t), pcm: read(self.pcm) };

        let (tok_st, st) = recv(join(), self.synth_tick_r);
        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_s, step_rising) = recv(join(), self.step_r);
        let (tok_m, step_mode) = recv(join(), self.step_mode_r);
        let (tok_r, t_rst) = recv(join(), self.t_rst_r);
        let tok = join(tok_st, tok_e, tok_s, tok_m, tok_r);

        let (next_state, pcm_out) = state.step(st, step_rising, step_mode, t_rst);
        let dacs = dac::r2r_dac_bank<N_TRACKS>(en, pcm_out);

        send(tok, self.pcm_s, pcm_out);
        send(tok, self.dac_s, dacs);
        write(self.t, next_state.t);
        write(self.pcm, next_state.pcm);
    }
}

#[test]
fn megabytebeat_advance_t_free_run_test() {
    // Free-run (step_mode=false): bit-exact sequential t = 0..512 via natural low-byte overflow.
    let t = for (i, t): (u32, u32) in u32:0..u32:512 {
        assert_eq(t, i);
        advance_t(t, true, false, false, false)
    }(u32:0);
    assert_eq(t, u32:512);
    // Without sample_tick, free-run holds t unchanged even if step_rising is asserted.
    assert_eq(advance_t(t, false, true, false, false), u32:512);
}

#[test]
fn megabytebeat_advance_t_freeze_test() {
    // Step mode (step_mode=true, step_rising=false): holds grain=2 while low byte loops 0..255.
    let t = for (i, t): (u32, u32) in u32:0..u32:300 {
        assert_eq(t, (u32:2 << u32:8) | (i & u32:0xff));
        advance_t(t, true, false, true, false)
    }(u32:2 << u32:8);
    assert_eq(t[8+:u24], u24:2);
    assert_eq(t[0+:u8], u8:44);
}

#[test]
fn megabytebeat_advance_t_step_rising_test() {
    // Each step_rising pulse increments grain +1 independently of sample_tick.
    let t0 = (u32:2 << u32:8) | u32:44;
    let t1 = advance_t(t0, false, true, true, false);
    assert_eq(t1[8+:u24], u24:3);
    assert_eq(t1[0+:u8], u8:44);

    let t2 = advance_t(t1, true, false, true, false);
    assert_eq(t2[8+:u24], u24:3);
    assert_eq(t2[0+:u8], u8:45);

    let t3 = advance_t(t2, true, true, true, false);
    assert_eq(t3[8+:u24], u24:4);
    assert_eq(t3[0+:u8], u8:46);
}

#[test]
fn megabytebeat_advance_t_reset_test() {
    // Active-HIGH t_rst resets t = 0 and holds t = 0 while asserted; release resumes from 0.
    let t0 = (u32:4 << u32:8) | u32:45;
    let t1 = advance_t(t0, true, true, true, true);
    assert_eq(t1, u32:0);
    let t2 = advance_t(t1, true, false, false, true);
    assert_eq(t2, u32:0);
    let t3 = advance_t(t2, true, false, false, false);
    assert_eq(t3, u32:1);
}

#[test]
fn megabytebeat_samples_test() {
    let params = u16:0x0a2a;  // a=0xa, b=0x2, c=0xa, d=0x0
    assert_eq(samples<u32:5>(u32:0, u16:0x0000), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(samples<u32:5>(u32:0, params), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(samples<u32:5>(u32:0, u16:0xffff), u8[5]:[0, 0, 0, 0, 0]);
    let got = samples<u32:5>(u32:2048, params);
    let p = bytebeat::Params::unpack(u16:0x0a2a);
    assert_eq(got[0], bytebeat::The42Melody::sample(u32:2048, p));
    assert_eq(got[1], bytebeat::FractalTrees::sample(u32:2048, p));
    assert_eq(got[2], bytebeat::UntitledDroid::sample(u32:2048, p));
    assert_eq(got[3], bytebeat::ATuneToShare::sample(u32:2048, p));
    assert_eq(got[4], bytebeat::SierpinskiHarmony::sample(u32:2048, p));
}

#[test]
proc MegaBytebeatSynthTest {
    terminator: chan<bool> out,
    synth_tick_s: chan<SynthTick> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    frame_r: chan<SynthFrame<5>> in,
}

impl MegaBytebeatSynthTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (synth_tick_s, synth_tick_r) = chan<SynthTick>("synth_tick");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (frame_s, frame_r) = chan<SynthFrame<5>>("frame");
        MegaBytebeatSynth<u32:5>::new(synth_tick_r, step_r, step_mode_r, t_rst_r, frame_s).spawn();
        Self { terminator, synth_tick_s, step_s, step_mode_s, t_rst_s, frame_r }
    }

    fn next(self) {
        let sp = bytebeat::SynthParams::from_4b(u16:0x0a2a);
        let tok = for (i, tok): (u32, token) in u32:0..u32:12 {
            let sample_tick = (i % u32:4) == u32:3;
            let tok = send(tok, self.synth_tick_s, SynthTick { sample_tick, params: sp });
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let (tok, got) = recv(tok, self.frame_r);
            assert_eq(got.sample_tick, sample_tick);
            assert_eq(got.pcm, samples<u32:5>(i / u32:4, u16:0x0a2a));
            tok
        }(join());
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatCoreTest {
    terminator: chan<bool> out,
    synth_tick_s: chan<SynthTick> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    pcm_r: chan<u8[5]> in,
}

impl MegaBytebeatCoreTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (synth_tick_s, synth_tick_r) = chan<SynthTick>("synth_tick");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        MegaBytebeatCore<u32:5>::new(synth_tick_r, step_r, step_mode_r, t_rst_r, pcm_s).spawn();
        Self { terminator, synth_tick_s, step_s, step_mode_s, t_rst_s, pcm_r }
    }

    fn next(self) {
        let sp = bytebeat::SynthParams::from_4b(u16:0x0a2a);
        // Step 5 frames (t = 0..4) with 1 sample_tick per 4 cycles; verify registered pcm lag.
        let (tok, held) = for (i, (tok, held)): (u32, (token, u8[5])) in u32:0..u32:20 {
            let sample_tick = (i % u32:4) == u32:3;
            let tok = send(tok, self.synth_tick_s, SynthTick { sample_tick, params: sp });
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let (tok, got) = recv(tok, self.pcm_r);
            assert_eq(got, held);
            let next_held = if sample_tick { samples<u32:5>(i / u32:4, u16:0x0a2a) } else { held };
            (tok, next_held)
        }((join(), u8[5]:[0, ...]));

        let tok = send(tok, self.synth_tick_s, SynthTick { sample_tick: false, params: sp });
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let (tok, got_last) = recv(tok, self.pcm_r);
        assert_eq(got_last, held);
        assert_eq(got_last, samples<u32:5>(u32:4, u16:0x0a2a));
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
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[5]>("dac");
        MegaBytebeat<u32:5>::new(en_r, step_r, step_mode_r, t_rst_r, adc_in_r, pcm_s, dac_s)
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

        let exp_pcm = samples<u32:5>(u32:4, u16:0x0315);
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
