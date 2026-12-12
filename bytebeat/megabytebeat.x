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

// 8-step musical grain-size lookup table for `step_mode` (`grain_sel: u3`, reset default = 3 -> 256).
// All 8 entries are monotonic multiples of 32 (max 1792 < 2048 -> fits in `u11`):
//   0:   64 (  8 ms, 125.0 Hz B2)
//   1:   96 ( 12 ms,  83.3 Hz E2)
//   2:  192 ( 24 ms,  41.7 Hz E1)
//   3:  256 ( 32 ms,  31.25 Hz B0, reset default)
//   4:  384 ( 48 ms, 1.5x)
//   5:  768 ( 96 ms, 3x)
//   6: 1280 (160 ms, 5x)
//   7: 1792 (224 ms, 7x)
pub const GRAIN_SEL_DEFAULT: u3 = u3:3;
pub const GRAIN_LENS: u11[8] = u11[8]:[
    u11:64,
    u11:96,
    u11:192,
    u11:256,
    u11:384,
    u11:768,
    u11:1280,
    u11:1792,
];

// Exhaustive 2-bit grain-size control command (decoded from synchronized `grain_up` / `grain_down`):
//   - `HOLD`  (0): hold current `grain_sel`
//   - `UP`    (1): saturating increment (`grain_sel + 1`, clamped at 7)
//   - `DOWN`  (2): saturating decrement (`grain_sel - 1`, clamped at 0)
//   - `RESET` (3): both inputs high (or simultaneous rising edges) -> snap immediately to `3` (256)
pub enum GrainCmd : u2 {
    HOLD = 0,
    UP = 1,
    DOWN = 2,
    RESET = 3,
}

pub fn grain_len(sel: u3) -> u11 {
    GRAIN_LENS[sel]
}

pub fn update_grain_sel(sel: u3, cmd: GrainCmd) -> u3 {
    match cmd {
        GrainCmd::HOLD => sel,
        GrainCmd::UP => if sel < u3:7 { sel + u3:1 } else { u3:7 },
        GrainCmd::DOWN => if sel > u3:0 { sel - u3:1 } else { u3:0 },
        GrainCmd::RESET => GRAIN_SEL_DEFAULT,
    }
}

// Per-tick input bundle to `MegaBytebeatSynth` / `MegaBytebeatCore`.
pub struct SynthTick {
    sample_tick: bool,
    params: bytebeat::SynthParams,
    grain_cmd: GrainCmd,
}

// Per-tick synthesizer output emitted by `MegaBytebeatSynth<N_TRACKS, GRAIN_CTRL>` before frame latching.
pub struct SynthFrame<N_TRACKS: u32> {
    sample_tick: bool,
    pcm: u8[N_TRACKS],
}

// Evaluate `N_TRACKS` canonical 4-bit bytebeat formulas at phase `t` and packed knobs `packed_params`.
pub fn samples<N_TRACKS: u32>(t: u32, packed_params: u16) -> u8[N_TRACKS] {
    bytebeat::samples<N_TRACKS>(t, packed_params)
}

// Advance phase counter `t = t_grain: u24 ++ t_osc: u8` (`GRAIN_CTRL == false`):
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

// Advance variable-grain phase `(grain_base, grain_off, grain_sel)` (`GRAIN_CTRL == true`):
//   - `grain_cmd` updates `grain_sel: u3` (reset default = 3 -> 256 samples, saturating 0..7,
//     `GrainCmd::RESET` snaps immediately to 3).
//   - `t_rst`: resets `(grain_base, grain_off)` to `(0, 0)` while preserving `grain_sel`.
//   - `step_mode == false` (free-run): `grain_base` tracks `t_eff + sample_tick` with `grain_off = 0`
//     so entering or leaving `step_mode` is seamless with zero phase discontinuity.
//   - `step_mode == true`: `grain_off` loops `[0 .. grain_len - 1]` around `grain_base`
//     (`t_eff = grain_base + grain_off`); `step_rising` advances `grain_base += grain_len`
//     and resets `grain_off = 0` (contiguous slice stepping; `+256` at default `grain_sel = 3`).
pub fn advance_grain(
    grain_base: u32,
    grain_off: u11,
    grain_sel: u3,
    sample_tick: bool,
    step_rising: bool,
    step_mode: bool,
    t_rst: bool,
    grain_cmd: GrainCmd,
) -> (u32, u11, u3) {
    let next_sel = update_grain_sel(grain_sel, grain_cmd);
    let len = grain_len(next_sel);
    let t_eff = grain_base + (grain_off as u32);
    if t_rst {
        (u32:0, u11:0, next_sel)
    } else if step_mode {
        if step_rising {
            (grain_base + (len as u32), u11:0, next_sel)
        } else if sample_tick {
            let next_off =
                if (grain_off + u11:1) >= len { u11:0 } else { grain_off + u11:1 };
            (grain_base, next_off, next_sel)
        } else {
            let next_off = if grain_off >= len { u11:0 } else { grain_off };
            (grain_base, next_off, next_sel)
        }
    } else {
        (t_eff + (sample_tick as u32), u11:0, next_sel)
    }
}

// Target-agnostic bytebeat synthesizer state (phase counter `t`, optional variable-grain state
// dead-state eliminated to 0 FFs when `!GRAIN_CTRL`, and registered `pcm` frame).
pub struct MegaBytebeatState<N_TRACKS: u32, GRAIN_CTRL: bool> {
    t: u32,
    grain_off: u11,
    grain_sel: u3,
    pcm: u8[N_TRACKS],
}

impl MegaBytebeatState {
    pub fn new() -> Self {
        MegaBytebeatState<N_TRACKS, GRAIN_CTRL> {
            t: u32:0,
            grain_off: u11:0,
            grain_sel: GRAIN_SEL_DEFAULT,
            pcm: u8[N_TRACKS]:[0, ...],
        }
    }

    pub fn step(
        self,
        st: SynthTick,
        step_rising: bool,
        step_mode: bool,
        t_rst: bool,
    ) -> (Self, u8[N_TRACKS]) {
        let t_eff = const if GRAIN_CTRL { self.t + (self.grain_off as u32) } else { self.t };
        let next_pcm = if st.sample_tick {
            bytebeat::samples_with<N_TRACKS>(t_eff, st.params)
        } else {
            self.pcm
        };
        let (next_t, next_grain_off, next_grain_sel) = const if GRAIN_CTRL {
            advance_grain(
                self.t, self.grain_off, self.grain_sel, st.sample_tick, step_rising, step_mode,
                t_rst, st.grain_cmd)
        } else {
            (
                advance_t(self.t, st.sample_tick, step_rising, step_mode, t_rst),
                u11:0,
                GRAIN_SEL_DEFAULT,
            )
        };
        (
            MegaBytebeatState<N_TRACKS, GRAIN_CTRL> {
                t: next_t,
                grain_off: next_grain_off,
                grain_sel: next_grain_sel,
                pcm: next_pcm,
            },
            self.pcm,
        )
    }
}

// Target-agnostic multi-track bytebeat synthesizer engine (transport phase `t: u32` +
// optional variable-grain state + `N_TRACKS` pure formulas). Emits `SynthFrame<N_TRACKS>` before
// frame latching so targets can mux pre-latch paths (e.g. ISHI-KAI frame-synchronous loopback)
// into one shared `pcm` bank.
pub proc MegaBytebeatSynth<N_TRACKS: u32, GRAIN_CTRL: bool> {
    synth_tick_r: chan<SynthTick> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    frame_s: chan<SynthFrame<N_TRACKS>> out,
    t: u32,
    grain_off: u11,
    grain_sel: u3,
}

impl MegaBytebeatSynth {
    pub fn new(
        synth_tick_r: chan<SynthTick> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        frame_s: chan<SynthFrame<N_TRACKS>> out,
    ) -> Self {
        Self {
            synth_tick_r,
            step_r,
            step_mode_r,
            t_rst_r,
            frame_s,
            t: u32:0,
            grain_off: u11:0,
            grain_sel: GRAIN_SEL_DEFAULT,
        }
    }

    fn next(self) {
        let t = read(self.t);
        let grain_off = read(self.grain_off);
        let grain_sel = read(self.grain_sel);

        let (tok_st, st) = recv(join(), self.synth_tick_r);
        let (tok_s, step_rising) = recv(join(), self.step_r);
        let (tok_m, step_mode) = recv(join(), self.step_mode_r);
        let (tok_r, t_rst) = recv(join(), self.t_rst_r);
        let tok = join(tok_st, tok_s, tok_m, tok_r);

        let t_eff = const if GRAIN_CTRL { t + (grain_off as u32) } else { t };
        let pcm = bytebeat::samples_with<N_TRACKS>(t_eff, st.params);
        let (next_t, next_grain_off, next_grain_sel) = const if GRAIN_CTRL {
            advance_grain(
                t, grain_off, grain_sel, st.sample_tick, step_rising, step_mode, t_rst,
                st.grain_cmd)
        } else {
            (advance_t(t, st.sample_tick, step_rising, step_mode, t_rst), u11:0, GRAIN_SEL_DEFAULT)
        };

        send(tok, self.frame_s, SynthFrame<N_TRACKS> { sample_tick: st.sample_tick, pcm });
        write(self.t, next_t);
        write(self.grain_off, next_grain_off);
        write(self.grain_sel, next_grain_sel);
    }
}

// Target-agnostic multi-track bytebeat core proc (transport + formula engine + PCM register).
pub proc MegaBytebeatCore<N_TRACKS: u32, GRAIN_CTRL: bool> {
    synth_tick_r: chan<SynthTick> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    pcm_s: chan<u8[N_TRACKS]> out,
    t: u32,
    grain_off: u11,
    grain_sel: u3,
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
        let init = MegaBytebeatState<N_TRACKS, GRAIN_CTRL>::new();
        Self {
            synth_tick_r,
            step_r,
            step_mode_r,
            t_rst_r,
            pcm_s,
            t: init.t,
            grain_off: init.grain_off,
            grain_sel: init.grain_sel,
            pcm: init.pcm,
        }
    }

    fn next(self) {
        let state = MegaBytebeatState<N_TRACKS, GRAIN_CTRL> {
            t: read(self.t),
            grain_off: read(self.grain_off),
            grain_sel: read(self.grain_sel),
            pcm: read(self.pcm),
        };

        let (tok_st, st) = recv(join(), self.synth_tick_r);
        let (tok_s, step_rising) = recv(join(), self.step_r);
        let (tok_m, step_mode) = recv(join(), self.step_mode_r);
        let (tok_r, t_rst) = recv(join(), self.t_rst_r);
        let tok = join(tok_st, tok_s, tok_m, tok_r);

        let (next_state, pcm_out) = state.step(st, step_rising, step_mode, t_rst);

        send(tok, self.pcm_s, pcm_out);
        write(self.t, next_state.t);
        write(self.grain_off, next_state.grain_off);
        write(self.grain_sel, next_state.grain_sel);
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
            grain_cmd: GrainCmd::HOLD,
        };
        send(tok, self.synth_tick_s, st);
        send(tok, self.en_s, tick.en);
    }
}

// Target-agnostic direct 1:1 synthesizer composing `adc_ramp::AdcRamp4b<false>`, `DirectParamStage`,
// `MegaBytebeatState<N_TRACKS, false>`, and `N_TRACKS` R-2R DACs over zero-depth cut-through internal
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

        adc_ramp::AdcRamp4b<false>::new(en_r, adc_in_r, adc_tick_s).spawn();
        DirectParamStage::new(adc_tick_r, synth_tick_s, en_out_s).spawn();

        let init = MegaBytebeatState<N_TRACKS, false>::new();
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
        let state = MegaBytebeatState<N_TRACKS, false> {
            t: read(self.t),
            grain_off: u11:0,
            grain_sel: GRAIN_SEL_DEFAULT,
            pcm: read(self.pcm),
        };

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
        MegaBytebeatSynth<u32:5, false>::new(synth_tick_r, step_r, step_mode_r, t_rst_r, frame_s)
            .spawn();
        Self { terminator, synth_tick_s, step_s, step_mode_s, t_rst_s, frame_r }
    }

    fn next(self) {
        let sp = bytebeat::SynthParams::from_4b(u16:0x0a2a);
        let tok = for (i, tok): (u32, token) in u32:0..u32:12 {
            let sample_tick = (i % u32:4) == u32:3;
            let tok = send(
                tok, self.synth_tick_s,
                SynthTick { sample_tick, params: sp, grain_cmd: GrainCmd::HOLD });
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
        MegaBytebeatCore<u32:5, false>::new(synth_tick_r, step_r, step_mode_r, t_rst_r, pcm_s)
            .spawn();
        Self { terminator, synth_tick_s, step_s, step_mode_s, t_rst_s, pcm_r }
    }

    fn next(self) {
        let sp = bytebeat::SynthParams::from_4b(u16:0x0a2a);
        // Step 5 frames (t = 0..4) with 1 sample_tick per 4 cycles; verify registered pcm lag.
        let (tok, held) = for (i, (tok, held)): (u32, (token, u8[5])) in u32:0..u32:20 {
            let sample_tick = (i % u32:4) == u32:3;
            let tok = send(
                tok, self.synth_tick_s,
                SynthTick { sample_tick, params: sp, grain_cmd: GrainCmd::HOLD });
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let (tok, got) = recv(tok, self.pcm_r);
            assert_eq(got, held);
            let next_held = if sample_tick { samples<u32:5>(i / u32:4, u16:0x0a2a) } else { held };
            (tok, next_held)
        }((join(), u8[5]:[0, ...]));

        let tok = send(
            tok, self.synth_tick_s,
            SynthTick { sample_tick: false, params: sp, grain_cmd: GrainCmd::HOLD });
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

#[test]
fn grain_len_table_invariants_test() {
    assert_eq(GRAIN_SEL_DEFAULT, u3:3);
    assert_eq(grain_len(GRAIN_SEL_DEFAULT), u11:256);
    assert_eq(grain_len(u3:0), u11:64);
    assert_eq(grain_len(u3:1), u11:96);
    assert_eq(grain_len(u3:2), u11:192);
    assert_eq(grain_len(u3:3), u11:256);
    assert_eq(grain_len(u3:4), u11:384);
    assert_eq(grain_len(u3:5), u11:768);
    assert_eq(grain_len(u3:6), u11:1280);
    assert_eq(grain_len(u3:7), u11:1792);
    // Strictly monotonic and every entry is a multiple of 32.
    for (i, _): (u32, ()) in u32:0..u32:8 {
        let cur = grain_len(i as u3);
        assert_eq(cur[0+:u5], u5:0);
        if i > u32:0 {
            assert_lt(grain_len((i - u32:1) as u3), cur);
        } else {
            ()
        }
    }(());
}

#[test]
fn update_grain_sel_saturating_up_down_test() {
    // Saturating UP from default 3 -> 4 -> 5 -> 6 -> 7 -> 7.
    let s = GRAIN_SEL_DEFAULT;
    let s = update_grain_sel(s, GrainCmd::HOLD);
    assert_eq(s, u3:3);
    let s = update_grain_sel(s, GrainCmd::UP);
    assert_eq(s, u3:4);
    let s = update_grain_sel(s, GrainCmd::UP);
    assert_eq(s, u3:5);
    let s = update_grain_sel(s, GrainCmd::UP);
    assert_eq(s, u3:6);
    let s = update_grain_sel(s, GrainCmd::UP);
    assert_eq(s, u3:7);
    let s = update_grain_sel(s, GrainCmd::UP);
    assert_eq(s, u3:7);

    // Saturating DOWN from 7 -> 0 -> 0.
    let s = for (_, cur): (u32, u3) in u32:0..u32:9 {
        update_grain_sel(cur, GrainCmd::DOWN)
    }(s);
    assert_eq(s, u3:0);
}

#[test]
fn update_grain_sel_reset_snaps_default_test() {
    // RESET snaps immediately to default 3 from every state 0..7.
    for (i, _): (u32, ()) in u32:0..u32:8 {
        assert_eq(update_grain_sel(i as u3, GrainCmd::RESET), GRAIN_SEL_DEFAULT);
    }(());
}

#[test]
fn advance_grain_all_sizes_loop_and_step_test() {
    // Verify loop wrap `[0 .. grain_len - 1]` and contiguous `step_rising` for every size 0..7.
    for (sel_i, _): (u32, ()) in u32:0..u32:8 {
        let sel = sel_i as u3;
        let len = grain_len(sel);
        let len32 = len as u32;

        // Loop `len + 5` samples around base=512: wraps cleanly from `len - 1` -> `0`.
        let (base, off, s) = for (i, (b, o, sl)): (u32, (u32, u11, u3)) in u32:0..u32:1800 {
            if i < (len32 + u32:5) {
                let exp_off = (i % len32) as u11;
                assert_eq(b, u32:512);
                assert_eq(o, exp_off);
                assert_eq(sl, sel);
                advance_grain(b, o, sl, true, false, true, false, GrainCmd::HOLD)
            } else {
                (b, o, sl)
            }
        }((u32:512, u11:0, sel));
        assert_eq(base, u32:512);
        assert_eq(off, u11:5);
        assert_eq(s, sel);

        // step_rising advances `grain_base += len` and resets `grain_off = 0`.
        let (b2, o2, sel2) =
            advance_grain(base, off, s, false, true, true, false, GrainCmd::HOLD);
        assert_eq(b2, u32:512 + len32);
        assert_eq(o2, u11:0);
        assert_eq(sel2, sel);

        // Simultaneous step_rising + sample_tick still lands cleanly at `grain_off = 0` of next slice.
        let (b3, o3, sel3) =
            advance_grain(b2, u11:17, sel2, true, true, true, false, GrainCmd::HOLD);
        assert_eq(b3, u32:512 + u32:2 * len32);
        assert_eq(o3, u11:0);
        assert_eq(sel3, sel);
    }(());
}

#[test]
fn advance_grain_shrink_wraps_off_test() {
    // Shrinking grain_sel while grain_off >= new_len immediately wraps grain_off to 0.
    let (b, o, s) =
        advance_grain(u32:1024, u11:200, u3:3, false, false, true, false, GrainCmd::DOWN);
    assert_eq(s, u3:2);  // len = 192 <= 200
    assert_eq(b, u32:1024);
    assert_eq(o, u11:0);
}

#[test]
fn advance_grain_freerun_step_mode_transition_test() {
    // Free-run <-> step_mode seamless transitions: freeze at t=100, advance 1 sample, unfreeze.
    let (b, o, s) =
        advance_grain(u32:99, u11:0, u3:4, true, false, false, false, GrainCmd::HOLD);
    assert_eq((b, o, s), (u32:100, u11:0, u3:4));
    let (b, o, s) = advance_grain(b, o, s, true, false, true, false, GrainCmd::HOLD);
    assert_eq((b, o, s), (u32:100, u11:1, u3:4));
    let (b, o, s) = advance_grain(b, o, s, true, false, false, false, GrainCmd::HOLD);
    assert_eq((b, o, s), (u32:102, u11:0, u3:4));
}

#[test]
fn advance_grain_trst_preserves_sel_test() {
    // t_rst resets (grain_base, grain_off) to (0, 0) while preserving grain_sel.
    let (b, o, s) =
        advance_grain(u32:4096, u11:50, u3:6, true, true, true, true, GrainCmd::HOLD);
    assert_eq((b, o, s), (u32:0, u11:0, u3:6));
}

#[test]
proc MegaBytebeatSynthGrainCtrlTest {
    terminator: chan<bool> out,
    synth_tick_s: chan<SynthTick> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    frame_r: chan<SynthFrame<5>> in,
}

impl MegaBytebeatSynthGrainCtrlTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (synth_tick_s, synth_tick_r) = chan<SynthTick>("synth_tick");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (frame_s, frame_r) = chan<SynthFrame<5>>("frame");
        MegaBytebeatSynth<u32:5, true>::new(synth_tick_r, step_r, step_mode_r, t_rst_r, frame_s)
            .spawn();
        Self { terminator, synth_tick_s, step_s, step_mode_s, t_rst_s, frame_r }
    }

    fn next(self) {
        let sp = bytebeat::SynthParams::from_4b(u16:0x0a2a);
        // 3x DOWN (3 -> 0 -> len=64), then 2x step_rising (+64, +64 -> base=128), then RESET + step (+256 -> 384).
        let tok = for (_, tok): (u32, token) in u32:0..u32:3 {
            let tok = send(
                tok, self.synth_tick_s,
                SynthTick { sample_tick: false, params: sp, grain_cmd: GrainCmd::DOWN });
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let (tok, _) = recv(tok, self.frame_r);
            tok
        }(join());

        let tok = for (_, tok): (u32, token) in u32:0..u32:2 {
            let tok = send(
                tok, self.synth_tick_s,
                SynthTick { sample_tick: false, params: sp, grain_cmd: GrainCmd::HOLD });
            let tok = send(tok, self.step_s, true);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let (tok, _) = recv(tok, self.frame_r);
            tok
        }(tok);

        // Observe t_eff == 128 and issue RESET + step_rising -> base = 128 + 256 = 384.
        let tok = send(
            tok, self.synth_tick_s,
            SynthTick { sample_tick: true, params: sp, grain_cmd: GrainCmd::RESET });
        let tok = send(tok, self.step_s, true);
        let tok = send(tok, self.step_mode_s, true);
        let tok = send(tok, self.t_rst_s, false);
        let (tok, got128) = recv(tok, self.frame_r);
        assert_eq(got128.pcm, samples<u32:5>(u32:128, u16:0x0a2a));

        // Observe t_eff == 384.
        let tok = send(
            tok, self.synth_tick_s,
            SynthTick { sample_tick: false, params: sp, grain_cmd: GrainCmd::HOLD });
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, true);
        let tok = send(tok, self.t_rst_s, false);
        let (tok, got384) = recv(tok, self.frame_r);
        assert_eq(got384.pcm, samples<u32:5>(u32:384, u16:0x0a2a));

        send(tok, self.terminator, true);
    }
}

