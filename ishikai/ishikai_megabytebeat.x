// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// ISHI-KAI 5.0 V VDD_BB top-level specialization composed from target-agnostic child procs:
//   - `adc_ramp::AdcRamp4b`: 4x 4-bit ramp ADCs (`ua[3:0]`) + 8 kHz `sample_tick`
//   - `IshikaiParamStage`: orthogonal 2-bit `AdcMode` selector multiplexing 4-bit ADC knobs
//     against external 4x 8-bit ADC parameters (`params_8b_r`, `ua[15:12]`)
//   - `megabytebeat::MegaBytebeatCore<24>`: 24-track bytebeat synthesizer + transport
//   - `IshikaiOutput`: frame-synchronous mirrored loopback + 2-bit LP `Side` bank selector
//     (`SIDE_A` 0..7, `SIDE_B` 8..15, `BONUS` 16..23, `DMM` Track 23 broadcast) driving
//     8 simultaneous 8-bit poly R-2R DACs (`ua[11:4]`)
//
// Zero dead ports (`dac_ext_r`, `uo_s`, `uio_s` removed); internal channels use `chan<T, u32:0>`
// cut-through wrappers (`stuff/xls_fifo_wrapper.v`) for single-cycle 1-stage pipelining.

#![feature(explicit_state_access)]

import adc_ramp;
import bytebeat;
import dac;
import megabytebeat;

pub const N_DAC: u32 = u32:8;

// Exhaustive 2-bit LP bank selector for ISHI-KAI 24-track -> 8-DAC routing:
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

// Exhaustive orthogonal 2-bit ADC mode (`bit 0`: 0=4b / 1=8b bank; `bit 1`: 0=synth / 1=loopback):
//   - `SYNTH_4B`    (2'b00): 4-bit synth (8-bit ADCs gated off)
//   - `SYNTH_8B`    (2'b01): 8-bit synth (full 8-bit on T0, T1, T3, T5, T6, T8, T17, T21; u5 hi on shifts)
//   - `LOOPBACK_4B` (2'b10): 4-bit ADC -> DAC mirrored loopback (`[a<<4, b<<4, c<<4, d<<4] x2`)
//   - `LOOPBACK_8B` (2'b11): 8-bit ADC -> DAC mirrored loopback (`[p0, p1, p2, p3] x2`)
pub enum AdcMode : u2 {
    SYNTH_4B = 0,
    SYNTH_8B = 1,
    LOOPBACK_4B = 2,
    LOOPBACK_8B = 3,
}

pub fn adc_mode_uses_8b(mode: AdcMode) -> bool {
    match mode {
        AdcMode::SYNTH_4B | AdcMode::LOOPBACK_4B => false,
        AdcMode::SYNTH_8B | AdcMode::LOOPBACK_8B => true,
    }
}

pub fn adc_mode_is_loopback(mode: AdcMode) -> bool {
    match mode {
        AdcMode::SYNTH_4B | AdcMode::SYNTH_8B => false,
        AdcMode::LOOPBACK_4B | AdcMode::LOOPBACK_8B => true,
    }
}

pub fn loopback_quad(packed_params: u16, params_8b: u32, use_8b: bool) -> u8[4] {
    if use_8b {
        u8[4]:[params_8b[0+:u8], params_8b[8+:u8], params_8b[16+:u8], params_8b[24+:u8]]
    } else {
        u8[4]:[
            (packed_params[0+:u4] as u8) << u8:4,
            (packed_params[4+:u4] as u8) << u8:4,
            (packed_params[8+:u4] as u8) << u8:4,
            (packed_params[12+:u4] as u8) << u8:4,
        ]
    }
}

pub fn mirror_loopback_24(quad: u8[4]) -> u8[megabytebeat::N_TRACKS_24] {
    u8[megabytebeat::N_TRACKS_24]:[
        quad[0], quad[1], quad[2], quad[3], quad[0], quad[1], quad[2], quad[3], u8:0, ...
    ]
}

// Pure reference helper evaluating all 24 tracks for a given `(t, packed_params, adc_mode, params_8b)`.
pub fn samples_8b(
    t: u32,
    packed_params: u16,
    adc_mode: AdcMode,
    params_8b: u32,
) -> u8[megabytebeat::N_TRACKS_24] {
    let use_8b = adc_mode_uses_8b(adc_mode);
    let sp = if use_8b {
        bytebeat::SynthParams::from_8b(params_8b)
    } else {
        bytebeat::SynthParams::from_4b(packed_params)
    };
    let synth = bytebeat::all_samples_with(t, sp);
    let lb = mirror_loopback_24(loopback_quad(packed_params, params_8b, use_8b));
    if adc_mode_is_loopback(adc_mode) { lb } else { synth }
}

// Select 8 simultaneous DAC codes from the 24-track PCM bus according to `Side`.
pub fn select_side_dacs(pcm: u8[megabytebeat::N_TRACKS_24], side: Side) -> u8[N_DAC] {
    match side {
        Side::SIDE_A => array_slice(pcm, u32:0, u8[N_DAC]:[0, ...]),
        Side::SIDE_B => array_slice(pcm, u32:8, u8[N_DAC]:[0, ...]),
        Side::BONUS => array_slice(pcm, u32:16, u8[N_DAC]:[0, ...]),
        Side::DMM => u8[N_DAC]:[pcm[23], ...],
    }
}

// Control bundle forwarded from `IshikaiParamStage` to `IshikaiOutput`.
struct IshikaiCtrl {
    en: bool,
    sample_tick: bool,
    is_lb: bool,
    lb_quad: u8[4],
}

// Stateless 0-FF ISHI-KAI front-end: resolves `AdcMode` to `SynthParams` (sharing one 24-track
// synth datapath across 4-bit and 8-bit ADC banks) and forwards loopback state to `IshikaiOutput`.
proc IshikaiParamStage {
    adc_tick_r: chan<adc_ramp::Adc4bTick> in,
    adc_mode_r: chan<u2> in,
    params_8b_r: chan<u32> in,
    synth_tick_s: chan<megabytebeat::SynthTick> out,
    ctrl_s: chan<IshikaiCtrl> out,
}

impl IshikaiParamStage {
    fn new(
        adc_tick_r: chan<adc_ramp::Adc4bTick> in,
        adc_mode_r: chan<u2> in,
        params_8b_r: chan<u32> in,
        synth_tick_s: chan<megabytebeat::SynthTick> out,
        ctrl_s: chan<IshikaiCtrl> out,
    ) -> Self {
        Self { adc_tick_r, adc_mode_r, params_8b_r, synth_tick_s, ctrl_s }
    }

    fn next(self) {
        let (tok_a, tick) = recv(join(), self.adc_tick_r);
        let (tok_m, adc_mode_raw) = recv(join(), self.adc_mode_r);
        let (tok_p, params_8b) = recv(join(), self.params_8b_r);
        let tok = join(tok_a, tok_m, tok_p);

        let mode = adc_mode_raw as AdcMode;
        let use_8b = adc_mode_uses_8b(mode);
        let is_lb = adc_mode_is_loopback(mode);
        let sp = if use_8b {
            bytebeat::SynthParams::from_8b(params_8b)
        } else {
            bytebeat::SynthParams::from_4b(tick.params)
        };
        let lb_quad = loopback_quad(tick.params, params_8b, use_8b);

        send(tok, self.synth_tick_s, megabytebeat::SynthTick { sample_tick: tick.sample_tick, params: sp });
        send(
            tok,
            self.ctrl_s,
            IshikaiCtrl { en: tick.en, sample_tick: tick.sample_tick, is_lb, lb_quad },
        );
    }
}

// ISHI-KAI back-end: latches mirrored loopback on `sample_tick` in the `gclk` domain (pure
// FF-to-FF `gclk_adc -> gclk` isolation, zero 320 kHz DAC glitching), selects 8 DACs via `Side`,
// and drives `dac::r2r_dac_bank<8>`.
proc IshikaiOutput {
    pcm_r: chan<u8[megabytebeat::N_TRACKS_24]> in,
    ctrl_r: chan<IshikaiCtrl> in,
    side_r: chan<u2> in,
    pcm_s: chan<u8[megabytebeat::N_TRACKS_24]> out,
    dac_s: chan<u1[N_DAC]> out,
    lb_active: bool,
    lb_quad: u8[4],
}

impl IshikaiOutput {
    fn new(
        pcm_r: chan<u8[megabytebeat::N_TRACKS_24]> in,
        ctrl_r: chan<IshikaiCtrl> in,
        side_r: chan<u2> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS_24]> out,
        dac_s: chan<u1[N_DAC]> out,
    ) -> Self {
        Self {
            pcm_r,
            ctrl_r,
            side_r,
            pcm_s,
            dac_s,
            lb_active: false,
            lb_quad: u8[4]:[0, ...],
        }
    }

    fn next(self) {
        let lb_active = read(self.lb_active);
        let lb_quad = read(self.lb_quad);

        let (tok_p, pcm_core) = recv(join(), self.pcm_r);
        let (tok_c, ctrl) = recv(join(), self.ctrl_r);
        let (tok_s, side_raw) = recv(join(), self.side_r);
        let tok = join(tok_p, tok_c, tok_s);

        let pcm_out = if lb_active { mirror_loopback_24(lb_quad) } else { pcm_core };
        let dac_codes = select_side_dacs(pcm_out, side_raw as Side);
        let dacs = dac::r2r_dac_bank<N_DAC>(ctrl.en, dac_codes);

        let next_lb_active = if ctrl.sample_tick { ctrl.is_lb } else { lb_active };
        let next_lb_quad = if ctrl.sample_tick { ctrl.lb_quad } else { lb_quad };

        send(tok, self.pcm_s, pcm_out);
        send(tok, self.dac_s, dacs);
        write(self.lb_active, next_lb_active);
        write(self.lb_quad, next_lb_quad);
    }
}

pub proc MegaBytebeatIshikai {}

impl MegaBytebeatIshikai {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        side_r: chan<u2> in,
        adc_mode_r: chan<u2> in,
        params_8b_r: chan<u32> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS_24]> out,
        dac_s: chan<u1[N_DAC]> out,
    ) -> Self {
        let (adc_tick_s, adc_tick_r) = chan<adc_ramp::Adc4bTick, u32:0>("adc_tick");
        let (synth_tick_s, synth_tick_r) = chan<megabytebeat::SynthTick, u32:0>("synth_tick");
        let (ctrl_s, ctrl_r) = chan<IshikaiCtrl, u32:0>("ishikai_ctrl");
        let (pcm_core_s, pcm_core_r) = chan<u8[megabytebeat::N_TRACKS_24], u32:0>("pcm_core");

        adc_ramp::AdcRamp4b::new(en_r, adc_in_r, adc_tick_s).spawn();
        IshikaiParamStage::new(adc_tick_r, adc_mode_r, params_8b_r, synth_tick_s, ctrl_s).spawn();
        megabytebeat::MegaBytebeatCore<megabytebeat::N_TRACKS_24>::new(
            synth_tick_r, step_r, step_mode_r, t_rst_r, pcm_core_s)
            .spawn();
        IshikaiOutput::new(pcm_core_r, ctrl_r, side_r, pcm_s, dac_s).spawn();
        Self {}
    }

    fn next(self) {}
}

#[test]
fn ishikai_samples_8b_mode00_invariance_test() {
    // Mode 00 (4b synth): matches `samples(t, params)` bit-for-bit across all 24 tracks regardless of `params_8b`.
    let t0 = u32:0x12345;
    let p4 = u16:0x0a2a;
    let base = megabytebeat::samples<megabytebeat::N_TRACKS_24>(t0, p4);
    assert_eq(samples_8b(t0, p4, AdcMode::SYNTH_4B, u32:0x00_00_00_00), base);
    assert_eq(samples_8b(t0, p4, AdcMode::SYNTH_4B, u32:0xff_aa_55_12), base);
}

#[test]
fn ishikai_samples_8b_mode01_synth_test() {
    // Mode 01 (8b synth): independent of 4-bit `packed_params`; full 8-bit on all 8 mask/mod/pattern tracks,
    // and top 5 bits (`p[3+:u5]`, 0..31) on shift/small-multiplier parameters.
    let t = u32:0x123456;
    let p8 = u32:0x81_a0_37_2a;  // p0=0x2a (>>3=5), p1=0x37 (>>3=6), p2=0xa0 (>>3=20), p3=0x81 (>>3=16)
    let got_a = samples_8b(t, u16:0x0000, AdcMode::SYNTH_8B, p8);
    let got_b = samples_8b(t, u16:0xffff, AdcMode::SYNTH_8B, p8);
    assert_eq(got_a, got_b);
    assert_eq(got_a[0], bytebeat::The42Melody::eval(t, u8:0x2a, u5:20));
    assert_eq(got_a[1], bytebeat::FractalTrees::eval(t, u8:0x2a, u9:162));
    assert_eq(got_a[3], bytebeat::ATuneToShare::eval(t, u5:5, u5:6, u8:0xa0));
    assert_eq(got_a[5], bytebeat::ViznutOrig::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    assert_eq(got_a[6], bytebeat::LostInSpace::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    assert_eq(got_a[8], bytebeat::RrrolaCa98::eval(t, p8));
    assert_eq(got_a[17], bytebeat::Tejeez123::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    assert_eq(got_a[21], bytebeat::Visy1st::eval(t, u5:5, u5:6, u5:20, u8:0x81));
    let p8_hi_all = bytebeat::all_samples(t, bytebeat::Params::unpack_8b_hi(p8));
    assert_eq(got_a[2], p8_hi_all[2]);
    assert_eq(got_a[4], p8_hi_all[4]);
    assert_eq(got_a[7], p8_hi_all[7]);
    assert_eq(got_a[15], p8_hi_all[15]);
    assert_eq(got_a[23], p8_hi_all[23]);

    // Divide-by-zero safety on T1 when p0 = 0 (m0 clamped to 1).
    let s_zero = samples_8b(t, u16:0x0000, AdcMode::SYNTH_8B, u32:0x00_00_00_00);
    assert_eq(s_zero[1], bytebeat::FractalTrees::eval(t, u8:0, u9:2));
}

#[test]
fn ishikai_samples_8b_mode10_4b_loopback_test() {
    let got = samples_8b(u32:0x12345, u16:0xf951, AdcMode::LOOPBACK_4B, u32:0xff_aa_55_12);
    assert_eq(
        got,
        u8[24]:[u8:0x10, u8:0x50, u8:0x90, u8:0xf0, u8:0x10, u8:0x50, u8:0x90, u8:0xf0, u8:0, ...],
    );
}

#[test]
fn ishikai_samples_8b_mode11_8b_loopback_test() {
    let got = samples_8b(u32:0x12345, u16:0xffff, AdcMode::LOOPBACK_8B, u32:0xff_fe_80_01);
    assert_eq(
        got,
        u8[24]:[u8:0x01, u8:0x80, u8:0xfe, u8:0xff, u8:0x01, u8:0x80, u8:0xfe, u8:0xff, u8:0, ...],
    );
}

#[test]
proc MegaBytebeatIshikaiSidesAndLutTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2> out,
    adc_mode_s: chan<u2> out,
    params_8b_s: chan<u32> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeatIshikaiSidesAndLutTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2>("side");
        let (adc_mode_s, adc_mode_r) = chan<u2>("adc_mode");
        let (params_8b_s, params_8b_r) = chan<u32>("params_8b");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        MegaBytebeatIshikai::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, adc_mode_r, params_8b_r,
            pcm_s, dac_s)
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
                let tok = send(tok, self.side_s, side_val);
                let tok = send(tok, self.adc_mode_s, AdcMode::SYNTH_4B as u2);
                let tok = send(tok, self.params_8b_s, u32:0);
                let (tok, got_pcm) = recv(tok, self.pcm_r);
                let (tok, got_dac) = recv(tok, self.dac_r);
                assert_eq(got_pcm, held_pcm);
                let exp_codes = select_side_dacs(held_pcm, side_val as Side);
                assert_eq(got_dac, dac::r2r_dac_bank<N_DAC>(true, exp_codes));
                tok
            }(tok);
            let next_held = megabytebeat::samples<u32:24>(frame, exp_params);
            (tok, next_held)
        }((join(), u8[24]:[0, ...]));

        // Observe frame 7's latched outputs (all 24 tracks at t=7, params=0x2315) on BONUS side.
        let exp7 = megabytebeat::samples<u32:24>(u32:7, u16:0x2315);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
        let tok = send(tok, self.side_s, Side::BONUS as u2);
        let tok = send(tok, self.adc_mode_s, AdcMode::SYNTH_4B as u2);
        let tok = send(tok, self.params_8b_s, u32:0);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        assert_eq(got_pcm, exp7);
        assert_eq(got_dac, dac::r2r_dac_bank<N_DAC>(true, select_side_dacs(exp7, Side::BONUS)));
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatIshikaiTransportAndDmmTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2> out,
    adc_mode_s: chan<u2> out,
    params_8b_s: chan<u32> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeatIshikaiTransportAndDmmTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2>("side");
        let (adc_mode_s, adc_mode_r) = chan<u2>("adc_mode");
        let (params_8b_s, params_8b_r) = chan<u32>("params_8b");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        MegaBytebeatIshikai::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, adc_mode_r, params_8b_r,
            pcm_s, dac_s)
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
        // Step grain to 0x80 (128 -> MSB=1 on dmm_staircase = t[8+:u8]) via step_mode=true,
        // checking Side::DMM broadcasts MSB=1 across all 8 DACs and t_rst clears back to 0.
        let tok = for (_, tok): (u32, token) in u32:0..u32:128 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, true);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.side_s, Side::DMM as u2);
            let tok = send(tok, self.adc_mode_s, AdcMode::SYNTH_4B as u2);
            let tok = send(tok, self.params_8b_s, u32:0);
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
            let tok = send(tok, self.side_s, Side::DMM as u2);
            let tok = send(tok, self.adc_mode_s, AdcMode::SYNTH_4B as u2);
            let tok = send(tok, self.params_8b_s, u32:0);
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
        let tok = send(tok, self.side_s, Side::DMM as u2);
        let tok = send(tok, self.adc_mode_s, AdcMode::SYNTH_4B as u2);
        let tok = send(tok, self.params_8b_s, u32:0);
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
        let tok = send(tok, self.side_s, Side::DMM as u2);
        let tok = send(tok, self.adc_mode_s, AdcMode::SYNTH_4B as u2);
        let tok = send(tok, self.params_8b_s, u32:0);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dmm_off) = recv(tok, self.dac_r);
        assert_eq(got_dmm_off, u1[8]:[0, ...]);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatIshikaiSidesAndAdc8bTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2> out,
    adc_mode_s: chan<u2> out,
    params_8b_s: chan<u32> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeatIshikaiSidesAndAdc8bTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2>("side");
        let (adc_mode_s, adc_mode_r) = chan<u2>("adc_mode");
        let (params_8b_s, params_8b_r) = chan<u32>("params_8b");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        MegaBytebeatIshikai::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, adc_mode_r, params_8b_r,
            pcm_s, dac_s)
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
        let p8_lb = u32:0x81_7f_ff_00;  // p0=0x00, p1=0xff, p2=0x7f, p3=0x81
        let p8_syn = u32:0x34_a0_78_2a;

        // 1. Advance 20 ticks (frames 0..4; knobs [5, 1, 3, 2] -> 0x2315 latch on tick 16, sampled at t=4).
        let tok = for (i, tok): (u32, token) in u32:0..u32:20 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, (i & u32:3) as u2);
            let tok = send(tok, self.adc_mode_s, AdcMode::SYNTH_4B as u2);
            let tok = send(tok, self.params_8b_s, p8_lb);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        // 2. Frame 4 (mode 00 baseline): check all 4 Side banks; queue mode 01 for frame 5 (t=5).
        let exp_m0 = megabytebeat::samples<u32:24>(u32:4, u16:0x2315);
        let tok = for (s, tok): (u32, token) in u32:0..u32:4 {
            let side_val = s as u2;
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, side_val);
            let tok = send(tok, self.adc_mode_s, AdcMode::SYNTH_8B as u2);
            let tok = send(tok, self.params_8b_s, p8_syn);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, got_dac) = recv(tok, self.dac_r);
            assert_eq(got_pcm, exp_m0);
            assert_eq(
                got_dac,
                dac::r2r_dac_bank<N_DAC>(true, select_side_dacs(exp_m0, side_val as Side)),
            );
            tok
        }(tok);

        // 3. Frame 5 (mode 01 8-bit synth); queue mode 10 (4b mirrored loopback) for frame 6.
        let exp_m1 = samples_8b(u32:5, u16:0x2315, AdcMode::SYNTH_8B, p8_syn);
        let tok = for (i, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, Side::SIDE_A as u2);
            let tok = send(tok, self.adc_mode_s, AdcMode::LOOPBACK_4B as u2);
            let tok = send(tok, self.params_8b_s, p8_syn);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            if i == u32:0 { assert_eq(got_pcm, exp_m1); } else { () };
            tok
        }(tok);

        // 4. Frame 6 (mode 10 4-bit mirrored loopback); queue mode 11 (8b mirrored loopback) for frame 7.
        let exp_m2 = samples_8b(u32:6, u16:0x2315, AdcMode::LOOPBACK_4B, p8_syn);
        let tok = for (i, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, Side::SIDE_A as u2);
            let tok = send(tok, self.adc_mode_s, AdcMode::LOOPBACK_8B as u2);
            let tok = send(tok, self.params_8b_s, p8_lb);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            if i == u32:0 { assert_eq(got_pcm, exp_m2); } else { () };
            tok
        }(tok);

        // 5. Frame 7 (mode 11 8b mirrored loopback): [0x00, 0xff, 0x7f, 0x81] x2 -> MSBs [0, 1, 0, 1] x2.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
        let tok = send(tok, self.side_s, Side::SIDE_A as u2);
        let tok = send(tok, self.adc_mode_s, AdcMode::LOOPBACK_8B as u2);
        let tok = send(tok, self.params_8b_s, p8_lb);
        let (tok, got_lb) = recv(tok, self.pcm_r);
        let (tok, got_dac_lb) = recv(tok, self.dac_r);
        assert_eq(
            got_lb,
            u8[24]:[u8:0x00, u8:0xff, u8:0x7f, u8:0x81, u8:0x00, u8:0xff, u8:0x7f, u8:0x81, u8:0, ...],
        );
        assert_eq(got_dac_lb, u1[8]:[0, 1, 0, 1, 0, 1, 0, 1]);

        // 6. Standby `en = false` clamps all 8 DACs to 0.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
        let tok = send(tok, self.side_s, Side::SIDE_A as u2);
        let tok = send(tok, self.adc_mode_s, AdcMode::LOOPBACK_8B as u2);
        let tok = send(tok, self.params_8b_s, p8_lb);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        assert_eq(got_dac_off, u1[8]:[0, ...]);

        send(tok, self.terminator, true);
    }
}
