// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Tiny Tapeout TTGF26c top-level specialization composed from target-agnostic child procs:
//   - `adc_ramp::AdcRamp4b<false>`: 4x 4-bit ramp ADCs (raw, 0 hyst FFs) + 8 kHz `sample_tick`
//   - `TtParamStage`: TT Mode 5 preset (`0x0a2a`) bypass with live background ADC sweep
//   - `megabytebeat::MegaBytebeatCore<5, false>`: 5-track bytebeat synthesizer + fixed-256 transport
//   - `TtOutput`: 2 muxed 8-bit R-2R DACs + raw 8-bit parallel PCM on `uo_s` + zero-FF
//     characterization modes on `dac0_sel` (`ui_in[4:2]`) codes 5 (preset), 6 (DAC char),
//     7 (ADC + loopback)
//
// Zero dead channels, zero ISHI-KAI-specific plumbing; internal channels use `chan<T, u32:0>`
// cut-through wrappers (`stuff/xls_fifo_wrapper.v`) for single-cycle 1-stage pipelining.

#![feature(explicit_state_access)]

import adc_ramp;
import bytebeat;
import dac;
import megabytebeat;

// Control bundle forwarded from `TtParamStage` to `TtOutput`.
struct TtCtrl {
    en: bool,
    params: u16,
    dac_sel: megabytebeat::TrackSel[2],
}

// TT front-end (no user state; synthesizes 1 XLS diamond-channel `already_done_reg` FF
// synchronously reset to 0): applies Mode 5 preset override (`0x0a2a`) while preserving live
// ADC updates in `AdcRamp4b` so switching back to Modes 0..4 immediately restores live knobs.
proc TtParamStage {
    adc_tick_r: chan<adc_ramp::Adc4bTick> in,
    dac_sel_r: chan<megabytebeat::TrackSel[2]> in,
    synth_tick_s: chan<megabytebeat::SynthTick> out,
    ctrl_s: chan<TtCtrl> out,
}

impl TtParamStage {
    fn new(
        adc_tick_r: chan<adc_ramp::Adc4bTick> in,
        dac_sel_r: chan<megabytebeat::TrackSel[2]> in,
        synth_tick_s: chan<megabytebeat::SynthTick> out,
        ctrl_s: chan<TtCtrl> out,
    ) -> Self {
        Self { adc_tick_r, dac_sel_r, synth_tick_s, ctrl_s }
    }

    fn next(self) {
        let (tok_a, tick) = recv(join(), self.adc_tick_r);
        let (tok_d, dac_sel) = recv(join(), self.dac_sel_r);
        let tok = join(tok_a, tok_d);

        let params_eff = match dac_sel[0] {
            u3:5 => adc_ramp::DEFAULT_PARAMS_4B,
            _ => tick.params,
        };
        let st = megabytebeat::SynthTick {
            sample_tick: tick.sample_tick,
            params: bytebeat::SynthParams::from_4b(params_eff),
            grain_cmd: megabytebeat::GrainCmd::HOLD,
        };
        send(tok, self.synth_tick_s, st);
        send(tok, self.ctrl_s, TtCtrl { en: tick.en, params: tick.params, dac_sel });
    }
}

// Stateless 0-FF TT back-end: per-DAC track mux + Modes 5/6/7 + 2x R-2R DACs + `uo_s`/`uio_s`.
proc TtOutput {
    pcm_r: chan<u8[megabytebeat::N_TRACKS]> in,
    ctrl_r: chan<TtCtrl> in,
    dac_ext_r: chan<u8> in,
    pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
    dac_s: chan<u1[2]> out,
    uo_s: chan<u8> out,
    uio_s: chan<u8> out,
}

impl TtOutput {
    fn new(
        pcm_r: chan<u8[megabytebeat::N_TRACKS]> in,
        ctrl_r: chan<TtCtrl> in,
        dac_ext_r: chan<u8> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
        dac_s: chan<u1[2]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        Self { pcm_r, ctrl_r, dac_ext_r, pcm_s, dac_s, uo_s, uio_s }
    }

    fn next(self) {
        let (tok_p, pcm) = recv(join(), self.pcm_r);
        let (tok_c, ctrl) = recv(join(), self.ctrl_r);
        let (tok_x, dac_ext) = recv(join(), self.dac_ext_r);
        let tok = join(tok_p, tok_c, tok_x);

        let sel0 = ctrl.dac_sel[0];
        let sel1 = ctrl.dac_sel[1];
        let preset_track = if (sel1 as u32) < megabytebeat::N_TRACKS { sel1 } else { u3:0 };
        let adc_nibbles = u4[4]:[
            ctrl.params[0+:u4],
            ctrl.params[4+:u4],
            ctrl.params[8+:u4],
            ctrl.params[12+:u4],
        ];
        let adc_bank = sel1[0+:u1];

        let dac_codes = for (i, acc): (u32, u8[2]) in u32:0..u32:2 {
            let code = match sel0 {
                // Mode 5: ADC-bypass preset playback on selected dac1_sel track.
                u3:5 => pcm[preset_track],
                // Mode 6: uio_in drives both DAC0 & DAC1 directly.
                u3:6 => dac_ext,
                // Mode 7: ADC->DAC loopback (ui[5]=0 -> adc[0,1]; ui[5]=1 -> adc[2,3]).
                u3:7 => adc_nibbles[adc_bank ++ (i as u1)] ++ u4:0,
                // Modes 0..4: per-DAC track mux with out-of-range fallback to channel index.
                _ => {
                    let sel_i = ctrl.dac_sel[i] as u32;
                    let idx = if sel_i < megabytebeat::N_TRACKS { sel_i } else { i };
                    pcm[idx as megabytebeat::TrackSel]
                },
            };
            update(acc, i, code)
        }(u8[2]:[0, ...]);
        let dacs = dac::r2r_dac_bank<u32:2>(ctrl.en, dac_codes);

        // Digital outputs (clamped to 0 when !en):
        //   - Modes 0..6: uo_s = dac_codes[0] (raw 8-bit PCM in 0..5, dac_ext echo in 6), uio_s = 0
        //   - Mode 7:     uo_s = {b, a} (`params[7:0]`), uio_s = {d, c} (`params[15:8]`)
        let (uo_raw, uio_raw) = match sel0 {
            u3:7 => (ctrl.params[0+:u8], ctrl.params[8+:u8]),
            _ => (dac_codes[0], u8:0),
        };
        let uo_out = if ctrl.en { uo_raw } else { u8:0 };
        let uio_out = if ctrl.en { uio_raw } else { u8:0 };

        send(tok, self.pcm_s, pcm);
        send(tok, self.dac_s, dacs);
        send(tok, self.uo_s, uo_out);
        send(tok, self.uio_s, uio_out);
    }
}

pub proc MegaBytebeatTT {}

impl MegaBytebeatTT {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<megabytebeat::TrackSel[2]> in,
        dac_ext_r: chan<u8> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
        dac_s: chan<u1[2]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        let (adc_tick_s, adc_tick_r) = chan<adc_ramp::Adc4bTick, u32:0>("adc_tick");
        let (synth_tick_s, synth_tick_r) = chan<megabytebeat::SynthTick, u32:0>("synth_tick");
        let (ctrl_s, ctrl_r) = chan<TtCtrl, u32:0>("tt_ctrl");
        let (pcm_core_s, pcm_core_r) = chan<u8[megabytebeat::N_TRACKS], u32:0>("pcm_core");

        adc_ramp::AdcRamp4b<false>::new(en_r, adc_in_r, adc_tick_s).spawn();
        TtParamStage::new(adc_tick_r, dac_sel_r, synth_tick_s, ctrl_s).spawn();
        megabytebeat::MegaBytebeatCore<megabytebeat::N_TRACKS, false>::new(
            synth_tick_r, step_r, step_mode_r, t_rst_r, pcm_core_s)
            .spawn();
        TtOutput::new(pcm_core_r, ctrl_r, dac_ext_r, pcm_s, dac_s, uo_s, uio_s).spawn();
        Self {}
    }

    fn next(self) {}
}

#[test]
proc MegaBytebeatTTAdcSweepTest {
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

impl MegaBytebeatTTAdcSweepTest {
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
        MegaBytebeatTT::new(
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
                    (tok, t_cnt + u32:1, megabytebeat::samples<u32:5>(t_cnt, exp_params))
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
        assert_eq(got_pcm, megabytebeat::samples<u32:5>(u32:4, u16:0x0315));
        assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
        assert_eq(got_uo, held_pcm[2]);
        assert_eq(got_uio, u8:0);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatTTDacSelectorFallbackTest {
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

impl MegaBytebeatTTDacSelectorFallbackTest {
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
        MegaBytebeatTT::new(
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
        let exp_pcm = megabytebeat::samples<u32:5>(u32:4, u16:0x0315);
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
proc MegaBytebeatTTStandbyGatingTest {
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

impl MegaBytebeatTTStandbyGatingTest {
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
        MegaBytebeatTT::new(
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
proc MegaBytebeatTTMode5PresetTest {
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

impl MegaBytebeatTTMode5PresetTest {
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
        MegaBytebeatTT::new(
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
        // sweep still latches 0x3c0f into AdcRamp4b.params.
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
        let exp_preset = megabytebeat::samples<u32:5>(u32:4, u16:0x0a2a);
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
        let exp_live = megabytebeat::samples<u32:5>(u32:5, u16:0x3c0f);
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
proc MegaBytebeatTTMode6DacCharTest {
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

impl MegaBytebeatTTMode6DacCharTest {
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
        MegaBytebeatTT::new(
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
proc MegaBytebeatTTMode7AdcLoopbackTest {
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

impl MegaBytebeatTTMode7AdcLoopbackTest {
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
        MegaBytebeatTT::new(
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
