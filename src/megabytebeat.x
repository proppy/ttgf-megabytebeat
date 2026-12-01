// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Fused Mixed-Signal Bytebeat Synthesizer Cores:
//   - `MegaBytebeat` (TTGF26c 2x2): 4x 4-bit Ramp ADC (#[extern_verilog] sc_adc_ramp_1ch_4b)
//     -> 32.768 kHz Bresenham BPM Sync -> 5-Track Bytebeat Synth (held `pcm_s` for 5x PWM)
//     -> 2x Track-Selected 8-bit R-2R DAC (`dac::r2r_dac_bank<u32:2>`).
//   - `megabytebeat_core` (wafer.space / Eurorack cosim): same `MegaBytebeat::step` DSP/ADC/BPM
//     core driving 5x 8-bit R-2R DAC (`dac::r2r_dac_bank<u32:5>`) + sample-tick `pcm_s`.

#![feature(explicit_state_access)]

import adc_ramp;
import bpm_sync;
import bytebeat;
import dac;

pub struct State {
    // Flopped ramp-ADC state (`count`, `done`, and per-channel crossing latches `vals`):
    // each 4-bit conversion sweeps 16 ticks, and registering comparator results isolates
    // raw analog `sc_adc_ramp_1ch_4b` transitions from the bytebeat/DAC combinational
    // paths under `--flop_outputs=false`.
    adc: adc_ramp::AdcState,
    // Bresenham BPM/tap-tempo state and last completed 16-step ADC parameter snapshot
    // (latched atomically on `count == 15` so mid-sweep writes never tear parameters).
    bpm: bpm_sync::BpmState,
    t: u32,
    // Registered 5-track PCM frame for glitch-free R-2R DAC & PWM drive under
    // `--flop_outputs=false`.
    pcm: u8[5],
}

// TTGF26c 2x2 mixed-signal core: 4x ADC + 2x track-selected DAC + held 5x 8-bit PCM for PWM.
pub proc MegaBytebeat {
    en_r: chan<bool> in,
    bpm_r: chan<bool> in,
    adc_in_r: chan<u4[4]> in,
    dac_sel_r: chan<u3[2]> in,
    pcm_s: chan<u8[5]> out,
    dac_s: chan<u1[2]> out,
    state: State,
}

impl MegaBytebeat {
    pub fn samples(t: u32, packed_params: u16) -> u8[5] {
        let a = packed_params[0+:u4];
        let b = packed_params[4+:u4];
        let c = packed_params[8+:u4];
        let d = packed_params[12+:u4];
        u8[5]:[
            bytebeat::the42melody(t, a, b, c, d), bytebeat::fractaltrees(t, a, b, c, d),
            bytebeat::untitleddroid(t, a, b, c, d), bytebeat::atunetoshare(t, a, b, c, d),
            bytebeat::sierpinskiharmony(t, a, b, c, d),
        ]
    }

    pub fn step(
        state: State, en: bool, bpm_in: bool, adc_in: u4[4],
    ) -> (State, u4, bool, u16, bool, u8[5]) {
        let (next_adc, step_eff, adc_vld, adc_params) = state.adc.step(en, adc_in);
        let (next_bpm, sample_tick, params) =
            bpm_sync::bpm_sync_step(state.bpm, bpm_in, adc_params, adc_vld);
        let next_pcm = if sample_tick { Self::samples(state.t, params) } else { state.pcm };
        let next_t = if sample_tick { state.t + u32:1 } else { state.t };
        let next_state = State { adc: next_adc, bpm: next_bpm, t: next_t, pcm: next_pcm };
        (next_state, step_eff, adc_vld, adc_params, sample_tick, next_pcm)
    }

    pub fn new(
        en_r: chan<bool> in,
        bpm_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<u3[2]> in,
        pcm_s: chan<u8[5]> out,
        dac_s: chan<u1[2]> out,
    ) -> Self {
        Self {
            en_r,
            bpm_r,
            adc_in_r,
            dac_sel_r,
            pcm_s,
            dac_s,
            state: State {
                adc: adc_ramp::AdcState::new(),
                bpm: bpm_sync::BPM_INIT_STATE,
                t: u32:0,
                pcm: u8[5]:[0, ...],
            },
        }
    }

    fn next(self) {
        let state = read(self.state);
        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_b, bpm_in) = recv(join(), self.bpm_r);
        let (tok_a, adc_in) = recv(join(), self.adc_in_r);
        let (tok_sel, dac_sel) = recv(join(), self.dac_sel_r);
        let tok = join(tok_e, tok_b, tok_a, tok_sel);

        let (next_state, _, _, _, _, _) = Self::step(state, en, bpm_in, adc_in);
        let dac_codes = u8[2]:[
            state.pcm[if dac_sel[0] < u3:5 { dac_sel[0] } else { u3:0 }],
            state.pcm[if dac_sel[1] < u3:5 { dac_sel[1] } else { u3:1 }],
        ];
        let dacs = dac::r2r_dac_bank<u32:2>(en, dac_codes);

        send(tok, self.pcm_s, state.pcm);
        send(tok, self.dac_s, dacs);
        write(self.state, next_state);
    }
}

// wafer.space / Eurorack 5-channel mixed-signal core: 4x ADC + 5x DAC + sample-tick PCM.
pub proc megabytebeat_core {
    en_r: chan<bool> in,
    bpm_r: chan<bool> in,
    adc_in_r: chan<u4[4]> in,
    adc_step_s: chan<u4> out,
    adc_params_s: chan<u16> out,
    pcm_s: chan<u8[5]> out,
    dac_s: chan<u1[5]> out,
    state: State,
}

impl megabytebeat_core {
    pub fn new(
        en_r: chan<bool> in,
        bpm_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        adc_step_s: chan<u4> out,
        adc_params_s: chan<u16> out,
        pcm_s: chan<u8[5]> out,
        dac_s: chan<u1[5]> out,
    ) -> Self {
        Self {
            en_r,
            bpm_r,
            adc_in_r,
            adc_step_s,
            adc_params_s,
            pcm_s,
            dac_s,
            state: State {
                adc: adc_ramp::AdcState::new(),
                bpm: bpm_sync::BPM_INIT_STATE,
                t: u32:0,
                pcm: u8[5]:[0, ...],
            },
        }
    }

    fn next(self) {
        let state = read(self.state);
        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_b, bpm_in) = recv(join(), self.bpm_r);
        let (tok_a, adc_in) = recv(join(), self.adc_in_r);
        let tok = join(tok_e, tok_b, tok_a);

        let (next_state, step_eff, adc_vld, adc_params, sample_tick, next_pcm) =
            MegaBytebeat::step(state, en, bpm_in, adc_in);
        let dacs = dac::r2r_dac_bank<u32:5>(en, state.pcm);

        send(tok, self.adc_step_s, step_eff);
        send_if(tok, self.adc_params_s, adc_vld, adc_params);
        send_if(tok, self.pcm_s, sample_tick, next_pcm);
        send(tok, self.dac_s, dacs);
        write(self.state, next_state);
    }
}

#[test]
fn megabytebeat_samples_test() {
    let params = u16:0x0a2a;  // a=0xa, b=0x2, c=0xa, d=0x0
    assert_eq(MegaBytebeat::samples(u32:0, u16:0x0000), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(MegaBytebeat::samples(u32:0, params), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(MegaBytebeat::samples(u32:0, u16:0xffff), u8[5]:[0, 0, 0, 0, 0]);
    let got = MegaBytebeat::samples(u32:2048, params);
    assert_eq(got[0], bytebeat::the42melody(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(got[1], bytebeat::fractaltrees(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(got[2], bytebeat::untitleddroid(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(got[3], bytebeat::atunetoshare(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(got[4], bytebeat::sierpinskiharmony(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
}

#[test]
proc MegaBytebeatAdcSweepTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    bpm_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
}

impl MegaBytebeatAdcSweepTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (bpm_s, bpm_r) = chan<bool>("bpm");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        MegaBytebeat::new(en_r, bpm_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self { terminator, en_s, bpm_s, adc_in_s, dac_sel_s, pcm_r, dac_r }
    }

    fn next(self) {
        // 16-tick ADC sweep latches knobs [5, 1, 3, 0] -> 0x0315 on tick 15; DAC0=track 2, DAC1=track 1.
        let (tok, _, held_pcm) =
            for (i, (tok, t_cnt, held_pcm)): (u32, (token, u32, u8[5])) in u32:0..u32:16 {
                let tok = send(tok, self.en_s, true);
                let tok = send(tok, self.bpm_s, false);
                let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
                let tok = send(tok, self.dac_sel_s, u3[2]:[2, 1]);
                let (tok, got_pcm) = recv(tok, self.pcm_r);
                let (tok, got_dac) = recv(tok, self.dac_r);
                assert_eq(got_pcm, held_pcm);
                assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
                if (i % u32:4) == u32:3 {
                    let exp_params = if i == u32:15 { u16:0x0315 } else { u16:0x0a2a };
                    (tok, t_cnt + u32:1, MegaBytebeat::samples(t_cnt, exp_params))
                } else {
                    (tok, t_cnt, held_pcm)
                }
            }((join(), u32:0, u8[5]:[0, ...]));

        // Tick 16 observes the latched 0x0315 sweep result from tick 15.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.bpm_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 1]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        assert_eq(got_pcm, held_pcm);
        assert_eq(got_pcm, MegaBytebeat::samples(u32:3, u16:0x0315));
        assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatDacSelectorFallbackTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    bpm_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
}

impl MegaBytebeatDacSelectorFallbackTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (bpm_s, bpm_r) = chan<bool>("bpm");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        MegaBytebeat::new(en_r, bpm_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self { terminator, en_s, bpm_s, adc_in_s, dac_sel_s, pcm_r, dac_r }
    }

    fn next(self) {
        // Advance 16 ticks so State.pcm holds non-zero samples from the latched 0x0315 sweep.
        let tok = for (_, tok): (u32, token) in u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.bpm_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 1]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        // Out-of-range selectors [7, 6] fall back to [track 0, track 1].
        let exp_pcm = MegaBytebeat::samples(u32:3, u16:0x0315);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.bpm_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[7, 6]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        assert_eq(got_pcm, exp_pcm);
        assert_eq(got_dac, u1[2]:[exp_pcm[0][7+:u1], exp_pcm[1][7+:u1]]);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatStandbyGatingTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    bpm_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
}

impl MegaBytebeatStandbyGatingTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (bpm_s, bpm_r) = chan<bool>("bpm");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        MegaBytebeat::new(en_r, bpm_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self { terminator, en_s, bpm_s, adc_in_s, dac_sel_s, pcm_r, dac_r }
    }

    fn next(self) {
        // Advance 12 ticks (to t=2 with init params 0x0a2a) so untitleddroid (track 2) has MSB=1.
        let tok = for (_, tok): (u32, token) in u32:0..u32:12 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.bpm_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        // Active en=true outputs track 2's MSB=1 on both DACs; en=false clamps both to 0.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.bpm_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_on) = recv(tok, self.dac_r);
        assert_eq(got_dac_on, u1[2]:[1, 1]);

        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.bpm_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        assert_eq(got_dac_off, u1[2]:[0, 0]);
        send(tok, self.terminator, true);
    }
}

#[test]
proc megabytebeat_core_test {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    bpm_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    adc_step_r: chan<u4> in,
    adc_params_r: chan<u16> in,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[5]> in,
}

impl megabytebeat_core_test {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (bpm_s, bpm_r) = chan<bool>("bpm");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (adc_step_s, adc_step_r) = chan<u4>("adc_step");
        let (adc_params_s, adc_params_r) = chan<u16>("adc_params");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[5]>("dac");
        megabytebeat_core::new(en_r, bpm_r, adc_in_r, adc_step_s, adc_params_s, pcm_s, dac_s)
            .spawn();
        Self { terminator, en_s, bpm_s, adc_in_s, adc_step_r, adc_params_r, pcm_r, dac_r }
    }

    fn next(self) {
        // Sweep 1 (16 ticks): virtual knobs [5, 1, 3, 0] -> 0x0315 on tick 15.
        let (tok, t_cnt, held_pcm) = for (i, (tok, t_cnt, held_pcm)): (u32, (token, u32, u8[5])) in
            u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.bpm_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let (tok, got_step) = recv(tok, self.adc_step_r);
            let (tok, got_dac) = recv(tok, self.dac_r);
            assert_eq(got_step, i as u4);
            assert_eq(got_dac, dac::r2r_dac_bank<u32:5>(true, held_pcm));
            let (tok, next_t, next_held) = if (i % u32:4) == u32:3 {
                let (tok, got_pcm) = recv(tok, self.pcm_r);
                let exp_params = if i == u32:15 { u16:0x0315 } else { u16:0x0a2a };
                let exp = MegaBytebeat::samples(t_cnt, exp_params);
                assert_eq(got_pcm, exp);
                (tok, t_cnt + u32:1, exp)
            } else {
                (tok, t_cnt, held_pcm)
            };
            (tok, next_t, next_held)
        }((join(), u32:0, u8[5]:[0, ...]));
        let (tok, got_p1) = recv(tok, self.adc_params_r);
        assert_eq(got_p1, u16:0x0315);

        // Standby gating check: en=false clamps step to 0xF and all 5 DAC ladders to 0.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.bpm_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let (tok, got_step_off) = recv(tok, self.adc_step_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        assert_eq(got_step_off, u4:15);
        assert_eq(got_dac_off, u1[5]:[0, ...]);
        send(tok, self.terminator, true);
    }
}
