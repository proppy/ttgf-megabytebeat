// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Unified Mixed-Signal Multi-Track Bytebeat Synthesizer Proc (parametric on `N_DAC` & `DAC_SEL`).
// Composes 4x 4-bit ramp ADCs (`adc_ramp::AdcState::step` via #[extern_verilog]),
// 5 canonical bytebeat formulas from `src/bytebeat.x` (single shared `t: u32` counter
// enabling XLS cross-track CSE), and `N_DAC` 8-bit poly R-2R DACs (`dac::r2r_dac_bank<N_DAC>`
// via #[extern_verilog]) with combinational `en` standby power-gating:
//   - `MegaBytebeat` (`MegaBytebeatN<u32:5, false>`): 5 simultaneous direct DACs (ISHI-KAI; XLS folds mux away)
//   - `MegaBytebeatDacSel` (`MegaBytebeatN<u32:2, true>`): 2 muxed DACs via `dac_sel_r` (Tiny Tapeout)

#![feature(explicit_state_access)]

import adc_ramp;
import bytebeat;
import dac;

pub struct State {
    // Flopped ramp-ADC state (`count`, `done`, and per-channel crossing latches `vals`):
    // each 4-bit conversion sweeps 16 ticks, and registering comparator results isolates
    // raw analog `sc_adc_ramp_1ch_4b` transitions from the bytebeat/DAC combinational
    // paths under `--flop_outputs=false`.
    adc: adc_ramp::AdcState,
    // Last completed 16-step ADC sweep, latched atomically on `count == 15` so mid-sweep
    // updates to `adc.vals` never tear parameters across channels.
    params: u16,
    t: u32,
    // Registered 5-track PCM frame for glitch-free R-2R DAC & PWM drive under
    // `--flop_outputs=false`.
    pcm: u8[5],
}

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

impl State {
    pub fn new() -> Self {
        Self {
            adc: adc_ramp::AdcState::new(),
            params: u16:0x0a2a,  // a=0xa, b=0x2, c=0xa, d=0x0
            t: u32:0,
            pcm: u8[5]:[0, ...],
        }
    }

    pub fn step(self, en: bool, adc_in: u4[4]) -> Self {
        let (next_adc, _, adc_vld, adc_params) = self.adc.step(en, adc_in);
        let params = if adc_vld { adc_params } else { self.params };
        // Advance sample every 4 ticks (/64 * 4 = /256 on TT, 1:4 on ISHI-KAI).
        let sample_tick = (self.adc.count & u4:3) == u4:3;
        let next_pcm = if sample_tick { samples(self.t, params) } else { self.pcm };
        let next_t = if sample_tick { self.t + u32:1 } else { self.t };
        Self { adc: next_adc, params, t: next_t, pcm: next_pcm }
    }
}

// Single parametric synth proc:
//   - `N_DAC`: number of 8-bit R-2R DAC channels instantiated via `dac::r2r_dac_bank<N_DAC>`
//   - `DAC_SEL`: when true, muxes each DAC via `dac_sel_r`; when false, wires tracks 0..N_DAC-1
//     directly and XLS constant-folds the `recv_if` and selector muxes to zero gates.
pub proc MegaBytebeatN<N_DAC: u32, DAC_SEL: bool> {
    en_r: chan<bool> in,
    adc_in_r: chan<u4[4]> in,
    dac_sel_r: chan<u3[N_DAC]> in,
    pcm_s: chan<u8[5]> out,
    dac_s: chan<u1[N_DAC]> out,
    state: State,
}

impl MegaBytebeatN {
    pub fn new(
        en_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<u3[N_DAC]> in,
        pcm_s: chan<u8[5]> out,
        dac_s: chan<u1[N_DAC]> out,
    ) -> Self {
        Self { en_r, adc_in_r, dac_sel_r, pcm_s, dac_s, state: State::new() }
    }

    fn next(self) {
        let state = read(self.state);
        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_a, adc_in) = recv(join(), self.adc_in_r);
        let (tok_d, dac_sel) = recv_if(join(), self.dac_sel_r, DAC_SEL, u3[N_DAC]:[0, ...]);
        let tok = join(tok_e, tok_a, tok_d);

        let next_state = state.step(en, adc_in);
        let dac_codes = for (i, acc): (u32, u8[N_DAC]) in u32:0..N_DAC {
            let fallback = (i % u32:5) as u3;
            let sel = if DAC_SEL && (dac_sel[i] < u3:5) { dac_sel[i] } else { fallback };
            update(acc, i, state.pcm[sel])
        }(u8[N_DAC]:[0, ...]);
        let dacs = dac::r2r_dac_bank<N_DAC>(en, dac_codes);

        send(tok, self.pcm_s, state.pcm);
        send(tok, self.dac_s, dacs);
        write(self.state, next_state);
    }
}

// Default 5-DAC simultaneous top (1 dedicated R-2R DAC per bytebeat track, zero dac_sel muxing).
pub proc MegaBytebeat {}

impl MegaBytebeat {
    pub fn new(
        en_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<u3[5]> in,
        pcm_s: chan<u8[5]> out,
        dac_s: chan<u1[5]> out,
    ) -> Self {
        MegaBytebeatN<u32:5, false>::new(en_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self {}
    }

    fn next(self) {}
}

// Tiny Tapeout 2-DAC selectable top (`ui_in[6:1]` selects 2 of 5 tracks onto `ua[5:4]`).
pub proc MegaBytebeatDacSel {}

impl MegaBytebeatDacSel {
    pub fn new(
        en_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<u3[2]> in,
        pcm_s: chan<u8[5]> out,
        dac_s: chan<u1[2]> out,
    ) -> Self {
        MegaBytebeatN<u32:2, true>::new(en_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self {}
    }

    fn next(self) {}
}

#[test]
fn megabytebeat_samples_test() {
    let params = u16:0x0a2a;  // a=0xa, b=0x2, c=0xa, d=0x0
    assert_eq(samples(u32:0, u16:0x0000), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(samples(u32:0, params), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(samples(u32:0, u16:0xffff), u8[5]:[0, 0, 0, 0, 0]);
    let got = samples(u32:2048, params);
    assert_eq(got[0], bytebeat::the42melody(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(got[1], bytebeat::fractaltrees(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(got[2], bytebeat::untitleddroid(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(got[3], bytebeat::atunetoshare(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
    assert_eq(got[4], bytebeat::sierpinskiharmony(u32:2048, u4:0xa, u4:0x2, u4:0xa, u4:0x0));
}

#[test]
proc MegaBytebeatDacSelAdcSweepTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
}

impl MegaBytebeatDacSelAdcSweepTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        MegaBytebeatN<u32:2, true>::new(en_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self { terminator, en_s, adc_in_s, dac_sel_s, pcm_r, dac_r }
    }

    fn next(self) {
        // 16-tick ADC sweep latches knobs [5, 1, 3, 0] -> 0x0315 on tick 15; DAC0=track 2, DAC1=track 1.
        let (tok, _, held_pcm) =
            for (i, (tok, t_cnt, held_pcm)): (u32, (token, u32, u8[5])) in u32:0..u32:16 {
                let tok = send(tok, self.en_s, true);
                let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
                let tok = send(tok, self.dac_sel_s, u3[2]:[2, 1]);
                let (tok, got_pcm) = recv(tok, self.pcm_r);
                let (tok, got_dac) = recv(tok, self.dac_r);
                assert_eq(got_pcm, held_pcm);
                assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
                if (i % u32:4) == u32:3 {
                    let exp_params = if i == u32:15 { u16:0x0315 } else { u16:0x0a2a };
                    (tok, t_cnt + u32:1, samples(t_cnt, exp_params))
                } else {
                    (tok, t_cnt, held_pcm)
                }
            }((join(), u32:0, u8[5]:[0, ...]));

        // Tick 16 observes the latched 0x0315 sweep result from tick 15.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 1]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        assert_eq(got_pcm, held_pcm);
        assert_eq(got_pcm, samples(u32:3, u16:0x0315));
        assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatDacSelectorFallbackTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
}

impl MegaBytebeatDacSelectorFallbackTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        MegaBytebeatN<u32:2, true>::new(en_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self { terminator, en_s, adc_in_s, dac_sel_s, pcm_r, dac_r }
    }

    fn next(self) {
        // Advance 16 ticks so State.pcm holds non-zero samples from the latched 0x0315 sweep.
        let tok = for (_, tok): (u32, token) in u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 1]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        // Out-of-range selectors [7, 6] fall back to [track 0, track 1].
        let exp_pcm = samples(u32:3, u16:0x0315);
        let tok = send(tok, self.en_s, true);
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
proc MegaBytebeatDacSelStandbyGatingTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
}

impl MegaBytebeatDacSelStandbyGatingTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        MegaBytebeatN<u32:2, true>::new(en_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self { terminator, en_s, adc_in_s, dac_sel_s, pcm_r, dac_r }
    }

    fn next(self) {
        // Advance 12 ticks (to t=2 with init params 0x0a2a) so untitleddroid (track 2) has MSB=1.
        let tok = for (_, tok): (u32, token) in u32:0..u32:12 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        // Active en=true outputs track 2's MSB=1 on both DACs; en=false clamps both to 0.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_on) = recv(tok, self.dac_r);
        assert_eq(got_dac_on, u1[2]:[1, 1]);

        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        assert_eq(got_dac_off, u1[2]:[0, 0]);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeat5DacTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[5]> in,
}

impl MegaBytebeat5DacTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (_, dac_sel_r) = chan<u3[5]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[5]>("dac");
        MegaBytebeatN<u32:5, false>::new(en_r, adc_in_r, dac_sel_r, pcm_s, dac_s).spawn();
        Self { terminator, en_s, adc_in_s, pcm_r, dac_r }
    }

    fn next(self) {
        // 16-tick ADC sweep latches knobs [5, 1, 3, 0] -> 0x0315 on tick 15; verify all 5 DAC MSBs.
        let tok = for (_, tok): (u32, token) in u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        let exp_pcm = samples(u32:3, u16:0x0315);
        let tok = send(tok, self.en_s, true);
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
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        assert_eq(got_dac_off, u1[5]:[0, ...]);
        send(tok, self.terminator, true);
    }
}
