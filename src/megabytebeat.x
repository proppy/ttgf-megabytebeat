// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Unified Mixed-Signal Multi-Track Bytebeat Synthesizer Proc (parametric on `N_DAC`, `DAC_SEL`,
// and `DEBUG_MODE`).
// Composes 4x 4-bit ramp ADCs (`adc_ramp::AdcState::step` via #[extern_verilog]),
// 5 canonical bytebeat formulas from `src/bytebeat.x` (single shared `t: u32` counter
// enabling XLS cross-track CSE), and `N_DAC` 8-bit poly R-2R DACs (`dac::r2r_dac_bank<N_DAC>`
// via #[extern_verilog]) with combinational `en` standby power-gating.
//
// Specialized by thin target top wrappers:
//   - `src/tt_megabytebeat.x` (`MegaBytebeatTT`): `MegaBytebeat<u32:2, true, true>`
//     (2 muxed DACs + MODE[1:0] debug/bring-up & bar_out)
//   - `ishikai/ishikai_megabytebeat.x` (`MegaBytebeatIshikai`): `MegaBytebeat<u32:5, false, false>`
//     (5 direct DACs, zero debug overhead on frozen pads)

#![feature(explicit_state_access)]

import std;

import adc_ramp;
import bytebeat;
import dac;

pub const N_TRACKS: u32 = u32:5;
pub type TrackSel = uN[std::clog2(N_TRACKS)];

// Single parametric synth proc:
//   - `N_DAC`: number of 8-bit R-2R DAC channels instantiated via `dac::r2r_dac_bank<N_DAC>`
//   - `DAC_SEL`: when true, muxes each DAC via `dac_sel_r` across all `N_TRACKS` tracks (and across
//     4 ADCs in `MODE=11`); when false, wires channels directly and XLS folds `recv_if` & muxes away.
//   - `DEBUG_MODE`: when true, enables `mode_r` (2-bit bring-up/characterization mode) and `dbg_s`
//     (`bar_out` / 1-bit audio / ramp sync / serial ADC readout); when false (ISHI-KAI frozen pads),
//     XLS constant-folds `mode`, `recv_if`, `send_if`, and all debug muxes to zero gates & zero FFs.
pub proc MegaBytebeat<N_DAC: u32, DAC_SEL: bool, DEBUG_MODE: bool> {
    en_r: chan<bool> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    mode_r: chan<u2> in,
    adc_in_r: chan<u4[4]> in,
    dac_sel_r: chan<TrackSel[N_DAC]> in,
    pcm_s: chan<u8[N_TRACKS]> out,
    dac_s: chan<u1[N_DAC]> out,
    dbg_s: chan<bool> out,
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
    pcm: u8[N_TRACKS],
    // Tick-registered debug mode (`u2:0` on reset, folded to 0 FFs when `DEBUG_MODE == false`).
    // Registering inside `u_megabytebeat` keeps `mode -> params_eff -> samples() -> pcm` inside
    // the 250-cycle multicycle register group while keeping `u_sync_mode{0,1} -> mode` at ~1 ns.
    mode: u2,
}

impl MegaBytebeat {
    pub fn samples(t: u32, packed_params: u16) -> u8[N_TRACKS] {
        let a = packed_params[0+:u4];
        let b = packed_params[4+:u4];
        let c = packed_params[8+:u4];
        let d = packed_params[12+:u4];
        u8[N_TRACKS]:[
            bytebeat::the42melody(t, a, b, c, d), bytebeat::fractaltrees(t, a, b, c, d),
            bytebeat::untitleddroid(t, a, b, c, d), bytebeat::atunetoshare(t, a, b, c, d),
            bytebeat::sierpinskiharmony(t, a, b, c, d),
        ]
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

    // Zero-FF Eurorack bar trigger anchored to raw master counter `t`:
    // rises on `t % 16384 == 0`, HIGH for 128 samples (16.000 ms @ 8000 Hz, period 2.048 s).
    pub fn bar_out(t: u32) -> bool {
        t[7+:u7] == u7:0
    }

    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        mode_r: chan<u2> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<TrackSel[N_DAC]> in,
        pcm_s: chan<u8[N_TRACKS]> out,
        dac_s: chan<u1[N_DAC]> out,
        dbg_s: chan<bool> out,
    ) -> Self {
        Self {
            en_r,
            step_r,
            step_mode_r,
            t_rst_r,
            mode_r,
            adc_in_r,
            dac_sel_r,
            pcm_s,
            dac_s,
            dbg_s,
            adc: adc_ramp::AdcState::new(),
            params: u16:0x0a2a,  // a=0xa, b=0x2, c=0xa, d=0x0
            t: u32:0,
            pcm: u8[N_TRACKS]:[0, ...],
            mode: u2:0,
        }
    }

    fn next(self) {
        let adc = read(self.adc);
        let params_reg = read(self.params);
        let t = read(self.t);
        let pcm = read(self.pcm);
        let mode_q = read(self.mode);

        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_s, step_rising) = recv(join(), self.step_r);
        let (tok_m, step_mode) = recv(join(), self.step_mode_r);
        let (tok_r, t_rst) = recv(join(), self.t_rst_r);
        let (tok_md, mode_in) = recv_if(join(), self.mode_r, DEBUG_MODE, u2:0);
        let (tok_a, adc_in) = recv(join(), self.adc_in_r);
        let (tok_d, dac_sel) =
            recv_if(join(), self.dac_sel_r, DAC_SEL, TrackSel[N_DAC]:[TrackSel:0, ...]);
        let tok = join(tok_e, tok_s, tok_m, tok_r, tok_md, tok_a, tok_d);

        let (next_adc, _, adc_vld, adc_params) = adc.step(en, adc_in);
        // Live ADC sweep always updates `self.params` in the background so switching
        // out of MODE=01 (ADC bypass) immediately restores live knobs without a 16-tick stall.
        let params = if adc_vld { adc_params } else { params_reg };
        let params_eff = if DEBUG_MODE && (mode_q == u2:1) { u16:0x0a2a } else { params };

        // Advance sample every 4 ticks (/250 * 4 = /1000 clocks -> exact 8000.000 Hz audio).
        let sample_tick = (adc.count & u4:3) == u4:3;
        let next_pcm = if sample_tick {
            MegaBytebeat<N_DAC, DAC_SEL, DEBUG_MODE>::samples(t, params_eff)
        } else {
            pcm
        };
        let next_t = MegaBytebeat<N_DAC, DAC_SEL, DEBUG_MODE>::advance_t(
            t, sample_tick, step_rising, step_mode, t_rst);

        // Registered ADC nibbles for MODE=11 loopback (`a=params_reg[3:0]`, ..., `d=params_reg[15:12]`).
        // Reading registered `params_reg` keeps DACs & `dbg_out` isolated from raw analog `cmp`
        // under `--flop_outputs=false` and prevents mid-frame bit tearing across `adc.count = 0..15`.
        let adc_nibbles = u4[4]:[
            params_reg[0+:u4],
            params_reg[4+:u4],
            params_reg[8+:u4],
            params_reg[12+:u4],
        ];
        let dac_codes = for (i, acc): (u32, u8[N_DAC]) in u32:0..N_DAC {
            let fallback = (i % N_TRACKS) as TrackSel;
            let sel = if DAC_SEL && (dac_sel[i] < (N_TRACKS as TrackSel)) {
                dac_sel[i]
            } else {
                fallback
            };
            let code = if DEBUG_MODE {
                match mode_q {
                    u2:2 => t[0+:u8],
                    u2:3 => {
                        let adc_fallback = (i % u32:4) as u2;
                        let adc_ch = if DAC_SEL && (dac_sel[i] < (u32:4 as TrackSel)) {
                            dac_sel[i] as u2
                        } else {
                            adc_fallback
                        };
                        adc_nibbles[adc_ch] ++ u4:0
                    },
                    _ => pcm[sel],
                }
            } else {
                pcm[sel]
            };
            update(acc, i, code)
        }(u8[N_DAC]:[0, ...]);
        let dacs = dac::r2r_dac_bank<N_DAC>(en, dac_codes);

        // Shared debug / Eurorack bar trigger output (purely from registered state + combinational `en` clamp):
        //   00: bar_out (`t[13:7] == 7'b0`, 16.0 ms HIGH every 2.048 s)
        //   01: Track 0 MSB (`pcm[0][7]`, registered 1-bit digital audio fallback)
        //   10: DAC ramp scope sync (`t[7]`, 50% 31.25 Hz square wave; fall=code 0, rise=code 128)
        //   11: Serial 16-bit ADC readout (`params_reg[adc.count]`, LSB-first a[0..3], b, c, d @ 32 kHz)
        let dbg_raw = if DEBUG_MODE {
            match mode_q {
                u2:0 => MegaBytebeat<N_DAC, DAC_SEL, DEBUG_MODE>::bar_out(t),
                u2:1 => pcm[0][7+:u1] == u1:1,
                u2:2 => t[7+:u1] == u1:1,
                u2:3 => ((params_reg >> (adc.count as u16)) & u16:1) == u16:1,
            }
        } else {
            false
        };
        let dbg_out = en && dbg_raw;

        send(tok, self.pcm_s, pcm);
        send(tok, self.dac_s, dacs);
        send_if(tok, self.dbg_s, DEBUG_MODE, dbg_out);
        write(self.adc, next_adc);
        write(self.params, params);
        write(self.t, next_t);
        write(self.pcm, next_pcm);
        write(self.mode, if DEBUG_MODE { mode_in } else { u2:0 });
    }
}

#[test]
fn megabytebeat_advance_t_free_run_test() {
    // Free-run (step_mode=false): bit-exact sequential t = 0..512 via natural low-byte overflow.
    let t = for (i, t): (u32, u32) in u32:0..u32:512 {
        assert_eq(t, i);
        MegaBytebeat<u32:2, true, true>::advance_t(t, true, false, false, false)
    }(u32:0);
    assert_eq(t, u32:512);
    // Without sample_tick, free-run holds t unchanged even if step_rising is asserted.
    assert_eq(MegaBytebeat<u32:2, true, true>::advance_t(t, false, true, false, false), u32:512);
}

#[test]
fn megabytebeat_advance_t_freeze_test() {
    // Step mode (step_mode=true, step_rising=false): holds grain=2 while low byte loops 0..255.
    let t = for (i, t): (u32, u32) in u32:0..u32:300 {
        assert_eq(t, (u32:2 << u32:8) | (i & u32:0xff));
        MegaBytebeat<u32:2, true, true>::advance_t(t, true, false, true, false)
    }(u32:2 << u32:8);
    assert_eq(t[8+:u24], u24:2);
    assert_eq(t[0+:u8], u8:44);
}

#[test]
fn megabytebeat_advance_t_step_rising_test() {
    // Each step_rising pulse increments grain +1 independently of sample_tick.
    let t0 = (u32:2 << u32:8) | u32:44;
    let t1 = MegaBytebeat<u32:2, true, true>::advance_t(t0, false, true, true, false);
    assert_eq(t1[8+:u24], u24:3);
    assert_eq(t1[0+:u8], u8:44);

    let t2 = MegaBytebeat<u32:2, true, true>::advance_t(t1, true, false, true, false);
    assert_eq(t2[8+:u24], u24:3);
    assert_eq(t2[0+:u8], u8:45);

    let t3 = MegaBytebeat<u32:2, true, true>::advance_t(t2, true, true, true, false);
    assert_eq(t3[8+:u24], u24:4);
    assert_eq(t3[0+:u8], u8:46);
}

#[test]
fn megabytebeat_advance_t_reset_test() {
    // Active-HIGH t_rst resets t = 0 and holds t = 0 while asserted; release resumes from 0.
    let t0 = (u32:4 << u32:8) | u32:45;
    let t1 = MegaBytebeat<u32:2, true, true>::advance_t(t0, true, true, true, true);
    assert_eq(t1, u32:0);
    let t2 = MegaBytebeat<u32:2, true, true>::advance_t(t1, true, false, false, true);
    assert_eq(t2, u32:0);
    let t3 = MegaBytebeat<u32:2, true, true>::advance_t(t2, true, false, false, false);
    assert_eq(t3, u32:1);
}

#[test]
fn megabytebeat_bar_out_test() {
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:0), true);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:1), true);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:127), true);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:128), false);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:129), false);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:16383), false);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:16384), true);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:16511), true);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:16512), false);
    assert_eq(MegaBytebeat<u32:2, true, true>::bar_out(u32:32768), true);
}

#[test]
fn megabytebeat_samples_test() {
    let params = u16:0x0a2a;  // a=0xa, b=0x2, c=0xa, d=0x0
    assert_eq(MegaBytebeat<u32:2, true, true>::samples(u32:0, u16:0x0000), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(MegaBytebeat<u32:2, true, true>::samples(u32:0, params), u8[5]:[0, 0, 0, 0, 0]);
    assert_eq(MegaBytebeat<u32:2, true, true>::samples(u32:0, u16:0xffff), u8[5]:[0, 0, 0, 0, 0]);
    let got = MegaBytebeat<u32:2, true, true>::samples(u32:2048, params);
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
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    mode_s: chan<u2> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    dbg_r: chan<bool> in,
}

impl MegaBytebeatDacSelAdcSweepTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (mode_s, mode_r) = chan<u2>("mode");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (dbg_s, dbg_r) = chan<bool>("dbg");
        MegaBytebeat<u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            mode_s,
            adc_in_s,
            dac_sel_s,
            pcm_r,
            dac_r,
            dbg_r,
        }
    }

    fn next(self) {
        // 16-tick ADC sweep latches knobs [5, 1, 3, 0] -> 0x0315 on tick 15; DAC0=track 2, DAC1=track 1.
        let (tok, _, held_pcm) =
            for (i, (tok, t_cnt, held_pcm)): (u32, (token, u32, u8[5])) in u32:0..u32:16 {
                let tok = send(tok, self.en_s, true);
                let tok = send(tok, self.step_s, false);
                let tok = send(tok, self.step_mode_s, false);
                let tok = send(tok, self.t_rst_s, false);
                let tok = send(tok, self.mode_s, u2:0);
                let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
                let tok = send(tok, self.dac_sel_s, u3[2]:[2, 1]);
                let (tok, got_pcm) = recv(tok, self.pcm_r);
                let (tok, got_dac) = recv(tok, self.dac_r);
                let (tok, got_dbg) = recv(tok, self.dbg_r);
                assert_eq(got_pcm, held_pcm);
                assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
                assert_eq(got_dbg, true);  // t < 128 -> bar_out HIGH while en=true
                if (i % u32:4) == u32:3 {
                    let exp_params = if i == u32:15 { u16:0x0315 } else { u16:0x0a2a };
                    (tok, t_cnt + u32:1, MegaBytebeat<u32:2, true, true>::samples(t_cnt, exp_params))
                } else {
                    (tok, t_cnt, held_pcm)
                }
            }((join(), u32:0, u8[5]:[0, ...]));

        // Tick 16 observes the latched 0x0315 sweep result from tick 15.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:0);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 1]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        let (tok, got_dbg) = recv(tok, self.dbg_r);
        assert_eq(got_pcm, held_pcm);
        assert_eq(got_pcm, MegaBytebeat<u32:2, true, true>::samples(u32:3, u16:0x0315));
        assert_eq(got_dac, u1[2]:[held_pcm[2][7+:u1], held_pcm[1][7+:u1]]);
        assert_eq(got_dbg, true);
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
    mode_s: chan<u2> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    dbg_r: chan<bool> in,
}

impl MegaBytebeatDacSelectorFallbackTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (mode_s, mode_r) = chan<u2>("mode");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (dbg_s, dbg_r) = chan<bool>("dbg");
        MegaBytebeat<u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            mode_s,
            adc_in_s,
            dac_sel_s,
            pcm_r,
            dac_r,
            dbg_r,
        }
    }

    fn next(self) {
        // Advance 16 ticks so pcm holds non-zero samples from the latched 0x0315 sweep.
        let tok = for (_, tok): (u32, token) in u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.mode_s, u2:0);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 1]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, got_dbg) = recv(tok, self.dbg_r);
            assert_eq(got_dbg, true);
            tok
        }(join());

        // Out-of-range selectors [7, 6] fall back to [track 0, track 1].
        let exp_pcm = MegaBytebeat<u32:2, true, true>::samples(u32:3, u16:0x0315);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:0);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[7, 6]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        let (tok, got_dbg) = recv(tok, self.dbg_r);
        assert_eq(got_pcm, exp_pcm);
        assert_eq(got_dac, u1[2]:[exp_pcm[0][7+:u1], exp_pcm[1][7+:u1]]);
        assert_eq(got_dbg, true);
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
    mode_s: chan<u2> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    dbg_r: chan<bool> in,
}

impl MegaBytebeatDacSelStandbyGatingTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (mode_s, mode_r) = chan<u2>("mode");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (dbg_s, dbg_r) = chan<bool>("dbg");
        MegaBytebeat<u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            mode_s,
            adc_in_s,
            dac_sel_s,
            pcm_r,
            dac_r,
            dbg_r,
        }
    }

    fn next(self) {
        // Advance 12 ticks (to t=2 with init params 0x0a2a) so untitleddroid (track 2) has MSB=1.
        let tok = for (_, tok): (u32, token) in u32:0..u32:12 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.mode_s, u2:0);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, _) = recv(tok, self.dbg_r);
            tok
        }(join());

        // Active en=true outputs track 2's MSB=1 on both DACs and bar_out=1; en=false clamps all to 0.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:0);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_on) = recv(tok, self.dac_r);
        let (tok, got_dbg_on) = recv(tok, self.dbg_r);
        assert_eq(got_dac_on, u1[2]:[1, 1]);
        assert_eq(got_dbg_on, true);

        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:0);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[2, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        let (tok, got_dbg_off) = recv(tok, self.dbg_r);
        assert_eq(got_dac_off, u1[2]:[0, 0]);
        assert_eq(got_dbg_off, false);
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
        let (_, mode_r) = chan<u2>("mode");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (_, dac_sel_r) = chan<u3[5]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[5]>("dac");
        let (dbg_s, _) = chan<bool>("dbg");
        MegaBytebeat<u32:5, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self { terminator, en_s, step_s, step_mode_s, t_rst_s, adc_in_s, pcm_r, dac_r }
    }

    fn next(self) {
        // 16-tick ADC sweep latches knobs [5, 1, 3, 0] -> 0x0315 on tick 15; verify all 5 DAC MSBs.
        let tok = for (_, tok): (u32, token) in u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        let exp_pcm = MegaBytebeat<u32:2, true, true>::samples(u32:3, u16:0x0315);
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
proc MegaBytebeatDebugModeBypassTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    mode_s: chan<u2> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    dbg_r: chan<bool> in,
}

impl MegaBytebeatDebugModeBypassTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (mode_s, mode_r) = chan<u2>("mode");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (dbg_s, dbg_r) = chan<bool>("dbg");
        MegaBytebeat<u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            mode_s,
            adc_in_s,
            dac_sel_s,
            pcm_r,
            dac_r,
            dbg_r,
        }
    }

    fn next(self) {
        // Ticks 0..15: MODE=01 bypasses live ADC [5, 1, 3, 0] (0x0315) with safe preset 0x0a2a,
        // while still latching 0x0315 into self.params in the background on tick 15.
        let tok = for (i, tok): (u32, token) in u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.mode_s, u2:1);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 2]);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, got_dbg) = recv(tok, self.dbg_r);
            if i == u32:0 {
                // Tick 0 still has mode_q=0 (reset) -> bar_out(0)=true.
                assert_eq(got_dbg, true);
            } else {
                // Ticks 1..15 have mode_q=1 -> Track 0 MSB (pcm[0][7]).
                assert_eq(got_dbg, got_pcm[0][7+:u1] == u1:1);
            };
            tok
        }(join());

        // Ticks 16..55 (40 ticks): step grain 0 -> 40 while osc advances 4 -> 14 (t = 10254).
        // On tick 16 verify pcm matches safe preset 0x0a2a (not background 0x0315).
        let tok = for (i, tok): (u32, token) in u32:0..u32:40 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, true);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.mode_s, u2:1);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 2]);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, got_dbg) = recv(tok, self.dbg_r);
            if i == u32:0 {
                assert_eq(got_pcm, MegaBytebeat<u32:2, true, true>::samples(u32:3, u16:0x0a2a));
            } else {};
            assert_eq(got_dbg, got_pcm[0][7+:u1] == u1:1);
            tok
        }(tok);

        // Ticks 56..59: free-run at t = (40 << 8) | 14 = 10254; tick 59 computes
        // samples(10254, 0x0a2a) where the42melody = 140 (0x8c, MSB = 1).
        let tok = for (_, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.mode_s, u2:1);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 2]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, _) = recv(tok, self.dbg_r);
            tok
        }(tok);

        // Tick 60: observe pcm[0] == 140 (MSB=1) -> dbg_out == true and DAC0 MSB == 1.
        let exp_bypass = MegaBytebeat<u32:2, true, true>::samples(u32:10254, u16:0x0a2a);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:1);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[0, 2]);
        let (tok, got_pcm) = recv(tok, self.pcm_r);
        let (tok, got_dac) = recv(tok, self.dac_r);
        let (tok, got_dbg) = recv(tok, self.dbg_r);
        assert_eq(got_pcm, exp_bypass);
        assert_eq(got_pcm[0], u8:140);
        assert_eq(got_dac[0], u1:1);
        assert_eq(got_dbg, true);

        // Tick 61: en=false clamps both DACs and dbg_out to 0 even when pcm[0][7] == 1.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:1);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[0, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        let (tok, got_dbg_off) = recv(tok, self.dbg_r);
        assert_eq(got_dac_off, u1[2]:[0, 0]);
        assert_eq(got_dbg_off, false);

        // Tick 62: switch mode back to 00 (latches mode_q=0 at end of tick 62).
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:0);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[0, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, _) = recv(tok, self.dac_r);
        let (tok, _) = recv(tok, self.dbg_r);

        // Tick 63 (sample_tick with mode_q=0, t=10255): uses background params 0x0315!
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:0);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[0, 2]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, _) = recv(tok, self.dac_r);
        let (tok, got_dbg_bar) = recv(tok, self.dbg_r);
        assert_eq(got_dbg_bar, false);  // bar_out(10255) == false

        // Tick 64: observe live background 0x0315 sample without waiting for a new ADC sweep.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:0);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[0, 2]);
        let (tok, got_pcm_live) = recv(tok, self.pcm_r);
        let (tok, _) = recv(tok, self.dac_r);
        let (tok, _) = recv(tok, self.dbg_r);
        assert_eq(got_pcm_live, MegaBytebeat<u32:2, true, true>::samples(u32:10255, u16:0x0315));
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatDebugModeRampTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    mode_s: chan<u2> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    dbg_r: chan<bool> in,
}

impl MegaBytebeatDebugModeRampTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (mode_s, mode_r) = chan<u2>("mode");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (dbg_s, dbg_r) = chan<bool>("dbg");
        MegaBytebeat<u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            mode_s,
            adc_in_s,
            dac_sel_s,
            pcm_r,
            dac_r,
            dbg_r,
        }
    }

    fn next(self) {
        // Run 512 ticks (t = 0..127); mode_q=2 takes effect from tick 1 onward.
        // For all ticks 1..511, t[7] == 0 so both DAC MSBs and dbg_out are 0 regardless of dac_sel.
        let tok = for (i, tok): (u32, token) in u32:0..u32:512 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.mode_s, u2:2);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[3, 4]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, got_dac) = recv(tok, self.dac_r);
            let (tok, got_dbg) = recv(tok, self.dbg_r);
            if i == u32:0 {
                assert_eq(got_dbg, true);  // tick 0: mode_q=0 -> bar_out(0)=true
            } else {
                assert_eq(got_dac, u1[2]:[0, 0]);
                assert_eq(got_dbg, false);
            };
            tok
        }(join());

        // Tick 512: t == 128 (0x80) -> both DACs get t[7:0]=0x80 (MSB=1) and dbg_out=t[7]=true.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:2);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[3, 4]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_hi) = recv(tok, self.dac_r);
        let (tok, got_dbg_hi) = recv(tok, self.dbg_r);
        assert_eq(got_dac_hi, u1[2]:[1, 1]);
        assert_eq(got_dbg_hi, true);

        // Tick 513: en=false clamps both DACs and dbg_out to 0 even at t == 128.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:2);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[3, 4]);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        let (tok, got_dbg_off) = recv(tok, self.dbg_r);
        assert_eq(got_dac_off, u1[2]:[0, 0]);
        assert_eq(got_dbg_off, false);
        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatDebugModeAdcLoopbackTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    mode_s: chan<u2> out,
    adc_in_s: chan<u4[4]> out,
    dac_sel_s: chan<u3[2]> out,
    pcm_r: chan<u8[5]> in,
    dac_r: chan<u1[2]> in,
    dbg_r: chan<bool> in,
}

impl MegaBytebeatDebugModeAdcLoopbackTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (mode_s, mode_r) = chan<u2>("mode");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (dac_sel_s, dac_sel_r) = chan<u3[2]>("dac_sel");
        let (pcm_s, pcm_r) = chan<u8[5]>("pcm");
        let (dac_s, dac_r) = chan<u1[2]>("dac");
        let (dbg_s, dbg_r) = chan<bool>("dbg");
        MegaBytebeat<u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            mode_s,
            adc_in_s,
            dac_sel_s,
            pcm_r,
            dac_r,
            dbg_r,
        }
    }

    fn next(self) {
        // Sweep 1 (ticks 0..15): capture [9, 3, 12, 6] -> 0x6c39 into params_reg at tick 15.
        let tok = for (_, tok): (u32, token) in u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.mode_s, u2:3);
            let tok = send(tok, self.adc_in_s, u4[4]:[9, 3, 12, 6]);
            let tok = send(tok, self.dac_sel_s, u3[2]:[0, 1]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            let (tok, _) = recv(tok, self.dbg_r);
            tok
        }(join());

        // Ticks 16..31 (adc.count = 0..15): verify all 16 serial bits of 0x6c39 LSB-first
        // (zero bit-15 tearing even while adc_in changes) and DAC loopback + fallback.
        let tok = for (i, tok): (u32, token) in u32:0..u32:16 {
            let sel = if i < u32:4 {
                u3[2]:[0, 1]  // a=9 (MSB 1), b=3 (MSB 0)
            } else if i < u32:8 {
                u3[2]:[2, 3]  // c=12 (MSB 1), d=6 (MSB 0)
            } else if i < u32:12 {
                u3[2]:[3, 2]  // d=6 (MSB 0), c=12 (MSB 1)
            } else {
                u3[2]:[4, 7]  // out-of-range -> fallback [0, 1] = a=9 (MSB 1), b=3 (MSB 0)
            };
            let exp_dac = if i < u32:8 {
                u1[2]:[1, 0]
            } else if i < u32:12 {
                u1[2]:[0, 1]
            } else {
                u1[2]:[1, 0]
            };
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.mode_s, u2:3);
            let tok = send(tok, self.adc_in_s, u4[4]:[0, 15, 0, 15]);
            let tok = send(tok, self.dac_sel_s, sel);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, got_dac) = recv(tok, self.dac_r);
            let (tok, got_dbg) = recv(tok, self.dbg_r);
            let exp_bit = ((u16:0x6c39 >> (i as u16)) & u16:1) == u16:1;
            assert_eq(got_dbg, exp_bit);
            assert_eq(got_dac, exp_dac);
            tok
        }(tok);

        // Tick 32 (adc.count == 0): en=false clamps both DACs and serial dbg_out to 0.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.mode_s, u2:3);
        let tok = send(tok, self.adc_in_s, u4[4]:[0, 15, 0, 15]);
        let tok = send(tok, self.dac_sel_s, u3[2]:[1, 3]);  // latched [0, 15, 0, 15] -> MSBs [1, 1] if en=true
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        let (tok, got_dbg_off) = recv(tok, self.dbg_r);
        assert_eq(got_dac_off, u1[2]:[0, 0]);
        assert_eq(got_dbg_off, false);
        send(tok, self.terminator, true);
    }
}
