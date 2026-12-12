// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Parametric 4-channel x `BITS`-bit In-Place Crossing-Latch Ramp ADC Controller.
// Specializations:
//   - 4-bit raw (`AdcState<u32:4, false>` / `AdcRamp4b<false>`, 45 FFs: 29 sweep + 16 params):
//     used in `tt_megabytebeat.x` at 32.000 kHz (16-step sweep = 2.000 kHz CV refresh),
//     instantiates 4x `sc_adc_ramp_1ch_4b`.
//   - 4-bit hysteresis (`AdcState<u32:4, true>` / `AdcRamp4b<true>`, 54 FFs: 29 sweep + 16 committed
//     + 9 hyst): used in `ishikai_megabytebeat.x` at 32.000 kHz.
//   - 8-bit hysteresis (`AdcState<u32:8, true>` / `AdcRamp8b`, 90 FFs: 49 sweep + 32 committed + 9 hyst):
//     clocked on `gclk_adc` (320.000 kHz = 8.000 MHz / 25 -> 256-step sweep = 1.250 kHz refresh) in
//     ISHI-KAI, instantiates 4x `sc_adc_ramp_1ch_8b` with synchronous state reset on `!en`.
//
// Each channel's combinational comparator (`sc_adc_ramp_1ch_{4,8}b.cmp`) feeds a single capture FF
// (`AdcState.cmp_q[i]`) and settles for a full tick before fanning out to `done[i]` and `vals[i]`,
// preventing split-fanout metastability when an analog input hovers near the switching threshold V_M.

#![feature(explicit_state_access)]

// Analog 4-bit resistive-summing ramp comparator channel (`sc_adc_ramp_1ch_4b`).
#[extern_verilog(
    "sc_adc_ramp_1ch_4b {fn} (.step({step}), .adc_in({adc_in}[0]), .cmp({return}))"
)]
pub fn adc_ramp_1ch_4b(step: u4, adc_in: u4) -> u1 {
    (step < adc_in) as u1
}

// Analog 8-bit resistive-summing ramp comparator channel (`sc_adc_ramp_1ch_8b`).
#[extern_verilog(
    "sc_adc_ramp_1ch_8b {fn} (.step({step}), .adc_in({adc_in}[0]), .cmp({return}))"
)]
pub fn adc_ramp_1ch_8b(step: u8, adc_in: u8) -> u1 {
    (step < adc_in) as u1
}

// Compile-time parametric comparator dispatch (`const if` ensures XLS only instantiates the
// selected 4-bit or 8-bit `#[extern_verilog]` macro per specialization).
pub fn adc_ramp_1ch<BITS: u32>(step: uN[BITS], adc_in: uN[BITS]) -> u1 {
    const if BITS == u32:8 {
        adc_ramp_1ch_8b(step as u8, adc_in as u8)
    } else {
        adc_ramp_1ch_4b(step as u4, adc_in as u4)
    }
}

pub struct AdcState<BITS: u32, HYSTERESIS: bool> {
    count: uN[BITS],
    // 1-tick registered comparator snapshot from `eval_step = count - 1` (single capture FF/ch).
    cmp_q: u4,
    // Cleared on reset (and on `!en` when `reset_on_disable`) so tick 0 suppresses `adc_vld`.
    primed: bool,
    done: u4,
    vals: uN[BITS][4],
    // Optional 1-LSB digital hysteresis state (dead-state eliminated to 0 FFs when `!HYSTERESIS`):
    //   - `settled`: false until Sweep 1 commits so power-on / re-enable sweeps latch immediately.
    //   - `pend_valid[i]` / `pend_up[i]`: tracks a pending 1-LSB move (+1 / -1) per channel.
    //   - `committed`: filtered committed output per channel.
    settled: bool,
    pend_valid: u4,
    pend_up: u4,
    committed: uN[BITS][4],
}

pub type AdcState4b = AdcState<u32:4, false>;
pub type AdcState4bHyst = AdcState<u32:4, true>;
pub type AdcState8bRaw = AdcState<u32:8, false>;
pub type AdcState8b = AdcState<u32:8, true>;

impl AdcState {
    pub fn new() -> Self {
        let init_vals = const if BITS == u32:4 {
            uN[BITS][4]:[uN[BITS]:0xa, uN[BITS]:0x2, uN[BITS]:0xa, uN[BITS]:0x0]
        } else {
            uN[BITS][4]:[uN[BITS]:0, ...]
        };
        AdcState<BITS, HYSTERESIS> {
            count: uN[BITS]:0,
            cmp_q: u4:0,
            primed: false,
            done: u4:0,
            vals: init_vals,
            settled: false,
            pend_valid: u4:0,
            pend_up: u4:0,
            committed: init_vals,
        }
    }

    // Little-endian channel packing of the registered committed values: ch0 in LSBs, ch3 in MSBs.
    pub fn packed_committed(self) -> uN[BITS * u32:4] {
        self.committed[3] ++ self.committed[2] ++ self.committed[1] ++ self.committed[0]
    }

    // Core 1-tick state update given pre-evaluated comparator bits `next_cmp_q`.
    // Factored out from `step()` so unit tests can directly inject never-tripping comparators
    // (`cmp == 1` across all steps) and post-crossing comparator bounce.
    pub fn step_with_cmp(
        self,
        en: bool,
        next_cmp_q: u4,
    ) -> (Self, uN[BITS], bool, uN[BITS * u32:4]) {
        let max_step = !uN[BITS]:0;
        let step_eff = if en { self.count } else { max_step };
        let reset_on_disable = BITS == u32:8;
        if reset_on_disable && !en {
            (AdcState<BITS, HYSTERESIS>::new(), step_eff, false, uN[BITS * u32:4]:0)
        } else {
            let eval_step = self.count - uN[BITS]:1;
            let is_zero = eval_step == uN[BITS]:0;
            let is_last = self.primed && (eval_step == max_step);
            let (next_done, next_vals) = if self.primed {
                for (i, (done, vals)): (u32, (u4, uN[BITS][4])) in u32:0..u32:4 {
                    let cmp_hi = self.cmp_q[i+:u1] == u1:1;
                    let d_prev = !is_zero && (self.done[i+:u1] == u1:1);
                    let trigger = !d_prev && (!cmp_hi || is_last);
                    let next_v = if trigger { eval_step } else { vals[i] };
                    let done_bit = ((d_prev || trigger) as u4) << (i as u4);
                    (done | done_bit, update(vals, i, next_v))
                }((u4:0, self.vals))
            } else {
                (self.done, self.vals)
            };
            let (next_settled, next_pend_valid, next_pend_up, next_committed) = const if HYSTERESIS {
                if is_last {
                    let (pv, pu, comm) =
                        for (i, (pv, pu, comm)): (u32, (u4, u4, uN[BITS][4])) in u32:0..u32:4 {
                            let (c_i, pv_i, pu_i) = AdcState<BITS, HYSTERESIS>::hysteresis_update(
                                self.committed[i],
                                next_vals[i],
                                self.settled,
                                self.pend_valid[i+:u1] == u1:1,
                                self.pend_up[i+:u1] == u1:1,
                            );
                            let pv_bit = (pv_i as u4) << (i as u4);
                            let pu_bit = (pu_i as u4) << (i as u4);
                            (pv | pv_bit, pu | pu_bit, update(comm, i, c_i))
                        }((u4:0, u4:0, self.committed));
                    (true, pv, pu, comm)
                } else {
                    (self.settled, self.pend_valid, self.pend_up, self.committed)
                }
            } else {
                (self.settled, self.pend_valid, self.pend_up, self.committed)
            };
            let out_vals = const if HYSTERESIS { next_committed } else { next_vals };
            // Little-endian channel packing: ch0 in LSBs, ch3 in MSBs.
            let params: uN[BITS * u32:4] =
                out_vals[3] ++ out_vals[2] ++ out_vals[1] ++ out_vals[0];
            let next_state = AdcState<BITS, HYSTERESIS> {
                count: self.count + uN[BITS]:1,
                cmp_q: next_cmp_q,
                primed: true,
                done: next_done,
                vals: next_vals,
                settled: next_settled,
                pend_valid: next_pend_valid,
                pend_up: next_pend_up,
                committed: next_committed,
            };
            (next_state, step_eff, is_last, params)
        }
    }

    // One ramp tick across all 4 channels (1-tick comparator pipeline):
    //   - Unconditionally invokes all 4 `sc_adc_ramp_1ch_{4,8}b` macros with `step_eff = count`
    //     when `en` or all-1s (`max_step`) when `!en` for ~0 nA standby clamping.
    //   - Evaluates the previous tick's settled `cmp_q` at `eval_step = count - 1` and emits
    //     `adc_vld = true` on `eval_step == max_step` (zero dead ticks between sweeps).
    pub fn step(self, en: bool, adc_in: uN[BITS][4]) -> (Self, uN[BITS], bool, uN[BITS * u32:4]) {
        let max_step = !uN[BITS]:0;
        let step_eff = if en { self.count } else { max_step };
        let next_cmp_q = for (i, acc): (u32, u4) in u32:0..u32:4 {
            let bit = (adc_ramp_1ch<BITS>(step_eff, adc_in[i]) as u4) << (i as u4);
            acc | bit
        }(u4:0);
        self.step_with_cmp(en, next_cmp_q)
    }

    // Per-channel 1-LSB digital hysteresis FSM (`settled`, `pend_valid`, `pend_up`):
    //
    //                    +---[ !settled | |Δ|>=2 | raw in {0, MAX} ]---> COMMIT(raw) -> SETTLED
    //                    |
    //                    |         Δ == 0
    //                    |       +--------+
    //                    |       v        |
    //   [COLD] --(!settled)--> SETTLED <--+
    //                            |  ^
    //           Δ == +1 (non-rail)  |  Δ == 0
    //                +-----------+  +-----------+
    //                v                          |
    //           PEND_UP <-----(Δ == +1)-----> COMMIT(raw) -> SETTLED
    //             |  ^                          ^
    //     Δ == -1 |  | Δ == +1          Δ == -1 |
    //             v  |                          |
    //           PEND_DN <-----(Δ == -1)---------+
    //                            ^
    //                            |  Δ == -1 (non-rail)
    //                         SETTLED
    //
    //   - Cold start (`!settled`), large steps (`|Δ| >= 2`), and rails (`0` or `MAX`) commit
    //     immediately in 1 sweep and clear pending state.
    //   - Non-rail 1-LSB moves (`|Δ| == 1`) arm `PEND_UP`/`PEND_DN` and require 2 consecutive
    //     same-direction sweeps to commit, suppressing `k <-> k+1` dither and 1-sweep glitches.
    pub fn hysteresis_update(
        committed: uN[BITS],
        raw: uN[BITS],
        settled: bool,
        pend_valid: bool,
        pend_up: bool,
    ) -> (uN[BITS], bool, bool) {
        let max_val = !uN[BITS]:0;
        let is_up = raw > committed;
        let diff = if is_up { raw - committed } else { committed - raw };
        let is_rail = (raw == uN[BITS]:0) || (raw == max_val);

        if !settled || (diff >= uN[BITS]:2) || is_rail {
            (raw, false, false)
        } else if diff == uN[BITS]:0 {
            (committed, false, false)
        } else if pend_valid && (pend_up == is_up) {
            (raw, false, false)
        } else {
            (committed, true, is_up)
        }
    }
}

pub const DEFAULT_PARAMS_4B: u16 = u16:0x0a2a;  // a=0xa, b=0x2, c=0xa, d=0x0

// Per-tick output of the 4-bit ramp ADC proc (`AdcRamp4b`):
//   - `en`:          forwarded standby-enable flag for downstream DAC/output gating
//   - `params`:      registered 4x 4-bit packed ADC codes `{d, c, b, a}` (updated on `adc_vld`)
//   - `sample_tick`: 1/4-rate audio sample strobe (`(adc.count & 3) == 3`, 32.000 kHz / 4 = 8 kHz)
pub struct Adc4bTick {
    en: bool,
    params: u16,
    sample_tick: bool,
}

// 4x 4-bit ramp ADC child proc clocked at 32.000 kHz (16-step sweep = 2.000 kHz CV refresh).
// Emits registered `params` (`0x0a2a` initial) and `sample_tick` (`adc.count % 4 == 3`).
// Because `adc_vld` only asserts at `adc.count == 0` while `sample_tick` asserts at `count % 4 == 3`,
// registered `params` is already settled on every `sample_tick` and matches direct ADC readout 1:1.
// When `HYSTERESIS == true`, `adc.committed` replaces the external `params` register (+9 FFs net).
// When `HYSTERESIS == false`, all hysteresis state is dead-state eliminated (0 extra FFs).
pub proc AdcRamp4b<HYSTERESIS: bool> {
    en_r: chan<bool> in,
    adc_in_r: chan<u4[4]> in,
    tick_s: chan<Adc4bTick> out,
    adc: AdcState<u32:4, HYSTERESIS>,
    params: u16,
}

impl AdcRamp4b {
    pub fn new(
        en_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        tick_s: chan<Adc4bTick> out,
    ) -> Self {
        Self {
            en_r,
            adc_in_r,
            tick_s,
            adc: AdcState<u32:4, HYSTERESIS>::new(),
            params: DEFAULT_PARAMS_4B,
        }
    }

    fn next(self) {
        let adc = read(self.adc);
        let params_reg = read(self.params);
        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_a, adc_in) = recv(join(), self.adc_in_r);
        let tok = join(tok_e, tok_a);

        let (next_adc, _, adc_vld, adc_params) = adc.step(en, adc_in);
        let params_out = const if HYSTERESIS { adc.packed_committed() } else { params_reg };
        let next_params = const if HYSTERESIS {
            DEFAULT_PARAMS_4B
        } else {
            if adc_vld { adc_params } else { params_reg }
        };
        let sample_tick = (adc.count & u4:3) == u4:3;

        send(tok, self.tick_s, Adc4bTick { en, params: params_out, sample_tick });
        write(self.adc, next_adc);
        write(self.params, next_params);
    }
}

// Standalone 4x 8-bit ramp ADC proc clocked on `gclk_adc` (320.000 kHz).
// Drives registered `params_8b_s` (`{p3, p2, p1, p0}`) for pure FF-to-FF `gclk_adc -> gclk`
// synchronous crossing (initial latency: 257 ticks to observe Sweep 1, then every 256 ticks;
// 1-LSB digital hysteresis suppresses boundary dithering while preserving full 8-bit resolution).
pub proc AdcRamp8b {
    en_r: chan<bool> in,
    adc_in_r: chan<u8[4]> in,
    params_8b_s: chan<u32> out,
    adc: AdcState8b,
}

impl AdcRamp8b {
    pub fn new(
        en_r: chan<bool> in,
        adc_in_r: chan<u8[4]> in,
        params_8b_s: chan<u32> out,
    ) -> Self {
        Self {
            en_r,
            adc_in_r,
            params_8b_s,
            adc: AdcState8b::new(),
        }
    }

    fn next(self) {
        let adc = read(self.adc);
        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_a, adc_in) = recv(join(), self.adc_in_r);
        let tok = join(tok_e, tok_a);

        let (next_adc, _, _, _) = adc.step(en, adc_in);

        send(tok, self.params_8b_s, adc.packed_committed());
        write(self.adc, next_adc);
    }
}

#[test]
fn adc_state_4b_step_test() {
    let init_st = AdcState4b::new();

    // Ticks 0..15 drive step 0..15 for Sweep 1 [2, 5, 8, 11]; `primed` suppresses tick 0.
    let (st15, _, vld15, _) =
        for (i, (st, _, _, _)): (u32, (AdcState4b, u4, bool, u16)) in u32:0..u32:16 {
            let (next_st, step_out, vld, packed) = st.step(true, u4[4]:[2, 5, 8, 11]);
            assert_eq(step_out, i as u4);
            assert_eq(vld, false);
            (next_st, step_out, vld, packed)
        }((init_st, u4:0, false, u16:0));
    assert_eq(vld15, false);

    // Tick 16 evaluates step 15 of Sweep 1 (-> 0xb852) while capturing step 0 of Sweep 2 [15, 0, 7, 3].
    let (st16, step16, vld1, packed1) = st15.step(true, u4[4]:[15, 0, 7, 3]);
    assert_eq(step16, u4:0);
    assert_eq(vld1, true);
    assert_eq(packed1, u16:0xb852);

    // Ticks 17..31 capture steps 1..15 of Sweep 2; Tick 32 emits Sweep 2 (boundary codes 0 & 15 -> 0x370f).
    let (st31, _, _, _) =
        for (i, (st, _, _, _)): (u32, (AdcState4b, u4, bool, u16)) in u32:1..u32:16 {
            let (next_st, step_out, vld, packed) = st.step(true, u4[4]:[15, 0, 7, 3]);
            assert_eq(step_out, i as u4);
            assert_eq(vld, false);
            (next_st, step_out, vld, packed)
        }((st16, u4:0, false, u16:0));
    let (_, step32, vld2, packed2) = st31.step(true, u4[4]:[0, 0, 0, 0]);
    assert_eq(step32, u4:0);
    assert_eq(vld2, true);
    assert_eq(packed2, u16:0x370f);

    // Standby power-gating: en=false forces step_eff=4'hF -> all clkinv_12 outputs 0 V.
    let (_, step_off, vld_off, _) = init_st.step(false, u4[4]:[2, 5, 8, 11]);
    assert_eq(step_off, u4:15);
    assert_eq(vld_off, false);
}

#[test]
fn adc_state_8b_boundary_codes_test() {
    let init_st = AdcState8b::new();

    // Sweep 1: boundary codes [0, 1, 127, 128] across ticks 0..255 (`vld` stays false).
    let (st255, _, vld255, _) =
        for (i, (st, _, _, _)): (u32, (AdcState8b, u8, bool, u32)) in u32:0..u32:256 {
            let (next_st, step_out, vld, packed) = st.step(true, u8[4]:[0, 1, 127, 128]);
            assert_eq(step_out, i as u8);
            assert_eq(vld, false);
            (next_st, step_out, vld, packed)
        }((init_st, u8:0, false, u32:0));
    assert_eq(vld255, false);

    // Tick 256: evaluates step 255 of Sweep 1 (-> 0x80_7f_01_00) while driving step 0 of Sweep 2
    // [128, 254, 255, 0] with zero dead ticks.
    let (st256, step256, vld1, packed1) = st255.step(true, u8[4]:[128, 254, 255, 0]);
    assert_eq(step256, u8:0);
    assert_eq(vld1, true);
    assert_eq(packed1, u32:0x80_7f_01_00);

    // Ticks 257..511: capture steps 1..255 of Sweep 2; tick 512 commits Sweep 2 (-> 0x00_ff_fe_80)
    // while capturing step 0 of Sweep 3 [255, 0, 1, 254].
    let (st511, _, _, _) =
        for (i, (st, _, _, _)): (u32, (AdcState8b, u8, bool, u32)) in u32:1..u32:256 {
            let (next_st, step_out, vld, packed) = st.step(true, u8[4]:[128, 254, 255, 0]);
            assert_eq(step_out, i as u8);
            assert_eq(vld, false);
            (next_st, step_out, vld, packed)
        }((st256, u8:0, false, u32:0));
    let (st512, step512, vld2, packed2) = st511.step(true, u8[4]:[255, 0, 1, 254]);
    assert_eq(step512, u8:0);
    assert_eq(vld2, true);
    assert_eq(packed2, u32:0x00_ff_fe_80);

    // Sweep 3 verifies no stale values leak from previous sweeps (e.g. ch1 254 -> 0, ch2 255 -> 1).
    let (st767, _, _, _) =
        for (i, (st, _, _, _)): (u32, (AdcState8b, u8, bool, u32)) in u32:1..u32:256 {
            let (next_st, step_out, vld, packed) = st.step(true, u8[4]:[255, 0, 1, 254]);
            assert_eq(step_out, i as u8);
            assert_eq(vld, false);
            (next_st, step_out, vld, packed)
        }((st512, u8:0, false, u32:0));
    let (_, step768, vld3, packed3) = st767.step(true, u8[4]:[0, 0, 0, 0]);
    assert_eq(step768, u8:0);
    assert_eq(vld3, true);
    assert_eq(packed3, u32:0xfe_01_00_ff);
}

#[test]
fn adc_state_8b_never_trips_and_bounce_test() {
    // Inject raw comparator patterns via `step_with_cmp`:
    //   - ch0: never trips (`cmp == 1` on all 256 steps) -> latches exact 255 on tick 256.
    //   - ch1: crosses at step 42 (`cmp == 0`), then bounces `1 -> 0 -> 1 -> 0` -> preserves 42.
    //   - ch2: crosses at step 0 (`cmp == 0`), then bounces back to `1` -> preserves 0.
    //   - ch3: crosses at exact step 255 (`cmp == 1` for 0..254, `0` at 255) -> latches 255.
    let (st255, _, _, _) =
        for (i, (st, _, _, _)): (u32, (AdcState8b, u8, bool, u32)) in u32:0..u32:256 {
            let cmp0 = u4:1;  // never trips
            let cmp1 = if i < u32:42 {
                u4:1
            } else if i == u32:42 {
                u4:0
            } else {
                ((i & u32:1) as u4)  // post-crossing bounce 1 -> 0 -> 1 -> 0
            };
            let cmp2 = if i == u32:0 { u4:0 } else { u4:1 };  // immediate cross + bounce
            let cmp3 = if i < u32:255 { u4:1 } else { u4:0 };
            let cmp_vec = cmp0 | (cmp1 << u4:1) | (cmp2 << u4:2) | (cmp3 << u4:3);
            let (next_st, step_out, vld, packed) = st.step_with_cmp(true, cmp_vec);
            assert_eq(step_out, i as u8);
            assert_eq(vld, false);
            (next_st, step_out, vld, packed)
        }((AdcState8b::new(), u8:0, false, u32:0));

    let (_, step256, vld, packed) = st255.step_with_cmp(true, u4:0b1111);
    assert_eq(step256, u8:0);
    assert_eq(vld, true);
    assert_eq(packed, u32:0xff_00_2a_ff);
}

#[test]
fn adc_state_8b_standby_clamp_test() {
    // Advance mid-sweep (100 ticks) with [10, 20, 30, 40] so all 4 channels have already latched.
    let (st_mid, _, _, _) =
        for (i, (st, _, _, _)): (u32, (AdcState8b, u8, bool, u32)) in u32:0..u32:100 {
            let (next_st, step_out, vld, packed) = st.step(true, u8[4]:[10, 20, 30, 40]);
            assert_eq(step_out, i as u8);
            assert_eq(vld, false);
            (next_st, step_out, vld, packed)
        }((AdcState8b::new(), u8:0, false, u32:0));

    // Deasserting `en` clamps `step_eff = 255`, clears `vld`, and resets all internal state.
    let (st_rst, step_off, vld_off, packed_off) = st_mid.step(false, u8[4]:[10, 20, 30, 40]);
    assert_eq(step_off, u8:255);
    assert_eq(vld_off, false);
    assert_eq(packed_off, u32:0);
    assert_eq(st_rst, AdcState8b::new());

    // Re-enabling starts a fresh 256-step sweep with zero stale `cmp_q` or `vals` corruption.
    let (st255, _, _, _) =
        for (i, (st, _, _, _)): (u32, (AdcState8b, u8, bool, u32)) in u32:0..u32:256 {
            let (next_st, step_out, vld, packed) = st.step(true, u8[4]:[200, 150, 100, 50]);
            assert_eq(step_out, i as u8);
            assert_eq(vld, false);
            (next_st, step_out, vld, packed)
        }((st_rst, u8:0, false, u32:0));
    let (_, step256, vld, packed) = st255.step(true, u8[4]:[0, 0, 0, 0]);
    assert_eq(step256, u8:0);
    assert_eq(vld, true);
    assert_eq(packed, u32:0x32_64_96_c8);
}

#[test]
proc AdcRamp8bProcTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    adc_in_s: chan<u8[4]> out,
    params_8b_r: chan<u32> in,
}

impl AdcRamp8bProcTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (adc_in_s, adc_in_r) = chan<u8[4]>("adc_in");
        let (params_8b_s, params_8b_r) = chan<u32>("params_8b");
        AdcRamp8b::new(en_r, adc_in_r, params_8b_s).spawn();
        Self { terminator, en_s, adc_in_s, params_8b_r }
    }

    fn next(self) {
        // Sweep 1: ticks 0..255 with [0, 1, 128, 255]; registered output remains 0x0000_0000.
        let tok = for (_, tok): (u32, token) in u32:0..u32:256 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u8[4]:[0, 1, 128, 255]);
            let (tok, got) = recv(tok, self.params_8b_r);
            assert_eq(got, u32:0);
            tok
        }(join());

        // Tick 256: commits Sweep 1 (0xff_80_01_00) into `params` at posedge while capturing
        // step 0 of Sweep 2 [254, 127, 42, 0]; pre-posedge output is still 0.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u8[4]:[254, 127, 42, 0]);
        let (tok, got256) = recv(tok, self.params_8b_r);
        assert_eq(got256, u32:0);

        // Ticks 257..511: observe Sweep 1 (0xff_80_01_00) while sweeping steps 1..255 of Sweep 2.
        let tok = for (_, tok): (u32, token) in u32:1..u32:256 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u8[4]:[254, 127, 42, 0]);
            let (tok, got) = recv(tok, self.params_8b_r);
            assert_eq(got, u32:0xff_80_01_00);
            tok
        }(tok);

        // Tick 512: commits Sweep 2 (0x00_2a_7f_fe) while capturing step 0 of Sweep 3.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u8[4]:[0x11, 0x22, 0x33, 0x44]);
        let (tok, got512) = recv(tok, self.params_8b_r);
        assert_eq(got512, u32:0xff_80_01_00);

        // Tick 513: Sweep 2 visible on registered `params_8b_s`.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u8[4]:[0x11, 0x22, 0x33, 0x44]);
        let (tok, got513) = recv(tok, self.params_8b_r);
        assert_eq(got513, u32:0x00_2a_7f_fe);

        // Standby `!en`: clears state & latched `params` to 0 on posedge (visible on next tick).
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.adc_in_s, u8[4]:[0xff, 0xff, 0xff, 0xff]);
        let (tok, got_before_clr) = recv(tok, self.params_8b_r);
        assert_eq(got_before_clr, u32:0x00_2a_7f_fe);

        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.adc_in_s, u8[4]:[0xff, 0xff, 0xff, 0xff]);
        let (tok, got_cleared) = recv(tok, self.params_8b_r);
        assert_eq(got_cleared, u32:0);

        // Re-enable: acquires [0x12, 0x34, 0x56, 0x78] cleanly after 257 ticks.
        let tok = for (_, tok): (u32, token) in u32:0..u32:257 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u8[4]:[0x12, 0x34, 0x56, 0x78]);
            let (tok, got) = recv(tok, self.params_8b_r);
            assert_eq(got, u32:0);
            tok
        }(tok);
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u8[4]:[0x12, 0x34, 0x56, 0x78]);
        let (tok, got_reacq) = recv(tok, self.params_8b_r);
        assert_eq(got_reacq, u32:0x78_56_34_12);

        send(tok, self.terminator, true);
    }
}

#[test]
proc AdcRamp4bProcTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    tick_r: chan<Adc4bTick> in,
}

impl AdcRamp4bProcTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (tick_s, tick_r) = chan<Adc4bTick>("tick");
        AdcRamp4b<false>::new(en_r, adc_in_r, tick_s).spawn();
        Self { terminator, en_s, adc_in_s, tick_r }
    }

    fn next(self) {
        // Ticks 0..15: sweep [5, 1, 3, 2], registered params holds DEFAULT_PARAMS_4B, sample_tick every 4 ticks.
        let tok = for (i, tok): (u32, token) in u32:0..u32:16 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let (tok, got) = recv(tok, self.tick_r);
            assert_eq(got.en, true);
            assert_eq(got.params, DEFAULT_PARAMS_4B);
            assert_eq(got.sample_tick, (i % u32:4) == u32:3);
            tok
        }(join());

        // Tick 16: commits Sweep 1 (0x2315) at posedge while pre-posedge output is still DEFAULT_PARAMS_4B.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 9]);
        let (tok, got16) = recv(tok, self.tick_r);
        assert_eq(got16.params, DEFAULT_PARAMS_4B);
        assert_eq(got16.sample_tick, false);

        // Tick 17..19: observe settled 0x2315 (including sample_tick at tick 19).
        let tok = for (i, tok): (u32, token) in u32:1..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u4[4]:[15, 0, 12, 9]);
            let (tok, got) = recv(tok, self.tick_r);
            assert_eq(got.params, u16:0x2315);
            assert_eq(got.sample_tick, i == u32:3);
            tok
        }(tok);

        // Standby en=false forwards en=false cleanly without corrupting registered params.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[0, 0, 0, 0]);
        let (tok, got_off) = recv(tok, self.tick_r);
        assert_eq(got_off.en, false);
        assert_eq(got_off.params, u16:0x2315);

        send(tok, self.terminator, true);
    }
}

#[test]
proc AdcRamp4bHystProcTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    tick_r: chan<Adc4bTick> in,
}

impl AdcRamp4bHystProcTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (tick_s, tick_r) = chan<Adc4bTick>("tick");
        AdcRamp4b<true>::new(en_r, adc_in_r, tick_s).spawn();
        Self { terminator, en_s, adc_in_s, tick_r }
    }

    fn next(self) {
        // Sweep 1 (ticks 0..15): cold-start [0, 1, 14, 15] commits at tick 16 (observed tick 17+).
        // Sweep 2 (ticks 16..31): [1, 0, 15, 14] -> rails 0/15 snap immediately, 0/15 hold -> 0xff00.
        // Sweep 3 (ticks 32..47): [0, 1, 14, 15] -> dither suppressed -> stays 0xff00.
        // Sweep 4 (ticks 48..63): [1, 1, 14, 14] -> ch1/ch2 2nd consecutive -> 0xfe10.
        // Sweep 5 (ticks 64..79): [1, 1, 14, 14] -> ch0/ch3 2nd consecutive -> 0xee11.
        let sweeps = u4[4][5]:[
            u4[4]:[0, 1, 14, 15],
            u4[4]:[1, 0, 15, 14],
            u4[4]:[0, 1, 14, 15],
            u4[4]:[1, 1, 14, 14],
            u4[4]:[1, 1, 14, 14],
        ];
        let exp = u16[5]:[u16:0xfe10, u16:0xff00, u16:0xff00, u16:0xfe10, u16:0xee11];
        let tok = for (tick, tok): (u32, token) in u32:0..u32:82 {
            let sw = tick >> u32:4;
            let cv = if sw < u32:5 { sweeps[sw] } else { sweeps[4] };
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, cv);
            let (tok, got) = recv(tok, self.tick_r);
            assert_eq(got.sample_tick, (tick % u32:4) == u32:3);
            if tick <= u32:16 {
                assert_eq(got.params, DEFAULT_PARAMS_4B);
            } else if tick == u32:17 || tick == u32:33 || tick == u32:49 || tick == u32:65 ||
                      tick == u32:81 {
                let idx = (tick - u32:17) >> u32:4;
                assert_eq(got.params, exp[idx]);
            } else {
                ()
            };
            tok
        }(join());
        send(tok, self.terminator, true);
    }
}

#[test]
fn hysteresis_update_4b_test() {
    // Cold start (`!settled`): accepts every boundary & adjacent code immediately.
    assert_eq(AdcState4bHyst::hysteresis_update(u4:2, u4:1, false, false, false), (u4:1, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(u4:10, u4:0, false, false, false), (u4:0, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(u4:0, u4:1, false, false, false), (u4:1, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(u4:15, u4:14, false, false, false), (u4:14, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(u4:14, u4:15, false, false, false), (u4:15, false, false));

    // Alternating 1-LSB dither at mid-scale (`7 <-> 8`): zero output transitions.
    let (c, pv, pu) = AdcState4bHyst::hysteresis_update(u4:7, u4:8, true, false, false);
    assert_eq((c, pv, pu), (u4:7, true, true));
    let (c, pv, pu) = AdcState4bHyst::hysteresis_update(c, u4:7, true, pv, pu);
    assert_eq((c, pv, pu), (u4:7, false, false));
    // Direction reversal (`7 -> 8 -> 6 -> 8`): re-arms without committing.
    let (c, pv, pu) = AdcState4bHyst::hysteresis_update(u4:7, u4:8, true, false, false);
    let (c, pv, pu) = AdcState4bHyst::hysteresis_update(c, u4:6, true, pv, pu);
    assert_eq((c, pv, pu), (u4:7, true, false));
    let (c, pv, pu) = AdcState4bHyst::hysteresis_update(c, u4:8, true, pv, pu);
    assert_eq((c, pv, pu), (u4:7, true, true));
    // Second consecutive sweep in the same direction (`8, 8`) commits `8`.
    let (c, pv, pu) = AdcState4bHyst::hysteresis_update(c, u4:8, true, pv, pu);
    assert_eq((c, pv, pu), (u4:8, false, false));

    // Rail boundary codes `0`, `1`, `14`, `15`:
    //   - `1 -> 0` and `14 -> 15` commit immediately on 1st sweep.
    //   - `0 -> 1` and `15 -> 14` hold on 1st sweep (suppressing rail dither) and commit on 2nd.
    assert_eq(AdcState4bHyst::hysteresis_update(u4:1, u4:0, true, false, false), (u4:0, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(u4:14, u4:15, true, false, false), (u4:15, false, false));
    let (c0, pv0, pu0) = AdcState4bHyst::hysteresis_update(u4:0, u4:1, true, false, false);
    assert_eq((c0, pv0, pu0), (u4:0, true, true));
    assert_eq(AdcState4bHyst::hysteresis_update(c0, u4:0, true, pv0, pu0), (u4:0, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(c0, u4:1, true, pv0, pu0), (u4:1, false, false));

    let (c15, pv15, pu15) = AdcState4bHyst::hysteresis_update(u4:15, u4:14, true, false, false);
    assert_eq((c15, pv15, pu15), (u4:15, true, false));
    assert_eq(AdcState4bHyst::hysteresis_update(c15, u4:15, true, pv15, pu15), (u4:15, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(c15, u4:14, true, pv15, pu15), (u4:14, false, false));

    // Large steps (`>= 2 LSB`) commit immediately with zero extra latency.
    assert_eq(AdcState4bHyst::hysteresis_update(u4:0, u4:2, true, false, false), (u4:2, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(u4:15, u4:13, true, false, false), (u4:13, false, false));
    assert_eq(AdcState4bHyst::hysteresis_update(u4:7, u4:9, true, true, false), (u4:9, false, false));
}

#[test]
fn hysteresis_update_8b_test() {
    // Cold start (`!settled`): commits `0 -> 1` and `255 -> 254` immediately.
    assert_eq(AdcState8b::hysteresis_update(u8:0, u8:1, false, false, false), (u8:1, false, false));
    assert_eq(AdcState8b::hysteresis_update(u8:255, u8:254, false, false, false), (u8:254, false, false));

    // Mid-scale `127 <-> 128` dither suppression + 2-sweep tracking (`127 -> 128`, `128 -> 127`, `128 -> 129`).
    let (c, pv, pu) = AdcState8b::hysteresis_update(u8:127, u8:128, true, false, false);
    assert_eq((c, pv, pu), (u8:127, true, true));
    assert_eq(AdcState8b::hysteresis_update(c, u8:127, true, pv, pu), (u8:127, false, false));
    assert_eq(AdcState8b::hysteresis_update(c, u8:128, true, pv, pu), (u8:128, false, false));

    let (c, pv, pu) = AdcState8b::hysteresis_update(u8:128, u8:127, true, false, false);
    assert_eq((c, pv, pu), (u8:128, true, false));
    assert_eq(AdcState8b::hysteresis_update(c, u8:127, true, pv, pu), (u8:127, false, false));

    let (c, pv, pu) = AdcState8b::hysteresis_update(u8:128, u8:129, true, false, false);
    assert_eq((c, pv, pu), (u8:128, true, true));
    assert_eq(AdcState8b::hysteresis_update(c, u8:129, true, pv, pu), (u8:129, false, false));

    // Rail boundary codes `0`, `1`, `254`, `255`:
    assert_eq(AdcState8b::hysteresis_update(u8:1, u8:0, true, false, false), (u8:0, false, false));
    assert_eq(AdcState8b::hysteresis_update(u8:254, u8:255, true, false, false), (u8:255, false, false));
    let (c0, pv0, pu0) = AdcState8b::hysteresis_update(u8:0, u8:1, true, false, false);
    assert_eq((c0, pv0, pu0), (u8:0, true, true));
    assert_eq(AdcState8b::hysteresis_update(c0, u8:1, true, pv0, pu0), (u8:1, false, false));
    let (c255, pv255, pu255) = AdcState8b::hysteresis_update(u8:255, u8:254, true, false, false);
    assert_eq((c255, pv255, pu255), (u8:255, true, false));
    assert_eq(AdcState8b::hysteresis_update(c255, u8:254, true, pv255, pu255), (u8:254, false, false));

    // Large steps (`>= 2 LSB`) commit immediately.
    assert_eq(AdcState8b::hysteresis_update(u8:0, u8:2, true, false, false), (u8:2, false, false));
    assert_eq(AdcState8b::hysteresis_update(u8:255, u8:253, true, false, false), (u8:253, false, false));
}

// Helper for multi-sweep tests: drives ticks `1..2^BITS` of an already-started sweep `cur` and
// tick `0` of `next_in`, returning the post-commit state and packed output.
fn run_sweep_after_step0<BITS: u32, HYSTERESIS: bool>(
    st_after_step0: AdcState<BITS, HYSTERESIS>,
    cur: uN[BITS][4],
    next_in: uN[BITS][4],
) -> (AdcState<BITS, HYSTERESIS>, uN[BITS * u32:4]) {
    let n_steps = u32:1 << BITS;
    let st_end = for (i, st): (u32, AdcState<BITS, HYSTERESIS>) in u32:1..n_steps {
        let (next_st, _, vld, _) = st.step(true, cur);
        assert_eq(vld, false);
        next_st
    }(st_after_step0);
    let (st_next, _, vld, packed) = st_end.step(true, next_in);
    assert_eq(vld, true);
    (st_next, packed)
}

#[test]
fn adc_state_4b_hysteresis_dither_and_boundaries_test() {
    // Capture step 0 of Sweep 1 [0, 1, 14, 15].
    let (st0, _, vld0, _) = AdcState4bHyst::new().step(true, u4[4]:[0, 1, 14, 15]);
    assert_eq(vld0, false);

    // Sweep 1 (cold start): commits boundary codes [0, 1, 14, 15] immediately.
    let (st1, p1) = run_sweep_after_step0(st0, u4[4]:[0, 1, 14, 15], u4[4]:[1, 0, 15, 14]);
    assert_eq(p1, u16:0xfe10);

    // Sweep 2 (rail dither): ch0 holds 0, ch1 snaps to rail 0, ch2 snaps to rail 15, ch3 holds 15.
    let (st2, p2) = run_sweep_after_step0(st1, u4[4]:[1, 0, 15, 14], u4[4]:[0, 1, 14, 15]);
    assert_eq(p2, u16:0xff00);

    // Sweep 3 (opposite rail dither): all 4 channels stay rock solid at [0, 0, 15, 15].
    let (st3, p3) = run_sweep_after_step0(st2, u4[4]:[0, 1, 14, 15], u4[4]:[1, 1, 14, 14]);
    assert_eq(p3, u16:0xff00);

    // Sweep 4 (1st steady 1-LSB move for ch0/ch3, 2nd consecutive for ch1/ch2):
    // ch0 arms +1 (holds 0), ch1 commits 1, ch2 commits 14, ch3 arms -1 (holds 15).
    let (st4, p4) = run_sweep_after_step0(st3, u4[4]:[1, 1, 14, 14], u4[4]:[1, 1, 14, 14]);
    assert_eq(p4, u16:0xfe10);

    // Sweep 5 (2nd consecutive 1-LSB move for ch0/ch3): ch0 commits 1, ch3 commits 14.
    let (st5, p5) = run_sweep_after_step0(st4, u4[4]:[1, 1, 14, 14], u4[4]:[7, 8, 5, 10]);
    assert_eq(p5, u16:0xee11);

    // Sweep 6 (large step >= 2 LSB): all 4 commit immediately in 1 sweep -> [7, 8, 5, 10].
    let (st6, p6) = run_sweep_after_step0(st5, u4[4]:[7, 8, 5, 10], u4[4]:[8, 7, 6, 15]);
    assert_eq(p6, u16:0xa587);

    // Sweep 7 & 8 (mid-scale dither ch0/ch1, +/-1 reversal ch2 6->4, rail jump ch3 10->15):
    let (st7, p7) = run_sweep_after_step0(st6, u4[4]:[8, 7, 6, 15], u4[4]:[7, 8, 4, 15]);
    assert_eq(p7, u16:0xf587);
    let (_, p8) = run_sweep_after_step0(st7, u4[4]:[7, 8, 4, 15], u4[4]:[0, 0, 0, 0]);
    assert_eq(p8, u16:0xf587);
}

#[test]
fn adc_state_8b_raw_step_test() {
    // `HYSTERESIS = false` commits 1-LSB steps immediately on Sweep 2 (zero deadband).
    let (st0, _, _, _) = AdcState8bRaw::new().step(true, u8[4]:[0, 127, 128, 255]);
    let (st1, p1) = run_sweep_after_step0(st0, u8[4]:[0, 127, 128, 255], u8[4]:[1, 128, 127, 254]);
    assert_eq(p1, u32:0xff_80_7f_00);
    let (_, p2) = run_sweep_after_step0(st1, u8[4]:[1, 128, 127, 254], u8[4]:[0, 0, 0, 0]);
    assert_eq(p2, u32:0xfe_7f_80_01);
}

#[test]
fn adc_state_8b_hysteresis_dither_and_boundaries_test() {
    // Capture step 0 of Sweep 1 [0, 1, 127, 255].
    let (st0, _, vld0, _) = AdcState8b::new().step(true, u8[4]:[0, 1, 127, 255]);
    assert_eq(vld0, false);

    // Sweep 1 (cold start): commits [0, 1, 127, 255] immediately.
    let (st1, p1) = run_sweep_after_step0(st0, u8[4]:[0, 1, 127, 255], u8[4]:[1, 0, 128, 254]);
    assert_eq(p1, u32:0xff_7f_01_00);

    // Sweep 2 (dither 1): ch0 holds 0, ch1 snaps to rail 0, ch2 holds 127, ch3 holds 255.
    let (st2, p2) = run_sweep_after_step0(st1, u8[4]:[1, 0, 128, 254], u8[4]:[0, 1, 127, 255]);
    assert_eq(p2, u32:0xff_7f_00_00);

    // Sweep 3 (dither 2): all 4 channels stay pinned at [0, 0, 127, 255].
    let (st3, p3) = run_sweep_after_step0(st2, u8[4]:[0, 1, 127, 255], u8[4]:[1, 1, 128, 254]);
    assert_eq(p3, u32:0xff_7f_00_00);

    // Sweep 4 (1st steady 1-LSB move for ch0/ch2/ch3, 2nd consecutive for ch1 -> ch1 commits 1).
    let (st4, p4) = run_sweep_after_step0(st3, u8[4]:[1, 1, 128, 254], u8[4]:[1, 1, 128, 254]);
    assert_eq(p4, u32:0xff_7f_01_00);

    // Sweep 5 (2nd consecutive 1-LSB move): ch0 commits 1, ch2 commits 128, ch3 commits 254.
    let (st5, p5) = run_sweep_after_step0(st4, u8[4]:[1, 1, 128, 254], u8[4]:[0, 0, 127, 255]);
    assert_eq(p5, u32:0xfe_80_01_01);

    // Sweep 6 (rail escape): ch0/ch1 snap to 0, ch3 snaps to 255 immediately; ch2 holds 128 (1st -1).
    let (st6, p6) = run_sweep_after_step0(st5, u8[4]:[0, 0, 127, 255], u8[4]:[0, 0, 127, 255]);
    assert_eq(p6, u32:0xff_80_00_00);

    // Standby `!en`: clears all hysteresis & sweep state cleanly so re-enable acquires [1, 128, 254, 0] in 1 sweep.
    let (st_rst, step_off, vld_off, packed_off) = st6.step(false, u8[4]:[0xff, 0xff, 0xff, 0xff]);
    assert_eq(step_off, u8:255);
    assert_eq(vld_off, false);
    assert_eq(packed_off, u32:0);
    assert_eq(st_rst, AdcState8b::new());

    let (st_r0, _, _, _) = st_rst.step(true, u8[4]:[1, 128, 254, 0]);
    let (_, p_reacq) = run_sweep_after_step0(st_r0, u8[4]:[1, 128, 254, 0], u8[4]:[0, 0, 0, 0]);
    assert_eq(p_reacq, u32:0x00_fe_80_01);
}

#[test]
proc AdcRamp8bHysteresisProcTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    adc_in_s: chan<u8[4]> out,
    params_8b_r: chan<u32> in,
}

impl AdcRamp8bHysteresisProcTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (adc_in_s, adc_in_r) = chan<u8[4]>("adc_in");
        let (params_8b_s, params_8b_r) = chan<u32>("params_8b");
        AdcRamp8b::new(en_r, adc_in_r, params_8b_s).spawn();
        Self { terminator, en_s, adc_in_s, params_8b_r }
    }

    fn next(self) {
        // Sweep 1 (ticks 0..255): cold start [0, 127, 128, 255].
        let tok = for (_, tok): (u32, token) in u32:0..u32:256 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u8[4]:[0, 127, 128, 255]);
            let (tok, got) = recv(tok, self.params_8b_r);
            assert_eq(got, u32:0);
            tok
        }(join());

        // Tick 256 commits Sweep 1 (0xff_80_7f_00) while capturing step 0 of Sweep 2 [1, 128, 127, 254].
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u8[4]:[1, 128, 127, 254]);
        let (tok, _) = recv(tok, self.params_8b_r);

        // Sweep 2 (1-LSB step on all 4 channels): held off on first occurrence!
        let tok = for (_, tok): (u32, token) in u32:1..u32:256 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u8[4]:[1, 128, 127, 254]);
            let (tok, got) = recv(tok, self.params_8b_r);
            assert_eq(got, u32:0xff_80_7f_00);
            tok
        }(tok);

        // Tick 512 evaluates Sweep 2 (arms pending, holds 0xff_80_7f_00) while capturing step 0 of Sweep 3 [1, 128, 127, 254].
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u8[4]:[1, 128, 127, 254]);
        let (tok, got512) = recv(tok, self.params_8b_r);
        assert_eq(got512, u32:0xff_80_7f_00);

        // Ticks 513..767: output MUST STILL BE 0xff_80_7f_00 (1-LSB glitch suppressed)!
        let tok = for (_, tok): (u32, token) in u32:1..u32:256 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.adc_in_s, u8[4]:[1, 128, 127, 254]);
            let (tok, got) = recv(tok, self.params_8b_r);
            assert_eq(got, u32:0xff_80_7f_00);
            tok
        }(tok);

        // Tick 768 evaluates Sweep 3 (2nd consecutive 1-LSB sweep -> commits 0xfe_7f_80_01).
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u8[4]:[1, 128, 127, 254]);
        let (tok, got768) = recv(tok, self.params_8b_r);
        assert_eq(got768, u32:0xff_80_7f_00);

        // Tick 769 observes committed 0xfe_7f_80_01 on registered `params_8b_s`.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.adc_in_s, u8[4]:[1, 128, 127, 254]);
        let (tok, got769) = recv(tok, self.params_8b_r);
        assert_eq(got769, u32:0xfe_7f_80_01);

        send(tok, self.terminator, true);
    }
}
