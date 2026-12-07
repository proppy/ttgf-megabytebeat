// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// 4-channel x 4-bit In-Place Crossing-Latch Ramp ADC Controller (29 FFs total).
// Uses XLS Verilog FFI (#[extern_verilog]) to instantiate 4x sc_adc_ramp_1ch_4b
// directly while supplying a cycle-accurate DSLX comparator model for JIT/interpreter tests.
//
// Each channel's combinational comparator (`sc_adc_ramp_1ch_4b.cmp`) feeds a single
// flip-flop (`AdcState.cmp_q[i]`) and settles for a full core tick (31.25 us) before
// fanning out to `done[i]` and `vals[i][3:0]`, preventing split-fanout metastability
// when an analog input hovers near the comparator switching threshold V_M.

// Analog 4-bit resistive-summing ramp comparator channel (`sc_adc_ramp_1ch_4b`).
// In DSLX interpreter/JIT, `adc_in` is the quantized virtual input code (0..15) and
// returns 1 while `step < adc_in`. In emitted Verilog, `adc_in[0]` wires directly to the
// 1-bit analog pad `ua[ch]` (unused upper bits are tied low and optimized away by synthesis).
#[extern_verilog(
    "sc_adc_ramp_1ch_4b {fn} (.step({step}), .adc_in({adc_in}[0]), .cmp({return}))"
)]
pub fn adc_ramp_1ch(step: u4, adc_in: u4) -> u1 {
    (step < adc_in) as u1
}

pub struct AdcState {
    count: u4,
    // 1-tick registered comparator snapshot from `eval_step = count - 1` (single capture FF/ch).
    cmp_q: u4,
    // Cleared on reset so tick 0 (before `cmp_q` captures step 0) suppresses `adc_vld`.
    primed: bool,
    done: u4,
    vals: u4[4],
}

impl AdcState {
    pub fn new() -> Self {
        Self {
            count: u4:0,
            cmp_q: u4:0,
            primed: false,
            done: u4:0,
            vals: u4[4]:[0xa, 0x2, 0xa, 0x0],
        }
    }

    // One ramp tick across all 4 channels (1-tick comparator pipeline):
    //   - Drives `step_eff = count` onto `sc_adc_ramp_1ch_4b` and captures raw `cmp` into
    //     single-sink `cmp_q` (or clamps `step_eff = 4'hF` when `!en` for ~0 nA standby).
    //   - Evaluates the previous tick's settled `cmp_q` at `eval_step = count - 1` and emits
    //     `adc_vld = true` on `eval_step == 15` (tick 16, 32, 48, ...; zero throughput loss).
    pub fn step(self, en: bool, adc_in: u4[4]) -> (Self, u4, bool, u16) {
        let step_eff = if en { self.count } else { u4:15 };
        let next_cmp_q = for (i, acc): (u32, u4) in u32:0..u32:4 {
            let bit = (adc_ramp_1ch(step_eff, adc_in[i]) as u4) << (i as u4);
            acc | bit
        }(u4:0);

        let eval_step = self.count - u4:1;
        let is_zero = eval_step == u4:0;
        let is_last = self.primed && (eval_step == u4:15);
        let (next_done, next_vals) = if self.primed {
            for (i, (done, vals)): (u32, (u4, u4[4])) in u32:0..u32:4 {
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
        let params: u16 = next_vals[3] ++ next_vals[2] ++ next_vals[1] ++ next_vals[0];
        let next_state = Self {
            count: self.count + u4:1,
            cmp_q: next_cmp_q,
            primed: true,
            done: next_done,
            vals: next_vals,
        };
        (next_state, step_eff, is_last, params)
    }
}

#[test]
fn adc_state_step_test() {
    let init_st = AdcState::new();

    // Ticks 0..15 drive step 0..15 for Sweep 1 [2, 5, 8, 11]; `primed` suppresses tick 0.
    let (st15, _, vld15, _) =
        for (i, (st, _, _, _)): (u32, (AdcState, u4, bool, u16)) in u32:0..u32:16 {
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
        for (i, (st, _, _, _)): (u32, (AdcState, u4, bool, u16)) in u32:1..u32:16 {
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
