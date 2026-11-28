// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// 4-channel x 4-bit In-Place Crossing-Latch Ramp ADC Controller (24 FFs total).
// Uses XLS Verilog FFI (#[extern_verilog]) to instantiate 4x sc_adc_ramp_1ch_4b
// directly while supplying a cycle-accurate DSLX comparator model for JIT/interpreter tests.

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
    done: u4,
    vals: u4[4],
}

impl AdcState {
    pub fn new() -> Self {
        Self { count: u4:0, done: u4:0, vals: u4[4]:[0xa, 0x2, 0xa, 0x0] }
    }

    // One ramp tick across all 4 channels.
    // When `en` is false (reset or deselected `!ena`), `step_eff` clamps to 4'hF so the
    // `clkinv_12` drivers hold all passive R-2R ladder inputs at 0 V (~0 nA standby).
    pub fn step(self, en: bool, adc_in: u4[4]) -> (Self, u4, bool, u16) {
        let step_eff = if en { self.count } else { u4:15 };
        let is_zero = self.count == u4:0;
        let is_last = self.count == u4:15;
        let (next_done, next_vals) = for (i, (done, vals)): (u32, (u4, u4[4])) in u32:0..u32:4 {
            let cmp_hi = adc_ramp_1ch(step_eff, adc_in[i]) == u1:1;
            let d_prev = !is_zero && (self.done[i+:u1] == u1:1);
            let trigger = !d_prev && (!cmp_hi || is_last);
            let next_v = if trigger { self.count } else { vals[i] };
            let done_bit = ((d_prev || trigger) as u4) << (i as u4);
            (done | done_bit, update(vals, i, next_v))
        }((u4:0, self.vals));
        let params: u16 = next_vals[3] ++ next_vals[2] ++ next_vals[1] ++ next_vals[0];
        let next_state = Self { count: self.count + u4:1, done: next_done, vals: next_vals };
        (next_state, step_eff, is_last, params)
    }
}

#[test]
fn adc_state_step_test() {
    let init_st = AdcState::new();

    // Sweep 1: virtual analog codes [2, 5, 8, 11] -> 0xb852
    let (st1, _, vld1, packed1) =
        for (i, (st, _, _, _)): (u32, (AdcState, u4, bool, u16)) in u32:0..u32:16 {
            let (next_st, step_out, vld, packed) = st.step(true, u4[4]:[2, 5, 8, 11]);
            assert_eq(step_out, i as u4);
            (next_st, step_out, vld, packed)
        }((init_st, u4:0, false, u16:0));
    assert_eq(vld1, true);
    assert_eq(packed1, u16:0xb852);

    // Sweep 2 (verifies wraparound reset + boundary codes 0 & 15): [15, 0, 7, 3] -> 0x370f
    let (_, _, vld2, packed2) =
        for (i, (st, _, _, _)): (u32, (AdcState, u4, bool, u16)) in u32:0..u32:16 {
            let (next_st, step_out, vld, packed) = st.step(true, u4[4]:[15, 0, 7, 3]);
            assert_eq(step_out, i as u4);
            (next_st, step_out, vld, packed)
        }((st1, u4:0, false, u16:0));
    assert_eq(vld2, true);
    assert_eq(packed2, u16:0x370f);

    // Standby power-gating: en=false forces step_eff=4'hF -> all clkinv_12 outputs 0 V.
    let (_, step_off, _, _) = init_st.step(false, u4[4]:[2, 5, 8, 11]);
    assert_eq(step_off, u4:15);
}
