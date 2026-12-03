// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// 32.768 kHz Bresenham BPM / Tap-Tempo Sync.
// Measures clock ticks between rising edges of synchronized `bpm_in`
// (clamped >= 1024 ticks) and emits 1024 `sample_tick` pulses per measured period.

pub struct BpmState {
    prev_bpm: bool,
    tick_cnt: u16,
    period_m: u16,
    acc: u16,
}

impl BpmState {
    pub fn new() -> Self {
        Self { prev_bpm: false, tick_cnt: u16:0, period_m: u16:4096, acc: u16:0 }
    }

    pub fn step(self, bpm_in: bool) -> (Self, bool) {
        let rising = bpm_in && !self.prev_bpm;
        let measured =
            if rising && (self.tick_cnt >= u16:1024) { self.tick_cnt } else { self.period_m };
        let next_tick_cnt = if rising {
            u16:1
        } else if self.tick_cnt == u16:65535 {
            u16:65535
        } else {
            self.tick_cnt + u16:1
        };
        let next_acc = (self.acc as u17) + u17:1024;
        let sample_tick = next_acc >= (measured as u17);
        let acc = (if sample_tick { next_acc - (measured as u17) } else { next_acc }) as u16;
        (Self { prev_bpm: bpm_in, tick_cnt: next_tick_cnt, period_m: measured, acc }, sample_tick)
    }
}

#[test]
fn bpm_state_step_test() {
    // Default 4096-clock period (120 BPM @ 32.768 kHz) emits 1024 sample ticks over 4096 clocks.
    let (st, ticks) = for (_, (st, cnt)): (u32, (BpmState, u32)) in u32:0..u32:4096 {
        let (next_st, tick) = st.step(false);
        (next_st, cnt + (tick as u32))
    }((BpmState::new(), u32:0));
    assert_eq(ticks, u32:1024);

    // Re-lock to 2048-clock period (240 BPM @ 32.768 kHz) via two rising edges 2048 clocks apart.
    let st = for (cyc, st): (u32, BpmState) in u32:0..u32:2049 {
        let bpm_hi = (cyc == u32:0) || (cyc == u32:2048);
        let (next_st, _) = st.step(bpm_hi);
        next_st
    }(st);
    assert_eq(st.period_m, u16:2048);

    // Sub-minimum glitch edge (2 ticks < 1024) must not overwrite period_m.
    let (st, _) = st.step(false);
    let (st, _) = st.step(true);
    assert_eq(st.period_m, u16:2048);

    let (_, relock_ticks) = for (_, (st, cnt)): (u32, (BpmState, u32)) in u32:0..u32:2048 {
        let (next_st, tick) = st.step(false);
        (next_st, cnt + (tick as u32))
    }((st, u32:0));
    assert_eq(relock_ticks, u32:1024);
}
