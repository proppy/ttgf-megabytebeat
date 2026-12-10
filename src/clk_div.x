// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Cascaded dual-rate clock-tick divider (`SUB_DIV` for 8-bit ramp ADC, `SUB_DIV * MAIN_DIV`
// for core audio synthesis).
// Used in ISHI-KAI (`ishikai/megabytebeat_macro.sv`) to drive two half-phase staggered ICG cells:
//   - `tick_adc_s`: 8.000 MHz / 25  = 320.000 kHz (`gclk_adc`, 0.800 ms / 1.250 kHz 8-bit ramp)
//   - `tick_en_s`:  8.000 MHz / 250 =  32.000 kHz (`gclk`, /4 = 8000.000 Hz exact audio)
// Because `250 = 10 * 25` is an exact integer multiple, firing `tick_en_s` at `sub_mid = SUB_DIV/2`
// (`sub_cnt == 12`, `main_cnt == 9`) locks `gclk` permanently 13 master cycles (1.625 us) after
// `gclk_adc` and 12 master cycles (1.500 us) before the next `gclk_adc`. This eliminates zero-hold
// crossings between the two unbalanced ICG clock trees and halves peak simultaneous clock-tree di/dt.
// When `en` is low, both counters reset synchronously to 0 and both ticks stay 0 (zero dynamic toggling).

#![feature(explicit_state_access)]

import std;

pub proc ClkDivDual<
    SUB_DIV: u32,
    MAIN_DIV: u32,
    W_SUB: u32 = {std::clog2(SUB_DIV)},
    W_MAIN: u32 = {std::clog2(MAIN_DIV)},
> {
    en_r: chan<bool> in,
    tick_en_s: chan<bool> out,
    tick_adc_s: chan<bool> out,
    sub_cnt: uN[W_SUB],
    main_cnt: uN[W_MAIN],
}

impl ClkDivDual {
    pub fn new(
        en_r: chan<bool> in,
        tick_en_s: chan<bool> out,
        tick_adc_s: chan<bool> out,
    ) -> Self {
        Self {
            en_r,
            tick_en_s,
            tick_adc_s,
            sub_cnt: uN[W_SUB]:0,
            main_cnt: uN[W_MAIN]:0,
        }
    }

    fn next(self) {
        let sub_cnt = read(self.sub_cnt);
        let main_cnt = read(self.main_cnt);
        let (tok, en) = recv(join(), self.en_r);
        let sub_last = sub_cnt == ((SUB_DIV - u32:1) as uN[W_SUB]);
        let sub_mid = sub_cnt == ((SUB_DIV / u32:2) as uN[W_SUB]);
        let main_last = main_cnt == ((MAIN_DIV - u32:1) as uN[W_MAIN]);
        let tick_adc = en && sub_last;
        let tick_en = en && sub_mid && main_last;
        let next_sub = if !en || sub_last { uN[W_SUB]:0 } else { sub_cnt + uN[W_SUB]:1 };
        let next_main = if !en {
            uN[W_MAIN]:0
        } else if sub_last {
            if main_last { uN[W_MAIN]:0 } else { main_cnt + uN[W_MAIN]:1 }
        } else {
            main_cnt
        };
        send(tok, self.tick_en_s, tick_en);
        send(tok, self.tick_adc_s, tick_adc);
        write(self.sub_cnt, next_sub);
        write(self.main_cnt, next_main);
    }
}

// 8.000 MHz / 25 = 320.000 kHz (`tick_adc_s`) cascaded with /10 = 32.000 kHz (`tick_en_s`).
pub proc ClkDiv250 {}

impl ClkDiv250 {
    pub fn new(
        en_r: chan<bool> in,
        tick_en_s: chan<bool> out,
        tick_adc_s: chan<bool> out,
    ) -> Self {
        ClkDivDual<u32:25, u32:10>::new(en_r, tick_en_s, tick_adc_s).spawn();
        Self {}
    }

    fn next(self) {}
}

#[test]
proc ClkDivDualTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    tick_en_r: chan<bool> in,
    tick_adc_r: chan<bool> in,
}

impl ClkDivDualTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (tick_en_s, tick_en_r) = chan<bool>("tick_en");
        let (tick_adc_s, tick_adc_r) = chan<bool>("tick_adc");
        ClkDivDual<u32:5, u32:3>::new(en_r, tick_en_s, tick_adc_s).spawn();
        Self { terminator, en_s, tick_en_r, tick_adc_r }
    }

    fn next(self) {
        // Disabled (`en=false`): both ticks stay low and both counters stay at 0.
        let tok = for (_, tok): (u32, token) in u32:0..u32:6 {
            let tok = send(tok, self.en_s, false);
            let (tok, tick_en) = recv(tok, self.tick_en_r);
            let (tok, tick_adc) = recv(tok, self.tick_adc_r);
            assert_eq(tick_en, false);
            assert_eq(tick_adc, false);
            tok
        }(join());

        // Enabled (`en=true`): tick_adc every 5 cycles (i%5==4), tick_en every 15 cycles at
        // half-phase sub_mid=2 (i%15==12), strictly non-overlapping !(tick_en && tick_adc).
        let tok = for (i, tok): (u32, token) in u32:0..u32:30 {
            let tok = send(tok, self.en_s, true);
            let (tok, tick_en) = recv(tok, self.tick_en_r);
            let (tok, tick_adc) = recv(tok, self.tick_adc_r);
            assert_eq(tick_adc, (i % u32:5) == u32:4);
            assert_eq(tick_en, (i % u32:15) == u32:12);
            assert_eq(!(tick_en && tick_adc), true);
            tok
        }(tok);

        // Advance 7 enabled cycles so both sub_cnt == 2 > 0 and main_cnt == 1 > 0.
        let tok = for (i, tok): (u32, token) in u32:0..u32:7 {
            let tok = send(tok, self.en_s, true);
            let (tok, tick_en) = recv(tok, self.tick_en_r);
            let (tok, tick_adc) = recv(tok, self.tick_adc_r);
            assert_eq(tick_adc, i == u32:4);
            assert_eq(tick_en, false);
            tok
        }(tok);

        // Mid-count disable resets BOTH sub_cnt and main_cnt cleanly to 0.
        let tok = send(tok, self.en_s, false);
        let (tok, tick_en_off) = recv(tok, self.tick_en_r);
        let (tok, tick_adc_off) = recv(tok, self.tick_adc_r);
        assert_eq(tick_en_off, false);
        assert_eq(tick_adc_off, false);

        // Re-enabling restarts exact /5 and half-phase staggered /15 timing.
        let tok = for (i, tok): (u32, token) in u32:0..u32:15 {
            let tok = send(tok, self.en_s, true);
            let (tok, tick_en) = recv(tok, self.tick_en_r);
            let (tok, tick_adc) = recv(tok, self.tick_adc_r);
            assert_eq(tick_adc, (i % u32:5) == u32:4);
            assert_eq(tick_en, i == u32:12);
            assert_eq(!(tick_en && tick_adc), true);
            tok
        }(tok);

        send(tok, self.terminator, true);
    }
}

#[test]
proc ClkDiv250Test {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    tick_en_r: chan<bool> in,
    tick_adc_r: chan<bool> in,
}

impl ClkDiv250Test {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (tick_en_s, tick_en_r) = chan<bool>("tick_en");
        let (tick_adc_s, tick_adc_r) = chan<bool>("tick_adc");
        ClkDiv250::new(en_r, tick_en_s, tick_adc_s).spawn();
        Self { terminator, en_s, tick_en_r, tick_adc_r }
    }

    fn next(self) {
        // Disabled cycles stay silent.
        let tok = for (_, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, false);
            let (tok, tick_en) = recv(tok, self.tick_en_r);
            let (tok, tick_adc) = recv(tok, self.tick_adc_r);
            assert_eq(tick_en, false);
            assert_eq(tick_adc, false);
            tok
        }(join());

        // 500 enabled cycles (2 full 32 kHz periods, 20 full 320 kHz periods):
        // tick_adc at sub_cnt==24 (24, 49, ..., 249), tick_en at sub_cnt==12, main_cnt==9 (237, 487).
        let tok = for (i, tok): (u32, token) in u32:0..u32:500 {
            let tok = send(tok, self.en_s, true);
            let (tok, tick_en) = recv(tok, self.tick_en_r);
            let (tok, tick_adc) = recv(tok, self.tick_adc_r);
            assert_eq(tick_adc, (i % u32:25) == u32:24);
            assert_eq(tick_en, (i % u32:250) == u32:237);
            assert_eq(!(tick_en && tick_adc), true);
            tok
        }(tok);

        // Mid-count disable after 30 cycles (main_cnt=1, sub_cnt=5) resets both counters.
        let tok = for (i, tok): (u32, token) in u32:0..u32:30 {
            let tok = send(tok, self.en_s, true);
            let (tok, tick_en) = recv(tok, self.tick_en_r);
            let (tok, tick_adc) = recv(tok, self.tick_adc_r);
            assert_eq(tick_adc, i == u32:24);
            assert_eq(tick_en, false);
            tok
        }(tok);

        let tok = send(tok, self.en_s, false);
        let (tok, tick_en_off) = recv(tok, self.tick_en_r);
        let (tok, tick_adc_off) = recv(tok, self.tick_adc_r);
        assert_eq(tick_en_off, false);
        assert_eq(tick_adc_off, false);

        // Full 250 cycles after restart verifies exact /25 and half-phase staggered /250 reset.
        let tok = for (i, tok): (u32, token) in u32:0..u32:250 {
            let tok = send(tok, self.en_s, true);
            let (tok, tick_en) = recv(tok, self.tick_en_r);
            let (tok, tick_adc) = recv(tok, self.tick_adc_r);
            assert_eq(tick_adc, (i % u32:25) == u32:24);
            assert_eq(tick_en, i == u32:237);
            assert_eq(!(tick_en && tick_adc), true);
            tok
        }(tok);

        send(tok, self.terminator, true);
    }
}
