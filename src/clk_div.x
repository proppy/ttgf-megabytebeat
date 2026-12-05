// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Parametric clock-tick divider (`DIV` input clocks per 1-cycle `tick_s` pulse).
// Shared across Tiny Tapeout (`tt_um_proppy_megabytebeat.v`, driving `_en_r_vld`)
// and ISHI-KAI (`ishikai/megabytebeat_macro.sv`, gating `u_icg` so zero 8 MHz edges
// enter `u_megabytebeat` or the East R-2R DAC drivers).
// When `en` is low, the counter resets to 0 and `tick_s` stays 0 (zero dynamic toggling).

#![feature(explicit_state_access)]

import std;

pub proc ClkDiv<DIV: u32, W: u32 = {std::clog2(DIV)}> {
    en_r: chan<bool> in,
    tick_s: chan<bool> out,
    cnt: uN[W],
}

impl ClkDiv {
    pub fn new(en_r: chan<bool> in, tick_s: chan<bool> out) -> Self {
        Self { en_r, tick_s, cnt: uN[W]:0 }
    }

    fn next(self) {
        let cnt = read(self.cnt);
        let (tok, en) = recv(join(), self.en_r);
        let last = cnt == ((DIV - u32:1) as uN[W]);
        let tick = en && last;
        let next_cnt = if !en || last { uN[W]:0 } else { cnt + uN[W]:1 };
        send(tok, self.tick_s, tick);
        write(self.cnt, next_cnt);
    }
}

// 8.000 MHz / 250 = 32.000 kHz core tick (/4 = 8000.000 Hz exact audio).
pub proc ClkDiv250 {}

impl ClkDiv250 {
    pub fn new(en_r: chan<bool> in, tick_s: chan<bool> out) -> Self {
        ClkDiv<u32:250>::new(en_r, tick_s).spawn();
        Self {}
    }

    fn next(self) {}
}

#[test]
proc ClkDivTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    tick_r: chan<bool> in,
}

impl ClkDivTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (tick_s, tick_r) = chan<bool>("tick");
        ClkDiv<u32:4>::new(en_r, tick_s).spawn();
        Self { terminator, en_s, tick_r }
    }

    fn next(self) {
        // Disabled (`en=false`): tick stays low and counter stays at 0.
        let tok = for (_, tok): (u32, token) in u32:0..u32:6 {
            let tok = send(tok, self.en_s, false);
            let (tok, tick) = recv(tok, self.tick_r);
            assert_eq(tick, false);
            tok
        }(join());

        // Enabled (`en=true`): pulses high exactly every DIV=4 cycles (indices 3 and 7).
        let tok = for (i, tok): (u32, token) in u32:0..u32:8 {
            let tok = send(tok, self.en_s, true);
            let (tok, tick) = recv(tok, self.tick_r);
            assert_eq(tick, (i % u32:4) == u32:3);
            tok
        }(tok);

        // Mid-count disable resets counter cleanly so next enable takes full DIV cycles.
        let tok = send(tok, self.en_s, true);
        let (tok, t0) = recv(tok, self.tick_r);
        assert_eq(t0, false);
        let tok = send(tok, self.en_s, false);
        let (tok, t1) = recv(tok, self.tick_r);
        assert_eq(t1, false);
        let tok = for (i, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let (tok, tick) = recv(tok, self.tick_r);
            assert_eq(tick, i == u32:3);
            tok
        }(tok);

        send(tok, self.terminator, true);
    }
}
