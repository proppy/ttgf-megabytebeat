// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Parametric clock-tick divider (`DIV` input clocks per 1-cycle `tick_s` pulse).
// Shared across Tiny Tapeout (`tt_um_proppy_megabytebeat.v`, driving `_en_r_vld`)
// and ISHI-KAI (`ishikai/megabytebeat_macro.sv`, gating `u_icg` so zero 8 MHz edges
// enter `u_megabytebeat` or the East R-2R DAC drivers).
// When `en` is low, the counter resets to 0 and `tick_s` stays 0 (zero dynamic toggling).

import std;

pub proc ClkDiv<DIV: u32, W: u32 = {std::clog2(DIV)}> {
    en_r: chan<bool> in;
    tick_s: chan<bool> out;

    config(en_r: chan<bool> in, tick_s: chan<bool> out) { (en_r, tick_s) }

    init { uN[W]:0 }

    next(cnt: uN[W]) {
        let (tok, en) = recv(join(), en_r);
        let last = cnt == ((DIV - u32:1) as uN[W]);
        let tick = en && last;
        send(tok, tick_s, tick);
        if !en || last { uN[W]:0 } else { cnt + uN[W]:1 }
    }
}

// 8.000 MHz / 250 = 32.000 kHz core tick (/4 = 8000.000 Hz exact audio).
pub proc ClkDiv250 = ClkDiv<u32:250, u32:8>;

#[test_proc]
proc ClkDivTest {
    terminator: chan<bool> out;
    en_s: chan<bool> out;
    tick_r: chan<bool> in;

    config(terminator: chan<bool> out) {
        let (en_s, en_r) = chan<bool>("en");
        let (tick_s, tick_r) = chan<bool>("tick");
        spawn ClkDiv<u32:4>(en_r, tick_s);
        (terminator, en_s, tick_r)
    }

    init { () }

    next(state: ()) {
        // Disabled (`en=false`): tick stays low and counter stays at 0.
        let tok = for (_, tok): (u32, token) in u32:0..u32:6 {
            let tok = send(tok, en_s, false);
            let (tok, tick) = recv(tok, tick_r);
            assert_eq(tick, false);
            tok
        }(join());

        // Enabled (`en=true`): pulses high exactly every DIV=4 cycles (indices 3 and 7).
        let tok = for (i, tok): (u32, token) in u32:0..u32:8 {
            let tok = send(tok, en_s, true);
            let (tok, tick) = recv(tok, tick_r);
            assert_eq(tick, (i % u32:4) == u32:3);
            tok
        }(tok);

        // Mid-count disable resets counter cleanly so next enable takes full DIV cycles.
        let tok = send(tok, en_s, true);
        let (tok, t0) = recv(tok, tick_r);
        assert_eq(t0, false);
        let tok = send(tok, en_s, false);
        let (tok, t1) = recv(tok, tick_r);
        assert_eq(t1, false);
        let tok = for (i, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, en_s, true);
            let (tok, tick) = recv(tok, tick_r);
            assert_eq(tick, i == u32:3);
            tok
        }(tok);

        send(tok, terminator, true);
    }
}
