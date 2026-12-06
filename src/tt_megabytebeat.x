// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Tiny Tapeout TTGF26c top-level specialization of parametric `megabytebeat::MegaBytebeat`:
// 2 muxed 8-bit R-2R DACs selected via `dac_sel_r` (`ui_in[6:1]`), plus `MODE[1:0]` debug/bring-up
// and `bar_out`/`dbg_out` (`DEBUG_MODE = true`).

#![feature(explicit_state_access)]

import megabytebeat;

pub proc MegaBytebeatTT {}

impl MegaBytebeatTT {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        mode_r: chan<u2> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<megabytebeat::TrackSel[2]> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
        dac_s: chan<u1[2]> out,
        dbg_s: chan<bool> out,
    ) -> Self {
        megabytebeat::MegaBytebeat<u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self {}
    }

    fn next(self) {}
}
