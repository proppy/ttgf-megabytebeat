// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// ISHI-KAI top-level specialization of parametric `megabytebeat::MegaBytebeat`:
// 5 simultaneous direct 8-bit R-2R DACs (one per bytebeat track, zero `dac_sel` muxing,
// `DEBUG_MODE = false` so debug logic & FFs constant-fold away on frozen macro pads).

#![feature(explicit_state_access)]

import megabytebeat;

pub proc MegaBytebeatIshikai {}

impl MegaBytebeatIshikai {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        mode_r: chan<u2> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<megabytebeat::TrackSel[megabytebeat::N_TRACKS]> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
        dac_s: chan<u1[megabytebeat::N_TRACKS]> out,
        dbg_s: chan<bool> out,
    ) -> Self {
        megabytebeat::MegaBytebeat<megabytebeat::N_TRACKS, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, mode_r, adc_in_r, dac_sel_r, pcm_s, dac_s, dbg_s)
            .spawn();
        Self {}
    }

    fn next(self) {}
}
