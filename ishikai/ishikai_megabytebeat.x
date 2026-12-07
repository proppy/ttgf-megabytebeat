// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// ISHI-KAI 5.0 V VDD_BB top-level specialization of parametric `megabytebeat::MegaBytebeat`:
// 5 simultaneous 8-bit poly R-2R DACs (`ua[8:4]`, 1 per track), zero `dac_sel` muxes, and
// `DEBUG_MODE = false` (XLS constant-folds all debug channels & muxes to zero gates).

#![feature(explicit_state_access)]

import megabytebeat;

pub proc MegaBytebeatIshikai {}

impl MegaBytebeatIshikai {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<megabytebeat::TrackSel[megabytebeat::N_TRACKS]> in,
        dac_ext_r: chan<u8> in,
        dac_quiet_r: chan<bool> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
        dac_s: chan<u1[megabytebeat::N_TRACKS]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        megabytebeat::MegaBytebeat<megabytebeat::N_TRACKS, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r, dac_quiet_r,
            pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {}
    }

    fn next(self) {}
}
