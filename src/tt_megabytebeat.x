// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Tiny Tapeout TTGF26c top-level specialization of parametric `megabytebeat::MegaBytebeat`:
// 2 muxed 8-bit R-2R DACs + raw 8-bit parallel PCM on `uo_s` + zero-FF characterization modes
// on unused `dac0_sel` (`ui_in[4:2]`) codes 5 (preset), 6 (DAC char), 7 (ADC + loopback).

#![feature(explicit_state_access)]

import megabytebeat;

pub proc MegaBytebeatTT {}

impl MegaBytebeatTT {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<megabytebeat::TrackSel[2]> in,
        dac_ext_r: chan<u8> in,
        dac_quiet_r: chan<bool> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
        dac_s: chan<u1[2]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        megabytebeat::MegaBytebeat<u32:2, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r, dac_quiet_r,
            pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {}
    }

    fn next(self) {}
}
