// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// Tiny Tapeout TTGF26c top-level specialization of `megabytebeat::MegaBytebeatState`:
// 5 tracks, 2 muxed 8-bit R-2R DACs + raw 8-bit parallel PCM on `uo_s` + zero-FF characterization
// modes on unused `dac0_sel` (`ui_in[4:2]`) codes 5 (preset), 6 (DAC char), 7 (ADC + loopback);
// `ADC_8B = false` (zero 8-bit ADC channels or gates).

#![feature(explicit_state_access)]

import adc_ramp;
import megabytebeat;

pub proc MegaBytebeatTT {
    en_r: chan<bool> in,
    step_r: chan<bool> in,
    step_mode_r: chan<bool> in,
    t_rst_r: chan<bool> in,
    adc_in_r: chan<u4[4]> in,
    dac_sel_r: chan<megabytebeat::TrackSel[2]> in,
    dac_ext_r: chan<u8> in,
    pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
    dac_s: chan<u1[2]> out,
    uo_s: chan<u8> out,
    uio_s: chan<u8> out,
    adc: adc_ramp::AdcState<u32:4>,
    params: u16,
    t: u32,
    pcm: u8[megabytebeat::N_TRACKS],
}

impl MegaBytebeatTT {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        dac_sel_r: chan<megabytebeat::TrackSel[2]> in,
        dac_ext_r: chan<u8> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
        dac_s: chan<u1[2]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        let init = megabytebeat::MegaBytebeatState<megabytebeat::N_TRACKS>::new();
        Self {
            en_r,
            step_r,
            step_mode_r,
            t_rst_r,
            adc_in_r,
            dac_sel_r,
            dac_ext_r,
            pcm_s,
            dac_s,
            uo_s,
            uio_s,
            adc: init.adc,
            params: init.params,
            t: init.t,
            pcm: init.pcm,
        }
    }

    fn next(self) {
        let state = megabytebeat::MegaBytebeatState<megabytebeat::N_TRACKS> {
            adc: read(self.adc),
            params: read(self.params),
            t: read(self.t),
            grain_off: u11:0,
            grain_sel: megabytebeat::GRAIN_SEL_DEFAULT,
            pcm: read(self.pcm),
        };
        let (tok_e, en) = recv(join(), self.en_r);
        let (tok_s, step_rising) = recv(join(), self.step_r);
        let (tok_m, step_mode) = recv(join(), self.step_mode_r);
        let (tok_r, t_rst) = recv(join(), self.t_rst_r);
        let (tok_a, adc_in) = recv(join(), self.adc_in_r);
        let (tok_d, dac_sel) = recv(join(), self.dac_sel_r);
        let (tok_x, dac_ext) = recv(join(), self.dac_ext_r);
        let tok = join(tok_e, tok_s, tok_m, tok_r, tok_a, tok_d, tok_x);

        let (next_state, pcm_out, dacs, uo_out, uio_out) =
            state.step<u32:2, true, true, false, false>(
                en, step_rising, step_mode, t_rst, adc_in, dac_sel, dac_ext, u2:0, u32:0,
                megabytebeat::GrainCmd::HOLD);

        send(tok, self.pcm_s, pcm_out);
        send(tok, self.dac_s, dacs);
        send(tok, self.uo_s, uo_out);
        send(tok, self.uio_s, uio_out);
        write(self.adc, next_state.adc);
        write(self.params, next_state.params);
        write(self.t, next_state.t);
        write(self.pcm, next_state.pcm);
    }
}
