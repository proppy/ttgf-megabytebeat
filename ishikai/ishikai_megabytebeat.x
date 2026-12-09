// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// ISHI-KAI 5.0 V VDD_BB top-level specializations of parametric `megabytebeat::MegaBytebeat`:
//   - `MegaBytebeatIshikai`:   5 tracks -> 5 simultaneous 8-bit poly R-2R DACs (`ua[8:4]`,
//     zero `dac_sel` muxes, `DEBUG_MODE = false`).
//   - `MegaBytebeatIshikai16`: 16 tracks -> 8 simultaneous 8-bit poly R-2R DACs with 1-bit
//     A/B-side selector (`side_r = [0]` -> Side A tracks 0..7; `side_r = [1]` -> Side B tracks 8..15).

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
        pcm_s: chan<u8[megabytebeat::N_TRACKS]> out,
        dac_s: chan<u1[megabytebeat::N_TRACKS]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        megabytebeat::MegaBytebeat<megabytebeat::N_TRACKS, megabytebeat::N_TRACKS, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, dac_sel_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {}
    }

    fn next(self) {}
}

// 16-track ISHI-KAI 5.0 V VDD_BB top-level specialization:
// 16 tracks (`N_TRACKS = 16`) routed to 8 simultaneous 8-bit poly R-2R DACs (`N_DAC = 8`) via a
// 1-bit A/B-side selector (`side_r = [0]`: Side A tracks 0..7; `side_r = [1]`: Side B tracks 8..15).
pub proc MegaBytebeatIshikai16 {}

impl MegaBytebeatIshikai16 {
    pub fn new(
        en_r: chan<bool> in,
        step_r: chan<bool> in,
        step_mode_r: chan<bool> in,
        t_rst_r: chan<bool> in,
        adc_in_r: chan<u4[4]> in,
        side_r: chan<u1[1]> in,
        dac_ext_r: chan<u8> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS_16]> out,
        dac_s: chan<u1[8]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        megabytebeat::MegaBytebeat<megabytebeat::N_TRACKS_16, u32:8, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {}
    }

    fn next(self) {}
}

#[test]
proc MegaBytebeatIshikai16SideABTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u1[1]> out,
    pcm_r: chan<u8[16]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeatIshikai16SideABTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u1[1]>("side");
        let (_, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[16]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        let (uo_s, _) = chan<u8>("uo");
        let (uio_s, _) = chan<u8>("uio");
        MegaBytebeatIshikai16::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self { terminator, en_s, step_s, step_mode_s, t_rst_s, adc_in_s, side_s, pcm_r, dac_r }
    }

    fn next(self) {
        // Advance 20 ticks (frames 0..4; knobs [5, 1, 3, 2] -> 0x2315 latch on tick 16, sampled at t=4).
        let tok = for (i, tok): (u32, token) in u32:0..u32:20 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, u1[1]:[((i >> u32:2) & u32:1) as u1]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        let exp = megabytebeat::MegaBytebeat<u32:16, u32:8, false, false>::samples(u32:4, u16:0x2315);

        // Tick 20: Side A (side=[0]) maps DACs 0..7 to tracks 0..7.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
        let tok = send(tok, self.side_s, u1[1]:[0]);
        let (tok, got_pcm_a) = recv(tok, self.pcm_r);
        let (tok, got_dac_a) = recv(tok, self.dac_r);
        assert_eq(got_pcm_a, exp);
        assert_eq(
            got_dac_a,
            u1[8]:[
                exp[0][7+:u1], exp[1][7+:u1], exp[2][7+:u1], exp[3][7+:u1],
                exp[4][7+:u1], exp[5][7+:u1], exp[6][7+:u1], exp[7][7+:u1],
            ],
        );

        // Tick 21: Side B (side=[1]) maps DACs 0..7 to tracks 8..15 on the same latched frame.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
        let tok = send(tok, self.side_s, u1[1]:[1]);
        let (tok, got_pcm_b) = recv(tok, self.pcm_r);
        let (tok, got_dac_b) = recv(tok, self.dac_r);
        assert_eq(got_pcm_b, exp);
        assert_eq(
            got_dac_b,
            u1[8]:[
                exp[8][7+:u1], exp[9][7+:u1], exp[10][7+:u1], exp[11][7+:u1],
                exp[12][7+:u1], exp[13][7+:u1], exp[14][7+:u1], exp[15][7+:u1],
            ],
        );

        send(tok, self.terminator, true);
    }
}
