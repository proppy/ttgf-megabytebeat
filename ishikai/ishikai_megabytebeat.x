// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// ISHI-KAI 5.0 V VDD_BB top-level specialization of parametric `megabytebeat::MegaBytebeat`:
// 24 tracks (`N_TRACKS = 24`) routed to 8 simultaneous 8-bit poly R-2R DACs (`N_DAC = 8`,
// `ua[11:4]`) via 2-bit `Side` enum (`side_r`: 0 = SIDE_A tracks 0..7, 1 = SIDE_B tracks 8..15,
// 2 = BONUS tracks 16..23, 3 = DMM staircase broadcast across all 8 DACs); `DEBUG_MODE = false`.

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
        side_r: chan<u2[1]> in,
        dac_ext_r: chan<u8> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS_24]> out,
        dac_s: chan<u1[8]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        megabytebeat::MegaBytebeat<megabytebeat::N_TRACKS_24, u32:8, false, false>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {}
    }

    fn next(self) {}
}

#[test]
proc MegaBytebeatIshikaiSidesTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2[1]> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeatIshikaiSidesTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2[1]>("side");
        let (_, dac_ext_r) = chan<u8>("dac_ext");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        let (uo_s, _) = chan<u8>("uo");
        let (uio_s, _) = chan<u8>("uio");
        MegaBytebeatIshikai::new(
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
            let tok = send(tok, self.side_s, u2[1]:[(i & u32:3) as u2]);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        let exp = megabytebeat::MegaBytebeat<u32:24, u32:8, false, false>::samples(u32:4, u16:0x2315);

        // Verify SIDE_A (0..7), SIDE_B (8..15), BONUS (16..23), and DMM (track 23 broadcast) on frame 4.
        let tok = for (s, tok): (u32, token) in u32:0..u32:4 {
            let side_val = s as u2;
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, u2[1]:[side_val]);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, got_dac) = recv(tok, self.dac_r);
            assert_eq(got_pcm, exp);
            let exp_dac = match side_val as megabytebeat::Side {
                megabytebeat::Side::SIDE_A => u1[8]:[
                    exp[0][7+:u1], exp[1][7+:u1], exp[2][7+:u1], exp[3][7+:u1],
                    exp[4][7+:u1], exp[5][7+:u1], exp[6][7+:u1], exp[7][7+:u1],
                ],
                megabytebeat::Side::SIDE_B => u1[8]:[
                    exp[8][7+:u1], exp[9][7+:u1], exp[10][7+:u1], exp[11][7+:u1],
                    exp[12][7+:u1], exp[13][7+:u1], exp[14][7+:u1], exp[15][7+:u1],
                ],
                megabytebeat::Side::BONUS => u1[8]:[
                    exp[16][7+:u1], exp[17][7+:u1], exp[18][7+:u1], exp[19][7+:u1],
                    exp[20][7+:u1], exp[21][7+:u1], exp[22][7+:u1], exp[23][7+:u1],
                ],
                megabytebeat::Side::DMM => u1[8]:[exp[23][7+:u1], ...],
            };
            assert_eq(got_dac, exp_dac);
            tok
        }(tok);

        send(tok, self.terminator, true);
    }
}
