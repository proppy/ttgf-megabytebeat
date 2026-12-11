// Copyright 2026 Google LLC.
// SPDX-License-Identifier: Apache-2.0

// ISHI-KAI 5.0 V VDD_BB top-level specialization of parametric `megabytebeat::MegaBytebeat`:
// 24 tracks (`N_TRACKS = 24`) routed to 8 simultaneous 8-bit poly R-2R DACs (`N_DAC = 8`,
// `ua[11:4]`) via 2-bit `Side` enum (`side_r`: 0 = SIDE_A tracks 0..7, 1 = SIDE_B tracks 8..15,
// 2 = BONUS tracks 16..23, 3 = DMM staircase broadcast across all 8 DACs), plus 4x 8-bit
// resistive-summing ramp ADCs (`ua[15:12]`) selected by orthogonal `adc_mode_r: u2`
// (`00` 4-bit synth, `01` 8-bit synth, `10` 4-bit mirrored loopback, `11` 8-bit mirrored loopback),
// and variable grain-size control (`grain_cmd_r: u2`, `GRAIN_CTRL = true`); `DEBUG_MODE = false`.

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
        adc_mode_r: chan<u2> in,
        params_8b_r: chan<u32> in,
        grain_cmd_r: chan<u2> in,
        pcm_s: chan<u8[megabytebeat::N_TRACKS_24]> out,
        dac_s: chan<u1[8]> out,
        uo_s: chan<u8> out,
        uio_s: chan<u8> out,
    ) -> Self {
        megabytebeat::MegaBytebeat<megabytebeat::N_TRACKS_24, u32:8, false, false, true, true>::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            adc_mode_r, params_8b_r, grain_cmd_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {}
    }

    fn next(self) {}
}

#[test]
proc MegaBytebeatIshikaiSidesAndAdc8bTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2[1]> out,
    adc_mode_s: chan<u2> out,
    params_8b_s: chan<u32> out,
    grain_cmd_s: chan<u2> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeatIshikaiSidesAndAdc8bTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2[1]>("side");
        let (_, dac_ext_r) = chan<u8>("dac_ext");
        let (adc_mode_s, adc_mode_r) = chan<u2>("adc_mode");
        let (params_8b_s, params_8b_r) = chan<u32>("params_8b");
        let (grain_cmd_s, grain_cmd_r) = chan<u2>("grain_cmd");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        let (uo_s, _) = chan<u8>("uo");
        let (uio_s, _) = chan<u8>("uio");
        MegaBytebeatIshikai::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            adc_mode_r, params_8b_r, grain_cmd_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            side_s,
            adc_mode_s,
            params_8b_s,
            grain_cmd_s,
            pcm_r,
            dac_r,
        }
    }

    fn next(self) {
        let p8_lb = u32:0x81_7f_ff_00;  // p0=0x00, p1=0xff, p2=0x7f, p3=0x81
        let p8_syn = u32:0x34_a0_78_2a;

        // 1. Advance 20 ticks (frames 0..4; knobs [5, 1, 3, 2] -> 0x2315 latch on tick 16, sampled at t=4).
        let tok = for (i, tok): (u32, token) in u32:0..u32:20 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, u2[1]:[(i & u32:3) as u2]);
            let tok = send(tok, self.adc_mode_s, u2:0);
            let tok = send(tok, self.params_8b_s, p8_lb);
            let tok = send(tok, self.grain_cmd_s, u2:0);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        // 2. Frame 4 (mode 00 baseline): check all 4 Side banks; queue mode 01 for frame 5 (t=5).
        let exp_m0 = megabytebeat::MegaBytebeat<u32:24, u32:8, false, false, true, true>::samples(
            u32:4, u16:0x2315);
        let tok = for (s, tok): (u32, token) in u32:0..u32:4 {
            let side_val = s as u2;
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, u2[1]:[side_val]);
            let tok = send(tok, self.adc_mode_s, u2:1);
            let tok = send(tok, self.params_8b_s, p8_syn);
            let tok = send(tok, self.grain_cmd_s, u2:0);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, got_dac) = recv(tok, self.dac_r);
            assert_eq(got_pcm, exp_m0);
            let exp_dac = match side_val as megabytebeat::Side {
                megabytebeat::Side::SIDE_A => u1[8]:[
                    exp_m0[0][7+:u1], exp_m0[1][7+:u1], exp_m0[2][7+:u1], exp_m0[3][7+:u1],
                    exp_m0[4][7+:u1], exp_m0[5][7+:u1], exp_m0[6][7+:u1], exp_m0[7][7+:u1],
                ],
                megabytebeat::Side::SIDE_B => u1[8]:[
                    exp_m0[8][7+:u1], exp_m0[9][7+:u1], exp_m0[10][7+:u1], exp_m0[11][7+:u1],
                    exp_m0[12][7+:u1], exp_m0[13][7+:u1], exp_m0[14][7+:u1], exp_m0[15][7+:u1],
                ],
                megabytebeat::Side::BONUS => u1[8]:[
                    exp_m0[16][7+:u1], exp_m0[17][7+:u1], exp_m0[18][7+:u1], exp_m0[19][7+:u1],
                    exp_m0[20][7+:u1], exp_m0[21][7+:u1], exp_m0[22][7+:u1], exp_m0[23][7+:u1],
                ],
                megabytebeat::Side::DMM => u1[8]:[exp_m0[23][7+:u1], ...],
            };
            assert_eq(got_dac, exp_dac);
            tok
        }(tok);

        // 3. Frame 5 (mode 01 8-bit synth); queue mode 10 (4b mirrored loopback) for frame 6.
        let exp_m1 = megabytebeat::MegaBytebeat<u32:24, u32:8, false, false, true, true>::samples_8b(
            u32:5, u16:0x2315, u2:1, p8_syn);
        let tok = for (i, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, u2[1]:[u2:0]);
            let tok = send(tok, self.adc_mode_s, u2:2);
            let tok = send(tok, self.params_8b_s, p8_syn);
            let tok = send(tok, self.grain_cmd_s, u2:0);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            if i == u32:0 { assert_eq(got_pcm, exp_m1); } else { () };
            tok
        }(tok);

        // 4. Frame 6 (mode 10 4-bit mirrored loopback); queue mode 11 (8b mirrored loopback) for frame 7.
        let exp_m2 = megabytebeat::MegaBytebeat<u32:24, u32:8, false, false, true, true>::samples_8b(
            u32:6, u16:0x2315, u2:2, p8_syn);
        let tok = for (i, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, false);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
            let tok = send(tok, self.side_s, u2[1]:[u2:0]);
            let tok = send(tok, self.adc_mode_s, u2:3);
            let tok = send(tok, self.params_8b_s, p8_lb);
            let tok = send(tok, self.grain_cmd_s, u2:0);
            let (tok, got_pcm) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            if i == u32:0 { assert_eq(got_pcm, exp_m2); } else { () };
            tok
        }(tok);

        // 5. Frame 7 (mode 11 8b mirrored loopback): [0x00, 0xff, 0x7f, 0x81] x2 -> MSBs [0, 1, 0, 1] x2.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
        let tok = send(tok, self.side_s, u2[1]:[u2:0]);
        let tok = send(tok, self.adc_mode_s, u2:3);
        let tok = send(tok, self.params_8b_s, p8_lb);
        let tok = send(tok, self.grain_cmd_s, u2:0);
        let (tok, got_lb) = recv(tok, self.pcm_r);
        let (tok, got_dac_lb) = recv(tok, self.dac_r);
        assert_eq(
            got_lb,
            u8[24]:[u8:0x00, u8:0xff, u8:0x7f, u8:0x81, u8:0x00, u8:0xff, u8:0x7f, u8:0x81, u8:0, ...],
        );
        assert_eq(got_dac_lb, u1[8]:[0, 1, 0, 1, 0, 1, 0, 1]);

        // 6. Standby `en = false` clamps all 8 DACs to 0.
        let tok = send(tok, self.en_s, false);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, false);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[5, 1, 3, 2]);
        let tok = send(tok, self.side_s, u2[1]:[u2:0]);
        let tok = send(tok, self.adc_mode_s, u2:3);
        let tok = send(tok, self.params_8b_s, p8_lb);
        let tok = send(tok, self.grain_cmd_s, u2:0);
        let (tok, _) = recv(tok, self.pcm_r);
        let (tok, got_dac_off) = recv(tok, self.dac_r);
        assert_eq(got_dac_off, u1[8]:[0, ...]);

        send(tok, self.terminator, true);
    }
}

#[test]
proc MegaBytebeatIshikaiGrainSizeTest {
    terminator: chan<bool> out,
    en_s: chan<bool> out,
    step_s: chan<bool> out,
    step_mode_s: chan<bool> out,
    t_rst_s: chan<bool> out,
    adc_in_s: chan<u4[4]> out,
    side_s: chan<u2[1]> out,
    adc_mode_s: chan<u2> out,
    params_8b_s: chan<u32> out,
    grain_cmd_s: chan<u2> out,
    pcm_r: chan<u8[24]> in,
    dac_r: chan<u1[8]> in,
}

impl MegaBytebeatIshikaiGrainSizeTest {
    fn new(terminator: chan<bool> out) -> Self {
        let (en_s, en_r) = chan<bool>("en");
        let (step_s, step_r) = chan<bool>("step");
        let (step_mode_s, step_mode_r) = chan<bool>("step_mode");
        let (t_rst_s, t_rst_r) = chan<bool>("t_rst");
        let (adc_in_s, adc_in_r) = chan<u4[4]>("adc_in");
        let (side_s, side_r) = chan<u2[1]>("side");
        let (_, dac_ext_r) = chan<u8>("dac_ext");
        let (adc_mode_s, adc_mode_r) = chan<u2>("adc_mode");
        let (params_8b_s, params_8b_r) = chan<u32>("params_8b");
        let (grain_cmd_s, grain_cmd_r) = chan<u2>("grain_cmd");
        let (pcm_s, pcm_r) = chan<u8[24]>("pcm");
        let (dac_s, dac_r) = chan<u1[8]>("dac");
        let (uo_s, _) = chan<u8>("uo");
        let (uio_s, _) = chan<u8>("uio");
        MegaBytebeatIshikai::new(
            en_r, step_r, step_mode_r, t_rst_r, adc_in_r, side_r, dac_ext_r,
            adc_mode_r, params_8b_r, grain_cmd_r, pcm_s, dac_s, uo_s, uio_s)
            .spawn();
        Self {
            terminator,
            en_s,
            step_s,
            step_mode_s,
            t_rst_s,
            adc_in_s,
            side_s,
            adc_mode_s,
            params_8b_s,
            grain_cmd_s,
            pcm_r,
            dac_r,
        }
    }

    fn next(self) {
        // Step UP 4x (3 -> 7 -> len=1792), step_rising once (base = 1792 = 0x700 -> dmm_staircase = 7),
        // then RESET (sel -> 3 -> len=256) and step_rising once (base = 2048 = 0x800 -> dmm_staircase = 8).
        let tok = for (i, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, i == u32:3);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.side_s, u2[1]:[megabytebeat::Side::DMM as u2]);
            let tok = send(tok, self.adc_mode_s, u2:0);
            let tok = send(tok, self.params_8b_s, u32:0);
            let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::UP as u2);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(join());

        // Ticks 4..7: sample_tick at tick 7 latches t=1792 (pcm[23] = 7).
        let tok = for (_, tok): (u32, token) in u32:0..u32:4 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.side_s, u2[1]:[megabytebeat::Side::DMM as u2]);
            let tok = send(tok, self.adc_mode_s, u2:0);
            let tok = send(tok, self.params_8b_s, u32:0);
            let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::HOLD as u2);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(tok);

        // Tick 8: observe pcm[23] == 7; issue RESET + step_rising -> base = 1792 + 256 = 2048.
        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, true);
        let tok = send(tok, self.step_mode_s, true);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.side_s, u2[1]:[megabytebeat::Side::DMM as u2]);
        let tok = send(tok, self.adc_mode_s, u2:0);
        let tok = send(tok, self.params_8b_s, u32:0);
        let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::RESET as u2);
        let (tok, got_1792) = recv(tok, self.pcm_r);
        let (tok, _) = recv(tok, self.dac_r);
        assert_eq(got_1792[23], u8:7);

        // Ticks 9..11: sample_tick at tick 11 latches t=2048 (pcm[23] = 8).
        let tok = for (_, tok): (u32, token) in u32:0..u32:3 {
            let tok = send(tok, self.en_s, true);
            let tok = send(tok, self.step_s, false);
            let tok = send(tok, self.step_mode_s, true);
            let tok = send(tok, self.t_rst_s, false);
            let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
            let tok = send(tok, self.side_s, u2[1]:[megabytebeat::Side::DMM as u2]);
            let tok = send(tok, self.adc_mode_s, u2:0);
            let tok = send(tok, self.params_8b_s, u32:0);
            let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::HOLD as u2);
            let (tok, _) = recv(tok, self.pcm_r);
            let (tok, _) = recv(tok, self.dac_r);
            tok
        }(tok);

        let tok = send(tok, self.en_s, true);
        let tok = send(tok, self.step_s, false);
        let tok = send(tok, self.step_mode_s, true);
        let tok = send(tok, self.t_rst_s, false);
        let tok = send(tok, self.adc_in_s, u4[4]:[10, 2, 10, 0]);
        let tok = send(tok, self.side_s, u2[1]:[megabytebeat::Side::DMM as u2]);
        let tok = send(tok, self.adc_mode_s, u2:0);
        let tok = send(tok, self.params_8b_s, u32:0);
        let tok = send(tok, self.grain_cmd_s, megabytebeat::GrainCmd::HOLD as u2);
        let (tok, got_2048) = recv(tok, self.pcm_r);
        let (tok, _) = recv(tok, self.dac_r);
        assert_eq(got_2048[23], u8:8);
        send(tok, self.terminator, true);
    }
}
