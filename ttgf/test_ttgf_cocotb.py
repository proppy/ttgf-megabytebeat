# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Tiny Tapeout-specific cocotb + pytest verification for `tt_um_proppy_megabytebeat` (RTL & GL).

Covers TT-only characterization modes and pinout features:
  - Mode 5 (`ui_in[4:2] = 5`): preset `0x0a2a` ADC bypass + instant live-ADC recovery on exit
  - Mode 6 (`ui_in[4:2] = 6`): direct 8-bit `uio_in` -> DAC0/DAC1 & `uo_out` characterization
  - Mode 7 (`ui_in[4:2] = 7`): 16-bit ADC readout on `{uio_out, uo_out}` + ADC->DAC loopback
  - Independent `ui_in[4:2]` / `ui_in[7:5]` 2-DAC mux combinations + `uo_out == DAC0` PCM parity
"""

from __future__ import annotations

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, Timer
import pytest

from bytebeat.formulas import eval_tracks
from stuff.harness import TopDutAdapter
from stuff.runner import (
    CORE_PERIOD_PS,
    INIT_PARAMS,
    SAMPLE_TICKS,
    VARIANTS,
    pack_tt_ui,
    run_cocotb_test,
)
from stuff.top_cocotb import (
    run_end_to_end_mixed_signal,
    run_reset_and_standby,
    run_transport,
)
from stuff.wav_cocotb import run_wav, run_wav_param_sweep

pytestmark = pytest.mark.cocotb


@cocotb.test()
async def cocotb_mode5_preset_adc_bypass(dut):
    """Verify ui_in[4:2]=5 bypasses ADCs across dac1_sel 0..7 (incl. Track 3 & fallback 5..7) and restores live knobs."""
    adapter = TopDutAdapter(dut, VARIANTS["tt"])
    await adapter.init_in_reset(dac0_sel=5, dac1_sel=1)  # preset mode, fractaltrees
    adapter.adc.set_codes([15, 0, 12, 3])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        # Run to Frame 7 (t=6 with preset 0x0a2a): Sweep 1 latched [15,0,12,3] at tick 16,
        # while preset mode forces 0x0a2a where all 5 tracks are distinct ([0, 6, 250, 2, 4]).
        await ClockCycles(dut.clk, 7 * SAMPLE_TICKS + 1)
        exp_preset_t6 = eval_tracks(6, *INIT_PARAMS)
        assert len(set(exp_preset_t6)) == 5, (
            f"Expected 5 distinct preset tracks at t=6, got {exp_preset_t6}"
        )

        # Sweep all dac1_sel 0..7 combinationally within held Frame 7:
        # 0..4 select Tracks 0..4 (incl. Track 3 atunetoshare); out-of-range 5..7 fall back to Track 0.
        for dac1_sel in range(8):
            dut.ui_in.value = pack_tt_ui(5, dac1_sel)
            await Timer(500, unit="ns")
            exp_track = dac1_sel if dac1_sel < 5 else 0
            exp_val = exp_preset_t6[exp_track]
            assert dut.uo_out.value.is_resolvable
            assert int(dut.uio_oe.value) == 0x00
            assert int(dut.uio_out.value) == 0x00
            assert int(dut.uo_out.value) == exp_val, (
                f"Mode 5 dac1_sel={dac1_sel} uo_out mismatch: got 0x{int(dut.uo_out.value):02x}, exp 0x{exp_val:02x}"
            )
            assert adapter.dac.codes() == [exp_val, exp_val], (
                f"Mode 5 dac1_sel={dac1_sel} DAC mismatch: got {adapter.dac.codes()}, exp {[exp_val, exp_val]}"
            )
            assert adapter.read_ua_msbs() == [(exp_val >> 7) & 1] * 2

        # Return to normal mode (dac0_sel=1, dac1_sel=2) on Frame 7 -> Frame 8 (t=7) immediately
        # uses the background-latched live ADC params [15, 0, 12, 3] without waiting 16 ticks.
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_tt_ui(1, 2)
        await ClockCycles(dut.clk, SAMPLE_TICKS)
        await Timer(500, unit="ns")
        live_t7 = eval_tracks(7, 15, 0, 12, 3)
        exp_live_t1, exp_live_t2 = live_t7[1], live_t7[2]
        assert int(dut.uo_out.value) == exp_live_t1
        assert adapter.dac.codes() == [exp_live_t1, exp_live_t2]
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_mode6_dac_characterization(dut):
    """Verify ui_in[4:2]=6 drives both DAC0 and DAC1 directly from uio_in[7:0] across dac1_sel 0..7 & ena recovery."""
    adapter = TopDutAdapter(dut, VARIANTS["tt"])
    await adapter.init_in_reset(dac0_sel=6, dac1_sel=0)
    adapter.adc.set_codes(list(INIT_PARAMS))
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        await ClockCycles(dut.clk, 2)

        for code in (0x00, 0x01, 0x02, 0x55, 0x7F, 0x80, 0xAA, 0xFD, 0xFF):
            dut.ui_in.value = pack_tt_ui(6, 0)
            dut.uio_in.value = code
            await Timer(500, unit="ns")
            assert dut.uo_out.value.is_resolvable
            assert int(dut.uio_oe.value) == 0x00
            assert int(dut.uio_out.value) == 0x00
            assert int(dut.uo_out.value) == code
            assert adapter.dac.codes() == [code, code]
            assert adapter.read_ua_msbs() == [(code >> 7) & 1] * 2

        # All dac1_sel 0..7 (incl. 5..7) are ignored in Mode 6: both DACs still follow uio_in[7:0].
        dut.uio_in.value = 0xA5
        for dac1_sel in range(8):
            dut.ui_in.value = pack_tt_ui(6, dac1_sel)
            await Timer(500, unit="ns")
            assert int(dut.uo_out.value) == 0xA5
            assert adapter.dac.codes() == [0xA5, 0xA5]

        # Standby clamp (ena=0) zeroes both DACs and uo_out echo, and ena=1 recovers cleanly with zero X.
        dut.ena.value = 0
        await Timer(500, unit="ns")
        assert dut.uo_out.value.is_resolvable
        assert int(dut.uo_out.value) == 0x00
        assert adapter.dac.codes() == [0, 0]
        assert adapter.read_ua_msbs() == [0, 0]

        dut.ena.value = 1
        await Timer(500, unit="ns")
        assert dut.uo_out.value.is_resolvable
        assert int(dut.uo_out.value) == 0xA5
        assert adapter.dac.codes() == [0xA5, 0xA5]
        assert adapter.read_ua_msbs() == [1, 1]
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_mode7_adc_and_loopback_characterization(dut):
    """Verify ui_in[4:2]=7 outputs all 16 ADC bits on {uio_out, uo_out} + loopback across dac1_sel 0..7 & ena recovery."""
    adapter = TopDutAdapter(dut, VARIANTS["tt"])
    await adapter.init_in_reset(dac0_sel=7, dac1_sel=0)
    adapter.adc.set_codes([5, 1, 12, 3])  # a=5, b=1 -> uo=0x15; c=12, d=3 -> uio=0x3c
    adapter.adc.start()
    try:
        # During reset, uio_oe stays safely Hi-Z (0x00).
        assert int(dut.uio_oe.value) == 0x00

        await adapter.release_reset(enable=True)
        # Advance 17 clocks (16-step sweep + 1-tick cmp_q commit on tick 16).
        await ClockCycles(dut.clk, 17)
        await Timer(CORE_PERIOD_PS // 2, unit="ps")

        # Sweep all dac1_sel 0..7: ui[5]=dac1_sel[0] selects bank 0 (a,b) vs bank 1 (c,d).
        for dac1_sel in range(8):
            dut.ui_in.value = pack_tt_ui(7, dac1_sel)
            await Timer(500, unit="ns")
            assert (
                dut.uio_oe.value.is_resolvable
                and dut.uo_out.value.is_resolvable
                and dut.uio_out.value.is_resolvable
            )
            assert int(dut.uio_oe.value) == 0xFF
            assert int(dut.uo_out.value) == 0x15  # {b=1, a=5}
            assert int(dut.uio_out.value) == 0x3C  # {d=3, c=12}
            exp_lb = [12 << 4, 3 << 4] if (dac1_sel & 1) else [5 << 4, 1 << 4]
            assert adapter.dac.codes() == exp_lb, (
                f"Mode 7 dac1_sel={dac1_sel} loopback mismatch: got {adapter.dac.codes()}, exp {exp_lb}"
            )

        # Standby (ena=0) returns uio_oe to Hi-Z and clamps outputs + ladders to 0; ena=1 recovers cleanly.
        dut.ena.value = 0
        await Timer(500, unit="ns")
        assert int(dut.uio_oe.value) == 0x00
        assert int(dut.uio_out.value) == 0x00
        assert int(dut.uo_out.value) == 0x00
        assert adapter.dac.codes() == [0, 0]

        dut.ena.value = 1
        await Timer(500, unit="ns")
        assert int(dut.uio_oe.value) == 0xFF
        assert int(dut.uo_out.value) == 0x15
        assert int(dut.uio_out.value) == 0x3C
        assert adapter.dac.codes() == [12 << 4, 3 << 4]  # dac1_sel=7 (odd) -> bank 1 (c,d)
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_ui_dac_mux(dut):
    """Verify all 40 normal-mode `(dac0_sel 0..4, dac1_sel 0..7)` pairs incl. Track 3 & fallback `5..7 -> Track 1`."""
    adapter = TopDutAdapter(dut, VARIANTS["tt"])
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1)
    adapter.adc.set_codes([5, 1, 3, 2])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        # Advance to Frame 6 (t=5 with latched knobs [5, 1, 3, 2]), where all 5 tracks are distinct.
        await ClockCycles(dut.clk, 6 * SAMPLE_TICKS + 1)
        exp = eval_tracks(5, 5, 1, 3, 2)
        assert len(set(exp)) == 5, f"Expected 5 distinct tracks at t=5, got {exp}"

        # Sweep all 40 (dac0_sel in 0..4, dac1_sel in 0..7) combinations within the held 4-tick frame.
        # Out-of-range dac1_sel in 5..7 falls back to `i % N_TRACKS = 1` (Track 1: FractalTrees).
        for dac0_sel in range(5):
            for dac1_sel in range(8):
                dut.ui_in.value = pack_tt_ui(dac0_sel, dac1_sel)
                await Timer(500, unit="ns")
                exp_dac1_idx = dac1_sel if dac1_sel < 5 else 1
                exp_dacs = [exp[dac0_sel], exp[exp_dac1_idx]]
                assert dut.uo_out.value.is_resolvable
                assert dut.uio_out.value.is_resolvable
                assert dut.uio_oe.value.is_resolvable
                assert int(dut.uio_oe.value) == 0x00
                assert int(dut.uio_out.value) == 0x00
                assert int(dut.uo_out.value) == exp_dacs[0], (
                    f"ui_dac_mux ({dac0_sel}, {dac1_sel}) uo_out mismatch: "
                    f"got 0x{int(dut.uo_out.value):02x}, expected 0x{exp_dacs[0]:02x}"
                )
                assert adapter.dac.codes() == exp_dacs, (
                    f"ui_dac_mux ({dac0_sel}, {dac1_sel}) DAC mismatch: "
                    f"got {adapter.dac.codes()}, expected {exp_dacs}"
                )
                assert adapter.read_ua_msbs() == [(c >> 7) & 1 for c in exp_dacs]
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_char_mode_gates_transport(dut):
    """Verify TT characterization modes (6 & 7) gate off `step_in`, `step_mode`, and `uio_in[0]` (`t_reset`)."""
    adapter = TopDutAdapter(dut, VARIANTS["tt"])
    await adapter.init_in_reset(dac0_sel=2, dac1_sel=1)
    adapter.adc.set_codes(list(INIT_PARAMS))
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        # Advance 4 frames (16 ticks): Frame 4 starts with pcm = eval_tracks(3), t = 4.
        await ClockCycles(dut.clk, 4 * SAMPLE_TICKS)

        # Enter Mode 6 with uio_in=0xA5 (bit 0 = 1 would assert t_reset in normal mode) and step_mode/step_in HIGH.
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_tt_ui(6, 0, step_mode=True, step_in=True)
        dut.uio_in.value = 0xA5
        await ClockCycles(dut.clk, 2 * SAMPLE_TICKS)  # Frames 4..5 (t advances 4 -> 6)
        await Timer(500, unit="ns")
        assert int(dut.uo_out.value) == 0xA5
        assert adapter.dac.codes() == [0xA5, 0xA5]

        # Enter Mode 7 for 1 frame (t advances 6 -> 7); clear transport inputs on the last 2 ticks
        # so the 2-FF input_sync pipeline drains to 0 before returning to normal playback.
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_tt_ui(7, 0, step_mode=True, step_in=True)
        dut.uio_in.value = 0xFF
        await ClockCycles(dut.clk, 2)
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_tt_ui(7, 0, step_mode=False, step_in=False)
        dut.uio_in.value = 0x00
        await ClockCycles(dut.clk, 2)

        # Return to normal mode on Frame 7 (pcm holds t=6); if t_reset or step_in leaked, pcm would not match t=6.
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_tt_ui(2, 1)
        await Timer(500, unit="ns")
        exp_t6 = eval_tracks(6, *INIT_PARAMS)
        assert int(dut.uo_out.value) == exp_t6[2]
        assert adapter.dac.codes() == [exp_t6[2], exp_t6[1]]

        # Advance into Frame 8 (t=7) to confirm uninterrupted free-run progression.
        await ClockCycles(dut.clk, SAMPLE_TICKS)
        await Timer(500, unit="ns")
        exp_t7 = eval_tracks(7, *INIT_PARAMS)
        assert int(dut.uo_out.value) == exp_t7[2]
        assert adapter.dac.codes() == [exp_t7[2], exp_t7[1]]
    finally:
        adapter.adc.stop()


def test_ttgf_reset_and_standby() -> None:
    """Verify `rst_n=0` clamp, `ena=0 -> 1` resume, and mid-run `rst_n=0 -> 1` recovery for Tiny Tapeout."""
    run_reset_and_standby("tt")


def test_ttgf_end_to_end_mixed_signal() -> None:
    """Verify end-to-end digital mixed-signal sweep, CV toggles, standby & reset for Tiny Tapeout."""
    run_end_to_end_mixed_signal("tt")


def test_ttgf_transport() -> None:
    """Verify all 7 transport control & CDC corner-case tests for Tiny Tapeout."""
    run_transport("tt")


def test_ttgf_mode5_preset_adc_bypass() -> None:
    """Verify TT Mode 5 (`ui_in[4:2]=5`) preset `0x0a2a` across `dac1_sel 0..7` & live recovery."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_mode5_preset_adc_bypass",
        min_tests=1,
    )


def test_ttgf_mode6_dac_characterization() -> None:
    """Verify TT Mode 6 (`ui_in[4:2]=6`) direct `uio_in` -> DAC0/DAC1 characterization & `ena` recovery."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_mode6_dac_characterization",
        min_tests=1,
    )


def test_ttgf_mode7_adc_and_loopback_characterization() -> None:
    """Verify TT Mode 7 (`ui_in[4:2]=7`) 16-bit ADC readout, `dac1_sel 0..7` loopback & `ena` recovery."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_mode7_adc_and_loopback_characterization",
        min_tests=1,
    )


def test_ttgf_ui_dac_mux() -> None:
    """Verify all 40 TT `(dac0_sel 0..4, dac1_sel 0..7)` combinations incl. Track 3 & fallback `5..7`."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_ui_dac_mux",
        min_tests=1,
    )


def test_ttgf_char_mode_gates_transport() -> None:
    """Verify TT characterization modes 6 & 7 gate off `step_in`, `step_mode`, and `uio_in[0]` (`t_reset`)."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_char_mode_gates_transport",
        min_tests=1,
    )


def test_ttgf_wav() -> None:
    """Render and golden-verify 5-track digital 8 kHz WAVs + `uo_out` parity for Tiny Tapeout."""
    run_wav("tt")


def test_ttgf_wav_param_sweep() -> None:
    """Render and golden-verify 5-track CV-step parameter-transition 8 kHz WAVs for Tiny Tapeout."""
    run_wav_param_sweep("tt")
