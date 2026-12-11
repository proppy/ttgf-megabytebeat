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
    """Verify ui_in[4:2]=5 bypasses ADCs with preset 0x0a2a and restores live knobs on exit."""
    adapter = TopDutAdapter(dut, VARIANTS["tt"])
    await adapter.init_in_reset(dac0_sel=5, dac1_sel=1)  # preset mode, fractaltrees
    adapter.adc.set_codes([15, 0, 12, 3])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        # Run 5 frames (Frame 0..4 = 20 ticks): Sweep 1 latches [15,0,12,3] at tick 16,
        # but preset mode forces 0x0a2a on Frame 5 (t=4).
        await ClockCycles(dut.clk, 5 * SAMPLE_TICKS + SAMPLE_TICKS // 2)
        await Timer(500, unit="ns")
        exp_preset_f5 = eval_tracks(4, *INIT_PARAMS)[1]
        assert int(dut.uio_oe.value) == 0x00
        assert int(dut.uio_out.value) == 0x00
        assert int(dut.uo_out.value) == exp_preset_f5
        assert adapter.dac.codes() == [exp_preset_f5, exp_preset_f5]

        # Return to normal mode (dac0_sel=1, dac1_sel=2) on Frame 5 -> Frame 6 (t=5) immediately
        # uses the background-latched live ADC params [15, 0, 12, 3] without waiting 16 ticks.
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_tt_ui(1, 2)
        await ClockCycles(dut.clk, SAMPLE_TICKS)
        await Timer(500, unit="ns")
        live_t5 = eval_tracks(5, 15, 0, 12, 3)
        exp_live_t1, exp_live_t2 = live_t5[1], live_t5[2]
        assert int(dut.uo_out.value) == exp_live_t1
        assert adapter.dac.codes() == [exp_live_t1, exp_live_t2]
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_mode6_dac_characterization(dut):
    """Verify ui_in[4:2]=6 drives both DAC0 and DAC1 directly from uio_in[7:0]."""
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
            assert int(dut.uio_oe.value) == 0x00
            assert int(dut.uio_out.value) == 0x00
            assert int(dut.uo_out.value) == code
            assert adapter.dac.codes() == [code, code]
            assert adapter.read_ua_msbs() == [(code >> 7) & 1] * 2

        # dac1_sel is ignored in Mode 6: both DACs still follow uio_in[7:0].
        dut.uio_in.value = 0xA5
        dut.ui_in.value = pack_tt_ui(6, 2)
        await Timer(500, unit="ns")
        assert int(dut.uo_out.value) == 0xA5
        assert adapter.dac.codes() == [0xA5, 0xA5]

        # Standby clamp (ena=0) zeroes both DACs and uo_out echo.
        dut.ena.value = 0
        await Timer(500, unit="ns")
        assert int(dut.uo_out.value) == 0x00
        assert adapter.dac.codes() == [0, 0]
        dut.ena.value = 1
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_mode7_adc_and_loopback_characterization(dut):
    """Verify ui_in[4:2]=7 outputs all 16 ADC bits on {uio_out, uo_out} + ADC->DAC loopback."""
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

        assert int(dut.uio_oe.value) == 0xFF
        assert int(dut.uo_out.value) == 0x15  # {b=1, a=5}
        assert int(dut.uio_out.value) == 0x3C  # {d=3, c=12}
        # ui[5]=0 (dac1_sel=0) -> DAC0=a(5), DAC1=b(1)
        assert adapter.dac.codes() == [5 << 4, 1 << 4]

        # ui[5]=1 (dac1_sel=1) -> DAC0=c(12), DAC1=d(3)
        dut.ui_in.value = pack_tt_ui(7, 1)
        await Timer(500, unit="ns")
        assert adapter.dac.codes() == [12 << 4, 3 << 4]

        # Standby (ena=0) returns uio_oe to Hi-Z and clamps outputs + ladders to 0.
        dut.ena.value = 0
        await Timer(500, unit="ns")
        assert int(dut.uio_oe.value) == 0x00
        assert int(dut.uio_out.value) == 0x00
        assert int(dut.uo_out.value) == 0x00
        assert adapter.dac.codes() == [0, 0]
        dut.ena.value = 1
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_ui_dac_mux(dut):
    """Verify all independent `ui_in[4:2]`/`ui_in[7:5]` 2-DAC mux combinations and `uo_out == DAC0`."""
    adapter = TopDutAdapter(dut, VARIANTS["tt"])
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1)
    adapter.adc.set_codes([5, 1, 3, 2])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        # Advance to Frame 6 (t=5 with latched knobs [5, 1, 3, 2]), where all 5 tracks are non-trivial.
        await ClockCycles(dut.clk, 6 * SAMPLE_TICKS + 1)
        exp = eval_tracks(5, 5, 1, 3, 2)

        # Sweep all 25 (dac0_sel, dac1_sel) pairs combinationally within the held 4-tick frame.
        for dac0_sel in range(5):
            for dac1_sel in range(5):
                dut.ui_in.value = pack_tt_ui(dac0_sel, dac1_sel)
                await Timer(500, unit="ns")
                exp_dacs = [exp[dac0_sel], exp[dac1_sel]]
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


def test_ttgf_reset_and_standby() -> None:
    """Verify `rst_n=0` and `ena=0` standby power-gating clamps for Tiny Tapeout."""
    run_reset_and_standby("tt")


def test_ttgf_end_to_end_mixed_signal() -> None:
    """Verify end-to-end digital mixed-signal sweep, CV toggles, standby & reset for Tiny Tapeout."""
    run_end_to_end_mixed_signal("tt")


def test_ttgf_transport() -> None:
    """Verify all 4 transport control tests (`step_mode`, `step_in`, `t_reset`) for Tiny Tapeout."""
    run_transport("tt")


def test_ttgf_mode5_preset_adc_bypass() -> None:
    """Verify TT Mode 5 (`ui_in[4:2]=5`) preset `0x0a2a` bypass & live recovery."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_mode5_preset_adc_bypass",
        min_tests=1,
    )


def test_ttgf_mode6_dac_characterization() -> None:
    """Verify TT Mode 6 (`ui_in[4:2]=6`) direct `uio_in` -> DAC0/DAC1 characterization."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_mode6_dac_characterization",
        min_tests=1,
    )


def test_ttgf_mode7_adc_and_loopback_characterization() -> None:
    """Verify TT Mode 7 (`ui_in[4:2]=7`) 16-bit ADC readout & ADC->DAC loopback."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_mode7_adc_and_loopback_characterization",
        min_tests=1,
    )


def test_ttgf_ui_dac_mux() -> None:
    """Verify all 25 independent TT `ui_in[4:2]`/`ui_in[7:5]` 2-DAC mux combinations & `uo_out` parity."""
    run_cocotb_test(
        "tt",
        test_module="ttgf.test_ttgf_cocotb",
        test_filter="cocotb_ui_dac_mux",
        min_tests=1,
    )


def test_ttgf_wav() -> None:
    """Render and golden-verify 5-track digital 8 kHz WAVs + `uo_out` parity for Tiny Tapeout."""
    run_wav("tt")


def test_ttgf_wav_param_sweep() -> None:
    """Render and golden-verify 5-track CV-step parameter-transition 8 kHz WAVs for Tiny Tapeout."""
    run_wav_param_sweep("tt")
