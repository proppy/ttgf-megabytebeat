# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""ISHI-KAI-specific cocotb + pytest verification for `megabytebeat_macro` (RTL & GL/SDF-safe).

Covers ISHI-KAI macro-only architectural features:
  - Static VDD_BB padring tie outputs (`vdd_bb_hi_s == 1`, `vss_lo_s == 0`) & quiet clamp
  - `/250` `clk_div` + `u_icg` zero-toggling when disabled, exact 250-cycle cadence when enabled,
    and single flush pulse + synchronous `input_sync`/core clear on `ena 1 -> 0`
  - 2-FF synchronized `side[1:0]` bank switching (`SIDE_A`, `SIDE_B`, `BONUS`, `DMM`) with live
    ADC LUT sweeps and `Side::DMM` grain staircase across all 8 simultaneous DACs
"""

from __future__ import annotations

import cocotb
from cocotb.triggers import FallingEdge, RisingEdge, Timer
import pytest

from harness import TransportHarness
from runner import VARIANTS, run_cocotb_test

pytestmark = pytest.mark.cocotb


@cocotb.test()
async def cocotb_standby_ties_and_clamp(dut):
    """Verify tie outputs and quiet clamping of all 8 DACs & 4 ADCs while `ena == 0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=False) as h:
        await Timer(500, unit="ns")
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0
        assert h.adc.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_div250_quiet_when_disabled(dut):
    """Verify `/250` `clk_div` + `u_icg` produce zero `gclk` pulses when `ena == 0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=False) as h:
        gclk_edges = 0

        async def _count_gclk():
            nonlocal gclk_edges
            while True:
                await RisingEdge(dut.u_dut.gclk)
                gclk_edges += 1

        mon = cocotb.start_soon(_count_gclk())
        for _ in range(600):
            await RisingEdge(dut.clk)
        mon.cancel()
        assert gclk_edges == 0, f"Expected zero gclk pulses while ena=0, got {gclk_edges}"
        assert h.adc.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_div250_active_and_flush(dut):
    """Verify exact `/250` `gclk` cadence while `ena=1` and single flush pulse on `ena 1->0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=True) as h:
        gclk_cycles: list[int] = []

        async def _record_gclk():
            cycle = 0
            while True:
                await RisingEdge(dut.clk)
                cycle += 1
                # Sample 25 ns into the 62.5 ns HIGH phase (SDF-safe past icgtp_4 + CTS delay).
                await Timer(25, unit="ns")
                if int(dut.u_dut.gclk.value) == 1:
                    gclk_cycles.append(cycle)

        mon = cocotb.start_soon(_record_gclk())
        for _ in range(1000):
            await RisingEdge(dut.clk)
        await Timer(30, unit="ns")
        assert len(gclk_cycles) == 4, (
            f"Expected 4 gclk pulses in 1000 clk cycles, got {gclk_cycles}"
        )
        diffs = [gclk_cycles[i + 1] - gclk_cycles[i] for i in range(len(gclk_cycles) - 1)]
        assert diffs == [250, 250, 250], f"Expected exact /250 spacing, got {diffs}"

        # Deassert ena: ena_q must emit 1 flush gclk pulse then stop completely, clamping all 8 DACs.
        before_flush = len(gclk_cycles)
        await FallingEdge(dut.clk)
        dut.ena.value = 0
        for _ in range(600):
            await RisingEdge(dut.clk)
        mon.cancel()
        assert len(gclk_cycles) - before_flush == 1, (
            f"Expected exactly 1 flush gclk pulse on ena 1->0, got {len(gclk_cycles) - before_flush}"
        )
        assert h.adc.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_ena_flush_clears_syncs(dut):
    """Verify `ena 1->0` flush clears `input_sync` state so re-enabling starts cleanly from `t=0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(8, step_mode=True, step_in=True, side=2)
        assert (h.t >> 8) == 1

        # Already aligned to FallingEdge(dut.clk) at end of run_ticks.
        dut.ena.value = 0
        dut.step_in.value = 0
        dut.step_mode.value = 0
        dut.side.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert h.dac.codes() == [0] * 8

        await FallingEdge(dut.clk)
        dut.ena.value = 1
        h.reset_golden_state()
        await h.run_ticks(12)
        assert (h.t >> 8) == 0


@cocotb.test()
async def cocotb_sides_and_live_lut_sweep(dut):
    """Verify all 4 `Side` banks (SIDE_A, SIDE_B, BONUS, DMM) and live ADC LUT sweeps."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        # Frames 0..3: play default 0x0a2a while sweeping knobs [5, 1, 3, 2].
        h.set_knobs((5, 1, 3, 2))
        for side in (0, 1, 2, 3):
            await h.run_ticks(4, side=side)

        # Frames 4..7: play latched [5, 1, 3, 2] across all 4 sides while sweeping [15, 0, 15, 0].
        h.set_knobs((15, 0, 15, 0))
        for side in (0, 1, 2, 3):
            await h.run_ticks(4, side=side)

        # Frames 8..11: play [15, 0, 15, 0] (FRACTAL_M0=255, M1=511) across all 4 sides.
        for side in (0, 1, 2, 3):
            await h.run_ticks(4, side=side)


@cocotb.test()
async def cocotb_step_in_dmm_staircase(dut):
    """Verify held-HIGH `step_in` advances grain +1 once and drives DMM staircase across all 8 DACs."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True, side=3)
        assert (h.t >> 8) == 0

        await h.run_ticks(12, step_mode=True, step_in=True, side=3)
        assert (h.t >> 8) == 1, (
            f"Expected single grain increment while step_in held, got {h.t >> 8}"
        )

        # Release and re-assert step_in -> grain advances to 2 and Side::DMM broadcasts 0x02 to all 8 DACs.
        await h.run_ticks(4, step_mode=True, step_in=False, side=3)
        await h.run_ticks(8, step_mode=True, step_in=True, side=3)
        assert (h.t >> 8) == 2
        assert h.dac.codes() == [2] * 8


def test_ishikai_ties_and_div250() -> None:
    """Verify ISHI-KAI tie outputs, `/250` `clk_div` + `u_icg` quiet/active/flush & sync clear."""
    run_cocotb_test(
        "ishikai",
        test_module="test_ishikai_cocotb",
        test_filter=(
            "cocotb_(standby_ties_and_clamp|div250_quiet_when_disabled|"
            "div250_active_and_flush|ena_flush_clears_syncs)"
        ),
        min_tests=4,
    )


def test_ishikai_sides_and_dmm() -> None:
    """Verify ISHI-KAI 2-FF `side[1:0]` Side A/B/Bonus/DMM bank switching & DMM staircase."""
    run_cocotb_test(
        "ishikai",
        test_module="test_ishikai_cocotb",
        test_filter="cocotb_(sides_and_live_lut_sweep|step_in_dmm_staircase)",
        min_tests=2,
    )
