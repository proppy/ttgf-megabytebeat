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

from bytebeat.formulas import eval_tracks_24_adc8b, select_side_dacs
from stuff.harness import TransportHarness
from stuff.runner import VARIANTS, run_cocotb_test
from stuff.top_cocotb import (
    run_end_to_end_mixed_signal,
    run_reset_and_standby,
    run_transport,
)
from stuff.wav_cocotb import run_wav

pytestmark = pytest.mark.cocotb

# Opaque-box convergence margins in `gclk` (32 kHz) ticks:
# - Cold start: 2 gclk (input_sync) + 26 gclk (257 gclk_adc sweep) + 4 gclk (sample_tick) = 32 -> 40
# - Mid-run CV change: 77 gclk (1 in-flight + 2 confirm sweeps for 1-LSB hysteresis) + 4 gclk = 81 -> 84
_SETTLE_COLD_GCLK = 40
_SETTLE_MIDRUN_GCLK = 84


@cocotb.test()
async def cocotb_standby_ties_and_clamp(dut):
    """Verify tie outputs and quiet clamping of all 8 DACs & 8 ADCs (4x 4b + 4x 8b) while `ena == 0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=False) as h:
        await Timer(500, unit="ns")
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0
        assert h.adc.ladder_codes() == [0] * 4
        assert h.adc8 is not None and h.adc8.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_div250_quiet_when_disabled(dut):
    """Verify `/25` + `/250` `clk_div` + ICGs produce zero `gclk`/`gclk_adc` pulses when `ena == 0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=False) as h:
        gclk_edges = 0
        gclk_adc_edges = 0

        async def _count_gclk():
            nonlocal gclk_edges
            while True:
                await RisingEdge(dut.u_dut.gclk)
                gclk_edges += 1

        async def _count_gclk_adc():
            nonlocal gclk_adc_edges
            while True:
                await RisingEdge(dut.u_dut.gclk_adc)
                gclk_adc_edges += 1

        mon_core = cocotb.start_soon(_count_gclk())
        mon_adc = cocotb.start_soon(_count_gclk_adc())
        for _ in range(600):
            await RisingEdge(dut.clk)
        mon_core.cancel()
        mon_adc.cancel()
        assert gclk_edges == 0, f"Expected zero gclk pulses while ena=0, got {gclk_edges}"
        assert gclk_adc_edges == 0, (
            f"Expected zero gclk_adc pulses while ena=0, got {gclk_adc_edges}"
        )
        assert h.adc.ladder_codes() == [0] * 4
        assert h.adc8 is not None and h.adc8.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_div250_active_and_flush(dut):
    """Verify `/25` `gclk_adc` + `/250` `gclk` half-phase stagger (13-cycle offset) & 1-pulse `ena` flush."""
    async with TransportHarness(dut, VARIANTS["ishikai"], enable=True) as h:
        gclk_cycles: list[int] = []
        gclk_adc_cycles: list[int] = []

        async def _record_clocks():
            cycle = 0
            while True:
                await RisingEdge(dut.clk)
                cycle += 1
                # Sample 25 ns into the 62.5 ns HIGH phase (SDF-safe past icgtp_4 + CTS delay).
                await Timer(25, unit="ns")
                if int(dut.u_dut.gclk.value) == 1:
                    gclk_cycles.append(cycle)
                if int(dut.u_dut.gclk_adc.value) == 1:
                    gclk_adc_cycles.append(cycle)

        mon = cocotb.start_soon(_record_clocks())
        for _ in range(1000):
            await RisingEdge(dut.clk)
        await Timer(30, unit="ns")
        assert len(gclk_cycles) == 4, (
            f"Expected 4 gclk pulses in 1000 clk cycles, got {gclk_cycles}"
        )
        assert [gclk_cycles[i + 1] - gclk_cycles[i] for i in range(len(gclk_cycles) - 1)] == [
            250,
            250,
            250,
        ]
        assert len(gclk_adc_cycles) == 40, (
            f"Expected 40 gclk_adc pulses in 1000 clk cycles, got {len(gclk_adc_cycles)}"
        )
        assert all(
            gclk_adc_cycles[i + 1] - gclk_adc_cycles[i] == 25
            for i in range(len(gclk_adc_cycles) - 1)
        )
        # Half-phase stagger: gclk never coincides with gclk_adc and leads by 13 cycles mod 25.
        assert set(gclk_cycles).isdisjoint(set(gclk_adc_cycles)), (
            f"gclk and gclk_adc collided: {set(gclk_cycles) & set(gclk_adc_cycles)}"
        )
        adc_phase = gclk_adc_cycles[0] % 25
        for c in gclk_cycles:
            assert (c - adc_phase) % 25 == 13, (
                f"Expected 13-cycle half-phase stagger between gclk ({c}) and gclk_adc phase ({adc_phase})"
            )

        # Deassert ena: ena_q emits 1 flush pulse on both gclk and gclk_adc, then stops & clamps all ladders.
        before_core = len(gclk_cycles)
        before_adc = len(gclk_adc_cycles)
        await FallingEdge(dut.clk)
        dut.ena.value = 0
        for _ in range(600):
            await RisingEdge(dut.clk)
        mon.cancel()
        assert len(gclk_cycles) - before_core == 1, (
            f"Expected 1 flush gclk pulse on ena 1->0, got {len(gclk_cycles) - before_core}"
        )
        assert len(gclk_adc_cycles) - before_adc == 1, (
            f"Expected 1 flush gclk_adc pulse on ena 1->0, got {len(gclk_adc_cycles) - before_adc}"
        )
        assert h.adc.ladder_codes() == [0] * 4
        assert h.adc8 is not None and h.adc8.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_ena_flush_clears_syncs(dut):
    """Verify `ena 1->0` flush clears `input_sync` state so re-enabling starts cleanly from `t=0`."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(8, step_mode=True, step_in=True, side=2)
        assert (h.t >> 8) == 1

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
        h.set_knobs((5, 1, 3, 2))
        for side in (0, 1, 2, 3):
            await h.run_ticks(4, side=side)

        h.set_knobs((15, 0, 15, 0))
        for side in (0, 1, 2, 3):
            await h.run_ticks(4, side=side)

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

        await h.run_ticks(4, step_mode=True, step_in=False, side=3)
        await h.run_ticks(8, step_mode=True, step_in=True, side=3)
        assert (h.t >> 8) == 2
        assert h.dac.codes() == [2] * 8


async def _wait_gclk_and_check_dacs(
    h: TransportHarness,
    ticks: int,
    *,
    adc_mode: int,
    params_4b: tuple[int, int, int, int],
    params_8b: tuple[int, int, int, int],
    side: int,
    check_frames: int = 2,
) -> None:
    """Wait `ticks` core `gclk` cycles for ADC/sync convergence, then verify `check_frames` frames bit-exact."""
    h.set_adc_mode(adc_mode)
    h.dut.side.value = side & 0x3
    for _ in range(ticks):
        await RisingEdge(h.adapter.core_clk)
        h.tick += 1
        if (h.tick % 4) == 0:
            h.t = (h.t + 1) & 0xFFFFFFFF

    # Align to start of next frame and check `check_frames` consecutive audio frames.
    while (h.tick % 4) != 0:
        await RisingEdge(h.adapter.core_clk)
        h.tick += 1
        if (h.tick % 4) == 0:
            h.t = (h.t + 1) & 0xFFFFFFFF

    for _ in range(check_frames):
        # At tick % 4 == 0, `pcm` holds sample for `t - 1`.
        await Timer(500, unit="ns")
        exp_pcm = eval_tracks_24_adc8b((h.t - 1) & 0xFFFFFFFF, adc_mode, params_4b, params_8b)
        exp_dacs = select_side_dacs(exp_pcm, side)
        got_dacs = h.dac.codes()
        assert got_dacs == exp_dacs, (
            f"adc_mode={adc_mode:02b} side={side} t={h.t - 1}: got DACs {got_dacs}, expected {exp_dacs}"
        )
        for _ in range(4):
            await RisingEdge(h.adapter.core_clk)
            h.tick += 1
        h.t = (h.t + 1) & 0xFFFFFFFF


@cocotb.test()
async def cocotb_adc8b_mode00_clamps_8b_ladders(dut):
    """Verify `adc_mode=00` keeps all 4x 8-bit ADC ladders clamped to 0 while running 4-bit synth."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b00) as h:
        h.set_knobs((5, 1, 3, 2))
        h.set_knobs_8b((0x2A, 0xFF, 0x80, 0x7F))
        for _ in range(24):
            await h.run_ticks(1)
            assert h.adc8 is not None and h.adc8.ladder_codes() == [0, 0, 0, 0], (
                f"8b ADC ladders not clamped in mode 00: {h.adc8.ladder_codes()}"
            )


@cocotb.test()
async def cocotb_adc8b_mode01_synth_all_sides(dut):
    """Verify `adc_mode=01` full 8-bit synth across Side A, Side B & Bonus (including T1 `m0=0` safety)."""
    p4 = (15, 0, 15, 0)
    p8 = (0x2A, 0x37, 0xA0, 0x81)
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b01) as h:
        h.set_knobs(p4)
        h.set_knobs_8b(p8)
        for idx, side in enumerate((0, 1, 2)):
            wait = _SETTLE_COLD_GCLK if idx == 0 else 4
            await _wait_gclk_and_check_dacs(
                h, wait, adc_mode=0b01, params_4b=p4, params_8b=p8, side=side, check_frames=2
            )

        # Boundary code p8=(0, 0, 0, 0) checks T1 divide-by-zero clamp on hardware.
        p8_zero = (0, 0, 0, 0)
        h.set_knobs_8b(p8_zero)
        await _wait_gclk_and_check_dacs(
            h, _SETTLE_MIDRUN_GCLK, adc_mode=0b01, params_4b=p4, params_8b=p8_zero, side=0
        )


@cocotb.test()
async def cocotb_adc8b_mode10_4b_mirrored_loopback(dut):
    """Verify `adc_mode=10` mirrors 4-bit ADCs across all 8 DACs while clamping 8-bit ADC ladders off."""
    p4 = (1, 5, 9, 15)
    p8 = (0xAA, 0x55, 0xFF, 0x12)
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b10) as h:
        h.set_knobs(p4)
        h.set_knobs_8b(p8)
        await _wait_gclk_and_check_dacs(
            h, 24, adc_mode=0b10, params_4b=p4, params_8b=p8, side=0, check_frames=2
        )
        assert h.adc8 is not None and h.adc8.ladder_codes() == [0, 0, 0, 0], (
            f"8b ADC ladders not clamped in mode 10: {h.adc8.ladder_codes()}"
        )


@cocotb.test()
async def cocotb_adc8b_mode11_8b_mirrored_loopback_and_boundaries(dut):
    """Verify `adc_mode=11` mirrors 8-bit ADCs across all 8 DACs including boundary codes 0/1/127/128/254/255."""
    p4 = (10, 2, 10, 0)
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b11) as h:
        h.set_knobs(p4)
        for idx, p8 in enumerate(((0, 1, 127, 128), (254, 255, 0x2A, 0x81))):
            h.set_knobs_8b(p8)
            wait = _SETTLE_COLD_GCLK if idx == 0 else _SETTLE_MIDRUN_GCLK
            await _wait_gclk_and_check_dacs(
                h, wait, adc_mode=0b11, params_4b=p4, params_8b=p8, side=0, check_frames=2
            )


@cocotb.test()
async def cocotb_adc8b_dynamic_mode_switch_and_ena_flush(dut):
    """Verify live `00 -> 01 -> 10 -> 11 -> 00` switching and mid-sweep `ena 1->0->1` recovery."""
    p4 = (5, 1, 3, 2)
    p8 = (0x33, 0x66, 0x99, 0xCC)
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b00) as h:
        h.set_knobs(p4)
        h.set_knobs_8b(p8)
        await _wait_gclk_and_check_dacs(
            h, 24, adc_mode=0b00, params_4b=p4, params_8b=p8, side=0, check_frames=1
        )
        await _wait_gclk_and_check_dacs(
            h, _SETTLE_COLD_GCLK, adc_mode=0b01, params_4b=p4, params_8b=p8, side=0, check_frames=1
        )
        await _wait_gclk_and_check_dacs(
            h, 8, adc_mode=0b10, params_4b=p4, params_8b=p8, side=0, check_frames=1
        )
        await _wait_gclk_and_check_dacs(
            h, _SETTLE_COLD_GCLK, adc_mode=0b11, params_4b=p4, params_8b=p8, side=0, check_frames=1
        )

        # Drop ena mid-sweep: clamps all 8 ADCs + 8 DACs to 0, then cleanly re-enables into mode 00.
        await h.adapter.set_ena(0)
        for _ in range(4):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert h.adc.ladder_codes() == [0] * 4
        assert h.adc8 is not None and h.adc8.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * 8

        h.set_adc_mode(0b00)
        await h.adapter.set_ena(1)
        h.reset_golden_state()
        h.set_knobs(p4)
        await h.run_ticks(24)
        assert h.adc8.ladder_codes() == [0] * 4


@cocotb.test()
async def cocotb_adc_hysteresis_4b(dut):
    """Verify 4-bit ADC 1-LSB digital hysteresis suppresses boundary dither while tracking 0/1/14/15."""

    async def _advance_to_step0(h: TransportHarness, *, max_ticks: int = 24) -> None:
        for _ in range(max_ticks):
            await RisingEdge(h.adapter.core_clk)
            await Timer(500, unit="ns")
            if h.adc.ladder_codes()[0] == 15:  # step_eff == 0
                return
        raise AssertionError("4-bit ADC ladder never reached step 0")

    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b10) as h:
        # Sweep 1 (cold start): commits boundary codes [0, 1, 14, 15] immediately.
        h.set_knobs((0, 1, 14, 15))
        await _advance_to_step0(
            h
        )  # end of Sweep 1 (step wraps 15 -> 0); set Sweep 2 before commit edge
        h.set_knobs((1, 0, 15, 14))
        # Sweep 1 commits on the next rising edge and updates pcm on sample_tick (+4 ticks).
        for _ in range(5):
            await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        assert h.dac.codes()[:4] == [0 << 4, 1 << 4, 14 << 4, 15 << 4]

        # Sweep 2 ([1, 0, 15, 14]): ch0 holds 0, ch1 snaps to rail 0, ch2 snaps to rail 15, ch3 holds 15.
        await _advance_to_step0(h)
        h.set_knobs((0, 1, 14, 15))  # Sweep 3 (opposite dither)
        for _ in range(5):
            await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        assert h.dac.codes()[:4] == [0 << 4, 0 << 4, 15 << 4, 15 << 4]

        # Sweep 3 ([0, 1, 14, 15]): alternating rail dither stays rock-solid at [0, 0, 15, 15].
        await _advance_to_step0(h)
        h.set_knobs((1, 1, 14, 14))  # Sweep 4 (1st steady 1-LSB move for ch0/ch3, 2nd for ch1/ch2)
        for _ in range(5):
            await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        assert h.dac.codes()[:4] == [0 << 4, 0 << 4, 15 << 4, 15 << 4]

        # Sweep 4: ch1/ch2 commit [1, 14]; ch0/ch3 arm pending (still [0, 15]).
        await _advance_to_step0(h)
        h.set_knobs((1, 1, 14, 14))  # Sweep 5 (2nd consecutive steady 1-LSB move for ch0/ch3)
        for _ in range(5):
            await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        assert h.dac.codes()[:4] == [0 << 4, 1 << 4, 14 << 4, 15 << 4]

        # Sweep 5: ch0 commits 1, ch3 commits 14 -> all 4 reach [1, 1, 14, 14].
        await _advance_to_step0(h)
        h.set_knobs((7, 8, 5, 10))  # Sweep 6 (large >=2 LSB step)
        for _ in range(5):
            await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        assert h.dac.codes()[:4] == [1 << 4, 1 << 4, 14 << 4, 14 << 4]

        # Sweep 6: large step commits in 1 sweep; Sweep 7 mid-scale dither [8, 7, 6, 9] suppressed.
        await _advance_to_step0(h)
        h.set_knobs((8, 7, 6, 9))
        for _ in range(5):
            await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        assert h.dac.codes()[:4] == [7 << 4, 8 << 4, 5 << 4, 10 << 4]

        await _advance_to_step0(h)
        h.set_knobs((7, 8, 5, 10))
        for _ in range(5):
            await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        assert h.dac.codes()[:4] == [7 << 4, 8 << 4, 5 << 4, 10 << 4]


@cocotb.test()
async def cocotb_adc_hysteresis_8b(dut):
    """Verify 8-bit ADC 1-LSB digital hysteresis suppresses 0/1/127/128/254/255 dither & tracks steady steps."""

    async def _advance_8b_to_step0(h: TransportHarness, *, max_ticks: int = 300) -> None:
        assert h.adc8 is not None
        for _ in range(max_ticks):
            await RisingEdge(dut.u_dut.gclk_adc)
            await Timer(200, unit="ns")
            if h.adc8.ladder_codes()[0] == 255:  # step_eff == 0
                return
        raise AssertionError("8-bit ADC ladder never reached step 0")

    async def _wait_gclk_samples(h: TransportHarness, count: int = 6) -> list[int]:
        for _ in range(count):
            await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        return h.dac.codes()[:4]

    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b11) as h:
        h.set_knobs((10, 2, 10, 0))
        h.set_knobs_8b((0, 127, 128, 255))

        # Wait for 2-FF adc_mode_sync[0] to enable adc_ramp_8b and start Sweep 1 at step 0,
        # then advance to the end of Sweep 1 (next step 0) and stage Sweep 2 (1-LSB dither).
        await _advance_8b_to_step0(h)
        await _advance_8b_to_step0(h)
        h.set_knobs_8b((1, 128, 127, 254))  # Sweep 2: 1-LSB move on all 4 channels (must hold!)
        assert await _wait_gclk_samples(h) == [0, 127, 128, 255]

        # End of Sweep 2: stage Sweep 3 back to [0, 127, 128, 255] -> alternating dither stays pinned!
        await _advance_8b_to_step0(h)
        h.set_knobs_8b((0, 127, 128, 255))
        assert await _wait_gclk_samples(h) == [0, 127, 128, 255]

        # End of Sweep 3: stage Sweep 4 [1, 128, 127, 254] (1st steady 1-LSB sweep -> still holds!).
        await _advance_8b_to_step0(h)
        h.set_knobs_8b((1, 128, 127, 254))
        assert await _wait_gclk_samples(h) == [0, 127, 128, 255]

        # End of Sweep 4: hold [1, 128, 127, 254] for Sweep 5 (2nd consecutive -> commits!).
        await _advance_8b_to_step0(h)
        h.set_knobs_8b((1, 128, 127, 254))
        assert await _wait_gclk_samples(h) == [0, 127, 128, 255]

        # End of Sweep 5: stage Sweep 6 rail escape [0, 0, 255, 255]; observe Sweep 5 committed [1, 128, 127, 254].
        await _advance_8b_to_step0(h)
        h.set_knobs_8b((0, 0, 255, 255))
        assert await _wait_gclk_samples(h) == [1, 128, 127, 254]

        # End of Sweep 6: rail codes [0, 0, 255, 255] commit in 1 sweep.
        await _advance_8b_to_step0(h)
        assert await _wait_gclk_samples(h) == [0, 0, 255, 255]


def test_ishikai_reset_and_standby() -> None:
    """Verify `rst_n=0` and `ena=0` standby power-gating clamps for ISHI-KAI."""
    run_reset_and_standby("ishikai")


def test_ishikai_end_to_end_mixed_signal() -> None:
    """Verify end-to-end digital mixed-signal sweep, CV toggles, standby & reset for ISHI-KAI."""
    run_end_to_end_mixed_signal("ishikai")


def test_ishikai_transport() -> None:
    """Verify all 4 transport control tests (`step_mode`, `step_in`, `t_reset`) for ISHI-KAI."""
    run_transport("ishikai")


def test_ishikai_ties_and_div250() -> None:
    """Verify ISHI-KAI tie outputs, `/25`+`/250` half-phase clock gates, quiet/active/flush & sync clear."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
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
        test_module="ishikai.test_ishikai_cocotb",
        test_filter="cocotb_(sides_and_live_lut_sweep|step_in_dmm_staircase)",
        min_tests=2,
    )


def test_ishikai_adc8b() -> None:
    """Verify ISHI-KAI 4x 8-bit ramp ADCs and orthogonal `adc_mode[1:0]` (`00`/`01`/`10`/`11`) & flush."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter="cocotb_adc8b_",
        min_tests=5,
    )


def test_ishikai_adc_hysteresis() -> None:
    """Verify ISHI-KAI 4-bit and 8-bit ADC 1-LSB digital hysteresis & boundary code tracking."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter="cocotb_adc_hysteresis_",
        min_tests=2,
    )


def test_ishikai_wav() -> None:
    """Render and golden-verify 24-track digital 8 kHz WAVs for ISHI-KAI."""
    run_wav("ishikai")
