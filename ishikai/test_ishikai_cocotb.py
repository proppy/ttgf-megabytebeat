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
from stuff.wav_cocotb import run_wav, run_wav_param_sweep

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
        await h.run_ticks(4, step_mode=True, side=2)
        await h.run_ticks(8, step_mode=True, step_in=True, side=2)
        assert (h.t >> 8) == 1

        dut.ena.value = 0
        dut.step_in.value = 0
        dut.step_mode.value = 0
        dut.grain_up.value = 0
        dut.grain_down.value = 0
        dut.side.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0
        assert h.adc.ladder_codes() == [0] * 4
        assert h.adc8 is not None and h.adc8.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * 8

        await FallingEdge(dut.clk)
        dut.ena.value = 1
        h.reset_golden_state()
        await h.run_ticks(12)
        assert (h.t >> 8) == 0


@cocotb.test()
async def cocotb_async_rst_n_during_clk_high_and_subcycle_ena_flush(dut):
    """Verify M-01 (`D2-03` + `CDC-1`): `rst_n` release during `clk==1` & sub-cycle `ena 1->0` flush."""
    from stuff.harness import TopDutAdapter

    variant = VARIANTS["ishikai"]
    adapter = TopDutAdapter(dut, variant)
    # 1. D2-03: Release `rst_n` in the middle of `clk == 1` with `cv4 = (0, 1, 14, 15)` in 4b
    #    mirrored loopback (`adc_mode = 0b10`) and verify Sweep 1 acquires exact CVs (NOT [0,0,0,0]).
    await adapter.init_in_reset(adc_mode=0b10, ena_during_reset=False)
    adapter.adc.set_codes([0, 1, 14, 15])
    adapter.adc.start()
    try:
        await RisingEdge(dut.clk)
        await Timer(30, unit="ns")  # strictly during clk == 1 (62.5 ns high phase)
        dut.rst_n.value = 1
        dut.ena.value = 1

        # Wait through 2-FF sync + 1st complete 16-tick 4b sweep + 4-tick audio frame latch.
        await adapter.wait_core_ticks(22)
        await Timer(500, unit="ns")
        got = adapter.dac.codes()[:4]
        assert got == [0 << 4, 1 << 4, 14 << 4, 15 << 4], (
            f"D2-03 regression: Sweep 1 corrupted after clk==1 rst_n release: got {got}"
        )

        # 2. CDC-1: Deassert `ena 1 -> 0` at a sub-cycle offset (1 ns before next `posedge clk`)
        #    while away from a `tick_adc` boundary; verify exactly 1 flush pulse on both `gclk`
        #    and `gclk_adc`, clean clamp to 0, and clean sub-cycle `ena 0 -> 1` recovery.
        #    Align right after a `gclk_adc` pulse so next `tick_adc` is 25 clk cycles away.
        await RisingEdge(dut.u_dut.gclk_adc)
        await RisingEdge(dut.clk)

        gclk_pulses = 0
        gclk_adc_pulses = 0

        async def _count_pulses():
            nonlocal gclk_pulses, gclk_adc_pulses
            while True:
                await RisingEdge(dut.clk)
                await Timer(25, unit="ns")
                if int(dut.u_dut.gclk.value) == 1:
                    gclk_pulses += 1
                if int(dut.u_dut.gclk_adc.value) == 1:
                    gclk_adc_pulses += 1

        mon = cocotb.start_soon(_count_pulses())
        await Timer(124, unit="ns")  # 1 ns before next posedge clk (125 ns period)
        dut.ena.value = 0
        for _ in range(600):
            await RisingEdge(dut.clk)
        await Timer(30, unit="ns")
        mon.cancel()

        assert gclk_pulses == 1, (
            f"CDC-1: expected 1 flush gclk pulse on sub-cycle ena=0, got {gclk_pulses}"
        )
        assert gclk_adc_pulses == 1, (
            f"CDC-1: expected 1 flush gclk_adc pulse on sub-cycle ena=0, got {gclk_adc_pulses}"
        )
        assert adapter.adc.ladder_codes() == [0] * 4
        assert adapter.adc8 is not None and adapter.adc8.ladder_codes() == [0] * 4
        assert adapter.dac.codes() == [0] * 8

        # Sub-cycle `ena 0 -> 1` recovery: must re-acquire exact CVs cleanly with zero X.
        await RisingEdge(dut.clk)
        await Timer(30, unit="ns")
        dut.ena.value = 1
        await adapter.wait_core_ticks(22)
        await Timer(500, unit="ns")
        got_rec = adapter.dac.codes()[:4]
        assert got_rec == [0 << 4, 1 << 4, 14 << 4, 15 << 4], (
            f"CDC-1 regression: sub-cycle ena=1 recovery corrupted: got {got_rec}"
        )
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_reset_wakeup_held_high_suppressed(dut):
    """Verify M-14 (`CDC-3`): holding `step_in`/`grain_up`/`grain_down` HIGH across `rst_n` or `ena` wake-up emits 0 spurious edges."""
    from stuff.harness import TopDutAdapter

    adapter = TopDutAdapter(dut, VARIANTS["ishikai"])
    await adapter.init_in_reset(side=3)
    adapter.adc.set_codes([10, 2, 10, 0])
    adapter.adc.start()

    async def _pulse_step_twice() -> list[int]:
        for _ in range(2):
            dut.step_in.value = 1
            await adapter.wait_core_ticks(2)
            dut.step_in.value = 0
            await adapter.wait_core_ticks(4)
        await adapter.wait_core_ticks(4)
        await Timer(500, unit="ns")
        return adapter.dac.codes()

    try:
        # 1. Global `rst_n` release with `step_in=1` and `grain_up=1` already held HIGH:
        #    Must NOT advance `grain_base` (DMM stays [0]*8) or bump `grain_sel` off default 3 (256).
        dut.step_mode.value = 1
        dut.step_in.value = 1
        dut.grain_up.value = 1
        dut.grain_down.value = 0
        dut.side.value = 3
        await adapter.release_reset(enable=True)
        await adapter.wait_core_ticks(16)
        await Timer(500, unit="ns")
        assert adapter.dac.codes() == [0] * 8, (
            f"CDC-3: spurious step_in on rst_n release: got DMM {adapter.dac.codes()}"
        )

        # Release held inputs, then apply 2 real `step_in` pulses:
        #   sel=2 (192) -> 2*192=384 -> [1]*8; sel=3 (256) -> 2*256=512 -> [2]*8; sel=4 (384) -> 2*384=768 -> [3]*8.
        dut.step_in.value = 0
        dut.grain_up.value = 0
        await adapter.wait_core_ticks(4)
        got = await _pulse_step_twice()
        assert got == [2] * 8, (
            f"CDC-3: rst_n release with grain_up=1 shifted grain_sel off default 3: got DMM {got}"
        )

        # 2. `ena 1 -> 0 -> 1` standby wake-up with `step_in=1` and `grain_down=1` held HIGH:
        #    Must NOT advance `grain_base` or decrement `grain_sel` off default 3 (256).
        await adapter.set_ena(0)
        for _ in range(4):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert adapter.dac.codes() == [0] * 8

        dut.step_mode.value = 1
        dut.step_in.value = 1
        dut.grain_up.value = 0
        dut.grain_down.value = 1
        dut.side.value = 3
        await adapter.set_ena(1)
        await adapter.wait_core_ticks(16)
        await Timer(500, unit="ns")
        assert adapter.dac.codes() == [0] * 8, (
            f"CDC-3: spurious step_in on ena wake-up (grain_down=1): got DMM {adapter.dac.codes()}"
        )

        dut.step_in.value = 0
        dut.grain_down.value = 0
        await adapter.wait_core_ticks(4)
        got = await _pulse_step_twice()
        assert got == [2] * 8, (
            f"CDC-3: ena wake-up with grain_down=1 shifted grain_sel off default 3: got DMM {got}"
        )

        # 3. `ena 1 -> 0 -> 1` wake-up with `step_in=1` and `grain_up=1` held HIGH, then confirm
        #    subsequent real `grain_up` rising edge still increments `grain_sel` (3 -> 4, len=384).
        await adapter.set_ena(0)
        for _ in range(4):
            await RisingEdge(dut.clk)
        dut.step_mode.value = 1
        dut.step_in.value = 1
        dut.grain_up.value = 1
        dut.grain_down.value = 0
        dut.side.value = 3
        await adapter.set_ena(1)
        await adapter.wait_core_ticks(16)
        await Timer(500, unit="ns")
        assert adapter.dac.codes() == [0] * 8, (
            f"CDC-3: spurious step_in on ena wake-up (grain_up=1): got DMM {adapter.dac.codes()}"
        )

        dut.step_in.value = 0
        dut.grain_up.value = 0
        await adapter.wait_core_ticks(4)
        got = await _pulse_step_twice()
        assert got == [2] * 8, (
            f"CDC-3: ena wake-up with grain_up=1 shifted grain_sel off default 3: got DMM {got}"
        )

        # Real `grain_up` pulse (3 -> 4, len=384): 2 more steps -> 512 + 2*384 = 1280 -> [5]*8.
        dut.grain_up.value = 1
        await adapter.wait_core_ticks(2)
        dut.grain_up.value = 0
        await adapter.wait_core_ticks(4)
        got = await _pulse_step_twice()
        assert got == [5] * 8, (
            f"CDC-3: subsequent real grain_up pulse failed to increment grain_sel: got DMM {got}"
        )
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_sides_and_live_lut_sweep(dut):
    """Verify all 4 `Side` banks (all 24 tracks + DMM) across boundary CVs `(0,0,0,0)` & `(15,15,15,15)` and live sweeps."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        # Each 16-tick pass sweeps all 4 Side banks while latching the next CV vector at tick % 16 == 0:
        # Pass 0: INIT_PARAMS active, latches (0, 0, 0, 0)
        # Pass 1: (0, 0, 0, 0) active across all 24 tracks, latches (15, 15, 15, 15)
        # Pass 2: (15, 15, 15, 15) active across all 24 tracks, latches (5, 1, 3, 2)
        # Pass 3: (5, 1, 3, 2) active across all 24 tracks
        for next_cv in ((0, 0, 0, 0), (15, 15, 15, 15), (5, 1, 3, 2), (5, 1, 3, 2)):
            h.set_knobs(next_cv)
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


@cocotb.test()
async def cocotb_grain_size_loop_wrap(dut):
    """Verify saturating `grain_down` to `sel=0` (len=64) and full 64-sample loop wrap to offset 0."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        for _ in range(4):
            await h.run_ticks(2, step_mode=True, grain_down=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0

        # Loop a full 64-sample grain + wrap around to offset 0 (260 core ticks = 65 samples).
        await h.run_ticks(260, step_mode=True)
        assert h.grain_base == 0


@cocotb.test()
async def cocotb_grain_size_all_lengths_step(dut):
    """Verify contiguous `step_in` across all 8 grain lengths (64..1792) and saturation at `sel=7`."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        for _ in range(4):
            await h.run_ticks(2, step_mode=True, grain_down=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0

        expected_base = 0
        for sel_i, expected_len in enumerate((64, 96, 192, 256, 384, 768, 1280, 1792)):
            assert h.grain_sel == sel_i
            await h.run_ticks(2, step_mode=True, step_in=True)
            await h.run_ticks(6, step_mode=True)
            expected_base += expected_len
            assert h.grain_base == expected_base
            if sel_i < 7:
                await h.run_ticks(2, step_mode=True, grain_up=True)
                await h.run_ticks(2, step_mode=True)

        # Extra grain_up pulses saturate cleanly at 7 (1792).
        await h.run_ticks(4, step_mode=True, grain_up=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 7
        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(6, step_mode=True)
        assert h.grain_base == expected_base + 1792


@cocotb.test()
async def cocotb_grain_size_shrink_wrap_and_trst(dut):
    """Verify shrinking `grain_sel` wraps `grain_off >= new_len` immediately and `t_reset` preserves `grain_sel`."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        # Advance 70 samples in default 256-sample grain (`grain_off >= 64`).
        await h.run_ticks(4, step_mode=True)
        await h.run_ticks(280, step_mode=True)
        assert h.grain_sel == 3 and h.grain_off >= 64

        # Shrink 3x down to grain_sel=0 (len=64 <= grain_off): must immediately wrap grain_off to 0.
        for _ in range(3):
            await h.run_ticks(2, step_mode=True, grain_down=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0 and h.grain_off < 64

        # t_reset clears (grain_base, grain_off) to (0, 0) while preserving grain_sel == 0.
        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_base == 64
        await h.run_ticks(4, step_mode=True, t_reset=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_base == 0 and h.grain_sel == 0


@cocotb.test()
async def cocotb_grain_size_both_high_chord_reset(dut):
    """Verify simultaneous and staggered `grain_up` + `grain_down` chords snap cleanly to default `3` (256)."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        for _ in range(3):
            await h.run_ticks(2, step_mode=True, grain_down=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 0

        # Pressing BOTH grain_up && grain_down simultaneously snaps immediately to 3 (256).
        await h.run_ticks(4, step_mode=True, grain_up=True, grain_down=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 3

        # Staggered chord: hold grain_up (3 -> 4), press grain_down while holding grain_up -> snaps to 3;
        # release grain_up first while holding grain_down -> stays at 3 (no spurious decrement).
        await h.run_ticks(4, step_mode=True, grain_up=True)
        await h.run_ticks(4, step_mode=True, grain_up=True, grain_down=True)
        await h.run_ticks(4, step_mode=True, grain_down=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 3

        # Verify step_in now steps by +256 (default).
        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(6, step_mode=True)
        assert h.grain_base == 256


@cocotb.test()
async def cocotb_grain_size_ena_flush_resets_default(dut):
    """Verify `ena 1 -> 0 -> 1` flush resets `grain_sel` cleanly back to default `3` (256)."""
    async with TransportHarness(dut, VARIANTS["ishikai"]) as h:
        await h.run_ticks(4, step_mode=True)
        for _ in range(2):
            await h.run_ticks(2, step_mode=True, grain_up=True)
            await h.run_ticks(2, step_mode=True)
        await h.run_ticks(4, step_mode=True)
        assert h.grain_sel == 5

        await h.adapter.set_ena(0)
        dut.step_mode.value = 0
        dut.step_in.value = 0
        dut.grain_up.value = 0
        dut.grain_down.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await Timer(500, unit="ns")
        assert h.dac.codes() == [0] * 8

        await h.adapter.set_ena(1)
        h.reset_golden_state()
        await h.run_ticks(4, step_mode=True)
        await h.run_ticks(2, step_mode=True, step_in=True)
        await h.run_ticks(6, step_mode=True)
        assert h.grain_sel == 3 and h.grain_base == 256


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
    """Verify `adc_mode=01` full 8-bit synth across Side A/B/Bonus at nominal, all-zero & all-ones 8b CVs."""
    p4 = (15, 0, 15, 0)
    p8 = (0x2A, 0x37, 0xA0, 0x81)
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b01) as h:
        h.set_knobs(p4)
        for vec_idx, vec_p8 in enumerate((p8, (0, 0, 0, 0), (255, 255, 255, 255))):
            h.set_knobs_8b(vec_p8)
            for side_idx, side in enumerate((0, 1, 2)):
                if side_idx == 0:
                    wait = _SETTLE_COLD_GCLK if vec_idx == 0 else _SETTLE_MIDRUN_GCLK
                else:
                    wait = 4
                await _wait_gclk_and_check_dacs(
                    h,
                    wait,
                    adc_mode=0b01,
                    params_4b=p4,
                    params_8b=vec_p8,
                    side=side,
                    check_frames=2,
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


async def _step_4b_hysteresis_sweep(
    h: TransportHarness, next_knobs: tuple[int, int, int, int], *, max_ticks: int = 24
) -> list[int]:
    """Wait for 4b ADC step wrap (`step_eff == 0`), stage `next_knobs`, and read committed DAC codes."""
    for _ in range(max_ticks):
        await RisingEdge(h.adapter.core_clk)
        await Timer(500, unit="ns")
        if h.adc.ladder_codes()[0] == 15:  # step_eff == 0
            break
    else:
        raise AssertionError("4-bit ADC ladder never reached step 0")
    h.set_knobs(next_knobs)
    # Sweep commits on the next rising edge and updates pcm on sample_tick (+4 ticks).
    for _ in range(5):
        await RisingEdge(h.adapter.core_clk)
    await Timer(500, unit="ns")
    return h.dac.codes()[:4]


async def _wait_8b_step0(dut, h: TransportHarness, *, max_ticks: int = 300) -> None:
    """Wait on `gclk_adc` until the 8-bit ADC ladder wraps to `step_eff == 0` (`ladder == 255`)."""
    assert h.adc8 is not None
    for _ in range(max_ticks):
        await RisingEdge(dut.u_dut.gclk_adc)
        await Timer(200, unit="ns")
        if h.adc8.ladder_codes()[0] == 255:  # step_eff == 0
            return
    raise AssertionError("8-bit ADC ladder never reached step 0")


async def _step_8b_hysteresis_sweep(
    dut,
    h: TransportHarness,
    next_knobs: tuple[int, int, int, int] | None = None,
    *,
    gclk_samples: int = 6,
) -> list[int]:
    """Advance to 8b ADC step wrap, optionally stage `next_knobs`, and read committed DAC codes."""
    await _wait_8b_step0(dut, h)
    if next_knobs is not None:
        h.set_knobs_8b(next_knobs)
    for _ in range(gclk_samples):
        await RisingEdge(h.adapter.core_clk)
    await Timer(500, unit="ns")
    return h.dac.codes()[:4]


@cocotb.test()
async def cocotb_adc_hysteresis_4b_dither_suppression(dut):
    """Verify 4-bit ADC 1-LSB digital hysteresis suppresses mid-scale alternating dither."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b10) as h:
        # Sweep 1 (cold start): commits [7, 8, 5, 10] immediately; stage 1-LSB dither for Sweep 2.
        h.set_knobs((7, 8, 5, 10))
        assert await _step_4b_hysteresis_sweep(h, (8, 7, 6, 9)) == [
            7 << 4,
            8 << 4,
            5 << 4,
            10 << 4,
        ]
        # Sweep 2 ([8, 7, 6, 9]): 1-LSB move holds [7, 8, 5, 10]; stage return dither for Sweep 3.
        assert await _step_4b_hysteresis_sweep(h, (7, 8, 5, 10)) == [
            7 << 4,
            8 << 4,
            5 << 4,
            10 << 4,
        ]
        # Sweep 3 ([7, 8, 5, 10]): alternating dither stays pinned at [7, 8, 5, 10].
        assert await _step_4b_hysteresis_sweep(h, (8, 7, 6, 9)) == [
            7 << 4,
            8 << 4,
            5 << 4,
            10 << 4,
        ]


@cocotb.test()
async def cocotb_adc_hysteresis_4b_steady_tracking(dut):
    """Verify 4-bit ADC hysteresis commits steady 1-LSB moves on 2nd sweep and >=2-LSB steps immediately."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b10) as h:
        # Sweep 1 (cold start): commits [0, 0, 15, 15]; stage 1st steady 1-LSB move for Sweep 2.
        h.set_knobs((0, 0, 15, 15))
        assert await _step_4b_hysteresis_sweep(h, (1, 1, 14, 14)) == [
            0 << 4,
            0 << 4,
            15 << 4,
            15 << 4,
        ]
        # Sweep 2 (1st consecutive [1, 1, 14, 14]): arms pending, holds [0, 0, 15, 15].
        assert await _step_4b_hysteresis_sweep(h, (1, 1, 14, 14)) == [
            0 << 4,
            0 << 4,
            15 << 4,
            15 << 4,
        ]
        # Sweep 3 (2nd consecutive [1, 1, 14, 14]): commits [1, 1, 14, 14]; stage large >=2-LSB step.
        assert await _step_4b_hysteresis_sweep(h, (7, 8, 5, 10)) == [
            1 << 4,
            1 << 4,
            14 << 4,
            14 << 4,
        ]
        # Sweep 4 (large step [7, 8, 5, 10]): bypasses pending and commits in 1 sweep.
        assert await _step_4b_hysteresis_sweep(h, (7, 8, 5, 10)) == [
            7 << 4,
            8 << 4,
            5 << 4,
            10 << 4,
        ]


@cocotb.test()
async def cocotb_adc_hysteresis_4b_rail_boundaries(dut):
    """Verify 4-bit ADC rail codes `0`/`15` commit immediately while off-rail `0<->1`/`14<->15` dither holds."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b10) as h:
        # Sweep 1 (cold start): commits [0, 1, 14, 15]; stage [1, 0, 15, 14] for Sweep 2.
        h.set_knobs((0, 1, 14, 15))
        assert await _step_4b_hysteresis_sweep(h, (1, 0, 15, 14)) == [
            0 << 4,
            1 << 4,
            14 << 4,
            15 << 4,
        ]
        # Sweep 2: ch1/ch2 snap to rails 0/15 immediately; ch0/ch3 hold 0/15.
        assert await _step_4b_hysteresis_sweep(h, (0, 1, 14, 15)) == [
            0 << 4,
            0 << 4,
            15 << 4,
            15 << 4,
        ]
        # Sweep 3 ([0, 1, 14, 15]): alternating rail dither stays pinned at [0, 0, 15, 15].
        assert await _step_4b_hysteresis_sweep(h, (1, 1, 14, 14)) == [
            0 << 4,
            0 << 4,
            15 << 4,
            15 << 4,
        ]
        # Sweep 4 ([1, 1, 14, 14]): 2nd consecutive off-rail move for ch1/ch2 commits [1, 14]; ch0/ch3 hold.
        assert await _step_4b_hysteresis_sweep(h, (1, 1, 14, 14)) == [
            0 << 4,
            1 << 4,
            14 << 4,
            15 << 4,
        ]


@cocotb.test()
async def cocotb_adc_hysteresis_8b_dither_suppression(dut):
    """Verify 8-bit ADC 1-LSB digital hysteresis suppresses 0/1, 127/128, and 254/255 alternating dither."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b11) as h:
        h.set_knobs((10, 2, 10, 0))
        h.set_knobs_8b((0, 127, 128, 255))
        # Wait for 2-FF adc_mode_sync[0] to start Sweep 1 at step 0, then complete Sweep 1.
        await _wait_8b_step0(dut, h)
        assert await _step_8b_hysteresis_sweep(dut, h, (1, 128, 127, 254)) == [0, 127, 128, 255]
        # Sweep 2 (1-LSB dither): holds [0, 127, 128, 255]; stage return dither for Sweep 3.
        assert await _step_8b_hysteresis_sweep(dut, h, (0, 127, 128, 255)) == [0, 127, 128, 255]
        # Sweep 3 (return): alternating dither stays pinned at [0, 127, 128, 255].
        assert await _step_8b_hysteresis_sweep(dut, h) == [0, 127, 128, 255]


@cocotb.test()
async def cocotb_adc_hysteresis_8b_steady_tracking(dut):
    """Verify 8-bit ADC hysteresis holds 1st steady 1-LSB sweep and commits on 2nd consecutive sweep."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b11) as h:
        h.set_knobs((10, 2, 10, 0))
        h.set_knobs_8b((0, 127, 128, 255))
        await _wait_8b_step0(dut, h)
        # Sweep 1 commits [0, 127, 128, 255]; stage 1st steady 1-LSB move [1, 128, 127, 254].
        assert await _step_8b_hysteresis_sweep(dut, h, (1, 128, 127, 254)) == [0, 127, 128, 255]
        # Sweep 2 (1st consecutive): arms pending, holds [0, 127, 128, 255].
        assert await _step_8b_hysteresis_sweep(dut, h, (1, 128, 127, 254)) == [0, 127, 128, 255]
        # Sweep 3 (2nd consecutive): commits [1, 128, 127, 254].
        assert await _step_8b_hysteresis_sweep(dut, h) == [1, 128, 127, 254]


@cocotb.test()
async def cocotb_adc_hysteresis_8b_rail_boundaries(dut):
    """Verify 8-bit ADC rail escapes (`0`/`255`) commit in 1 sweep while 1-LSB off-rail moves hold."""
    async with TransportHarness(dut, VARIANTS["ishikai"], adc_mode=0b11) as h:
        h.set_knobs((10, 2, 10, 0))
        h.set_knobs_8b((1, 128, 127, 254))
        await _wait_8b_step0(dut, h)
        # Sweep 1 (cold start): commits [1, 128, 127, 254]; stage rail escape [0, 0, 255, 255].
        assert await _step_8b_hysteresis_sweep(dut, h, (0, 0, 255, 255)) == [1, 128, 127, 254]
        # Sweep 2 (rail escape): commits [0, 0, 255, 255] immediately in 1 sweep; stage 1-LSB off-rail.
        assert await _step_8b_hysteresis_sweep(dut, h, (1, 1, 254, 254)) == [0, 0, 255, 255]
        # Sweep 3 (1-LSB off-rail): holds pinned at [0, 0, 255, 255].
        assert await _step_8b_hysteresis_sweep(dut, h) == [0, 0, 255, 255]


def test_ishikai_reset_and_standby() -> None:
    """Verify `rst_n=0` clamp, `ena=0 -> 1` resume, and mid-run `rst_n=0 -> 1` recovery for ISHI-KAI."""
    run_reset_and_standby("ishikai")


def test_ishikai_end_to_end_mixed_signal() -> None:
    """Verify end-to-end digital mixed-signal sweep, CV toggles, standby & reset for ISHI-KAI."""
    run_end_to_end_mixed_signal("ishikai")


def test_ishikai_transport() -> None:
    """Verify all 7 transport control & CDC corner-case tests for ISHI-KAI."""
    run_transport("ishikai")


def test_ishikai_ties_and_div250() -> None:
    """Verify ISHI-KAI tie outputs, `/25`+`/250` half-phase clock gates, quiet/active/flush & sync clear."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter=(
            "cocotb_(standby_ties_and_clamp|div250_quiet_when_disabled|"
            "div250_active_and_flush|ena_flush_clears_syncs|"
            "async_rst_n_during_clk_high_and_subcycle_ena_flush|"
            "reset_wakeup_held_high_suppressed)"
        ),
        min_tests=6,
    )


def test_ishikai_sides_and_dmm() -> None:
    """Verify ISHI-KAI 2-FF `side[1:0]` Side A/B/Bonus/DMM bank switching & DMM staircase."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter="cocotb_(sides_and_live_lut_sweep|step_in_dmm_staircase)",
        min_tests=2,
    )


def test_ishikai_grain_size() -> None:
    """Verify ISHI-KAI `grain_up`/`grain_down` 8-step table, loop wrap, both-HIGH reset & flush."""
    run_cocotb_test(
        "ishikai",
        test_module="ishikai.test_ishikai_cocotb",
        test_filter="cocotb_grain_size_",
        min_tests=5,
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
        min_tests=6,
    )


def test_ishikai_wav() -> None:
    """Render and golden-verify 24-track digital 8 kHz WAVs for ISHI-KAI."""
    run_wav("ishikai")


def test_ishikai_wav_param_sweep() -> None:
    """Render and golden-verify 24-track CV-step parameter-transition 8 kHz WAVs for ISHI-KAI."""
    run_wav_param_sweep("ishikai")
