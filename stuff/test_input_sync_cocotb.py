# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Standalone cocotb + pytest unit tests for `stuff/input_sync.v`."""

from __future__ import annotations

import os
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer
from cocotb_tools.check_results import get_results
from cocotb_tools.runner import get_runner
import pytest

from stuff.runner import patched_environ

pytestmark = pytest.mark.cocotb

STUFF_DIR = Path(__file__).resolve().parent
REPO_ROOT = STUFF_DIR.parent
INPUT_SYNC_V = STUFF_DIR / "input_sync.v"


async def _reset_dut(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst.value = 1
    dut.tick_en.value = 0
    dut.async_in.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst.value = 0
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")


async def _step(dut, *, async_in: int = 0, tick_en: int = 0) -> tuple[int, int, int]:
    """Drive inputs, advance one clock edge, and sample `(sync_level, sync_edge, sync_stretched)`."""
    dut.async_in.value = async_in
    dut.tick_en.value = tick_en
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")
    return (
        int(dut.sync_level.value),
        int(dut.sync_edge.value),
        int(dut.sync_stretched.value),
    )


@cocotb.test()
async def cocotb_2ff_sync_latency(dut):
    """Verify exact 2-clock CDC latency on `sync_level` and synchronous reset clearing."""
    await _reset_dut(dut)
    assert (int(dut.sync_level.value), int(dut.sync_edge.value), int(dut.sync_stretched.value)) == (
        0,
        0,
        0,
    )

    # Cycle 1: async_in=1 enters ff0, ff1 still 0.
    assert await _step(dut, async_in=1) == (0, 0, 0)
    # Cycle 2: ff1 rises -> sync_level=1, sync_edge=1, sync_stretched=1.
    assert await _step(dut, async_in=1) == (1, 1, 1)

    # Synchronous reset clears all flops immediately on the next rising edge.
    dut.rst.value = 1
    assert await _step(dut, async_in=1) == (0, 0, 0)


@cocotb.test()
async def cocotb_short_pulse_stretch_and_clear(dut):
    """Verify a narrow 1-clock pulse between `tick_en` pulses stretches until `tick_en`, then clears."""
    await _reset_dut(dut)

    # Narrow 1-clock pulse arrives mid-window (tick_en=0).
    assert await _step(dut, async_in=1, tick_en=0) == (0, 0, 0)
    assert await _step(dut, async_in=0, tick_en=0) == (1, 1, 1)  # ff1=1, rising=1
    assert await _step(dut, async_in=0, tick_en=0) == (0, 1, 1)  # ff1=0, pend=1 holds both HIGH
    assert await _step(dut, async_in=0, tick_en=0) == (0, 1, 1)  # still held before tick_en

    # Core consumes outputs on tick_en=1; pend clears on this edge so next cycle is LOW.
    assert await _step(dut, async_in=0, tick_en=1) == (0, 0, 0)
    assert await _step(dut, async_in=0, tick_en=0) == (0, 0, 0)


@cocotb.test()
async def cocotb_held_high_single_rising_edge(dut):
    """Verify holding `async_in` HIGH across multiple ticks fires `sync_edge` once while `sync_stretched` stays HIGH."""
    await _reset_dut(dut)

    # Hold async_in=1 continuously through 2 tick_en windows.
    assert await _step(dut, async_in=1, tick_en=0) == (0, 0, 0)
    assert await _step(dut, async_in=1, tick_en=0) == (1, 1, 1)  # rising=1
    assert await _step(dut, async_in=1, tick_en=0) == (1, 1, 1)  # pend=1

    # First tick_en clears pend -> sync_edge drops to 0 while sync_level & sync_stretched stay 1.
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)
    assert await _step(dut, async_in=1, tick_en=0) == (1, 0, 1)
    # Second tick_en sees no second rising edge.
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)

    # Dropping LOW and rising again arms a fresh single rising edge.
    assert await _step(dut, async_in=0, tick_en=0) == (1, 0, 1)
    assert await _step(dut, async_in=0, tick_en=0) == (0, 0, 0)
    assert await _step(dut, async_in=1, tick_en=0) == (0, 0, 0)
    assert await _step(dut, async_in=1, tick_en=0) == (1, 1, 1)


@cocotb.test()
async def cocotb_level_only_mode(dut):
    """Verify `PULSE_STRETCH=0` tracks 2-FF `sync_level == sync_stretched` with `sync_edge` tied low."""
    await _reset_dut(dut)

    assert await _step(dut, async_in=1, tick_en=0) == (0, 0, 0)
    assert await _step(dut, async_in=0, tick_en=0) == (1, 0, 1)
    # Without stretching, narrow pulse drops back to 0 immediately on next clock.
    assert await _step(dut, async_in=0, tick_en=0) == (0, 0, 0)


async def _reset_with_async_in(dut, *, async_in: int) -> None:
    """Reset DUT while holding `async_in` at a fixed level, then deassert `rst` before the 1st tick."""
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst.value = 1
    dut.tick_en.value = 0
    dut.async_in.value = async_in
    await ClockCycles(dut.clk, 3)
    await Timer(1, unit="ns")
    assert (int(dut.sync_level.value), int(dut.sync_edge.value), int(dut.sync_stretched.value)) == (
        0,
        0,
        0,
    )
    dut.rst.value = 0


@cocotb.test()
async def cocotb_legacy_reset_high_emits_edge(dut):
    """Verify `SUPPRESS_RESET_EDGE=0` preserves legacy behavior (held-HIGH across reset emits 1 edge)."""
    await _reset_with_async_in(dut, async_in=1)

    # Tick 1: ff0=1, ff1=0.
    assert await _step(dut, async_in=1, tick_en=0) == (0, 0, 0)
    # Tick 2: ff1=1, prev=0 -> legacy mode emits 1 rising edge.
    assert await _step(dut, async_in=1, tick_en=0) == (1, 1, 1)
    # Tick 3: tick_en clears pend, held HIGH stays quiet thereafter.
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)


@cocotb.test()
async def cocotb_suppress_reset_edge_held_high(dut):
    """Verify `SUPPRESS_RESET_EDGE=1` emits 0 spurious edges when held HIGH across reset, then tracks 1->0->1."""
    await _reset_with_async_in(dut, async_in=1)

    # Hold async_in=1 across reset release with both tick_en=0 and tick_en=1: zero spurious edges.
    assert await _step(dut, async_in=1, tick_en=0) == (0, 0, 0)  # tick 1: ff0=1, arm=1
    assert await _step(dut, async_in=1, tick_en=0) == (1, 0, 1)  # tick 2: arm=2 -> masked
    assert await _step(dut, async_in=1, tick_en=0) == (1, 0, 1)  # tick 3: arm=3, pend=0
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)  # tick 4: remains quiet

    # Drop LOW (1 -> 0) and then rise HIGH (0 -> 1): emits exactly 1 rising edge.
    assert await _step(dut, async_in=0, tick_en=0) == (1, 0, 1)
    assert await _step(dut, async_in=0, tick_en=0) == (0, 0, 0)
    assert await _step(dut, async_in=1, tick_en=0) == (0, 0, 0)
    assert await _step(dut, async_in=1, tick_en=0) == (1, 1, 1)  # real rising edge!
    assert await _step(dut, async_in=1, tick_en=0) == (1, 1, 1)  # stretched until tick_en
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)  # cleared on tick_en
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)

    # Mid-run synchronous reset while async_in=1 is still held HIGH re-arms cleanly (0 spurious edges).
    dut.rst.value = 1
    assert await _step(dut, async_in=1, tick_en=1) == (0, 0, 0)
    dut.rst.value = 0
    assert await _step(dut, async_in=1, tick_en=1) == (0, 0, 0)
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)
    assert await _step(dut, async_in=1, tick_en=1) == (1, 0, 1)


@cocotb.test()
async def cocotb_suppress_reset_edge_low_then_rise(dut):
    """Verify `SUPPRESS_RESET_EDGE=1` captures the earliest post-reset `0 -> 1` edge cleanly."""
    await _reset_with_async_in(dut, async_in=0)

    # Tick 1 samples initial LOW (arm=1); Tick 2 sees earliest possible 0->1 narrow pulse (arm=2).
    assert await _step(dut, async_in=0, tick_en=0) == (0, 0, 0)
    assert await _step(dut, async_in=1, tick_en=0) == (0, 0, 0)
    # Tick 3: ff1=1, prev=0, arm=3 (armed!) -> real rising edge emitted on exact cycle!
    assert await _step(dut, async_in=0, tick_en=0) == (1, 1, 1)
    # Tick 4: pend holds narrow pulse stretched until tick_en.
    assert await _step(dut, async_in=0, tick_en=0) == (0, 1, 1)
    assert await _step(dut, async_in=0, tick_en=1) == (0, 0, 0)


def _run_input_sync(
    tmp_path: Path,
    *,
    pulse_stretch: int,
    suppress_reset_edge: int = 0,
    test_filter: str,
    min_tests: int,
) -> None:
    sim = os.environ.get("SIM", "verilator")
    build_dir = tmp_path / f"build_ps{pulse_stretch}_sre{suppress_reset_edge}"
    runner = get_runner(sim)
    runner.build(
        sources=[INPUT_SYNC_V],
        hdl_toplevel="input_sync",
        parameters={
            "PULSE_STRETCH": pulse_stretch,
            "SUPPRESS_RESET_EDGE": suppress_reset_edge,
        },
        timescale=("1ns", "1ps"),
        build_dir=build_dir,
        always=True,
    )
    env = {
        "PYTHONPATH": (
            f"{REPO_ROOT}{os.pathsep}{os.environ['PYTHONPATH']}"
            if os.environ.get("PYTHONPATH")
            else str(REPO_ROOT)
        )
    }
    env_overrides = {**env, "COCOTB_TEST_FILTER": test_filter}
    with patched_environ(env_overrides, unset=("COCOTB_TEST_FILTER",)):
        results_xml = get_runner(sim).test(
            hdl_toplevel="input_sync",
            hdl_toplevel_lang="verilog",
            test_module="stuff.test_input_sync_cocotb",
            test_filter=test_filter,
            build_dir=build_dir,
            extra_env=env,
        )
    num_tests, num_failed = get_results(results_xml)
    assert num_tests >= min_tests and num_failed == 0


def test_input_sync_pulse_stretch(tmp_path: Path) -> None:
    """Run all default PULSE_STRETCH=1, SUPPRESS_RESET_EDGE=0 cocotb unit tests on `stuff/input_sync.v`."""
    _run_input_sync(
        tmp_path,
        pulse_stretch=1,
        suppress_reset_edge=0,
        test_filter=(
            "cocotb_(2ff_sync_latency|short_pulse_stretch_and_clear|"
            "held_high_single_rising_edge|legacy_reset_high_emits_edge)"
        ),
        min_tests=4,
    )


def test_input_sync_suppress_reset_edge(tmp_path: Path) -> None:
    """Run PULSE_STRETCH=1, SUPPRESS_RESET_EDGE=1 cocotb unit tests on `stuff/input_sync.v`."""
    _run_input_sync(
        tmp_path,
        pulse_stretch=1,
        suppress_reset_edge=1,
        test_filter=(
            "cocotb_(2ff_sync_latency|short_pulse_stretch_and_clear|"
            "held_high_single_rising_edge|suppress_reset_edge_held_high|"
            "suppress_reset_edge_low_then_rise)"
        ),
        min_tests=5,
    )


def test_input_sync_level_only(tmp_path: Path) -> None:
    """Run PULSE_STRETCH=0 cocotb unit test on `stuff/input_sync.v`."""
    _run_input_sync(
        tmp_path,
        pulse_stretch=0,
        suppress_reset_edge=0,
        test_filter="cocotb_level_only_mode",
        min_tests=1,
    )
