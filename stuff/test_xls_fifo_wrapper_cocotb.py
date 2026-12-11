# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Standalone cocotb + pytest unit tests for `stuff/xls_fifo_wrapper.v`."""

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
FIFO_WRAPPER_V = STUFF_DIR / "xls_fifo_wrapper.v"


async def _reset_dut(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst.value = 1
    dut.push_valid.value = 0
    dut.push_data.value = 0
    dut.pop_ready.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst.value = 0
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")


@cocotb.test()
async def cocotb_depth0_bypass(dut):
    """Verify `Depth=0, EnableBypass=1` is pure zero-latency combinational pass-through."""
    await _reset_dut(dut)

    for pv in (0, 1):
        for pr in (0, 1):
            for data in (0x00, 0x5A, 0xA5, 0xFF):
                dut.push_valid.value = pv
                dut.pop_ready.value = pr
                dut.push_data.value = data
                await Timer(1, unit="ns")
                assert int(dut.pop_valid.value) == pv
                assert int(dut.push_ready.value) == pr
                assert int(dut.pop_data.value) == data


@cocotb.test()
async def cocotb_depth1_bypass(dut):
    """Verify `Depth=1, EnableBypass=1` cut-through when empty, buffering on stall, and drain."""
    await _reset_dut(dut)
    assert int(dut.push_ready.value) == 1
    assert int(dut.pop_valid.value) == 0

    # Empty bypass cut-through: push_valid=1 & pop_ready=1 -> zero-cycle pop_data, stays empty.
    dut.push_valid.value = 1
    dut.push_data.value = 0x3C
    dut.pop_ready.value = 1
    await Timer(1, unit="ns")
    assert int(dut.pop_valid.value) == 1
    assert int(dut.pop_data.value) == 0x3C
    await RisingEdge(dut.clk)
    dut.push_valid.value = 0
    dut.pop_ready.value = 0
    await Timer(1, unit="ns")
    assert int(dut.pop_valid.value) == 0

    # Push with pop_ready=0 stores into register; full slot blocks push when pop_ready=0.
    dut.push_valid.value = 1
    dut.push_data.value = 0x11
    dut.pop_ready.value = 0
    await RisingEdge(dut.clk)
    dut.push_valid.value = 0
    await Timer(1, unit="ns")
    assert int(dut.pop_valid.value) == 1
    assert int(dut.pop_data.value) == 0x11
    assert int(dut.push_ready.value) == 0

    # Simultaneous pop & push while full (RegisterPushOutputs=0) replaces stored slot cleanly.
    dut.push_valid.value = 1
    dut.push_data.value = 0x22
    dut.pop_ready.value = 1
    await Timer(1, unit="ns")
    assert int(dut.push_ready.value) == 1
    assert int(dut.pop_data.value) == 0x11
    await RisingEdge(dut.clk)
    dut.push_valid.value = 0
    dut.pop_ready.value = 0
    await Timer(1, unit="ns")
    assert int(dut.pop_valid.value) == 1
    assert int(dut.pop_data.value) == 0x22

    # Drain last item -> empty.
    dut.pop_ready.value = 1
    await RisingEdge(dut.clk)
    dut.pop_ready.value = 0
    await Timer(1, unit="ns")
    assert int(dut.pop_valid.value) == 0
    assert int(dut.push_ready.value) == 1


@cocotb.test()
async def cocotb_depth1_reg_push(dut):
    """Verify `Depth=1, EnableBypass=0, RegisterPushOutputs=1` holds `push_ready` registered."""
    await _reset_dut(dut)
    assert int(dut.push_ready.value) == 1
    assert int(dut.pop_valid.value) == 0

    # Push 0x77 into empty slot (no bypass -> pop_valid stays 0 until posedge).
    dut.push_valid.value = 1
    dut.push_data.value = 0x77
    dut.pop_ready.value = 1
    await Timer(1, unit="ns")
    assert int(dut.pop_valid.value) == 0
    await RisingEdge(dut.clk)
    dut.push_valid.value = 0
    await Timer(1, unit="ns")
    # Registered push_ready must stay 0 even when pop_ready=1 while full.
    assert int(dut.pop_valid.value) == 1
    assert int(dut.pop_data.value) == 0x77
    assert int(dut.push_ready.value) == 0

    # Pop frees slot on posedge.
    await RisingEdge(dut.clk)
    dut.pop_ready.value = 0
    await Timer(1, unit="ns")
    assert int(dut.pop_valid.value) == 0
    assert int(dut.push_ready.value) == 1


@cocotb.test()
async def cocotb_depth_n_ring_buffer(dut):
    """Verify `Depth=3` ring buffer ordering, full/empty backpressure, wrap-around, and reset."""
    await _reset_dut(dut)
    assert int(dut.push_ready.value) == 1
    assert int(dut.pop_valid.value) == 0

    # Fill 3 entries (non-power-of-2 depth exercises modulo wrap).
    for val in (0xA1, 0xB2, 0xC3):
        dut.push_valid.value = 1
        dut.push_data.value = val
        dut.pop_ready.value = 0
        await Timer(1, unit="ns")
        assert int(dut.push_ready.value) == 1
        await RisingEdge(dut.clk)
    dut.push_valid.value = 0
    await Timer(1, unit="ns")
    assert int(dut.push_ready.value) == 0
    assert int(dut.pop_valid.value) == 1
    assert int(dut.pop_data.value) == 0xA1

    # Pop 2 entries, then push 2 more to wrap wr_ptr & rd_ptr across Depth=3 boundary.
    popped = []
    dut.pop_ready.value = 1
    for _ in range(2):
        await Timer(1, unit="ns")
        assert int(dut.pop_valid.value) == 1
        popped.append(int(dut.pop_data.value))
        await RisingEdge(dut.clk)
    dut.pop_ready.value = 0
    assert popped == [0xA1, 0xB2]

    for val in (0xD4, 0xE5):
        dut.push_valid.value = 1
        dut.push_data.value = val
        await Timer(1, unit="ns")
        assert int(dut.push_ready.value) == 1
        await RisingEdge(dut.clk)
    dut.push_valid.value = 0
    await Timer(1, unit="ns")
    assert int(dut.push_ready.value) == 0

    # Drain all 3 remaining entries and verify exact FIFO order.
    rest = []
    dut.pop_ready.value = 1
    for _ in range(3):
        await Timer(1, unit="ns")
        assert int(dut.pop_valid.value) == 1
        rest.append(int(dut.pop_data.value))
        await RisingEdge(dut.clk)
    dut.pop_ready.value = 0
    await Timer(1, unit="ns")
    assert rest == [0xC3, 0xD4, 0xE5]
    assert int(dut.pop_valid.value) == 0
    assert int(dut.push_ready.value) == 1

    # Push 1 item then assert synchronous reset -> clears cleanly.
    dut.push_valid.value = 1
    dut.push_data.value = 0x99
    await RisingEdge(dut.clk)
    dut.push_valid.value = 0
    dut.rst.value = 1
    await RisingEdge(dut.clk)
    dut.rst.value = 0
    await Timer(1, unit="ns")
    assert int(dut.pop_valid.value) == 0
    assert int(dut.push_ready.value) == 1


def _run_fifo(
    tmp_path: Path,
    *,
    tag: str,
    parameters: dict[str, int],
    test_filter: str,
) -> None:
    sim = os.environ.get("SIM", "verilator")
    build_dir = tmp_path / f"build_{tag}"
    runner = get_runner(sim)
    runner.build(
        sources=[FIFO_WRAPPER_V],
        hdl_toplevel="xls_fifo_wrapper",
        parameters=parameters,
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
            hdl_toplevel="xls_fifo_wrapper",
            hdl_toplevel_lang="verilog",
            test_module="stuff.test_xls_fifo_wrapper_cocotb",
            test_filter=test_filter,
            build_dir=build_dir,
            extra_env=env,
        )
    num_tests, num_failed = get_results(results_xml)
    assert num_tests >= 1 and num_failed == 0


def test_xls_fifo_wrapper_depth0_bypass(tmp_path: Path) -> None:
    """Verify `Depth=0, EnableBypass=1` zero-FF pass-through."""
    _run_fifo(
        tmp_path,
        tag="d0_bypass",
        parameters={
            "Width": 8,
            "Depth": 0,
            "EnableBypass": 1,
            "RegisterPushOutputs": 0,
            "RegisterPopOutputs": 0,
        },
        test_filter="cocotb_depth0_bypass",
    )


def test_xls_fifo_wrapper_depth1_bypass(tmp_path: Path) -> None:
    """Verify `Depth=1, EnableBypass=1` cut-through and buffering."""
    _run_fifo(
        tmp_path,
        tag="d1_bypass",
        parameters={
            "Width": 8,
            "Depth": 1,
            "EnableBypass": 1,
            "RegisterPushOutputs": 0,
            "RegisterPopOutputs": 0,
        },
        test_filter="cocotb_depth1_bypass",
    )


def test_xls_fifo_wrapper_depth1_reg_push(tmp_path: Path) -> None:
    """Verify `Depth=1, EnableBypass=0, RegisterPushOutputs=1`."""
    _run_fifo(
        tmp_path,
        tag="d1_regpush",
        parameters={
            "Width": 8,
            "Depth": 1,
            "EnableBypass": 0,
            "RegisterPushOutputs": 1,
            "RegisterPopOutputs": 0,
        },
        test_filter="cocotb_depth1_reg_push",
    )


def test_xls_fifo_wrapper_depth3_reg_io(tmp_path: Path) -> None:
    """Verify `Depth=3, EnableBypass=0, RegisterPushOutputs=1, RegisterPopOutputs=1` ring buffer."""
    _run_fifo(
        tmp_path,
        tag="d3_regio",
        parameters={
            "Width": 8,
            "Depth": 3,
            "EnableBypass": 0,
            "RegisterPushOutputs": 1,
            "RegisterPopOutputs": 1,
        },
        test_filter="cocotb_depth_n_ring_buffer",
    )
