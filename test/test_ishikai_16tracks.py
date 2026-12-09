# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Cocotb + pytest RTL tests for 16-track `MegaBytebeatIshikai16` (`ishikai/ishikai_megabytebeat.x`)."""

from __future__ import annotations

import os
from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer
from cocotb_tools.runner import get_runner

TEST_DIR = Path(__file__).resolve().parent
if str(TEST_DIR) not in sys.path:
    sys.path.insert(0, str(TEST_DIR))

from analog_model import R2RAdcModel, R2RDacModel  # noqa: E402
from formulas import eval_tracks_16  # noqa: E402

REPO_ROOT = TEST_DIR.parent
SRC_DIR = REPO_ROOT / "src"

_INIT_PARAMS = (10, 2, 10, 0)


def _pack_sel(sels: tuple[int, int, int, int, int]) -> int:
    val = 0
    for i, s in enumerate(sels):
        val |= (s & 0xF) << (4 * i)
    return val


def _unpack_pcm(pcm_bus: int) -> list[int]:
    return [(pcm_bus >> (8 * i)) & 0xFF for i in range(16)]


class _Core16Harness:
    """Bit-exact golden-checked harness for `MegaBytebeatIshikai16`."""

    def __init__(self, dut) -> None:
        self.dut = dut
        self.adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=5.0)
        self.dac = R2RDacModel(dut, expected_channels=5, vdd=5.0)
        self.tick = 0
        self.t = 0
        self._active_params = _INIT_PARAMS
        self._in_flight_params = _INIT_PARAMS
        self._sweep_params = _INIT_PARAMS
        self._held_pcm = [0] * 16

    async def __aenter__(self) -> _Core16Harness:
        cocotb.start_soon(Clock(self.dut.clk, 100, unit="ns").start())
        assert self.dac.channels == 5

        self.dut.rst.value = 1
        self.dut.en.value = 1
        self.dut.step_in.value = 0
        self.dut.step_mode.value = 0
        self.dut.t_rst.value = 0
        self.dut.ua_in.value = 0
        self.dut.dac_sel.value = _pack_sel((0, 1, 2, 3, 4))
        self.adc.set_codes(list(_INIT_PARAMS))

        for _ in range(4):
            await RisingEdge(self.dut.clk)
        await FallingEdge(self.dut.clk)
        self.dut.rst.value = 0
        self.adc.start()
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        self.adc.stop()

    def set_knobs(self, params: tuple[int, int, int, int]) -> None:
        self._sweep_params = params
        self.adc.set_codes(list(params))

    async def tick_once(
        self,
        *,
        sels: tuple[int, int, int, int, int],
        en: bool = True,
        step_in: bool = False,
        step_mode: bool = False,
        t_rst: bool = False,
    ) -> tuple[list[int], list[int]]:
        """Drive inputs for 1 clock, verify all 16 PCM outputs and 5 DAC codes, and advance state."""
        self.dut.en.value = 1 if en else 0
        self.dut.step_in.value = 1 if step_in else 0
        self.dut.step_mode.value = 1 if step_mode else 0
        self.dut.t_rst.value = 1 if t_rst else 0
        self.dut.dac_sel.value = _pack_sel(sels)
        await Timer(10, unit="ns")

        got_pcm = _unpack_pcm(int(self.dut.pcm_bus.value))
        got_dacs = self.dac.codes()
        exp_dacs = [self._held_pcm[s] for s in sels] if en else [0] * 5
        assert got_pcm == self._held_pcm, (
            f"PCM mismatch at tick={self.tick} t=0x{self.t:08x}: "
            f"got {got_pcm}, expected {self._held_pcm}"
        )
        assert got_dacs == exp_dacs, (
            f"5-DAC mismatch at tick={self.tick} t=0x{self.t:08x}: "
            f"got {got_dacs}, expected {exp_dacs}"
        )

        await RisingEdge(self.dut.clk)
        await FallingEdge(self.dut.clk)

        # Mirror unified MegaBytebeat<16, 5, true, false> state transition:
        #   - tick 0 starts capturing sweep 0; tick 16 latches sweep 0 & starts sweep 1, etc.
        #   - sample_tick (phase 3) latches all 16 PCM outputs
        if (self.tick % 16) == 0:
            if self.tick > 0:
                self._active_params = self._in_flight_params
            self._in_flight_params = self._sweep_params

        sample_tick = (self.tick % 4) == 3
        if sample_tick:
            self._held_pcm = eval_tracks_16(self.t, *self._active_params)

        if t_rst:
            self.t = 0
        elif step_mode:
            grain = ((self.t >> 8) + (1 if step_in else 0)) & 0xFFFFFF
            osc = ((self.t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
            self.t = (grain << 8) | osc
        else:
            self.t = (self.t + (1 if sample_tick else 0)) & 0xFFFFFFFF

        self.tick += 1
        return got_pcm, got_dacs


@cocotb.test()
async def cocotb_all_16_tracks_and_live_lut_sweep(dut):
    """Select all 16 tracks across 5 DACs and verify live ADC LUT sweeps."""
    banks: list[tuple[int, int, int, int, int]] = [
        (0, 1, 2, 3, 4),
        (5, 6, 7, 8, 9),
        (10, 11, 12, 13, 14),
        (15, 0, 1, 3, 7),
    ]
    async with _Core16Harness(dut) as h:
        # Frames 0..3 (ticks 0..15): play init params 0x0a2a while sweeping knobs [5, 1, 3, 2].
        h.set_knobs((5, 1, 3, 2))
        for frame in range(4):
            sel = banks[frame % 4]
            for _ in range(4):
                await h.tick_once(sels=sel)

        # Frames 4..7 (ticks 16..31): play [5, 1, 3, 2] while sweeping [15, 0, 15, 0] (m0=255, m1=511).
        h.set_knobs((15, 0, 15, 0))
        for frame in range(4):
            sel = banks[frame % 4]
            for _ in range(4):
                await h.tick_once(sels=sel)

        # Frames 8..11 (ticks 32..47): play [15, 0, 15, 0] across all 16 tracks.
        for frame in range(4):
            sel = banks[frame % 4]
            for _ in range(4):
                await h.tick_once(sels=sel)

        # One extra tick to observe frame 11's latched outputs.
        await h.tick_once(sels=banks[3])


@cocotb.test()
async def cocotb_transport_step_and_t_rst(dut):
    """Verify `step_mode` / `step_in` grain stepping and `t_rst` soft reset on all 16 tracks."""
    sel = (1, 2, 7, 13, 15)
    async with _Core16Harness(dut) as h:
        # Frame 0: assert step_in on tick 1 while step_mode=1 -> grain increments to 1,
        # sample_tick evaluates t=0x0100 and advances to t=0x0101.
        for cyc in range(4):
            await h.tick_once(sels=sel, step_mode=True, step_in=(cyc == 1))
        assert h.t == 0x0101

        # Frame 1: evaluates t=0x0101 and advances to t=0x0102.
        for _ in range(4):
            await h.tick_once(sels=sel, step_mode=True)
        assert h.t == 0x0102

        # Assert t_rst=1 on phase 0 -> resets t to 0 cleanly; resume free-run.
        await h.tick_once(sels=sel, t_rst=True)
        assert h.t == 0
        for _ in range(7):
            await h.tick_once(sels=sel)
        assert h.t == 2


@cocotb.test()
async def cocotb_standby_en_clamps_dacs(dut):
    """Verify `en=0` clamps all 5 R-2R DACs to 0 while `en=1` restores active output."""
    sel = (2, 7, 9, 13, 15)
    async with _Core16Harness(dut) as h:
        # Advance 12 ticks (t=2, track 2 non-zero) so held_pcm is active.
        for _ in range(12):
            await h.tick_once(sels=sel, en=True)
        pcm_on, dacs_on = await h.tick_once(sels=sel, en=True)
        exp_on = [pcm_on[s] for s in sel]
        assert any(v != 0 for v in exp_on)
        assert dacs_on == exp_on

        _, dacs_off = await h.tick_once(sels=sel, en=False)
        assert dacs_off == [0, 0, 0, 0, 0]


def _resolve_rtl(env_var: str, default_path: Path) -> Path:
    path = Path(os.environ.get(env_var, str(default_path)))
    if not path.is_file():
        raise FileNotFoundError(f"Missing {path} (generate XLS RTL first or set {env_var})")
    return path


def test_ishikai_16tracks(tmp_path: Path) -> None:
    """Run cocotb RTL tests for 16-track `MegaBytebeatIshikai16`."""
    sim = os.environ.get("SIM", "verilator")
    core_v = _resolve_rtl("ISHIKAI16_CORE_RTL", SRC_DIR / "megabytebeat16.v")

    runner = get_runner(sim)
    build_dir = tmp_path / "build"
    runner.build(
        sources=[
            TEST_DIR / "tb_ishikai_16tracks.v",
            core_v,
            SRC_DIR / "sc_adc_ramp_1ch_4b.v",
            SRC_DIR / "r2r_ladder_4bit_sum.v",
            SRC_DIR / "sc_r2r_dac_8bit.v",
            SRC_DIR / "r2r_ladder_8bit.v",
        ],
        defines={"SIM": 1},
        build_args=["--comp-limit-syms", "256"] if sim == "verilator" else [],
        hdl_toplevel="ishikai16_tb",
        timescale=("1ns", "1ps"),
        build_dir=build_dir,
        always=True,
    )
    runner.test(
        hdl_toplevel="ishikai16_tb",
        test_module="test_ishikai_16tracks",
        build_dir=build_dir,
        extra_env={"PYTHONPATH": str(TEST_DIR)},
    )
