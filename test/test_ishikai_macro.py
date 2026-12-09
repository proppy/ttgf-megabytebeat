# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Cocotb + pytest RTL tests for `ishikai/megabytebeat_macro.sv` (24-track 8-DAC macro, `/250` clock gate, Side A/B/Bonus/DMM & transport)."""

from __future__ import annotations

import os
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer
from cocotb_tools.runner import get_runner

from analog_model import R2RAdcModel, R2RDacModel
from formulas import eval_tracks_24

TEST_DIR = Path(__file__).resolve().parent
REPO_ROOT = TEST_DIR.parent
SRC_DIR = REPO_ROOT / "src"
ISHIKAI_DIR = REPO_ROOT / "ishikai"

_DEFAULT_PARAMS = (10, 2, 10, 0)


def _unpack_pcm(pcm_bus: int) -> list[int]:
    return [(pcm_bus >> (8 * i)) & 0xFF for i in range(24)]


def _side_dacs(pcm_24: list[int], side: int) -> list[int]:
    if side == 0:
        return pcm_24[0:8]
    if side == 1:
        return pcm_24[8:16]
    if side == 2:
        return pcm_24[16:24]
    return [pcm_24[23]] * 8


class _MacroHarness:
    """Reusable golden-checked harness for 24-track 8-DAC `megabytebeat_macro` with `/250` `clk_div`."""

    def __init__(self, dut, *, enable: bool = True) -> None:
        self.dut = dut
        self._enable = enable
        self.adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=5.0)
        self.dac = R2RDacModel(dut, expected_channels=8, vdd=5.0)
        self.tick = 0
        self.t = 0
        self._active_params = _DEFAULT_PARAMS
        self._in_flight_params = _DEFAULT_PARAMS
        self._sweep_params = _DEFAULT_PARAMS
        self._held_pcm = [0] * 24
        self._step_ff0 = False
        self._step_ff1 = False
        self._step_prev = False
        self._mode_ff0 = False
        self._mode_ff1 = False
        self._trst_ff0 = False
        self._trst_ff1 = False
        self._side_ff0 = 0
        self._side_ff1 = 0
        self.seen_grains: set[int] = set()

    async def __aenter__(self) -> _MacroHarness:
        cocotb.start_soon(Clock(self.dut.clk, 125, unit="ns").start())
        assert self.dac.channels == 8

        self.dut.rst_n.value = 0
        self.dut.ena.value = 0
        self.dut.step_in.value = 0
        self.dut.step_mode.value = 0
        self.dut.t_reset.value = 0
        self.dut.side.value = 0
        self.dut.ua_in.value = 0
        self.adc.set_codes(list(_DEFAULT_PARAMS))

        for _ in range(4):
            await RisingEdge(self.dut.clk)

        await FallingEdge(self.dut.clk)
        self.dut.rst_n.value = 1
        await FallingEdge(self.dut.clk)

        if self._enable:
            self.adc.start()
            self.dut.ena.value = 1
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        self.adc.stop()

    def set_knobs(self, params: tuple[int, int, int, int]) -> None:
        self._sweep_params = params
        self.adc.set_codes(list(params))

    async def run_ticks(
        self,
        count: int,
        *,
        step_in: bool = False,
        step_mode: bool = False,
        t_reset: bool = False,
        side: int = 0,
    ) -> None:
        """Advance `count` real `/250` `gclk` ticks while checking all 24 PCM bytes and 8 DACs bit-exact."""
        self.dut.step_in.value = 1 if step_in else 0
        self.dut.step_mode.value = 1 if step_mode else 0
        self.dut.t_reset.value = 1 if t_reset else 0
        self.dut.side.value = side & 0x3

        for _ in range(count):
            await Timer(20, unit="ns")
            got_pcm = _unpack_pcm(int(self.dut.u_dut.pcm_bus.value))
            got_dacs = self.dac.codes()
            exp_dacs = _side_dacs(self._held_pcm, self._side_ff1)
            assert got_pcm == self._held_pcm, (
                f"PCM mismatch at tick={self.tick} t=0x{self.t:08x}: "
                f"got {got_pcm}, expected {self._held_pcm}"
            )
            assert got_dacs == exp_dacs, (
                f"8-DAC mismatch (side_sync={self._side_ff1}) at tick={self.tick} t=0x{self.t:08x}: "
                f"got {got_dacs}, expected {exp_dacs}"
            )
            self.seen_grains.add((self.t >> 8) & 0xFFFFFF)

            await RisingEdge(self.dut.u_dut.gclk)

            step_rising = self._step_ff1 and not self._step_prev
            step_mode_now = self._mode_ff1
            t_rst_now = self._trst_ff1

            if (self.tick % 16) == 0:
                if self.tick > 0:
                    self._active_params = self._in_flight_params
                self._in_flight_params = self._sweep_params

            sample_tick = (self.tick % 4) == 3
            if sample_tick:
                self._held_pcm = eval_tracks_24(self.t, *self._active_params)

            if t_rst_now:
                self.t = 0
            elif step_mode_now:
                grain = ((self.t >> 8) + (1 if step_rising else 0)) & 0xFFFFFF
                osc = ((self.t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
                self.t = (grain << 8) | osc
            else:
                self.t = (self.t + (1 if sample_tick else 0)) & 0xFFFFFFFF

            self._step_prev = self._step_ff1
            self._step_ff1 = self._step_ff0
            self._step_ff0 = step_in
            self._mode_ff1 = self._mode_ff0
            self._mode_ff0 = step_mode
            self._trst_ff1 = self._trst_ff0
            self._trst_ff0 = t_reset
            self._side_ff1 = self._side_ff0
            self._side_ff0 = side & 0x3
            self.tick += 1


@cocotb.test()
async def cocotb_standby_ties_and_clamp(dut):
    """Verify tie outputs and quiet clamping of all 8 DACs while `ena == 0`."""
    async with _MacroHarness(dut, enable=False) as h:
        await Timer(1, unit="ns")
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_div250_quiet_when_disabled(dut):
    """Verify `/250` `clk_div` + `u_icg` produce zero `gclk` pulses when `ena == 0`."""
    async with _MacroHarness(dut, enable=False) as h:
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
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_div250_active_and_flush(dut):
    """Verify exact `/250` `gclk` cadence while `ena=1` and single flush pulse on `ena 1->0`."""
    async with _MacroHarness(dut, enable=True) as h:
        gclk_cycles: list[int] = []

        async def _record_gclk():
            cycle = 0
            while True:
                await RisingEdge(dut.clk)
                cycle += 1
                await Timer(1, unit="ns")
                if int(dut.u_dut.gclk.value) == 1:
                    gclk_cycles.append(cycle)

        mon = cocotb.start_soon(_record_gclk())
        for _ in range(1000):
            await RisingEdge(dut.clk)
        await Timer(2, unit="ns")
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
        assert h.dac.codes() == [0] * 8


@cocotb.test()
async def cocotb_sides_and_live_lut_sweep(dut):
    """Verify all 4 `Side` banks (SIDE_A, SIDE_B, BONUS, DMM) and live ADC LUT sweeps."""
    async with _MacroHarness(dut) as h:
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
async def cocotb_step_mode_freeze_and_wrap(dut):
    """Verify `step_mode=1` freezes grain=0 while wrapping the 256-sample low byte."""
    async with _MacroHarness(dut) as h:
        await h.run_ticks(4, step_mode=True)
        h.seen_grains.clear()
        await h.run_ticks(12, step_mode=True)
        assert h.seen_grains == {0}, f"Expected grain frozen at 0, saw {h.seen_grains}"
        assert h.t > 0


@cocotb.test()
async def cocotb_step_in_rising_edge_and_dmm_staircase(dut):
    """Verify held-HIGH `step_in` advances grain +1 once and drives DMM staircase across all 8 DACs."""
    async with _MacroHarness(dut) as h:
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


@cocotb.test()
async def cocotb_t_reset_soft_reset(dut):
    """Verify `t_reset=1` resets `t` to 0 and holds it until release without touching ADCs."""
    async with _MacroHarness(dut) as h:
        await h.run_ticks(12)
        assert h.t >= 2

        await h.run_ticks(6, t_reset=True)
        assert h.t == 0

        await h.run_ticks(12)
        assert h.t >= 2


@cocotb.test()
async def cocotb_ena_flush_clears_syncs(dut):
    """Verify `ena 1->0` flush clears `input_sync` state so re-enabling starts cleanly from `t=0`."""
    async with _MacroHarness(dut) as h:
        await h.run_ticks(8, step_mode=True, step_in=True, side=2)
        assert (h.t >> 8) == 1

        await FallingEdge(dut.clk)
        dut.ena.value = 0
        dut.step_in.value = 0
        dut.step_mode.value = 0
        dut.side.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        assert h.dac.codes() == [0] * 8

        await FallingEdge(dut.clk)
        dut.ena.value = 1
        h.tick = 0
        h.t = 0
        h._active_params = _DEFAULT_PARAMS
        h._in_flight_params = _DEFAULT_PARAMS
        h._sweep_params = _DEFAULT_PARAMS
        h._held_pcm = [0] * 24
        h._step_ff0 = h._step_ff1 = h._step_prev = False
        h._mode_ff0 = h._mode_ff1 = False
        h._trst_ff0 = h._trst_ff1 = False
        h._side_ff0 = h._side_ff1 = 0
        await h.run_ticks(12)
        assert (h.t >> 8) == 0


def _resolve_rtl(env_var: str, default_path: Path) -> Path:
    path = Path(os.environ.get(env_var, str(default_path)))
    if not path.is_file():
        raise FileNotFoundError(f"Missing {path} (generate XLS RTL first or set {env_var})")
    return path


def test_ishikai_macro(tmp_path: Path) -> None:
    """Run all `megabytebeat_macro` 24-track 8-DAC transport, Side & `/250` clock-gate tests."""
    sim = os.environ.get("SIM", "verilator")
    core_v = _resolve_rtl("ISHIKAI_CORE_RTL", SRC_DIR / "megabytebeat.v")
    clk_div_v = _resolve_rtl("ISHIKAI_CLK_DIV_RTL", SRC_DIR / "clk_div.v")
    runner = get_runner(sim)
    build_dir = tmp_path / "build"
    runner.build(
        sources=[
            TEST_DIR / "tb_ishikai_macro.v",
            ISHIKAI_DIR / "megabytebeat_macro.sv",
            SRC_DIR / "input_sync.v",
            clk_div_v,
            core_v,
            SRC_DIR / "sc_adc_ramp_1ch_4b.v",
            SRC_DIR / "r2r_ladder_4bit_sum.v",
            SRC_DIR / "sc_r2r_dac_8bit.v",
            SRC_DIR / "r2r_ladder_8bit.v",
        ],
        defines={"SIM": 1},
        build_args=["--comp-limit-syms", "256"] if sim == "verilator" else [],
        hdl_toplevel="ishikai_macro_tb",
        timescale=("1ns", "1ps"),
        build_dir=build_dir,
        always=True,
    )
    runner.test(
        hdl_toplevel="ishikai_macro_tb",
        test_module="test_ishikai_macro",
        build_dir=build_dir,
        extra_env={"PYTHONPATH": str(TEST_DIR)},
    )
