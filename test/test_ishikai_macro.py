# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Cocotb + pytest RTL tests for `ishikai/megabytebeat_macro.sv` (transport & clock-gating)."""

from __future__ import annotations

import os
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer
from cocotb_tools.runner import get_runner
import pytest

from analog_model import R2RAdcModel, R2RDacModel

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = REPO_ROOT / "src"
ISHIKAI_DIR = REPO_ROOT / "ishikai"

# Thin TB wrapper so `ua[3:0]` (ADC in) is driven cleanly without contending on `ua[8:4]` (DAC out).
_TB_WRAPPER_V = """\
`default_nettype none
module ishikai_macro_tb (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire       step_in,
    input  wire       step_mode,
    input  wire       t_reset,
    input  wire [3:0] ua_in,
    output wire       vdd_bb_hi_s,
    output wire       vss_lo_s
);
    wire [8:0] ua;
    assign ua[3:0] = ua_in;
    megabytebeat_macro u_dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .ena        (ena),
        .step_in    (step_in),
        .step_mode  (step_mode),
        .t_reset    (t_reset),
        .ua         (ua),
        .vdd_bb_hi_s(vdd_bb_hi_s),
        .vss_lo_s   (vss_lo_s)
    );
    wire _unused = &{ua[8:4], 1'b0};
endmodule
`default_nettype wire
"""

# 1-cycle behavioral pass-through for `clk_div` so transport tests run 1:1 per clk tick.
_CLK_DIV_BYPASS_V = """\
`default_nettype none
module clk_div (
    input  wire clk,
    input  wire reset,
    input  wire _en_r,
    input  wire _en_r_vld,
    output wire _en_r_rdy,
    output wire _tick_s,
    output wire _tick_s_vld,
    input  wire _tick_s_rdy
);
    assign _en_r_rdy   = 1'b1;
    assign _tick_s     = _en_r & ~reset;
    assign _tick_s_vld = 1'b1;
    wire _unused = &{_en_r_vld, _tick_s_rdy, 1'b0};
endmodule
`default_nettype wire
"""

_DEFAULT_PARAMS = (10, 2, 10, 0)


def _bytebeat_5tracks(t: int, a: int, b: int, c: int, d: int) -> list[int]:
    ab = (b << 4) | a
    ab_nz = 1 if ab == 0 else ab
    cd = (d << 4) | c
    t0 = (t * (ab & (t >> cd))) & 0xFF
    t1 = (t | (t % ab_nz) | (t % (cd + 2))) & 0xFF
    cond = (t >> a) & b
    t2 = ((t >> c) if cond != 0 else (((~t + 1) & 0xFFFFFFFF) >> d)) & 0xFF
    t3 = (t * ((t >> a) | (t >> b)) & cd) & 0xFF
    t4 = (((t * a) & (t >> b)) | ((t * c) & (t >> d))) & 0xFF
    return [t0, t1, t2, t3, t4]


def _unpack_pcm(pcm_bus: int) -> list[int]:
    return [(pcm_bus >> (8 * i)) & 0xFF for i in range(5)]


class _MacroHarness:
    """Reusable golden-checked harness for 1:1 `megabytebeat_macro` transport scenarios."""

    def __init__(self, dut, *, enable: bool = True) -> None:
        self.dut = dut
        self._enable = enable
        self.adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=5.0)
        self.dac = R2RDacModel(dut, expected_channels=5, vdd=5.0)
        self.tick = 0
        self.t = 0
        self._active_params = _DEFAULT_PARAMS
        self._held_pcm = [0] * 5
        self._step_ff0 = False
        self._step_ff1 = False
        self._step_prev = False
        self._mode_ff0 = False
        self._mode_ff1 = False
        self._trst_ff0 = False
        self._trst_ff1 = False
        self.seen_grains: set[int] = set()

    async def __aenter__(self) -> _MacroHarness:
        cocotb.start_soon(Clock(self.dut.clk, 100, unit="ns").start())
        assert self.dac.channels == 5

        self.dut.rst_n.value = 0
        self.dut.ena.value = 0
        self.dut.step_in.value = 0
        self.dut.step_mode.value = 0
        self.dut.t_reset.value = 0
        self.dut.ua_in.value = 0
        self.adc.set_codes(list(_DEFAULT_PARAMS))

        for _ in range(4):
            await RisingEdge(self.dut.clk)

        await FallingEdge(self.dut.clk)
        self.dut.rst_n.value = 1

        if self._enable:
            self.adc.start()
            await FallingEdge(self.dut.clk)
            self.dut.ena.value = 1
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        self.adc.stop()

    async def run_ticks(
        self,
        count: int,
        *,
        step_in: bool = False,
        step_mode: bool = False,
        t_reset: bool = False,
    ) -> None:
        """Advance `count` `gclk` ticks while checking all 5 DACs bit-exact against golden."""
        self.dut.step_in.value = 1 if step_in else 0
        self.dut.step_mode.value = 1 if step_mode else 0
        self.dut.t_reset.value = 1 if t_reset else 0

        for _ in range(count):
            await Timer(25, unit="ns")
            got_pcm = _unpack_pcm(int(self.dut.u_dut.pcm_bus.value))
            got_dacs = self.dac.codes()
            assert got_pcm == self._held_pcm, (
                f"PCM mismatch at tick={self.tick} t=0x{self.t:08x}: "
                f"got {got_pcm}, expected {self._held_pcm}"
            )
            assert got_dacs == self._held_pcm, (
                f"5-DAC mismatch at tick={self.tick} t=0x{self.t:08x}: "
                f"got {got_dacs}, expected {self._held_pcm}"
            )
            self.seen_grains.add((self.t >> 8) & 0xFFFFFF)

            await RisingEdge(self.dut.clk)

            step_rising = self._step_ff1 and not self._step_prev
            step_mode_now = self._mode_ff1
            t_rst_now = self._trst_ff1

            if (self.tick % 16) == 15:
                self._active_params = _DEFAULT_PARAMS
            sample_tick = (self.tick % 4) == 3
            if sample_tick:
                self._held_pcm = _bytebeat_5tracks(self.t, *self._active_params)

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
            self.tick += 1


async def _init_div250_dut(dut):
    """Reset real `/250` `megabytebeat_macro` and release `rst_n` cleanly on falling edge."""
    cocotb.start_soon(Clock(dut.clk, 125, unit="ns").start())
    dut.rst_n.value = 0
    dut.ena.value = 0
    dut.step_in.value = 0
    dut.step_mode.value = 0
    dut.t_reset.value = 0
    dut.ua_in.value = 0

    for _ in range(4):
        await RisingEdge(dut.clk)

    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


@cocotb.test()
async def cocotb_standby_ties_and_clamp(dut):
    """Verify tie outputs and quiet clamping of all 5 DACs while `ena == 0`."""
    async with _MacroHarness(dut, enable=False) as h:
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0
        for _ in range(4):
            await RisingEdge(dut.clk)
            await Timer(10, unit="ns")
            assert int(dut.u_dut.analog_en.value) == 0
            assert h.dac.codes() == [0, 0, 0, 0, 0]


@cocotb.test()
async def cocotb_free_run(dut):
    """Verify free-run (`step_mode=0`) advances `t` every 4 ticks across all 5 DACs bit-exact."""
    async with _MacroHarness(dut) as h:
        await h.run_ticks(32, step_mode=False)
        assert h.t == 8
        assert h.seen_grains == {0}


@cocotb.test()
async def cocotb_step_mode_freeze_and_wrap(dut):
    """Verify `step_mode=1` freezes grain `t[31:8]` while low byte `t[7:0]` wraps >256 samples."""
    async with _MacroHarness(dut) as h:
        await h.run_ticks(16, step_mode=False)
        await h.run_ticks(1040, step_mode=True, step_in=False)
        assert (h.t >> 8) == 0
        assert h.seen_grains == {0}


@cocotb.test()
async def cocotb_step_in_rising_edge_and_hold(dut):
    """Verify `step_in` advances grain +1 per rising edge without double-firing while held HIGH."""
    async with _MacroHarness(dut) as h:
        await h.run_ticks(8, step_mode=True, step_in=False)
        await h.run_ticks(12, step_mode=True, step_in=True)
        assert (h.t >> 8) == 1
        assert int(dut.u_dut.u_sync_step.ff1.value) == 1
        assert int(dut.u_dut.step_rising.value) == 0

        await h.run_ticks(4, step_mode=True, step_in=False)
        await h.run_ticks(12, step_mode=True, step_in=True)
        assert (h.t >> 8) == 2


@cocotb.test()
async def cocotb_t_reset_soft_reset(dut):
    """Verify `t_reset=1` resets `t` back to 0 while `ena` stays 1 and resumes cleanly."""
    async with _MacroHarness(dut) as h:
        await h.run_ticks(8, step_mode=True, step_in=False)
        await h.run_ticks(8, step_mode=True, step_in=True)
        assert (h.t >> 8) == 1

        await h.run_ticks(4, step_mode=True, step_in=False, t_reset=True)
        assert h.t == 0
        assert int(dut.u_dut.t_rst_sync.value) == 1

        await h.run_ticks(16, step_mode=False, step_in=False, t_reset=False)
        assert (h.t >> 8) == 0
        assert h.t > 0


@cocotb.test()
async def cocotb_ena_flush_clears_syncs(dut):
    """Verify dropping `ena 1 -> 0` flushes `u_sync_*` FFs and clamps all 5 DACs to 0."""
    async with _MacroHarness(dut) as h:
        await h.run_ticks(8, step_mode=True, step_in=True, t_reset=True)
        assert int(dut.u_dut.u_sync_step.ff1.value) == 1
        assert int(dut.u_dut.u_sync_mode.ff1.value) == 1
        assert int(dut.u_dut.u_sync_trst.ff1.value) == 1

        await FallingEdge(dut.clk)
        dut.ena.value = 0
        await RisingEdge(dut.clk)
        await Timer(10, unit="ns")
        assert int(dut.u_dut.analog_en.value) == 0
        assert int(dut.u_dut.u_sync_step.ff0.value) == 0
        assert int(dut.u_dut.u_sync_step.ff1.value) == 0
        assert int(dut.u_dut.u_sync_mode.ff1.value) == 0
        assert int(dut.u_dut.u_sync_trst.ff1.value) == 0
        assert h.dac.codes() == [0, 0, 0, 0, 0]


@cocotb.test()
async def cocotb_div250_quiet_when_disabled(dut):
    """Verify real `/250` `clk_div` + `u_icg` emits zero `gclk` pulses while `ena == 0`."""
    await _init_div250_dut(dut)
    gclk_edges = 0

    async def count_gclk() -> None:
        nonlocal gclk_edges
        while True:
            await RisingEdge(dut.u_dut.gclk)
            gclk_edges += 1

    watcher = cocotb.start_soon(count_gclk())
    for _ in range(500):
        await RisingEdge(dut.clk)
    assert gclk_edges == 0, f"Expected 0 gclk edges with ena=0, got {gclk_edges}"
    watcher.cancel()


@cocotb.test()
async def cocotb_div250_active_and_flush(dut):
    """Verify real `/250` `clk_div` + `u_icg` divides by 250 when enabled and flushes on `1->0`."""
    await _init_div250_dut(dut)
    gclk_edges = 0

    async def count_gclk() -> None:
        nonlocal gclk_edges
        while True:
            await RisingEdge(dut.u_dut.gclk)
            gclk_edges += 1

    watcher = cocotb.start_soon(count_gclk())

    dut.ena.value = 1
    for _ in range(500):
        await RisingEdge(dut.clk)
    await Timer(10, unit="ns")
    assert gclk_edges == 2, f"Expected 2 gclk edges in 500 clks (/250), got {gclk_edges}"

    await FallingEdge(dut.clk)
    gclk_edges = 0
    dut.ena.value = 0
    for _ in range(300):
        await RisingEdge(dut.clk)
    await Timer(10, unit="ns")
    assert gclk_edges == 1, f"Expected 1 flush gclk edge on ena 1->0, got {gclk_edges}"
    watcher.cancel()


def _resolve_rtl(env_var: str, default_path: Path) -> Path:
    path = Path(os.environ.get(env_var, str(default_path)))
    if not path.is_file():
        raise FileNotFoundError(f"Missing {path} (generate XLS RTL first or set {env_var})")
    return path


def _build_macro(build_root: Path, *, name: str, clk_div_v: Path) -> tuple[object, Path]:
    sim = os.environ.get("SIM", "verilator")
    core_v = _resolve_rtl("ISHIKAI_CORE_RTL", SRC_DIR / "megabytebeat.v")
    tb_v = build_root / f"tb_{name}.v"
    tb_v.write_text(_TB_WRAPPER_V, encoding="utf-8")
    runner = get_runner(sim)
    build_dir = build_root / f"build_{name}"
    runner.build(
        sources=[
            tb_v,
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
    return runner, build_dir


def _run_cocotb_case(built: tuple[object, Path], test_filter: str) -> None:
    runner, build_dir = built
    runner.test(
        hdl_toplevel="ishikai_macro_tb",
        test_module="test_ishikai_macro",
        test_filter=f"^{test_filter}$",
        build_dir=build_dir,
        extra_env={"PYTHONPATH": str(Path(__file__).resolve().parent)},
    )


@pytest.fixture(scope="module")
def _transport_build(tmp_path_factory: pytest.TempPathFactory) -> tuple[object, Path]:
    root = tmp_path_factory.mktemp("ishikai_transport")
    bypass_v = root / "clk_div_bypass.v"
    bypass_v.write_text(_CLK_DIV_BYPASS_V, encoding="utf-8")
    return _build_macro(root, name="transport", clk_div_v=bypass_v)


@pytest.fixture(scope="module")
def _div250_build(tmp_path_factory: pytest.TempPathFactory) -> tuple[object, Path]:
    root = tmp_path_factory.mktemp("ishikai_div250")
    clk_div_v = _resolve_rtl("ISHIKAI_CLK_DIV_RTL", SRC_DIR / "clk_div.v")
    return _build_macro(root, name="div250", clk_div_v=clk_div_v)


@pytest.mark.parametrize(
    "case",
    [
        "cocotb_standby_ties_and_clamp",
        "cocotb_free_run",
        "cocotb_step_mode_freeze_and_wrap",
        "cocotb_step_in_rising_edge_and_hold",
        "cocotb_t_reset_soft_reset",
        "cocotb_ena_flush_clears_syncs",
    ],
)
def test_ishikai_macro_transport(_transport_build: tuple[object, Path], case: str) -> None:
    """Run each `megabytebeat_macro` transport scenario as an isolated cocotb test."""
    _run_cocotb_case(_transport_build, case)


@pytest.mark.parametrize(
    "case",
    [
        "cocotb_div250_quiet_when_disabled",
        "cocotb_div250_active_and_flush",
    ],
)
def test_ishikai_macro_div250(_div250_build: tuple[object, Path], case: str) -> None:
    """Run each `/250` `clk_div` + `u_icg` clock-gating scenario as an isolated cocotb test."""
    _run_cocotb_case(_div250_build, case)
