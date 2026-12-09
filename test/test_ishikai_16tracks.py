# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Cocotb + pytest RTL tests for 16-track `MegaBytebeatIshikai16` (`ishikai/ishikai_megabytebeat.x`)."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer
from cocotb_tools.runner import get_runner
import pytest

TEST_DIR = Path(__file__).resolve().parent
if str(TEST_DIR) not in sys.path:
    sys.path.insert(0, str(TEST_DIR))

from analog_model import R2RAdcModel, R2RDacModel  # noqa: E402
from formulas import eval_tracks_16  # noqa: E402

REPO_ROOT = TEST_DIR.parent
SRC_DIR = REPO_ROOT / "src"
ISHIKAI_DIR = REPO_ROOT / "ishikai"

_TB_WRAPPER_V = """\
`default_nettype none
module ishikai16_tb (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    input  wire        step_in,
    input  wire        step_mode,
    input  wire        t_rst,
    input  wire [3:0]  ua_in,
    input  wire [19:0] dac_sel,
    output wire [39:0] pcm_bus,
    output wire [4:0]  dac_out
);
    wire [15:0] adc_in_packed = {
        3'b0, ua_in[3], 3'b0, ua_in[2], 3'b0, ua_in[1], 3'b0, ua_in[0]
    };
    wire en_rdy, step_rdy, step_mode_rdy, t_rst_rdy, adc_rdy, dac_sel_rdy;
    wire pcm_vld, dac_vld;

    megabytebeat16 u_dut (
        .clk             (clk),
        .reset           (rst),
        ._en_r           (en),
        ._en_r_vld       (1'b1),
        ._en_r_rdy       (en_rdy),
        ._step_r         (step_in),
        ._step_r_vld     (1'b1),
        ._step_r_rdy     (step_rdy),
        ._step_mode_r    (step_mode),
        ._step_mode_r_vld(1'b1),
        ._step_mode_r_rdy(step_mode_rdy),
        ._t_rst_r        (t_rst),
        ._t_rst_r_vld    (1'b1),
        ._t_rst_r_rdy    (t_rst_rdy),
        ._adc_in_r       (adc_in_packed),
        ._adc_in_r_vld   (1'b1),
        ._adc_in_r_rdy   (adc_rdy),
        ._dac_sel_r      (dac_sel),
        ._dac_sel_r_vld  (1'b1),
        ._dac_sel_r_rdy  (dac_sel_rdy),
        ._pcm_s          (pcm_bus),
        ._pcm_s_vld      (pcm_vld),
        ._pcm_s_rdy      (1'b1),
        ._dac_s          (dac_out),
        ._dac_s_vld      (dac_vld),
        ._dac_s_rdy      (1'b1)
    );
    wire _unused = &{
        en_rdy, step_rdy, step_mode_rdy, t_rst_rdy, adc_rdy, dac_sel_rdy, pcm_vld, dac_vld, 1'b0
    };
endmodule
`default_nettype wire
"""

_INIT_PARAMS = (10, 2, 10, 0)


def _pack_sel(sels: tuple[int, int, int, int, int]) -> int:
    val = 0
    for i, s in enumerate(sels):
        val |= (s & 0xF) << (4 * i)
    return val


def _unpack_pcm(pcm_bus: int) -> list[int]:
    return [(pcm_bus >> (8 * i)) & 0xFF for i in range(5)]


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
        self._held_pcm = [0] * 5
        self._step_pending = False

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
        """Drive inputs for 1 clock, verify `pcm_bus` and 5-DAC codes, and advance state."""
        self.dut.en.value = 1 if en else 0
        self.dut.step_in.value = 1 if step_in else 0
        self.dut.step_mode.value = 1 if step_mode else 0
        self.dut.t_rst.value = 1 if t_rst else 0
        self.dut.dac_sel.value = _pack_sel(sels)
        await Timer(10, unit="ns")

        got_pcm = _unpack_pcm(int(self.dut.pcm_bus.value))
        got_dacs = self.dac.codes()
        exp_dacs = self._held_pcm if en else [0] * 5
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

        # Mirror MegaBytebeat16 state transition:
        #   - tick 0 starts capturing sweep 0; tick 16 latches sweep 0 & starts sweep 1, etc.
        #   - sample_tick (phase 3) latches muxed PCM & applies deferred step_pending
        if (self.tick % 16) == 0:
            if self.tick > 0:
                self._active_params = self._in_flight_params
            self._in_flight_params = self._sweep_params

        phase = self.tick % 4
        sample_tick = phase == 3
        if sample_tick:
            all_16 = eval_tracks_16(self.t, *self._active_params)
            self._held_pcm = [all_16[s] for s in sels]

        step_apply = (self._step_pending or step_in) if sample_tick else False
        if t_rst or sample_tick:
            self._step_pending = False
        elif step_mode and step_in:
            self._step_pending = True

        if t_rst:
            self.t = 0
        elif step_mode:
            grain = ((self.t >> 8) + (1 if step_apply else 0)) & 0xFFFFFF
            osc = ((self.t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
            self.t = (grain << 8) | osc
        else:
            self.t = (self.t + (1 if sample_tick else 0)) & 0xFFFFFFFF

        self.tick += 1
        return got_pcm, got_dacs


@cocotb.test()
async def cocotb_all_16_tracks_and_live_lut_sweep(dut):
    """Select all 16 tracks across 5 DACs and verify live ADC LUT sweeps + 4-cycle divider."""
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

        # Frames 8..11 (ticks 32..47): play [15, 0, 15, 0] across all 16 tracks (incl. m1=511 divider).
        for frame in range(4):
            sel = banks[frame % 4]
            for _ in range(4):
                await h.tick_once(sels=sel)

        # One extra tick to observe frame 11's latched outputs.
        await h.tick_once(sels=banks[3])


@cocotb.test()
async def cocotb_transport_step_pending_and_t_rst(dut):
    """Verify mid-frame `step_in` defers to phase 3 (`step_pending`) and `t_rst` resets `t`."""
    sel = (1, 2, 7, 13, 15)
    async with _Core16Harness(dut) as h:
        # Frame 0: assert step_in on phase 1 while step_mode=1 -> t advances to 0x0101 on phase 3.
        for cyc in range(4):
            await h.tick_once(sels=sel, step_mode=True, step_in=(cyc == 1))
        assert h.t == 0x0101

        # Frame 1: evaluates t=0x0101 across all 4 divider phases, then advances to 0x0102.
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
        assert any(v != 0 for v in pcm_on)
        assert dacs_on == pcm_on

        _, dacs_off = await h.tick_once(sels=sel, en=False)
        assert dacs_off == [0, 0, 0, 0, 0]


def _find_xls_dir() -> Path | None:
    if (
        shutil.which("ir_converter_main")
        and shutil.which("opt_main")
        and shutil.which("codegen_main")
    ):
        return Path(shutil.which("ir_converter_main") or "").resolve().parent
    for candidate in sorted(Path("/tmp").glob("xls-*"), reverse=True):
        if (candidate / "ir_converter_main").is_file() and (candidate / "codegen_main").is_file():
            return candidate
    return None


def _resolve_or_build_rtl(tmp_path: Path) -> Path:
    env_rtl = os.environ.get("ISHIKAI16_CORE_RTL")
    if env_rtl:
        path = Path(env_rtl)
        if not path.is_file():
            raise FileNotFoundError(f"ISHIKAI16_CORE_RTL={path} does not exist")
        return path

    xls_dir = _find_xls_dir()
    if xls_dir is None:
        pytest.skip("MegaBytebeatIshikai16 RTL unavailable (set ISHIKAI16_CORE_RTL or install XLS)")

    stdlib_path = xls_dir / "xls/dslx/stdlib"
    ir_path = tmp_path / "megabytebeat16.ir"
    opt_path = tmp_path / "megabytebeat16.opt.ir"
    out_v = tmp_path / "megabytebeat16.v"

    for cmd, dest in (
        (
            [
                str(xls_dir / "ir_converter_main"),
                f"--dslx_stdlib_path={stdlib_path}",
                f"--dslx_path={SRC_DIR}",
                "--top=MegaBytebeatIshikai16",
                str(ISHIKAI_DIR / "ishikai_megabytebeat.x"),
            ],
            ir_path,
        ),
        (
            [
                str(xls_dir / "opt_main"),
                "--delay_model=gf180mcu_5v0",
                "--area_model=gf180mcu_5v0",
                str(ir_path),
            ],
            opt_path,
        ),
        (
            [
                str(xls_dir / "codegen_main"),
                "--module_name=megabytebeat16",
                "--use_system_verilog=false",
                "--clock_period_ps=31250000",
                "--delay_model=gf180mcu_5v0",
                "--reset=reset",
                "--ffi_fallback_delay_ps=500",
                str(opt_path),
            ],
            out_v,
        ),
    ):
        with open(dest, "wb") as fh:
            subprocess.run(cmd, check=True, stdout=fh)
    return out_v


def test_ishikai_16tracks(tmp_path: Path) -> None:
    """Run cocotb RTL tests for 16-track `MegaBytebeatIshikai16`."""
    sim = os.environ.get("SIM", "verilator")
    core_v = _resolve_or_build_rtl(tmp_path)
    tb_v = tmp_path / "tb_ishikai16.v"
    tb_v.write_text(_TB_WRAPPER_V, encoding="utf-8")

    runner = get_runner(sim)
    build_dir = tmp_path / "build"
    runner.build(
        sources=[
            tb_v,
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
