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


@cocotb.test()
async def cocotb_transport_step_and_reset(dut):
    """Verify `step_in`, `step_mode`, `t_reset`, and `ena` flush bit-exact across all 5 DACs."""
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())

    adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=5.0)
    dac = R2RDacModel(dut, expected_channels=5, vdd=5.0)
    assert dac.channels == 5

    dut.rst_n.value = 0
    dut.ena.value = 0
    dut.step_in.value = 0
    dut.step_mode.value = 0
    dut.t_reset.value = 0
    dut.ua_in.value = 0
    adc.set_codes(list(_DEFAULT_PARAMS))

    for _ in range(4):
        await RisingEdge(dut.clk)

    # Tie outputs must always reflect VDD_BB / VSS constants.
    assert int(dut.vdd_bb_hi_s.value) == 1
    assert int(dut.vss_lo_s.value) == 0

    # Release reset while ena == 0: analog_en stays 0, all 5 DAC ladders clamped quiet.
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    for _ in range(4):
        await RisingEdge(dut.clk)
        await Timer(10, unit="ns")
        assert int(dut.u_dut.analog_en.value) == 0
        assert dac.codes() == [0, 0, 0, 0, 0]

    # Start closed-loop ramp ADC model driving ua[3:0] for params=(10, 2, 10, 0) and enable macro.
    adc.start()
    try:
        await FallingEdge(dut.clk)
        dut.ena.value = 1

        tick = 0
        t = 0
        active_params = _DEFAULT_PARAMS
        held_pcm = [0] * 5
        step_ff0 = step_ff1 = step_prev = False
        mode_ff0 = mode_ff1 = False
        trst_ff0 = trst_ff1 = False
        seen_grains: set[int] = set()

        async def run_ticks(
            count: int,
            *,
            step_in: bool = False,
            step_mode: bool = False,
            t_reset: bool = False,
        ) -> None:
            nonlocal tick, t, active_params, held_pcm
            nonlocal step_ff0, step_ff1, step_prev, mode_ff0, mode_ff1, trst_ff0, trst_ff1

            dut.step_in.value = 1 if step_in else 0
            dut.step_mode.value = 1 if step_mode else 0
            dut.t_reset.value = 1 if t_reset else 0

            for _ in range(count):
                await Timer(25, unit="ns")
                got_pcm = _unpack_pcm(int(dut.u_dut.pcm_bus.value))
                got_dacs = dac.codes()
                assert got_pcm == held_pcm, (
                    f"PCM mismatch at tick={tick} t=0x{t:08x}: got {got_pcm}, expected {held_pcm}"
                )
                assert got_dacs == held_pcm, (
                    f"5-DAC mismatch at tick={tick} t=0x{t:08x}: got {got_dacs}, expected {held_pcm}"
                )
                seen_grains.add((t >> 8) & 0xFFFFFF)

                await RisingEdge(dut.clk)

                step_rising = step_ff1 and not step_prev
                step_mode_now = mode_ff1
                t_rst_now = trst_ff1

                if (tick % 16) == 15:
                    active_params = _DEFAULT_PARAMS
                sample_tick = (tick % 4) == 3
                if sample_tick:
                    held_pcm = _bytebeat_5tracks(t, *active_params)

                if t_rst_now:
                    t = 0
                elif step_mode_now:
                    grain = ((t >> 8) + (1 if step_rising else 0)) & 0xFFFFFF
                    osc = ((t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
                    t = (grain << 8) | osc
                else:
                    t = (t + (1 if sample_tick else 0)) & 0xFFFFFFFF

                step_prev = step_ff1
                step_ff1 = step_ff0
                step_ff0 = step_in
                mode_ff1 = mode_ff0
                mode_ff0 = step_mode
                trst_ff1 = trst_ff0
                trst_ff0 = t_reset
                tick += 1

        # 1. Free-run for 16 ticks (4 samples): t advances 0 -> 4.
        await run_ticks(16, step_mode=False)
        assert t == 4
        assert seen_grains == {0}

        # 2. Switch to step_mode=1 and run > 256 samples (1040 ticks) with step_in=0:
        #    low byte wraps freely while grain stays frozen at 0 across all 5 DACs.
        await run_ticks(1040, step_mode=True, step_in=False)
        assert (t >> 8) == 0
        assert seen_grains == {0}

        # 3. Assert step_in=1 and hold HIGH for 12 ticks: grain advances by EXACTLY +1
        #    (single rising-edge pulse, zero double-firing while held HIGH).
        await run_ticks(12, step_mode=True, step_in=True)
        assert (t >> 8) == 1
        assert int(dut.u_dut.u_sync_step.ff1.value) == 1
        assert int(dut.u_dut.step_rising.value) == 0

        # 4. Drop step_in LOW then pulse HIGH again: grain advances to +2.
        await run_ticks(4, step_mode=True, step_in=False)
        await run_ticks(12, step_mode=True, step_in=True)
        assert (t >> 8) == 2

        # 5. Pulse t_reset=1 while ena stays 1: t soft-resets to 0.
        await run_ticks(4, step_mode=True, step_in=False, t_reset=True)
        assert t == 0
        assert int(dut.u_dut.t_rst_sync.value) == 1

        # Release t_reset and confirm grain=0 free-run resumes bit-exact.
        await run_ticks(16, step_mode=False, step_in=False, t_reset=False)
        assert (t >> 8) == 0
        assert t > 0

        # 6. Drop ena 1 -> 0: 1-cycle flush resets u_sync_* and clamps all 5 DACs to 0.
        await FallingEdge(dut.clk)
        dut.step_in.value = 1
        dut.step_mode.value = 1
        dut.t_reset.value = 1
        await RisingEdge(dut.clk)
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.ena.value = 0
        await RisingEdge(dut.clk)
        await Timer(10, unit="ns")
        assert int(dut.u_dut.analog_en.value) == 0
        assert int(dut.u_dut.u_sync_step.ff0.value) == 0
        assert int(dut.u_dut.u_sync_step.ff1.value) == 0
        assert int(dut.u_dut.u_sync_mode.ff1.value) == 0
        assert int(dut.u_dut.u_sync_trst.ff1.value) == 0
        assert dac.codes() == [0, 0, 0, 0, 0]
    finally:
        adc.stop()


@cocotb.test()
async def cocotb_div250_clock_gate(dut):
    """Verify real `/250` clk_div + `u_icg` gates `gclk` quiet when `ena == 0` and flushes on `1->0`."""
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

    gclk_edges = 0

    async def count_gclk() -> None:
        nonlocal gclk_edges
        while True:
            await RisingEdge(dut.u_dut.gclk)
            gclk_edges += 1

    watcher = cocotb.start_soon(count_gclk())

    # While ena == 0, ZERO gclk pulses over 500 clk cycles (GNSS coexistence).
    for _ in range(500):
        await RisingEdge(dut.clk)
    assert gclk_edges == 0, f"Expected 0 gclk edges with ena=0, got {gclk_edges}"

    # While ena == 1, exact /250 division -> 2 gclk pulses over 500 clk cycles.
    await FallingEdge(dut.clk)
    dut.ena.value = 1
    for _ in range(500):
        await RisingEdge(dut.clk)
    await Timer(10, unit="ns")
    assert gclk_edges == 2, f"Expected 2 gclk edges in 500 clks (/250), got {gclk_edges}"

    # Dropping ena 1 -> 0 emits 1 synchronous reset flush pulse then halts completely.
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


def _run_macro_test(tmp_path: Path, *, name: str, clk_div_v: Path, test_filter: str) -> None:
    sim = os.environ.get("SIM", "verilator")
    core_v = _resolve_rtl("ISHIKAI_CORE_RTL", SRC_DIR / "megabytebeat.v")
    tb_v = tmp_path / f"tb_{name}.v"
    tb_v.write_text(_TB_WRAPPER_V, encoding="utf-8")
    runner = get_runner(sim)
    build_dir = tmp_path / f"build_{name}"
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
    runner.test(
        hdl_toplevel="ishikai_macro_tb",
        test_module="test_ishikai_macro",
        test_filter=test_filter,
        build_dir=build_dir,
        extra_env={"PYTHONPATH": str(Path(__file__).resolve().parent)},
    )


def test_ishikai_macro_transport(tmp_path: Path) -> None:
    """Verify `step_in`, `step_mode`, `t_reset`, and `ena` flush on `megabytebeat_macro`."""
    bypass_v = tmp_path / "clk_div_bypass.v"
    bypass_v.write_text(_CLK_DIV_BYPASS_V, encoding="utf-8")
    _run_macro_test(
        tmp_path,
        name="transport",
        clk_div_v=bypass_v,
        test_filter="cocotb_transport_step_and_reset",
    )


def test_ishikai_macro_div250_clock_gate(tmp_path: Path) -> None:
    """Verify `/250` `clk_div` + `u_icg` quiet gating & 1-cycle flush on `megabytebeat_macro`."""
    clk_div_v = _resolve_rtl("ISHIKAI_CLK_DIV_RTL", SRC_DIR / "clk_div.v")
    _run_macro_test(
        tmp_path,
        name="div250",
        clk_div_v=clk_div_v,
        test_filter="cocotb_div250_clock_gate",
    )
