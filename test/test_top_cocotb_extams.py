# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Parametric `cocotbext-ams` (`libngspice0`, `AMS_NGSPICE=1`) suite across `tt` (3.3 V) & `ishikai` (5.0 V).

Enforces live `libngspice0` co-simulation with zero silent skips:
  - `test_mixed_signal_ams_end_to_end[tt|ishikai]` (4ch ADC + Nch DAC + `analog_vcd`)
  - `test_dac_ams_dc_vs_tran[tt|ishikai]` (256-code monotonic DC LUT vs 3 live transient windows)
  - `test_dac_ams_pvt[tt|ishikai]` (3.3 V TT corners / 5.0 V ISHI-KAI corners + 127/128 MSB carry)
  - `test_adc_ams_pvt[tt|ishikai]` (15-trip DNL/INL + live 2-sweep transient across PVT corners)
  - `test_wav_ams[tt|ishikai]` (256-code monotonic DC LUT + 8-bit/16-bit AMS WAV parity + SPEF)
"""

from __future__ import annotations

import filecmp
import math
import os
from pathlib import Path
import sys

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer
import pytest

TEST_DIR = Path(__file__).resolve().parent
SRC_DIR = TEST_DIR.parent / "src"
for _p in (TEST_DIR, SRC_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import analog  # noqa: E402
from analog_model import AdcAmsBridge, DacAmsBridge, MixedSignalAmsBridge  # noqa: E402
from formulas import TRACK_NAMES_24, eval_tracks_24  # noqa: E402
from sim_utils import (  # noqa: E402
    CORE_PERIOD_PS,
    INIT_PARAMS,
    SAMPLE_RATE,
    SAMPLE_TICKS,
    VARIANT_NAMES,
    VARIANTS,
    TopDutAdapter,
    current_variant,
    is_gates_mode,
    pack_tt_ui,
    resolve_variant_spef,
    run_cocotb_test,
    side_dacs,
    sim_suffix,
    write_wav,
    write_wav_16bit,
)
from test_top_cocotb import capture_wav_frame  # noqa: E402

pytestmark = [pytest.mark.cocotb, pytest.mark.cocotb_extams]

_DAC_DC_LUTS: dict[tuple[float, str, str, float | None, str, bool, int], list[list[float]]] = {}
_ADC_TRIPS: dict[tuple[float, str, str, float | None, str, bool], list[float]] = {}

_ACTIVE_VARIANT_FOR_PARAM = VARIANTS[os.environ.get("TOP_VARIANT", "tt")]


def _get_dac_dc_luts(ams: DacAmsBridge) -> list[list[float]]:
    key = (
        ams.vdd,
        ams.corner,
        ams.rcorner,
        ams.temp,
        str(ams.r2r_spice),
        ams.route_rc is not None,
        ams.channels,
    )
    if key not in _DAC_DC_LUTS:
        luts = ams.measure_dc_luts()
        for ch, lut in enumerate(luts):
            assert all(lut[k + 1] > lut[k] for k in range(255)), (
                f"libngspice0 256-code DC LUT is non-monotonic on ch{ch} for {key}"
            )
        _DAC_DC_LUTS[key] = luts
    return _DAC_DC_LUTS[key]


def _get_adc_trip_points(ams: AdcAmsBridge) -> list[float]:
    key = (
        ams.vdd,
        ams.corner,
        ams.rcorner,
        ams.temp,
        str(ams.r2r_spice),
        ams.route_rc is not None,
    )
    if key not in _ADC_TRIPS:
        trips = ams.measure_trip_points()
        assert all(trips[k + 1] > trips[k] for k in range(len(trips) - 1)), (
            f"libngspice0 15-step ADC trip curve is non-monotonic for {key}: {trips}"
        )
        _ADC_TRIPS[key] = trips
    return _ADC_TRIPS[key]


async def _collect_dac_and_ams(
    adapter: TopDutAdapter, ams: DacAmsBridge, num_samples: int
) -> tuple[list[list[int]], list[list[float]]]:
    """Collect digital DAC codes and live `libngspice0` voltages at the midpoint of each audio frame."""
    dac_frames: list[list[int]] = []
    ams_frames: list[list[float]] = []
    for _ in range(num_samples):
        for cyc in range(SAMPLE_TICKS):
            await RisingEdge(adapter.core_clk)
            if cyc == SAMPLE_TICKS // 2:
                await Timer(10, unit="us")
                dac_frames.append(adapter.dac.codes())
                ams_frames.append(ams.voltages())
    return dac_frames, ams_frames


@cocotb.test()
async def cocotb_mixed_signal_ams_end_to_end(dut):
    """Live `MixedSignalAmsBridge` (4ch ADC + Nch DAC) end-to-end sweep, clamps, recovery & VCD."""
    variant = current_variant()
    sim_name = os.environ.get("SIM", "verilator")
    suffix = sim_suffix()
    spef_path = resolve_variant_spef(variant)

    dac0_sel, dac1_sel = 2, 1  # untitleddroid on DAC0, fractaltrees on DAC1 (TT)
    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=dac0_sel, dac1_sel=dac1_sel, side=0)

    adc_ams = AdcAmsBridge.create(
        dut,
        drive_handle=dut.ua_in,
        expected_channels=4,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        in_nets=variant.adc_in_nets,
    )
    dac_ams = DacAmsBridge.create(
        dut,
        expected_channels=variant.n_dacs,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        out_nets=variant.dac_out_nets,
    )
    assert adc_ams is not None and dac_ams is not None, (
        f"[{variant.name}] AMS_NGSPICE=1 required: AdcAmsBridge/DacAmsBridge returned None"
    )
    mixed_ams = MixedSignalAmsBridge(dut, adc_ams, dac_ams)
    analog_vcd = TEST_DIR / "output" / variant.name / f"analog_{suffix}_{sim_name}.vcd"

    adc_trips = _get_adc_trip_points(adc_ams)
    dac_luts = _get_dac_dc_luts(dac_ams)
    lsb = dac_ams.vdd / 256.0

    def _expected_dacs(exp_24: list[int], cur_sels: tuple[int, int]) -> list[int]:
        if variant.name == "tt":
            return [exp_24[cur_sels[0]], exp_24[cur_sels[1]]]
        return side_dacs(exp_24, 0)

    def _check_frame(
        label: str,
        exp_24: list[int],
        uo_mid: int | None,
        dac_mid: list[int],
        ua_mid: list[int],
        v_spice_mid: list[float],
        cur_sels: tuple[int, int],
    ) -> tuple[float, float]:
        exp_dacs = _expected_dacs(exp_24, cur_sels)
        if variant.name == "tt":
            assert uo_mid == exp_dacs[0], (
                f"{label} uo_out mismatch: got 0x{uo_mid:02x}, exp 0x{exp_dacs[0]:02x}"
            )
            assert ua_mid == [(c >> 7) & 1 for c in exp_dacs]
        else:
            assert int(dut.vdd_bb_hi_s.value) == 1
            assert int(dut.vss_lo_s.value) == 0
        assert dac_mid == exp_dacs, (
            f"[{variant.name}] {label} DAC 8-bit mismatch: got {dac_mid}, exp {exp_dacs}"
        )
        worst_tran = 0.0
        worst_ideal = 0.0
        for ch, (code, v_got) in enumerate(zip(exp_dacs, v_spice_mid, strict=True)):
            v_lut = dac_luts[ch][code]
            tran_err = abs(v_got - v_lut) / lsb
            worst_tran = max(worst_tran, tran_err)
            assert tran_err < 0.05, (
                f"[{variant.name}] {label} ch{ch} code={code}: "
                f"V_tran={v_got:.5f}V vs DC LUT={v_lut:.5f}V ({tran_err:.4f} LSB >= 0.05)"
            )
            err_lsb = abs(v_got - code * lsb) / lsb
            worst_ideal = max(worst_ideal, err_lsb)
            assert err_lsb < 0.5, (
                f"[{variant.name}] {label} ch{ch} code={code}: "
                f"V_spice={v_got:.4f}V vs ideal={code * lsb:.4f}V ({err_lsb:.4f} LSB >= 0.5)"
            )
        return worst_tran, worst_ideal

    async def _run_frame(
        mid_cv: list[int] | None = None, ui_val: int | None = None
    ) -> tuple[int | None, list[int], list[int], list[float]]:
        uo_mid: int | None = None
        dac_mid: list[int] = []
        ua_mid: list[int] = []
        v_spice_mid: list[float] = []
        for cyc in range(SAMPLE_TICKS):
            if cyc == 0 and (mid_cv is not None or ui_val is not None):
                await FallingEdge(dut.clk)
                if ui_val is not None and variant.name == "tt":
                    dut.ui_in.value = ui_val
                if mid_cv is not None:
                    adc_ams.set_codes(mid_cv, trips=adc_trips)
            await RisingEdge(adapter.core_clk)
            if cyc == SAMPLE_TICKS // 2:
                await Timer(10, unit="us")
                if variant.name == "tt":
                    assert dut.uo_out.value.is_resolvable
                    assert int(dut.uio_oe.value) == 0x00
                    assert int(dut.uio_out.value) == 0x00
                    uo_mid = int(dut.uo_out.value)
                    ua_mid = adapter.read_ua_msbs()
                dac_mid = adapter.dac.codes()
                v_spice_mid = dac_ams.voltages()
        return uo_mid, dac_mid, ua_mid, v_spice_mid

    adc_ams.set_codes([5, 1, 3, 0], trips=adc_trips)
    await mixed_ams.start(duration_ns=5_000_000.0, analog_vcd=analog_vcd)
    try:
        await adapter.release_reset(enable=True)

        max_err_lsb = 0.0
        max_tran_vs_lut_lsb = 0.0
        for frame_idx in range(17):
            mid_cv: list[int] | None = None
            ui_val: int | None = None
            if frame_idx == 4:
                mid_cv = [0, 0, 0, 0]
                dac0_sel, dac1_sel = 0, 4
                ui_val = pack_tt_ui(dac0_sel, dac1_sel)
            elif frame_idx == 8:
                mid_cv = [15, 15, 15, 15]
            elif frame_idx == 13:
                dac0_sel, dac1_sel = 2, 1
                ui_val = pack_tt_ui(dac0_sel, dac1_sel)

            uo_mid, dac_mid, ua_mid, v_spice_mid = await _run_frame(mid_cv=mid_cv, ui_val=ui_val)
            if frame_idx == 0:
                exp_24 = [0] * 24
            else:
                t_idx = frame_idx - 1
                if frame_idx <= 4:
                    params = INIT_PARAMS
                elif frame_idx <= 8:
                    params = (5, 1, 3, 0)
                elif frame_idx <= 12:
                    params = (0, 0, 0, 0)
                else:
                    params = (15, 15, 15, 15)
                exp_24 = eval_tracks_24(t_idx, *params)

            w_tran, w_ideal = _check_frame(
                f"Frame {frame_idx}",
                exp_24,
                uo_mid,
                dac_mid,
                ua_mid,
                v_spice_mid,
                (dac0_sel, dac1_sel),
            )
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, w_tran)
            max_err_lsb = max(max_err_lsb, w_ideal)

        # Live ena=0 -> 1 standby clamp (< 1.0 mV) & variant-specific recovery/restart.
        await adapter.wait_core_ticks(1)
        await Timer(10, unit="us")
        active_codes = adapter.dac.codes()
        active_uo = int(dut.uo_out.value) if variant.name == "tt" else None
        assert any(c > 0 for c in active_codes), f"Expected non-zero DAC codes: {active_codes}"

        await adapter.set_ena(0)
        await Timer(25, unit="us")
        assert adapter.adc.ladder_codes() == [0] * 4
        assert adapter.dac.codes() == [0] * variant.n_dacs
        if variant.name == "tt":
            assert int(dut.uo_out.value) == 0x00
            assert adapter.read_ua_msbs() == [0, 0]
        standby_v = dac_ams.voltages()
        max_standby_mv = max(abs(v) for v in standby_v) * 1e3
        assert max_standby_mv < 1.0, f"[{variant.name}] Standby V_spice={standby_v} exceeds 1.0 mV"

        max_ena_recover_lsb = 0.0
        if variant.name == "tt":
            dut.ena.value = 1
            await Timer(25, unit="us")
            assert int(dut.uo_out.value) == active_uo
            assert adapter.dac.codes() == active_codes
            assert adapter.read_ua_msbs() == [(c >> 7) & 1 for c in active_codes]
            for ch, (code, v_got) in enumerate(zip(active_codes, dac_ams.voltages(), strict=True)):
                err_lsb = abs(v_got - code * lsb) / lsb
                max_ena_recover_lsb = max(max_ena_recover_lsb, err_lsb)
                max_err_lsb = max(max_err_lsb, err_lsb)
                assert err_lsb < 0.5, (
                    f"[tt] ena=1 recovery ch{ch} code={code}: "
                    f"V_spice={v_got:.4f}V vs ideal={code * lsb:.4f}V ({err_lsb:.4f} LSB >= 0.5)"
                )
        else:
            adc_ams.set_codes([5, 1, 3, 0], trips=adc_trips)
            await adapter.set_ena(1)
            for restart_idx in range(4):
                uo_mid, dac_mid, ua_mid, v_spice_mid = await _run_frame()
                exp_24 = (
                    [0] * 24 if restart_idx == 0 else eval_tracks_24(restart_idx - 1, *INIT_PARAMS)
                )
                w_tran, w_ideal = _check_frame(
                    f"ena-restart frame {restart_idx}",
                    exp_24,
                    uo_mid,
                    dac_mid,
                    ua_mid,
                    v_spice_mid,
                    (dac0_sel, dac1_sel),
                )
                max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, w_tran)
                max_ena_recover_lsb = max(max_ena_recover_lsb, w_ideal)
                max_err_lsb = max(max_err_lsb, w_ideal)

        # Mid-stream rst_n=0 clamps all ladders to < 1.0 mV and restarts cleanly at Frame 0 / t=0.
        adc_ams.set_codes([5, 1, 3, 0], trips=adc_trips)
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 2 * variant.tick_div)
        assert adapter.adc.ladder_codes() == [0] * 4
        assert adapter.dac.codes() == [0] * variant.n_dacs
        if variant.name == "tt":
            assert int(dut.uo_out.value) == 0x00
            assert adapter.read_ua_msbs() == [0, 0]
        reset_v = dac_ams.voltages()
        max_reset_mv = max(abs(v) for v in reset_v) * 1e3
        assert max_reset_mv < 1.0, (
            f"[{variant.name}] Mid-stream rst_n=0 V_spice={reset_v} exceeds 1.0 mV"
        )

        await adapter.release_reset(enable=True)
        for restart_idx in range(4):
            uo_mid, dac_mid, ua_mid, v_spice_mid = await _run_frame()
            exp_24 = [0] * 24 if restart_idx == 0 else eval_tracks_24(restart_idx - 1, *INIT_PARAMS)
            w_tran, w_ideal = _check_frame(
                f"Restart frame {restart_idx}",
                exp_24,
                uo_mid,
                dac_mid,
                ua_mid,
                v_spice_mid,
                (dac0_sel, dac1_sel),
            )
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, w_tran)
            max_err_lsb = max(max_err_lsb, w_ideal)

        dut._log.info(
            f"[{variant.name}] Mixed-signal ngspice AMS co-sim (4x ADC + {dac_ams.channels}x DAC "
            f"@ {dac_ams.vdd:.1f}V): max|V_tran - V_lut|={max_tran_vs_lut_lsb:.4f} LSB, "
            f"max|V_spice - V_ideal|={max_err_lsb:.4f} LSB, "
            f"ena_recover={max_ena_recover_lsb:.4f} LSB, "
            f"standby_max={max_standby_mv:.3f} mV, reset_max={max_reset_mv:.3f} mV"
        )
    finally:
        await mixed_ams.stop()

    assert analog_vcd.is_file() and analog_vcd.stat().st_size > 0, (
        f"[{variant.name}] Expected non-empty analog VCD at {analog_vcd}"
    )


@cocotb.test()
@cocotb.parametrize((("start", "end"), [(0, 16), (120, 136), (240, 256)]))
async def cocotb_dac_ams_dc_vs_tran(dut, start: int, end: int):
    """Verify BSIM3v3 + LVS/PEX R-2R 256-code DC LUT matches live transient `libngspice0` co-sim."""
    variant = current_variant()
    spef_path = resolve_variant_spef(variant)
    dac_sels = (
        2,
        4,
    )  # TT: untitleddroid & sierpinskiharmony; ISHI-KAI Side A includes both on ch2,4
    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=dac_sels[0], dac1_sel=dac_sels[1], side=0)

    ams = DacAmsBridge.create(
        dut,
        expected_channels=variant.n_dacs,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        out_nets=variant.dac_out_nets,
    )
    assert ams is not None, f"[{variant.name}] AMS_NGSPICE=1 required: DacAmsBridge returned None"

    dac_luts = _get_dac_dc_luts(ams)
    adapter.adc.set_codes([5, 1, 3, 0])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        # Skip Frame 0 (reset State.pcm == 0) plus `start` audio frames before starting ngspice tran.
        await adapter.wait_frames(1 + start)

        count = end - start
        win_ns = (count + 4) * SAMPLE_TICKS * CORE_PERIOD_PS / 1000.0
        await ams.start(duration_ns=win_ns, analog_vcd=None)
        try:
            dac_frames, ams_frames = await _collect_dac_and_ams(adapter, ams, count)
        finally:
            await ams.stop()
    finally:
        adapter.adc.stop()

    lsb = ams.vdd / 256.0
    max_tran_vs_lut_lsb = 0.0
    max_tran_err_lsb = 0.0
    for offset, (codes, v_spice) in enumerate(zip(dac_frames, ams_frames, strict=True)):
        frame_idx = start + offset
        for ch, (code, v_live) in enumerate(zip(codes, v_spice, strict=True)):
            v_lut = dac_luts[ch][code]
            tran_err = abs(v_live - v_lut) / lsb
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, tran_err)
            assert tran_err < 0.05, (
                f"[{variant.name}] ch{ch} frame {frame_idx} code={code}: "
                f"live V_tran={v_live:.5f}V vs DC LUT={v_lut:.5f}V ({tran_err:.4f} LSB >= 0.05)"
            )
            ideal_err = abs(v_live - code * lsb) / lsb
            max_tran_err_lsb = max(max_tran_err_lsb, ideal_err)
            assert ideal_err < 0.5, (
                f"[{variant.name}] ch{ch} frame {frame_idx} code={code}: "
                f"live V_tran={v_live:.5f}V vs ideal={code * lsb:.5f}V ({ideal_err:.4f} LSB >= 0.5)"
            )

    dut._log.info(
        f"[{variant.name}] DAC AMS DC vs tran ({ams.vdd:.1f}V, {ams.channels}ch, frames {start}:{end}): "
        f"max|V_tran - V_lut|={max_tran_vs_lut_lsb:.4f} LSB, "
        f"max|V_tran - V_ideal|={max_tran_err_lsb:.4f} LSB"
    )


@cocotb.test()
@cocotb.parametrize(
    (
        ("corner", "rcorner", "vdd", "temp", "max_ideal_lsb"),
        list(_ACTIVE_VARIANT_FOR_PARAM.dac_pvt_corners),
    )
)
async def cocotb_dac_ams_pvt(
    dut,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    max_ideal_lsb: float,
):
    """Verify DAC transient settling & 127<->128 MSB carry accuracy across variant PVT corners."""
    variant = current_variant()
    spef_path = resolve_variant_spef(variant)
    dac_sels = (2, 4)  # untitleddroid (128->127) and sierpinskiharmony (127->128) in frames 124:132
    adapter = TopDutAdapter(dut, variant, vdd=vdd)
    await adapter.init_in_reset(dac0_sel=dac_sels[0], dac1_sel=dac_sels[1], side=0)

    ams = DacAmsBridge.create(
        dut,
        expected_channels=variant.n_dacs,
        vdd=vdd,
        corner=corner,
        rcorner=rcorner,
        temp=temp,
        spef_path=spef_path,
        auto_spef=False,
        out_nets=variant.dac_out_nets,
    )
    assert ams is not None, f"[{variant.name}] AMS_NGSPICE=1 required: DacAmsBridge returned None"

    dac_luts = _get_dac_dc_luts(ams)
    start, end = 124, 132  # Crosses 127 -> 128 MSB carry at t=128 and 128 -> 127 at t=129
    adapter.adc.set_codes([5, 1, 3, 0])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        await adapter.wait_frames(1 + start)

        count = end - start
        win_ns = (count + 4) * SAMPLE_TICKS * CORE_PERIOD_PS / 1000.0
        await ams.start(duration_ns=win_ns, analog_vcd=None)
        try:
            dac_frames, ams_frames = await _collect_dac_and_ams(adapter, ams, count)
        finally:
            await ams.stop()
    finally:
        adapter.adc.stop()

    seen_codes = [c for codes in dac_frames for c in codes]
    assert 127 in seen_codes and 128 in seen_codes, (
        f"[{variant.name}] Expected MSB carry codes 127 & 128 in window {start}:{end}, "
        f"saw {sorted(set(seen_codes))}"
    )

    lsb = ams.vdd / 256.0
    max_tran_vs_lut_lsb = 0.0
    max_tran_err_lsb = 0.0
    for offset, (codes, v_spice) in enumerate(zip(dac_frames, ams_frames, strict=True)):
        frame_idx = start + offset
        for ch, (code, v_live) in enumerate(zip(codes, v_spice, strict=True)):
            v_lut = dac_luts[ch][code]
            tran_err = abs(v_live - v_lut) / lsb
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, tran_err)
            assert tran_err < 0.05, (
                f"[{variant.name} {corner}/{rcorner} {vdd}V {temp}C] ch{ch} "
                f"frame {frame_idx} code={code}: "
                f"live V_tran={v_live:.5f}V vs DC LUT={v_lut:.5f}V ({tran_err:.4f} LSB >= 0.05)"
            )
            ideal_err = abs(v_live - code * lsb) / lsb
            max_tran_err_lsb = max(max_tran_err_lsb, ideal_err)
            assert ideal_err < max_ideal_lsb, (
                f"[{variant.name} {corner}/{rcorner} {vdd}V {temp}C] ch{ch} "
                f"frame {frame_idx} code={code}: "
                f"live V_tran={v_live:.5f}V vs ideal={code * lsb:.5f}V "
                f"({ideal_err:.4f} LSB >= {max_ideal_lsb})"
            )

    dut._log.info(
        f"[{variant.name}] DAC AMS PVT ({corner}/{rcorner} @ {vdd:.1f}V {temp:.0f}C, frames {start}:{end}): "
        f"max|V_tran - V_lut|={max_tran_vs_lut_lsb:.4f} LSB, "
        f"max|V_tran - V_ideal|={max_tran_err_lsb:.4f} LSB"
    )


@cocotb.test()
@cocotb.parametrize(
    (
        ("corner", "rcorner", "vdd", "temp", "max_dnl", "max_inl"),
        list(_ACTIVE_VARIANT_FOR_PARAM.adc_pvt_corners),
    )
)
async def cocotb_adc_ams_pvt(
    dut,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    max_dnl: float,
    max_inl: float,
):
    """Verify BSIM3v3 + LVS/PEX 4x ramp ADC trip linearity & live 2-sweep quantization across PVT."""
    variant = current_variant()
    spef_path = resolve_variant_spef(variant)
    adc_ams = AdcAmsBridge.create(
        dut,
        drive_handle=dut.ua_in,
        expected_channels=4,
        vdd=vdd,
        corner=corner,
        rcorner=rcorner,
        temp=temp,
        spef_path=spef_path,
        auto_spef=False,
        in_nets=variant.adc_in_nets,
    )
    assert adc_ams is not None, (
        f"[{variant.name}] AMS_NGSPICE=1 required: AdcAmsBridge returned None"
    )

    adapter = TopDutAdapter(dut, variant, vdd=vdd)
    await adapter.init_in_reset(dac0_sel=2, dac1_sel=1, side=0)

    trips = _get_adc_trip_points(adc_ams)
    assert 0.0 < trips[0] < trips[-1] < vdd, (
        f"[{variant.name} {corner}/{rcorner} {vdd}V {temp}C] trip points "
        f"[{trips[0]:.3f}..{trips[-1]:.3f}]V outside (0, {vdd:.1f}V)"
    )
    lin = analog.measure_linearity(trips)
    assert lin.monotonic and lin.max_dnl < max_dnl and lin.max_inl < max_inl, (
        f"[{variant.name} {corner}/{rcorner} {vdd}V {temp}C] ADC linearity failed: "
        f"DNL={lin.max_dnl:.4f} (limit {max_dnl}), INL={lin.max_inl:.4f} (limit {max_inl})"
    )

    vin1 = [
        0.0,
        vdd,
        AdcAmsBridge.code_voltage(7, trips, vdd),
        AdcAmsBridge.code_voltage(10, trips, vdd),
    ]
    exp_codes1 = tuple(AdcAmsBridge.predict_code(v, trips) for v in vin1)
    assert exp_codes1 == (0, 15, 7, 10), f"Unexpected Sweep 1 predicted codes: {exp_codes1}"

    vin2 = [
        vdd,
        0.0,
        AdcAmsBridge.code_voltage(12, trips, vdd),
        AdcAmsBridge.code_voltage(3, trips, vdd),
    ]
    exp_codes2 = tuple(AdcAmsBridge.predict_code(v, trips) for v in vin2)
    assert exp_codes2 == (15, 0, 12, 3), f"Unexpected Sweep 2 predicted codes: {exp_codes2}"

    adc_ams.set_voltages(vin1)
    await adc_ams.start(duration_ns=1_800_000.0, analog_vcd=None)
    try:
        await adapter.release_reset(enable=True)

        # Wait through Frames 0..3 (Sweep 1), switch to Sweep 2 at Frame 4 mid-tick (before tick 16's
        # step 0 capture while tick 16 latches Sweep 1 via 1-tick cmp_q pipeline), and verify
        # Frame 5 (t=4) & Frame 9 (t=8).
        for frame in range(10):
            uo_mid = 0
            dac_mid: list[int] | None = None
            for cyc in range(SAMPLE_TICKS):
                if frame == 4 and cyc == 0:
                    await Timer(CORE_PERIOD_PS // 2, unit="ps")
                    adc_ams.set_voltages(vin2)
                    vsums = adc_ams.vsum_voltages()
                    assert all(-0.1 <= vs <= vdd + 0.1 for vs in vsums), (
                        f"[{variant.name}] Out-of-range vsum voltages: {vsums}"
                    )
                await RisingEdge(adapter.core_clk)
                if frame in (5, 9) and cyc == SAMPLE_TICKS // 2:
                    await Timer(500, unit="ns")
                    if variant.name == "tt":
                        assert dut.uo_out.value.is_resolvable
                        uo_mid = int(dut.uo_out.value)
                    dac_mid = adapter.dac.codes()

            if frame == 5:
                exp_24 = eval_tracks_24(4, *exp_codes1)
                if variant.name == "tt":
                    assert uo_mid == exp_24[2], (
                        f"[tt {corner}/{rcorner} {vdd}V {temp}C] Sweep 1 Frame 5 uo_out mismatch: "
                        f"got 0x{uo_mid:02x}, expected 0x{exp_24[2]:02x} (codes={exp_codes1})"
                    )
                    assert dac_mid == [exp_24[2], exp_24[1]]
                else:
                    assert dac_mid == side_dacs(exp_24, 0), (
                        f"[ishikai {corner}/{rcorner} {vdd}V {temp}C] Sweep 1 Frame 5 DAC mismatch: "
                        f"got {dac_mid}, expected {side_dacs(exp_24, 0)} (codes={exp_codes1})"
                    )
            elif frame == 9:
                exp_24 = eval_tracks_24(8, *exp_codes2)
                if variant.name == "tt":
                    assert uo_mid == exp_24[2], (
                        f"[tt {corner}/{rcorner} {vdd}V {temp}C] Sweep 2 Frame 9 uo_out mismatch: "
                        f"got 0x{uo_mid:02x}, expected 0x{exp_24[2]:02x} (codes={exp_codes2})"
                    )
                    assert dac_mid == [exp_24[2], exp_24[1]]
                else:
                    assert dac_mid == side_dacs(exp_24, 0), (
                        f"[ishikai {corner}/{rcorner} {vdd}V {temp}C] Sweep 2 Frame 9 DAC mismatch: "
                        f"got {dac_mid}, expected {side_dacs(exp_24, 0)} (codes={exp_codes2})"
                    )
    finally:
        await adc_ams.stop()

    dut._log.info(
        f"[{variant.name}] ADC AMS PVT ({corner}/{rcorner} @ {vdd:.1f}V {temp:.0f}C, "
        f"ladder={adc_ams.r2r_spice.name}): Vtrip={trips[0]:.3f}..{trips[-1]:.3f}V, "
        f"max|DNL|={lin.max_dnl:.4f} LSB, max|INL|={lin.max_inl:.4f} LSB, "
        f"live sweeps {exp_codes1} & {exp_codes2} bit-exact"
    )


@cocotb.test()
async def cocotb_wav_ams(dut):
    """Verify 256-code monotonic DC LUT + render/verify 8-bit & 16-bit AMS WAVs at variant VDD."""
    variant = current_variant()
    num_samples = int(os.environ["WAV_NUM_SAMPLES"])
    suffix = sim_suffix()
    spef_path = resolve_variant_spef(variant)

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1, side=0)
    ams = DacAmsBridge.create(
        dut,
        expected_channels=variant.n_dacs,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        out_nets=variant.dac_out_nets,
    )
    assert ams is not None, f"[{variant.name}] AMS_NGSPICE=1 required: DacAmsBridge returned None"

    dac_luts = _get_dac_dc_luts(ams)
    adapter.adc.set_codes(list(INIT_PARAMS))
    adapter.adc.start()

    captured = [bytearray() for _ in range(variant.n_tracks)]
    try:
        await adapter.release_reset(enable=True)
        for tick in range(SAMPLE_TICKS):
            if variant.name == "ishikai":
                await FallingEdge(dut.clk)
                dut.side.value = 1 if tick == 3 else 0
            await RisingEdge(adapter.core_clk)

        for _ in range(num_samples):
            frame, _ = await capture_wav_frame(adapter)
            for idx, sample in enumerate(frame):
                captured[idx].append(sample)
    finally:
        adapter.adc.stop()

    golden = [bytearray() for _ in range(variant.n_tracks)]
    for t in range(num_samples):
        vals = eval_tracks_24(t, *INIT_PARAMS)
        for idx in range(variant.n_tracks):
            golden[idx].append(vals[idx])

    out_dir = TEST_DIR / "output" / variant.name
    lsb = ams.vdd / 256.0
    max_ams_err_lsb = 0.0
    sum_sq_err_lsb = 0.0
    total_ams_pts = 0

    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        write_wav(golden_wav, bytes(golden[idx]))

        dac_ch = idx % variant.n_dacs
        v_track: list[float] = []
        for code in captured[idx]:
            v_val = dac_luts[dac_ch][code]
            v_track.append(v_val)
            err = abs(v_val - code * lsb) / lsb
            max_ams_err_lsb = max(max_ams_err_lsb, err)
            sum_sq_err_lsb += err * err
            total_ams_pts += 1

        ams_wav = out_dir / f"{stem}_{suffix}_ams.wav"
        write_wav(ams_wav, bytes([max(0, min(255, round(v / lsb))) for v in v_track]))
        write_wav_16bit(out_dir / f"{stem}_{suffix}_ams_16bit.wav", v_track, vdd=ams.vdd)
        assert filecmp.cmp(ams_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {ams_wav.name} differs from {golden_wav.name}"
        )

    rms_err_lsb = math.sqrt(sum_sq_err_lsb / total_ams_pts)
    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} AMS track WAVs x {num_samples} samples "
        f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz, {ams.vdd:.1f}V, {suffix}): "
        f"max|V_ams - V_ideal|={max_ams_err_lsb:.4f} LSB, rms={rms_err_lsb:.4f} LSB -> {out_dir}"
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_mixed_signal_ams_end_to_end(variant: str) -> None:
    """Run live `MixedSignalAmsBridge` end-to-end sweep + clamps + `analog_vcd` for `variant`."""
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb_extams",
        test_filter="cocotb_mixed_signal_ams_end_to_end",
        min_tests=1,
        extra_env={"AMS_NGSPICE": "1"},
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_dac_ams_dc_vs_tran(variant: str) -> None:
    """Verify 256-code BSIM3v3 DC LUT vs live transient across 3 windows for `variant`."""
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb_extams",
        test_filter="cocotb_dac_ams_dc_vs_tran",
        min_tests=3,
        extra_env={"AMS_NGSPICE": "1"},
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_dac_ams_pvt(variant: str) -> None:
    """Verify DAC transient settling & 127<->128 MSB carry across PVT corners for `variant`."""
    n_corners = len(VARIANTS[variant].dac_pvt_corners)
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb_extams",
        test_filter="cocotb_dac_ams_pvt",
        min_tests=n_corners,
        extra_env={"AMS_NGSPICE": "1"},
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_adc_ams_pvt(variant: str) -> None:
    """Verify 4x ramp ADC trip linearity & live 2-sweep transient across PVT corners for `variant`."""
    n_corners = len(VARIANTS[variant].adc_pvt_corners)
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb_extams",
        test_filter="cocotb_adc_ams_pvt",
        min_tests=n_corners,
        extra_env={"AMS_NGSPICE": "1"},
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_wav_ams(variant: str) -> None:
    """Render and golden-verify 8-bit & 16-bit AMS WAVs at variant VDD (+ optional SPEF)."""
    cfg = VARIANTS[variant]
    sim = os.environ.get("SIM", "verilator").strip() or "verilator"
    gates = is_gates_mode()
    default_samples = cfg.default_wav_samples(sim=sim, gates=gates)
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb_extams",
        test_filter="cocotb_wav_ams",
        min_tests=1,
        extra_env={"AMS_NGSPICE": "1", "WAV_NUM_SAMPLES": str(num_samples)},
    )
