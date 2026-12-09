# Copyright 2025-2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""End-to-end cocotb verification for mixed-signal `tt_um_proppy_megabytebeat`.

Uses the Python bytebeat reference models (`FORMULAS`), `analog_model.R2RAdcModel` /
`analog_model.R2RDacModel`, and live `libngspice0` `AdcAmsBridge` / `DacAmsBridge` /
`MixedSignalAmsBridge` (`cocotbext-ams`) to verify the full analog-in -> 4x4b ramp ADC ->
5-track bytebeat -> 5x 1-bit track MSBs & 2x 8-bit R-2R DAC datapath bit-for-bit on RTL and GL.
"""

import array
import filecmp
import math
import os
from pathlib import Path
import sys
import wave

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from analog_model import (
    AdcAmsBridge,
    DacAmsBridge,
    MixedSignalAmsBridge,
    R2RAdcModel,
    R2RDacModel,
)

TEST_DIR = Path(__file__).resolve().parent
SRC_DIR = TEST_DIR.parent / "src"
for _path in (TEST_DIR, SRC_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import analog  # noqa: E402
from formulas import eval_tracks  # noqa: E402

SAMPLE_RATE = 8000
TICK_DIV = 1  # Direct 32.000 kHz core tick (no /250 divider)
SAMPLE_CLKS = 4 * TICK_DIV  # 4 clocks per exact 8000 Hz audio sample
FREQ = SAMPLE_RATE * SAMPLE_CLKS  # 32.000 kHz
PERIOD_PS = 31_250_000  # 32.000 kHz (31.25 us core tick = 1/4 of 8000 Hz audio)
PWM_PINS = (0, 1, 2, 3, 7)  # 5x zero-FF 1-bit track MSB outputs on uo_out[{0..3,7}]
ADC_IN_NETS = ("ua[0]", "ua[1]", "ua[2]", "ua[3]")
DAC_OUT_NETS = ("ua[4]", "ua[5]")
SIM_SUFFIX = "glsim" if os.environ.get("GATES") == "yes" else "sim"
SIM_NAME = os.environ.get("SIM", "verilator")


def _track_fn(track_idx: int, name: str):
    def _fn(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> int:
        return eval_tracks(t, a, b, c, d, raw_mode=raw_mode)[track_idx]

    _fn.__name__ = name
    return _fn


the42melody = _track_fn(0, "the42melody")
fractaltrees = _track_fn(1, "fractaltrees")
untitleddroid = _track_fn(2, "untitleddroid")
atunetoshare = _track_fn(3, "atunetoshare")
sierpinskiharmony = _track_fn(4, "sierpinskiharmony")


def silence(t: int, a: int, b: int, c: int, d: int, raw_mode: bool = False) -> int:
    del t, a, b, c, d, raw_mode
    return 0


FORMULAS = [
    the42melody,
    fractaltrees,
    untitleddroid,
    atunetoshare,
    silence,
    silence,
    silence,
    sierpinskiharmony,
]


def pack_ui(
    dac0_sel: int = 0,
    dac1_sel: int = 0,
    *,
    step_mode: bool = False,
    step_in: bool = False,
) -> int:
    """Pack ui_in[7:0]: [0]=step_in, [1]=step_mode, [4:2]=dac0_sel/mode, [7:5]=dac1_sel."""
    return (
        ((dac1_sel & 0x7) << 5)
        | ((dac0_sel & 0x7) << 2)
        | (0x02 if step_mode else 0)
        | (1 if step_in else 0)
    )


def golden_sample(num_samples: int, a: int, b: int, c: int, d: int):
    for t in range(num_samples):
        yield [fn(t, a, b, c, d) for fn in FORMULAS]


def write_wav(path: Path, samples: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(1)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(samples)


def write_wav_16bit(path: Path, voltages: list[float], vdd: float) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    pcm = array.array(
        "h", (max(-32768, min(32767, round((v / vdd - 0.5) * 65536.0))) for v in voltages)
    )
    if array.array("h", [1]).tobytes() != b"\x01\x00":
        pcm.byteswap()
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(pcm.tobytes())


async def _wait_frames(dut, num_frames: int) -> None:
    if num_frames > 0:
        await Timer(num_frames * SAMPLE_CLKS * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)


async def collect_uo(dut, num_samples: int):
    """Collect raw 8-bit parallel DAC0 PCM on `uo_out[7:0]` once per 4-clock audio sample."""
    half = SAMPLE_CLKS // 2
    for _ in range(num_samples):
        await Timer(half * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)
        assert dut.uo_out.value.is_resolvable
        yield int(dut.uo_out.value)
        await Timer((SAMPLE_CLKS - half) * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)


async def collect_dac(dut, dac: R2RDacModel, num_samples: int):
    """Collect 2x 8-bit R-2R DAC codes and `ua[5:4]` MSBs once per 4-clock audio sample."""
    half = SAMPLE_CLKS // 2
    for _ in range(num_samples):
        await Timer(half * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)
        yield (
            dac.codes(),
            [int(dut.ua.value[4]), int(dut.ua.value[5])],
        )
        await Timer((SAMPLE_CLKS - half) * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)


async def collect_dac_ams(dut, ams: DacAmsBridge, num_samples: int):
    """Collect continuous live `libngspice0` DAC voltages once per 4-clock audio sample."""
    half = SAMPLE_CLKS // 2
    for _ in range(num_samples):
        await Timer(half * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)
        yield ams.voltages()
        await Timer((SAMPLE_CLKS - half) * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)


async def _collect(agen):
    return [item async for item in agen]


_DAC_DC_LUTS: dict[tuple[float, str, str, float | None, str, bool], list[list[float]]] = {}
_ADC_TRIPS: dict[tuple[float, str, str, float | None, str, bool], list[float]] = {}


def _get_dac_dc_luts(ams: DacAmsBridge) -> list[list[float]]:
    key = (
        ams.vdd,
        ams.corner,
        ams.rcorner,
        ams.temp,
        str(ams.r2r_spice),
        ams.route_rc is not None,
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


async def init_dut(dut, dac0_sel: int = 0, dac1_sel: int = 1, vdd: float = 3.3):
    adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=vdd)
    dac = R2RDacModel(dut, expected_channels=2, vdd=vdd)
    clock = Clock(dut.clk, PERIOD_PS, unit="ps", impl="gpi")
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.rst_n.value = 0
    dut.ui_in.value = pack_ui(dac0_sel, dac1_sel)
    dut.uio_in.value = 0
    dut.ua_in.value = 0
    await ClockCycles(dut.clk, 4)
    return adc, dac


@cocotb.test()
async def test_reset_and_standby_power_gating(dut):
    """Verify rst_n=0 and combinational ena=0 clamp all 4 ADC, 2 DAC ladders, and uo_out to 0."""
    adc, dac = await init_dut(dut, dac0_sel=2, dac1_sel=1)

    # During reset: all 4 ADC ladders (in=~4'hF=0), both DAC ladders, and uo_out clamped to 0.
    assert int(dut.uio_oe.value) == 0x00
    assert int(dut.uio_out.value) == 0x00
    assert int(dut.uo_out.value) == 0x00
    assert adc.ladder_codes() == [0] * 4
    assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
    assert int(dut.ua.value[4]) == 0 and int(dut.ua.value[5]) == 0

    # Release reset and drive CV inputs so the synth produces non-zero DAC codes.
    adc.set_codes([10, 2, 10, 0])
    adc.start()
    try:
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 3 * SAMPLE_CLKS + SAMPLE_CLKS // 2)
        assert any(c != 0 for c in dac.codes()), f"Expected active DAC output, got {dac.codes()}"

        # Deselecting project (ena=0) combinationally clamps both DACs, all 4 ADCs, and uo_out.
        await FallingEdge(dut.clk)
        dut.ena.value = 0
        await Timer(100, unit="ns")
        assert int(dut.uo_out.value) == 0x00
        assert adc.ladder_codes() == [0] * 4
        assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
        assert int(dut.ua.value[4]) == 0 and int(dut.ua.value[5]) == 0
        dut.ena.value = 1
    finally:
        adc.stop()


@cocotb.test()
async def test_end_to_end_mixed_signal(dut):
    """Bit-exact mixed-signal check: live 4x4b ADC, mid-frame CV toggles, ena recovery & reset."""
    dac0_sel, dac1_sel = 2, 1  # untitleddroid on DAC0, fractaltrees on DAC1
    adc_py, dac = await init_dut(dut, dac0_sel=dac0_sel, dac1_sel=dac1_sel)
    adc_ams = AdcAmsBridge.create(
        dut, drive_handle=dut.ua_in, expected_channels=4, vdd=3.3, in_nets=ADC_IN_NETS
    )
    dac_ams = DacAmsBridge.create(dut, expected_channels=2, vdd=3.3, out_nets=DAC_OUT_NETS)
    mixed_ams = (
        MixedSignalAmsBridge(dut, adc_ams, dac_ams)
        if (adc_ams is not None and dac_ams is not None)
        else None
    )
    analog_vcd = Path(__file__).resolve().parent / "output" / f"analog_{SIM_SUFFIX}_{SIM_NAME}.vcd"

    dac_luts: list[list[float]] | None = None
    adc_trips: list[float] | None = None
    if mixed_ams is not None and dac_ams is not None and adc_ams is not None:
        adc_trips = _get_adc_trip_points(adc_ams)
        dac_luts = _get_dac_dc_luts(dac_ams)

    def _drive_cv(codes: list[int]) -> None:
        if mixed_ams is not None and adc_ams is not None and adc_trips is not None:
            adc_ams.set_codes(codes, trips=adc_trips)
        else:
            adc_py.set_codes(codes)

    def _check_frame(
        label: str,
        exp_sample: list[int],
        uo_mid: int,
        dac_mid: list[int],
        ua_mid: list[int],
        v_spice_mid: list[float] | None,
        cur_sels: tuple[int, int],
    ) -> tuple[float, float]:
        exp_tracks = [exp_sample[p] for p in PWM_PINS]
        exp_dacs = [exp_tracks[cur_sels[0]], exp_tracks[cur_sels[1]]]
        assert uo_mid == exp_dacs[0], (
            f"{label} uo_out raw 8-bit PCM mismatch: got 0x{uo_mid:02x}, exp 0x{exp_dacs[0]:02x}"
        )
        assert dac_mid == exp_dacs, f"{label} DAC 8-bit mismatch: got {dac_mid}, exp {exp_dacs}"
        assert ua_mid == [(c >> 7) & 1 for c in exp_dacs]
        worst_tran = 0.0
        worst_ideal = 0.0
        if v_spice_mid is not None and dac_luts is not None and dac_ams is not None:
            lsb = dac_ams.vdd / 256.0
            for ch, (code, v_got) in enumerate(zip(exp_dacs, v_spice_mid, strict=True)):
                v_lut = dac_luts[ch][code]
                tran_err = abs(v_got - v_lut) / lsb
                worst_tran = max(worst_tran, tran_err)
                assert tran_err < 0.05, (
                    f"{label} ch{ch} code={code}: "
                    f"V_tran={v_got:.5f}V vs DC LUT={v_lut:.5f}V ({tran_err:.4f} LSB)"
                )
                err_lsb = abs(v_got - code * lsb) / lsb
                worst_ideal = max(worst_ideal, err_lsb)
                assert err_lsb < 0.5, (
                    f"{label} ch{ch} code={code}: "
                    f"V_spice={v_got:.4f}V vs ideal={code * lsb:.4f}V ({err_lsb:.4f} LSB >= 0.5)"
                )
        return worst_tran, worst_ideal

    async def _run_frame(mid_cv: list[int] | None = None, ui_val: int | None = None):
        uo_mid = 0
        dac_mid: list[int] = []
        ua_mid: list[int] = []
        v_spice_mid: list[float] | None = None
        for cyc in range(SAMPLE_CLKS):
            # Mid-tick CV / ui_in update on FallingEdge before tick 0's posedge: satisfies SDF
            # setup/hold checks and verifies State.pcm holds the in-flight frame glitch-free.
            if cyc == 0 and (mid_cv is not None or ui_val is not None):
                await FallingEdge(dut.clk)
                if ui_val is not None:
                    dut.ui_in.value = ui_val
                if mid_cv is not None:
                    _drive_cv(mid_cv)
            await RisingEdge(dut.clk)
            if cyc == SAMPLE_CLKS // 2:
                assert dut.uo_out.value.is_resolvable
                assert int(dut.uio_oe.value) == 0x00
                assert int(dut.uio_out.value) == 0x00
                uo_mid = int(dut.uo_out.value)
                dac_mid = dac.codes()
                ua_mid = [int(dut.ua.value[4]), int(dut.ua.value[5])]
                if mixed_ams is not None and dac_ams is not None:
                    v_spice_mid = dac_ams.voltages()
        return uo_mid, dac_mid, ua_mid, v_spice_mid

    _drive_cv([5, 1, 3, 0])
    if mixed_ams is not None:
        await mixed_ams.start(duration_ns=4_000_000.0, analog_vcd=analog_vcd)
    else:
        adc_py.start()

    try:
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1

        # Frame 0: reset pcm = 0; Sweep 1 (ticks 0..15) latches CV1=(5,1,3,0) on tick 16 (1-tick cmp_q pipeline).
        # Frames 1..4: t=0..3 with init params (10,2,10,0).
        # Frame 4: mid-tick CV toggle to edge-case (0,0,0,0) (ab==0 guard); DAC sel -> (0,4).
        # Frames 5..8: t=4..7 with (5,1,3,0); Sweep 2 latches (0,0,0,0) on tick 32.
        # Frame 8: mid-tick CV toggle to edge-case (15,15,15,15) (max nibbles).
        # Frames 9..12: t=8..11 with (0,0,0,0); Sweep 3 latches (15,15,15,15) on tick 48.
        # Frames 13..16: t=12..15 with (15,15,15,15); DAC sel -> (2,1) (untitleddroid=255, fractaltrees=12..15).
        max_err_lsb = 0.0
        max_tran_vs_lut_lsb = 0.0
        for frame_idx in range(17):
            mid_cv: list[int] | None = None
            ui_val: int | None = None
            if frame_idx == 4:
                mid_cv = [0, 0, 0, 0]
                dac0_sel, dac1_sel = 0, 4  # the42melody on DAC0, sierpinskiharmony on DAC1
                ui_val = pack_ui(dac0_sel, dac1_sel)
            elif frame_idx == 8:
                mid_cv = [15, 15, 15, 15]
            elif frame_idx == 13:
                dac0_sel, dac1_sel = 2, 1  # untitleddroid (255) on DAC0, fractaltrees on DAC1
                ui_val = pack_ui(dac0_sel, dac1_sel)

            uo_mid, dac_mid, ua_mid, v_spice_mid = await _run_frame(mid_cv=mid_cv, ui_val=ui_val)
            if frame_idx == 0:
                exp_sample = [0] * len(FORMULAS)
            else:
                t_idx = frame_idx - 1
                if frame_idx <= 4:
                    params = (10, 2, 10, 0)
                elif frame_idx <= 8:
                    params = (5, 1, 3, 0)
                elif frame_idx <= 12:
                    params = (0, 0, 0, 0)
                else:
                    params = (15, 15, 15, 15)
                exp_sample = [fn(t_idx, *params) for fn in FORMULAS]

            w_tran, w_ideal = _check_frame(
                f"Frame {frame_idx}",
                exp_sample,
                uo_mid,
                dac_mid,
                ua_mid,
                v_spice_mid,
                (dac0_sel, dac1_sel),
            )
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, w_tran)
            max_err_lsb = max(max_err_lsb, w_ideal)

        # Live ena=0 -> 1 standby clamp & full-scale recovery within the same active frame.
        await ClockCycles(dut.clk, 1)  # settle into Frame 17 (t=16), 3 clocks (93.75 us) left
        active_codes = dac.codes()
        active_uo = int(dut.uo_out.value)
        assert any(c > 0 for c in active_codes), f"Expected non-zero DAC codes: {active_codes}"
        await FallingEdge(dut.clk)
        dut.ena.value = 0
        await Timer(25, unit="us")
        assert int(dut.uo_out.value) == 0x00
        assert adc_py.ladder_codes() == [0] * 4
        assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
        assert int(dut.ua.value[4]) == 0 and int(dut.ua.value[5]) == 0
        max_standby_mv = 0.0
        if mixed_ams is not None and dac_ams is not None:
            standby_v = dac_ams.voltages()
            max_standby_mv = max(abs(v) for v in standby_v) * 1e3
            assert max_standby_mv < 1.0, f"Standby V_spice={standby_v} exceeds 1 mV"

        dut.ena.value = 1
        await Timer(25, unit="us")  # still inside Frame 17 before tick 71 updates State.pcm
        assert int(dut.uo_out.value) == active_uo
        assert dac.codes() == active_codes, (
            f"ena=1 recovery DAC codes mismatch: got {dac.codes()}, expected {active_codes}"
        )
        assert [int(dut.ua.value[4]), int(dut.ua.value[5])] == [(c >> 7) & 1 for c in active_codes]
        max_ena_recover_lsb = 0.0
        if mixed_ams is not None and dac_ams is not None:
            lsb = dac_ams.vdd / 256.0
            for ch, (code, v_got) in enumerate(zip(active_codes, dac_ams.voltages(), strict=True)):
                err_lsb = abs(v_got - code * lsb) / lsb
                max_ena_recover_lsb = max(max_ena_recover_lsb, err_lsb)
                max_err_lsb = max(max_err_lsb, err_lsb)
                assert err_lsb < 0.5, (
                    f"ena=1 recovery ch{ch} code={code}: "
                    f"V_spice={v_got:.4f}V vs ideal={code * lsb:.4f}V ({err_lsb:.4f} LSB >= 0.5)"
                )

        # Mid-stream rst_n=0 clamps all ladders to <1 mV and restarts cleanly at Frame 0 / t=0.
        _drive_cv([5, 1, 3, 0])
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        await ClockCycles(
            dut.clk, 2
        )  # 62.5 us @ 32.000 kHz (> 25 us settling) & re-align to posedge
        assert int(dut.uo_out.value) == 0x00
        assert adc_py.ladder_codes() == [0] * 4
        assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
        assert int(dut.ua.value[4]) == 0 and int(dut.ua.value[5]) == 0
        max_reset_mv = 0.0
        if mixed_ams is not None and dac_ams is not None:
            reset_v = dac_ams.voltages()
            max_reset_mv = max(abs(v) for v in reset_v) * 1e3
            assert max_reset_mv < 1.0, f"Mid-stream rst_n=0 V_spice={reset_v} exceeds 1 mV"

        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        for restart_idx in range(4):
            uo_mid, dac_mid, ua_mid, v_spice_mid = await _run_frame()
            exp_sample = (
                [0] * len(FORMULAS)
                if restart_idx == 0
                else [fn(restart_idx - 1, 10, 2, 10, 0) for fn in FORMULAS]
            )
            w_tran, w_ideal = _check_frame(
                f"Restart frame {restart_idx}",
                exp_sample,
                uo_mid,
                dac_mid,
                ua_mid,
                v_spice_mid,
                (dac0_sel, dac1_sel),
            )
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, w_tran)
            max_err_lsb = max(max_err_lsb, w_ideal)

        if mixed_ams is not None and dac_ams is not None:
            dut._log.info(
                f"Mixed-signal ngspice AMS co-sim (4x ADC + {dac_ams.channels}x DAC @ {dac_ams.vdd:.1f}V): "
                f"max|V_tran - V_lut|={max_tran_vs_lut_lsb:.4f} LSB, "
                f"max|V_spice - V_ideal|={max_err_lsb:.4f} LSB, "
                f"ena_recover={max_ena_recover_lsb:.4f} LSB, "
                f"standby_max={max_standby_mv:.3f} mV, reset_max={max_reset_mv:.3f} mV"
            )
    finally:
        if mixed_ams is not None:
            await mixed_ams.stop()
        else:
            adc_py.stop()

    if mixed_ams is not None:
        assert analog_vcd.is_file() and analog_vcd.stat().st_size > 0, (
            f"Expected non-empty analog VCD at {analog_vcd}"
        )


@cocotb.test()
@cocotb.parametrize((("start", "end"), [(0, 16), (120, 136), (240, 256)]))
async def test_dac_ams_dc_vs_tran(dut, start: int, end: int):
    """Verify BSIM3v3 + LVS/PEX R-2R 256-code DC LUT matches live transient `libngspice0` co-sim."""
    dac_sels = (2, 4)  # untitleddroid on DAC0, sierpinskiharmony on DAC1
    dac_pins = tuple(PWM_PINS[sel] for sel in dac_sels)
    adc, dac = await init_dut(dut, dac0_sel=dac_sels[0], dac1_sel=dac_sels[1], vdd=3.3)
    ams = DacAmsBridge.create(dut, expected_channels=2, vdd=3.3, out_nets=DAC_OUT_NETS)
    if ams is None:
        dut._log.info("Skipping test_dac_ams_dc_vs_tran (ngspice AMS co-sim unavailable)")
        return

    dac_luts = _get_dac_dc_luts(ams)
    adc.set_codes([5, 1, 3, 0])
    adc.start()
    try:
        dut.rst_n.value = 1
        # Skip Frame 0 (reset State.pcm == 0) plus `start` audio frames.
        await _wait_frames(dut, 1 + start)

        count = end - start
        win_ns = (count + 4) * SAMPLE_CLKS * PERIOD_PS / 1000.0
        await ams.start(duration_ns=win_ns, analog_vcd=None)
        try:
            dac_task = cocotb.start_soon(_collect(collect_dac(dut, dac, count)))
            ams_task = cocotb.start_soon(_collect(collect_dac_ams(dut, ams, count)))
            dac_frames = await dac_task
            ams_frames = await ams_task
        finally:
            await ams.stop()
    finally:
        adc.stop()

    lsb = ams.vdd / 256.0
    max_tran_vs_lut_lsb = 0.0
    max_tran_err_lsb = 0.0
    for offset, ((codes, _), v_spice) in enumerate(zip(dac_frames, ams_frames, strict=True)):
        frame_idx = start + offset
        for dac_ch, track_ch in enumerate(dac_pins):
            code = codes[dac_ch]
            v_lut = dac_luts[dac_ch][code]
            v_live = v_spice[dac_ch]
            tran_err = abs(v_live - v_lut) / lsb
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, tran_err)
            assert tran_err < 0.05, (
                f"{FORMULAS[track_ch].__name__} frame {frame_idx} code={code}: "
                f"live V_tran={v_live:.5f}V vs DC LUT={v_lut:.5f}V ({tran_err:.4f} LSB >= 0.05)"
            )
            ideal_err = abs(v_live - code * lsb) / lsb
            max_tran_err_lsb = max(max_tran_err_lsb, ideal_err)
            assert ideal_err < 0.5, (
                f"{FORMULAS[track_ch].__name__} frame {frame_idx} code={code}: "
                f"live V_tran={v_live:.5f}V vs ideal={code * lsb:.5f}V ({ideal_err:.4f} LSB >= 0.5)"
            )

    dut._log.info(
        f"DAC AMS DC vs tran check (frames {start}:{end}): "
        f"max|V_tran - V_lut|={max_tran_vs_lut_lsb:.4f} LSB, "
        f"max|V_tran - V_ideal|={max_tran_err_lsb:.4f} LSB"
    )


@cocotb.test()
@cocotb.parametrize(
    (
        ("corner", "rcorner", "vdd", "temp", "max_ideal_lsb"),
        [
            ("ss", "res_ff", 3.0, 125.0, 0.95),
            ("typical", "res_typical", 5.0, 27.0, 0.50),
        ],
    )
)
async def test_dac_ams_pvt(
    dut,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    max_ideal_lsb: float,
):
    """Spot-check worst-case PVT (3.0V ss/res_ff 125C) and dual-voltage (5.0V) transient settling."""
    dac_sels = (2, 4)  # untitleddroid (128->127) and sierpinskiharmony (127->128) in 124:132
    dac_pins = tuple(PWM_PINS[sel] for sel in dac_sels)
    adc, dac = await init_dut(dut, dac0_sel=dac_sels[0], dac1_sel=dac_sels[1], vdd=vdd)
    ams = DacAmsBridge.create(
        dut,
        expected_channels=2,
        vdd=vdd,
        corner=corner,
        rcorner=rcorner,
        temp=temp,
        out_nets=DAC_OUT_NETS,
    )
    if ams is None:
        dut._log.info("Skipping test_dac_ams_pvt (ngspice AMS co-sim unavailable)")
        return

    dac_luts = _get_dac_dc_luts(ams)
    start, end = 124, 132  # Crosses 127 -> 128 MSB carry at t=128 and 128 -> 127 at t=129
    adc.set_codes([5, 1, 3, 0])
    adc.start()
    try:
        dut.rst_n.value = 1
        await _wait_frames(dut, 1 + start)

        count = end - start
        win_ns = (count + 4) * SAMPLE_CLKS * PERIOD_PS / 1000.0
        await ams.start(duration_ns=win_ns, analog_vcd=None)
        try:
            dac_task = cocotb.start_soon(_collect(collect_dac(dut, dac, count)))
            ams_task = cocotb.start_soon(_collect(collect_dac_ams(dut, ams, count)))
            dac_frames = await dac_task
            ams_frames = await ams_task
        finally:
            await ams.stop()
    finally:
        adc.stop()

    seen_codes = [c for codes, _ in dac_frames for c in codes]
    assert 127 in seen_codes and 128 in seen_codes, (
        f"Expected MSB carry codes 127 & 128 in window {start}:{end}, saw {sorted(set(seen_codes))}"
    )

    lsb = ams.vdd / 256.0
    max_tran_vs_lut_lsb = 0.0
    max_tran_err_lsb = 0.0
    for offset, ((codes, _), v_spice) in enumerate(zip(dac_frames, ams_frames, strict=True)):
        frame_idx = start + offset
        for dac_ch, track_ch in enumerate(dac_pins):
            code = codes[dac_ch]
            v_lut = dac_luts[dac_ch][code]
            v_live = v_spice[dac_ch]
            tran_err = abs(v_live - v_lut) / lsb
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, tran_err)
            assert tran_err < 0.05, (
                f"[{corner}/{rcorner} {vdd}V {temp}C] {FORMULAS[track_ch].__name__} "
                f"frame {frame_idx} code={code}: "
                f"live V_tran={v_live:.5f}V vs DC LUT={v_lut:.5f}V ({tran_err:.4f} LSB >= 0.05)"
            )
            ideal_err = abs(v_live - code * lsb) / lsb
            max_tran_err_lsb = max(max_tran_err_lsb, ideal_err)
            assert ideal_err < max_ideal_lsb, (
                f"[{corner}/{rcorner} {vdd}V {temp}C] {FORMULAS[track_ch].__name__} "
                f"frame {frame_idx} code={code}: "
                f"live V_tran={v_live:.5f}V vs ideal={code * lsb:.5f}V "
                f"({ideal_err:.4f} LSB >= {max_ideal_lsb})"
            )

    dut._log.info(
        f"DAC AMS PVT check ({corner}/{rcorner} @ {vdd:.1f}V {temp:.0f}C, frames {start}:{end}): "
        f"max|V_tran - V_lut|={max_tran_vs_lut_lsb:.4f} LSB, "
        f"max|V_tran - V_ideal|={max_tran_err_lsb:.4f} LSB"
    )


@cocotb.test()
@cocotb.parametrize(
    (
        ("corner", "rcorner", "vdd", "temp", "max_dnl", "max_inl"),
        [
            ("typical", "res_typical", 3.3, 27.0, 0.25, 0.50),
            ("ss", "res_ff", 3.0, 125.0, 0.50, 0.50),
            ("typical", "res_typical", 5.0, 27.0, 0.25, 0.50),
        ],
    )
)
async def test_adc_ams_pvt(
    dut,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    max_dnl: float,
    max_inl: float,
):
    """Verify BSIM3v3 + LVS/PEX 4x ramp ADC trip linearity & live transient quantization across PVT."""
    adc_ams = AdcAmsBridge.create(
        dut,
        drive_handle=dut.ua_in,
        expected_channels=4,
        vdd=vdd,
        corner=corner,
        rcorner=rcorner,
        temp=temp,
        in_nets=ADC_IN_NETS,
    )
    if adc_ams is None:
        dut._log.info("Skipping test_adc_ams_pvt (ngspice AMS co-sim unavailable)")
        return

    _, dac = await init_dut(dut, dac0_sel=2, dac1_sel=1)

    trips = _get_adc_trip_points(adc_ams)
    assert 0.0 < trips[0] < trips[-1] < vdd, (
        f"[{corner}/{rcorner} {vdd}V {temp}C] trip points [{trips[0]:.3f}..{trips[-1]:.3f}]V "
        f"outside (0, {vdd:.1f}V)"
    )
    lin = analog.measure_linearity(trips)
    assert lin.monotonic and lin.max_dnl < max_dnl and lin.max_inl < max_inl, (
        f"[{corner}/{rcorner} {vdd}V {temp}C] ADC linearity failed: "
        f"DNL={lin.max_dnl:.4f} (limit {max_dnl}), INL={lin.max_inl:.4f} (limit {max_inl})"
    )

    # Sweep 1 exercises boundary rails (0 V -> 0, VDD -> 15) + mid-scale [7, 10].
    # Sweep 2 swaps rails and exercises wraparound reset with [15, 0, 12, 3].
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
        dut.rst_n.value = 1

        # Wait through Frames 0..3 (Sweep 1), switch to Sweep 2 at Frame 4 (before tick 16's
        # step 0 capture while tick 16 latches Sweep 1 via 1-tick cmp_q pipeline), and verify
        # Frame 5 (t=4) & Frame 9 (t=8).
        for frame in range(10):
            uo_mid = 0
            dac_mid = None
            for cyc in range(SAMPLE_CLKS):
                if frame == 4 and cyc == 0:
                    await Timer(PERIOD_PS // 2, unit="ps")
                    adc_ams.set_voltages(vin2)
                    vsums = adc_ams.vsum_voltages()
                    assert all(-0.1 <= vs <= vdd + 0.1 for vs in vsums), (
                        f"Out-of-range vsum voltages: {vsums}"
                    )
                await RisingEdge(dut.clk)
                if frame in (5, 9) and cyc == SAMPLE_CLKS // 2:
                    assert dut.uo_out.value.is_resolvable
                    uo_mid = int(dut.uo_out.value)
                    dac_mid = dac.codes()

            if frame == 5:
                exp_s5 = [fn(4, *exp_codes1) for fn in FORMULAS]
                exp_uo5 = exp_s5[PWM_PINS[2]]
                assert uo_mid == exp_uo5, (
                    f"[{corner}/{rcorner} {vdd}V {temp}C] Sweep 1 Frame 5 uo_out mismatch: "
                    f"got 0x{uo_mid:02x}, expected 0x{exp_uo5:02x} (codes={exp_codes1})"
                )
                assert dac_mid == [exp_s5[PWM_PINS[2]], exp_s5[PWM_PINS[1]]]
            elif frame == 9:
                exp_s9 = [fn(8, *exp_codes2) for fn in FORMULAS]
                exp_uo9 = exp_s9[PWM_PINS[2]]
                assert uo_mid == exp_uo9, (
                    f"[{corner}/{rcorner} {vdd}V {temp}C] Sweep 2 Frame 9 uo_out mismatch: "
                    f"got 0x{uo_mid:02x}, expected 0x{exp_uo9:02x} (codes={exp_codes2})"
                )
                assert dac_mid == [exp_s9[PWM_PINS[2]], exp_s9[PWM_PINS[1]]]
    finally:
        await adc_ams.stop()

    dut._log.info(
        f"ADC AMS PVT check ({corner}/{rcorner} @ {vdd:.1f}V {temp:.0f}C, ladder={adc_ams.r2r_spice.name}): "
        f"Vtrip={trips[0]:.3f}..{trips[-1]:.3f}V, max|DNL|={lin.max_dnl:.4f} LSB, "
        f"max|INL|={lin.max_inl:.4f} LSB, live sweeps {exp_codes1} & {exp_codes2} bit-exact"
    )


@cocotb.test()
async def test_wav(dut):
    """Verify raw 8-bit DAC0 PCM on uo_out and render 8 kHz WAVs for 2 selected R-2R DACs (+ AMS LUT)."""
    dac_sels = (0, 4)  # DAC0 -> the42melody (pin 0), DAC1 -> sierpinskiharmony (pin 7)
    dac_pins = tuple(PWM_PINS[sel] for sel in dac_sels)
    adc, dac = await init_dut(dut, dac0_sel=dac_sels[0], dac1_sel=dac_sels[1])
    ams = DacAmsBridge.create(dut, expected_channels=2, vdd=3.3, out_nets=DAC_OUT_NETS)

    a, b, c, d = 0xA, 0x2, 0xA, 0x0  # matches ADC_INIT_STATE so t=0..N-1 use consistent params
    default_samples = 256 if os.environ.get("GATES") == "yes" else 8 * SAMPLE_RATE
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    dac_luts = _get_dac_dc_luts(ams) if ams is not None else None

    adc.set_codes([a, b, c, d])
    adc.start()
    try:
        dut.rst_n.value = 1
        # Skip Frame 0 (4 clocks = ticks 0..3; tick 3 latches State.pcm = f(t=0)).
        await ClockCycles(dut.clk, SAMPLE_CLKS)

        uo_task = cocotb.start_soon(_collect(collect_uo(dut, num_samples)))
        dac_task = cocotb.start_soon(_collect(collect_dac(dut, dac, num_samples)))
        uo_frames = await uo_task
        dac_frames = await dac_task
    finally:
        adc.stop()

    expected = list(golden_sample(num_samples, a, b, c, d))
    dac0_codes = [codes[0] for codes, _ in dac_frames]
    assert uo_frames == dac0_codes, (
        f"uo_out raw 8-bit PCM stream diverged from DAC0 across {num_samples} samples"
    )

    out_dir = Path(__file__).resolve().parent / "output"
    for track_ch in PWM_PINS:
        fn = FORMULAS[track_ch]
        write_wav(
            out_dir / f"{fn.__name__}_golden.wav",
            bytes([s[track_ch] for s in expected]),
        )

    dac0_fn = FORMULAS[dac_pins[0]]
    write_wav(out_dir / f"{dac0_fn.__name__}_{SIM_SUFFIX}.wav", bytes(uo_frames))

    max_ams_err_lsb = 0.0
    sum_sq_err_lsb = 0.0
    total_ams_pts = 0
    for dac_ch, track_ch in enumerate(dac_pins):
        fn = FORMULAS[track_ch]
        write_wav(
            out_dir / f"{fn.__name__}_{SIM_SUFFIX}_dac.wav",
            bytes([codes[dac_ch] for codes, _ in dac_frames]),
        )
        if ams is not None and dac_luts is not None:
            lsb = ams.vdd / 256.0
            v_track: list[float] = []
            for codes, _ in dac_frames:
                code = codes[dac_ch]
                v_val = dac_luts[dac_ch][code]
                v_track.append(v_val)
                err = abs(v_val - code * lsb) / lsb
                max_ams_err_lsb = max(max_ams_err_lsb, err)
                sum_sq_err_lsb += err * err
                total_ams_pts += 1

            write_wav(
                out_dir / f"{fn.__name__}_{SIM_SUFFIX}_ams.wav",
                bytes([max(0, min(255, round(v / lsb))) for v in v_track]),
            )
            write_wav_16bit(
                out_dir / f"{fn.__name__}_{SIM_SUFFIX}_ams_16bit.wav",
                v_track,
                vdd=ams.vdd,
            )

    uo_wav = out_dir / f"{dac0_fn.__name__}_{SIM_SUFFIX}.wav"
    dac0_golden = out_dir / f"{dac0_fn.__name__}_golden.wav"
    assert filecmp.cmp(uo_wav, dac0_golden, shallow=False), (
        f"{uo_wav.name} differs from {dac0_golden.name}"
    )

    for track_ch in dac_pins:
        fn = FORMULAS[track_ch]
        dac_wav = out_dir / f"{fn.__name__}_{SIM_SUFFIX}_dac.wav"
        golden_wav = out_dir / f"{fn.__name__}_golden.wav"
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"{dac_wav.name} differs from {golden_wav.name}"
        )
        if ams is not None:
            ams_wav = out_dir / f"{fn.__name__}_{SIM_SUFFIX}_ams.wav"
            assert filecmp.cmp(ams_wav, golden_wav, shallow=False), (
                f"{ams_wav.name} differs from {golden_wav.name}"
            )

    if ams is not None and total_ams_pts > 0:
        rms_err_lsb = math.sqrt(sum_sq_err_lsb / total_ams_pts)
        dut._log.info(
            f"AMS WAV check ({num_samples} samples = {num_samples / SAMPLE_RATE:.3f}s, SPICE DC LUT): "
            f"max|V_ams - V_ideal|={max_ams_err_lsb:.4f} LSB, rms={rms_err_lsb:.4f} LSB"
        )


class _TransportHarness:
    """Async coroutine harness for direct 32.000 kHz transport tests with bit-exact DAC/PCM checking."""

    def __init__(self, dut, dac0_sel: int = 0, dac1_sel: int = 1):
        self.dut = dut
        self.dac0_sel = dac0_sel
        self.dac1_sel = dac1_sel
        self._adc = None
        self._dac = None
        self._tick = 0
        # Exact 2-FF CDC + rising-edge state of input_sync at TICK_DIV = 1 (tick_en = 1)
        self._step_ff0 = False
        self._step_ff1 = False
        self._step_prev = False
        self._mode_ff0 = False
        self._mode_ff1 = False
        self._trst_ff0 = False
        self._trst_ff1 = False
        self._active_params = (10, 2, 10, 0)
        self._held_pcm = [0] * 5
        self.t = 0
        self.seen_grains: set[int] = set()

    async def __aenter__(self) -> "_TransportHarness":
        self._adc, self._dac = await init_dut(
            self.dut, dac0_sel=self.dac0_sel, dac1_sel=self.dac1_sel
        )
        self._adc.set_codes([10, 2, 10, 0])  # original the42melody params (a=10, b=2, c=10, d=0)
        self._adc.start()
        self.dut.rst_n.value = 1
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        if self._adc is not None:
            self._adc.stop()

    async def run_ticks(
        self,
        count: int,
        *,
        step_mode: bool = False,
        short_step: bool = False,
        hold_step: bool = False,
        short_rst: bool = False,
        hold_rst: bool = False,
    ) -> None:
        """Advance `count` 32.000 kHz core ticks while driving transport pins and checking DAC/PCM."""
        step_in = short_step or hold_step
        t_rst = short_rst or hold_rst

        for _ in range(count):
            self.dut.ui_in.value = pack_ui(
                self.dac0_sel, self.dac1_sel, step_mode=step_mode, step_in=step_in
            )
            self.dut.uio_in.value = 1 if t_rst else 0

            await Timer(PERIOD_PS // 2, unit="ps")

            exp_dacs = [self._held_pcm[self.dac0_sel], self._held_pcm[self.dac1_sel]]
            got_dacs = self._dac.codes()
            assert got_dacs == exp_dacs, (
                f"Transport DAC mismatch at tick={self._tick} t=0x{self.t:08x}: "
                f"got {got_dacs}, expected {exp_dacs}"
            )
            exp_uo = self._held_pcm[self.dac0_sel]
            got_uo = int(self.dut.uo_out.value)
            assert got_uo == exp_uo, (
                f"Transport uo_out PCM mismatch at tick={self._tick} t=0x{self.t:08x}: "
                f"got 0x{got_uo:02x}, expected 0x{exp_uo:02x}"
            )
            self.seen_grains.add((self.t >> 8) & 0xFFFFFF)

            await RisingEdge(self.dut.clk)

            # Advance golden core state on this posedge using pre-edge input_sync outputs.
            step_rising = self._step_ff1 and not self._step_prev
            step_mode_now = self._mode_ff1
            t_rst_now = self._trst_ff1

            if (self._tick % 16) == 15:
                self._active_params = (10, 2, 10, 0)
            sample_tick = (self._tick % 4) == 3
            if sample_tick:
                self._held_pcm = [FORMULAS[p](self.t, *self._active_params) for p in PWM_PINS]

            if t_rst_now:
                self.t = 0
            elif step_mode_now:
                grain = ((self.t >> 8) + (1 if step_rising else 0)) & 0xFFFFFF
                osc = ((self.t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
                self.t = (grain << 8) | osc
            else:
                self.t = (self.t + (1 if sample_tick else 0)) & 0xFFFFFFFF

            # Shift 2-FF input_sync registers on the same posedge.
            self._step_prev = self._step_ff1
            self._step_ff1 = self._step_ff0
            self._step_ff0 = step_in
            self._mode_ff1 = self._mode_ff0
            self._mode_ff0 = step_mode
            self._trst_ff1 = self._trst_ff0
            self._trst_ff0 = t_rst
            self._tick += 1


@cocotb.test()
async def test_step_mode_freeze(dut):
    """Verify ui_in[1] step_mode=1 freezes grain while low byte t[7:0] keeps advancing."""
    async with _TransportHarness(dut) as tr:
        await tr.run_ticks(16, step_mode=False)
        await tr.run_ticks(16, step_mode=True)
        assert tr.seen_grains == {0}
        assert tr.t == 8


@cocotb.test()
async def test_step_in_short_pulse(dut):
    """Verify a 1-clock ui_in[0] step_in pulse steps grain +1 once after 2-FF CDC."""
    async with _TransportHarness(dut) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(15, step_mode=True)
        assert tr.seen_grains == {0, 1}
        assert (tr.t >> 8) == 1


@cocotb.test()
async def test_step_in_held_high_single_edge(dut):
    """Verify a multi-tick held-HIGH ui_in[0] step_in advances grain once per rising edge."""
    async with _TransportHarness(dut) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(4, step_mode=True, hold_step=True)
        await tr.run_ticks(4, step_mode=True)
        await tr.run_ticks(4, step_mode=True, hold_step=True)
        await tr.run_ticks(8, step_mode=True)
        assert tr.seen_grains == {0, 1, 2}
        assert (tr.t >> 8) == 2


@cocotb.test()
async def test_t_reset_pulse_and_hold(dut):
    """Verify 1-clock uio_in[0] t_reset pulse and multi-tick hold reset/hold t = 0 cleanly."""
    async with _TransportHarness(dut) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(7, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_rst=True)
        await tr.run_ticks(3, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(3, step_mode=True)
        await tr.run_ticks(8, step_mode=True, hold_rst=True)
        await tr.run_ticks(8, step_mode=True)
        assert tr.seen_grains == {0, 1}
        assert tr.t == 2


@cocotb.test()
async def test_mode5_preset_adc_bypass(dut):
    """Verify ui_in[4:2]=5 bypasses ADCs with preset 0x0a2a and restores live knobs on exit."""
    adc, dac = await init_dut(dut, dac0_sel=5, dac1_sel=1)  # preset mode, fractaltrees
    adc.set_codes([15, 0, 12, 3])
    adc.start()
    try:
        dut.rst_n.value = 1
        # Run 5 frames (Frame 0..4 = 20 ticks): Sweep 1 latches [15,0,12,3] at tick 16,
        # but preset mode forces 0x0a2a on Frame 5 (t=4).
        await ClockCycles(dut.clk, 5 * SAMPLE_CLKS + SAMPLE_CLKS // 2)
        exp_preset_f5 = fractaltrees(4, 0xA, 0x2, 0xA, 0x0)
        assert int(dut.uio_oe.value) == 0x00
        assert int(dut.uio_out.value) == 0x00
        assert int(dut.uo_out.value) == exp_preset_f5
        assert dac.codes() == [exp_preset_f5, exp_preset_f5]

        # Return to normal mode (dac0_sel=1, dac1_sel=2) on Frame 5 -> Frame 6 (t=5) immediately
        # uses the background-latched live ADC params [15, 0, 12, 3] without waiting 16 ticks.
        dut.ui_in.value = pack_ui(1, 2)
        await ClockCycles(dut.clk, SAMPLE_CLKS)
        exp_live_t1 = fractaltrees(5, 15, 0, 12, 3)
        exp_live_t2 = untitleddroid(5, 15, 0, 12, 3)
        assert int(dut.uo_out.value) == exp_live_t1
        assert dac.codes() == [exp_live_t1, exp_live_t2]
    finally:
        adc.stop()


@cocotb.test()
async def test_mode6_dac_characterization(dut):
    """Verify ui_in[4:2]=6 drives both DAC0 and DAC1 directly from uio_in[7:0]."""
    adc, dac = await init_dut(dut, dac0_sel=6, dac1_sel=0)
    adc.set_codes([10, 2, 10, 0])
    adc.start()
    try:
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 2)

        for code in (0x00, 0x01, 0x02, 0x55, 0x7F, 0x80, 0xAA, 0xFD, 0xFF):
            dut.ui_in.value = pack_ui(6, 0)
            dut.uio_in.value = code
            await Timer(100, unit="ns")
            assert int(dut.uio_oe.value) == 0x00
            assert int(dut.uio_out.value) == 0x00
            assert int(dut.uo_out.value) == code
            assert dac.codes() == [code, code]
            assert [int(dut.ua.value[4]), int(dut.ua.value[5])] == [(code >> 7) & 1] * 2

        # dac1_sel is ignored in Mode 6: both DACs still follow uio_in[7:0].
        dut.uio_in.value = 0xA5
        dut.ui_in.value = pack_ui(6, 2)
        await Timer(100, unit="ns")
        assert int(dut.uo_out.value) == 0xA5
        assert dac.codes() == [0xA5, 0xA5]

        # Standby clamp (ena=0) zeroes both DACs and uo_out echo.
        dut.ena.value = 0
        await Timer(100, unit="ns")
        assert int(dut.uo_out.value) == 0x00
        assert dac.codes() == [0, 0]
        dut.ena.value = 1
    finally:
        adc.stop()


@cocotb.test()
async def test_mode7_adc_and_loopback_characterization(dut):
    """Verify ui_in[4:2]=7 outputs all 16 ADC bits on {uio_out, uo_out} + ADC->DAC loopback."""
    adc, dac = await init_dut(dut, dac0_sel=7, dac1_sel=0)
    adc.set_codes([5, 1, 12, 3])  # a=5, b=1 -> uo=0x15; c=12, d=3 -> uio=0x3c
    adc.start()
    try:
        # During reset, uio_oe stays safely Hi-Z (0x00).
        assert int(dut.uio_oe.value) == 0x00

        dut.rst_n.value = 1
        # Advance 17 clocks (16-step sweep + 1-tick cmp_q commit on tick 16).
        await ClockCycles(dut.clk, 17)
        await Timer(PERIOD_PS // 2, unit="ps")

        assert int(dut.uio_oe.value) == 0xFF
        assert int(dut.uo_out.value) == 0x15  # {b=1, a=5}
        assert int(dut.uio_out.value) == 0x3C  # {d=3, c=12}
        # ui[5]=0 (dac1_sel=0) -> DAC0=a(5), DAC1=b(1)
        assert dac.codes() == [5 << 4, 1 << 4]

        # Toggling uio_in[1] (raw_mode) in Mode 7 must not perturb readout or loopback.
        dut.uio_in.value = 0x02
        await ClockCycles(dut.clk, 3)
        await Timer(PERIOD_PS // 2, unit="ps")
        assert int(dut.uio_oe.value) == 0xFF
        assert int(dut.uo_out.value) == 0x15
        assert int(dut.uio_out.value) == 0x3C
        assert dac.codes() == [5 << 4, 1 << 4]
        dut.uio_in.value = 0x00

        # ui[5]=1 (dac1_sel=1) -> DAC0=c(12), DAC1=d(3)
        dut.ui_in.value = pack_ui(7, 1)
        await Timer(100, unit="ns")
        assert dac.codes() == [12 << 4, 3 << 4]

        # Standby (ena=0) returns uio_oe to Hi-Z and clamps outputs + ladders to 0.
        dut.ena.value = 0
        await Timer(100, unit="ns")
        assert int(dut.uio_oe.value) == 0x00
        assert int(dut.uio_out.value) == 0x00
        assert int(dut.uo_out.value) == 0x00
        assert dac.codes() == [0, 0]
        dut.ena.value = 1
    finally:
        adc.stop()


@cocotb.test()
async def test_lut_mode_and_raw_mode_toggle(dut):
    """Verify LUT default (uio_in[1]=0) & runtime raw_mode toggle (uio_in[1]=1) via u_sync_raw."""
    adc, dac = await init_dut(dut, dac0_sel=0, dac1_sel=3)  # the42melody, atunetoshare
    knobs1 = [10, 2, 1, 2]  # d=2 silences the42melody in raw mode, active in LUT mode
    knobs2 = [15, 0, 10, 0]  # LUT fractaltrees (255, 257) & atunetoshare (123) vs raw (15, 12, 10)

    async def _step_frame(
        *,
        uio_val: int | None = None,
        ui_val: int | None = None,
        cv: list[int] | None = None,
    ) -> tuple[int, list[int]]:
        uo_mid = 0
        dac_mid: list[int] = []
        for cyc in range(SAMPLE_CLKS):
            if cyc == 0 and (uio_val is not None or ui_val is not None or cv is not None):
                await FallingEdge(dut.clk)
                if uio_val is not None:
                    dut.uio_in.value = uio_val
                if ui_val is not None:
                    dut.ui_in.value = ui_val
                if cv is not None:
                    adc.set_codes(cv)
            await RisingEdge(dut.clk)
            if cyc == SAMPLE_CLKS // 2:
                assert dut.uo_out.value.is_resolvable
                assert int(dut.uio_oe.value) == 0x00
                uo_mid = int(dut.uo_out.value)
                dac_mid = dac.codes()
        return uo_mid, dac_mid

    adc.set_codes(knobs1)
    adc.start()
    try:
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1

        # Frames 0..4: Sweep 1 latches knobs1 at tick 16; tick 19 computes t=4 in LUT mode.
        for _ in range(5):
            await _step_frame()

        # Frame 5 (t=4, LUT): the42melody is active (8 != 0) despite d=2; assert uio_in[1]=1 for t=5.
        uo5, dac5 = await _step_frame(uio_val=0x02)
        exp_t4_42 = the42melody(4, *knobs1, raw_mode=False)
        exp_t4_at = atunetoshare(4, *knobs1, raw_mode=False)
        assert exp_t4_42 == 8 and exp_t4_42 != the42melody(4, *knobs1, raw_mode=True)
        assert uo5 == exp_t4_42 and dac5 == [exp_t4_42, exp_t4_at]

        # Frame 6 (t=5, RAW via 2-FF u_sync_raw): d=2 silences the42melody (0), atunetoshare=1.
        uo6, dac6 = await _step_frame(uio_val=0x00)
        exp_t5_42_raw = the42melody(5, *knobs1, raw_mode=True)
        exp_t5_at_raw = atunetoshare(5, *knobs1, raw_mode=True)
        assert exp_t5_42_raw == 0 and exp_t5_at_raw == 1
        assert exp_t5_42_raw != the42melody(5, *knobs1, raw_mode=False)
        assert exp_t5_at_raw != atunetoshare(5, *knobs1, raw_mode=False)
        assert uo6 == exp_t5_42_raw and dac6 == [exp_t5_42_raw, exp_t5_at_raw]

        # Frame 7 (t=6, back to LUT): the42melody resumes (12 != 0).
        uo7, dac7 = await _step_frame()
        exp_t6_42_lut = the42melody(6, *knobs1, raw_mode=False)
        exp_t6_at_lut = atunetoshare(6, *knobs1, raw_mode=False)
        assert exp_t6_42_lut == 12
        assert uo7 == exp_t6_42_lut and dac7 == [exp_t6_42_lut, exp_t6_at_lut]

        # Frame 8 (start of Sweep 3, tick 32): switch to knobs2 and tracks (1=fractaltrees, 3=atune).
        # Run Frames 8..15 (knobs2 latches at tick 48 = Frame 12; stay in raw_mode=1 for t=16 at Frame 16).
        for f_idx in range(8, 17):
            cv_arg = knobs2 if f_idx == 8 else None
            ui_arg = pack_ui(1, 3) if f_idx == 8 else None
            uio_arg = 0x02 if f_idx == 16 else None
            await _step_frame(cv=cv_arg, ui_val=ui_arg, uio_val=uio_arg)

        # Frame 17 (t=16, RAW): fractaltrees(16, 15,0,10,0, raw=True) == 21 vs LUT == 16.
        uo17, dac17 = await _step_frame(uio_val=0x00)
        exp_t16_ft_raw = fractaltrees(16, *knobs2, raw_mode=True)
        exp_t16_at_raw = atunetoshare(16, *knobs2, raw_mode=True)
        assert exp_t16_ft_raw == 21 and exp_t16_ft_raw != fractaltrees(16, *knobs2, raw_mode=False)
        assert uo17 == exp_t16_ft_raw and dac17 == [exp_t16_ft_raw, exp_t16_at_raw]

        # Frame 18 (t=17, LUT): canonical fractaltrees(255,257)=17 & atunetoshare(123)=33 vs raw (23, 0).
        uo18, dac18 = await _step_frame()
        exp_t17_ft_lut = fractaltrees(17, *knobs2, raw_mode=False)
        exp_t17_at_lut = atunetoshare(17, *knobs2, raw_mode=False)
        assert exp_t17_ft_lut == 17 and exp_t17_ft_lut != fractaltrees(17, *knobs2, raw_mode=True)
        assert exp_t17_at_lut == 33 and exp_t17_at_lut != atunetoshare(17, *knobs2, raw_mode=True)
        assert uo18 == exp_t17_ft_lut and dac18 == [exp_t17_ft_lut, exp_t17_at_lut]

        # Frame 19: switch to Mode 5 preset (0x0a2a, track 3) in LUT mode; cycle 3 computes t=19.
        await _step_frame(ui_val=pack_ui(5, 3), uio_val=0x00)

        # Frame 20 (t=19, Mode 5 preset 0x0a2a track 3 in LUT mode -> 72); assert raw_mode=1 for t=20.
        uo20, dac20 = await _step_frame(uio_val=0x02)
        exp_p19_lut = atunetoshare(19, 0xA, 0x2, 0xA, 0x0, raw_mode=False)
        assert exp_p19_lut == 72 and exp_p19_lut != atunetoshare(
            19, 0xA, 0x2, 0xA, 0x0, raw_mode=True
        )
        assert uo20 == exp_p19_lut and dac20 == [exp_p19_lut, exp_p19_lut]

        # Frame 21 (t=20, Mode 5 preset 0x0a2a track 3 in RAW mode -> 0 vs 96 in LUT).
        uo21, dac21 = await _step_frame(uio_val=0x00)
        exp_p20_raw = atunetoshare(20, 0xA, 0x2, 0xA, 0x0, raw_mode=True)
        assert exp_p20_raw == 0 and exp_p20_raw != atunetoshare(
            20, 0xA, 0x2, 0xA, 0x0, raw_mode=False
        )
        assert uo21 == exp_p20_raw and dac21 == [exp_p20_raw, exp_p20_raw]
    finally:
        adc.stop()
