# Copyright 2025-2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""End-to-end cocotb verification for mixed-signal `tt_um_proppy_megabytebeat`.

Uses the Python bytebeat reference models (`FORMULAS`), `analog_model.R2RAdcModel` /
`analog_model.R2RDacModel`, and live `libngspice0` `AdcAmsBridge` / `DacAmsBridge` /
`MixedSignalAmsBridge` (`cocotbext-ams`) to verify the full analog-in -> 4x4b ramp ADC ->
5-track bytebeat -> 5x PWM & 2x 8-bit R-2R DAC datapath bit-for-bit on RTL and Gate-Level.
"""

import array
import difflib
import filecmp
import math
import os
from pathlib import Path
import pprint
import sys
import wave

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from analog_model import (
    AdcAmsBridge,
    DacAmsBridge,
    MixedSignalAmsBridge,
    R2RAdcModel,
    R2RDacModel,
)

SRC_DIR = Path(__file__).resolve().parent.parent / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

import analog  # noqa: E402

SAMPLE_RATE = 8000
PWM_PERIOD = 256
TICK_DIV = 250  # 8.000 MHz / 250 = 32.000 kHz core tick
SAMPLE_CLKS = 4 * TICK_DIV  # 1000 clocks per exact 8000 Hz audio sample
FREQ = SAMPLE_RATE * SAMPLE_CLKS  # 8.000 MHz
PERIOD_PS = 125_000  # 8.000 MHz (= 250 * 32 kHz core tick = 1000 * 8 kHz audio; 31.25 kHz PWM)
PWM_PINS = (0, 1, 2, 3, 7)
DBG_OUT_PIN = 4
MODE_SHIFT = 1
SAFE_PRESET_PARAMS = (0xA, 0x2, 0xA, 0x0)
BAR_PERIOD = 16384
BAR_PULSE_WIDTH = 128
ADC_IN_NETS = ("ua[0]", "ua[1]", "ua[2]", "ua[3]")
DAC_OUT_NETS = ("ua[4]", "ua[5]")
SIM_SUFFIX = "glsim" if os.environ.get("GATES") == "yes" else "sim"
SIM_NAME = os.environ.get("SIM", "verilator")


def the42melody(t: int, a: int, b: int, c: int, d: int) -> int:
    ab = (b << 4) | a
    cd = (d << 4) | c
    return (t * (ab & (t >> cd))) & 0xFF


def fractaltrees(t: int, a: int, b: int, c: int, d: int) -> int:
    ab = (b << 4) | a
    ab_nz = 1 if ab == 0 else ab
    cd = (d << 4) | c
    return (t | (t % ab_nz) | (t % (cd + 2))) & 0xFF


def untitleddroid(t: int, a: int, b: int, c: int, d: int) -> int:
    cond = (t >> a) & b
    s = (t >> c) if cond != 0 else (((~t + 1) & 0xFFFFFFFF) >> d)
    return s & 0xFF


def atunetoshare(t: int, a: int, b: int, c: int, d: int) -> int:
    cd = (d << 4) | c
    return (t * ((t >> a) | (t >> b)) & cd) & 0xFF


def sierpinskiharmony(t: int, a: int, b: int, c: int, d: int) -> int:
    return (((t * a) & (t >> b)) | ((t * c) & (t >> d))) & 0xFF


def silence(t: int, a: int, b: int, c: int, d: int) -> int:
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


def bar_out_bit(t: int) -> int:
    """Zero-FF Eurorack bar trigger anchored to raw `t`: HIGH when `t[13:7] == 7'b0`."""
    return int(((t >> 7) & 0x7F) == 0)


def pack_ui_in(
    *,
    dac0_sel: int = 0,
    dac1_sel: int = 1,
    step_in: bool = False,
    step_mode: bool = False,
) -> int:
    return (
        ((1 if step_mode else 0) << 7)
        | ((dac1_sel & 0x7) << 4)
        | ((dac0_sel & 0x7) << 1)
        | (1 if step_in else 0)
    )


def pack_uio_in(*, t_reset: bool = False, mode: int = 0) -> int:
    return ((mode & 0x3) << MODE_SHIFT) | (1 if t_reset else 0)


def read_uo_out(dut) -> int:
    assert dut.uo_out.value.is_resolvable, f"Unresolvable uo_out: {dut.uo_out.value}"
    uo = int(dut.uo_out.value)
    assert ((uo >> 5) & 0x3) == 0, f"Unused uo_out[6:5] non-zero: 0b{uo:08b}"
    return uo


def read_dbg_out(dut) -> int:
    return (read_uo_out(dut) >> DBG_OUT_PIN) & 1


def golden_sample(num_samples: int, a: int, b: int, c: int, d: int):
    for t in range(num_samples):
        yield [fn(t, a, b, c, d) for fn in FORMULAS]


def golden_pwm(num_samples: int, a: int, b: int, c: int, d: int):
    for s in golden_sample(num_samples, a, b, c, d):
        yield [
            sum((count < s[ch]) << ch for ch in range(len(FORMULAS))) for count in range(PWM_PERIOD)
        ]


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


async def collect_pwm(dut, num_samples: int):
    """Capture one complete 256-clock ultrasonic PWM cycle inside each 1000-clock audio sample."""
    # 1 audio sample = SAMPLE_CLKS (1000 clks @ 8 MHz = 8 kHz), while 1 PWM cycle = PWM_PERIOD
    # (256 clks = 31.25 kHz). Wait 1 clock for registered pwm_audio output latency after State.pcm
    # updates, capture 256 consecutive clocks (visiting count 0..255 once), then skip the rest.
    tail_clks = SAMPLE_CLKS - PWM_PERIOD - 1
    for _ in range(num_samples):
        await RisingEdge(dut.clk)
        frame = []
        for _ in range(PWM_PERIOD):
            await RisingEdge(dut.clk)
            assert dut.uo_out.value.is_resolvable
            frame.append(int(dut.uo_out.value))
        yield frame
        await Timer(tail_clks * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)


async def collect_sample(dut, num_samples: int):
    async for frame in collect_pwm(dut, num_samples):
        # count high cycles over each 256-clock window to recover the exact 8-bit PCM sample
        yield [sum((val >> ch) & 1 for val in frame) for ch in range(len(FORMULAS))]


async def collect_dac(dut, dac: R2RDacModel, num_samples: int):
    """Collect 2x 8-bit R-2R DAC codes and `ua[5:4]` MSBs once per 1000-clock audio sample."""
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
    """Collect continuous live `libngspice0` DAC voltages once per 1000-clock audio sample."""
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


async def init_dut(
    dut,
    dac0_sel: int = 0,
    dac1_sel: int = 1,
    vdd: float = 3.3,
    mode: int = 0,
):
    adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=vdd)
    dac = R2RDacModel(dut, expected_channels=2, vdd=vdd)
    clock = Clock(dut.clk, PERIOD_PS, unit="ps", impl="gpi")
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.rst_n.value = 0
    dut.ui_in.value = pack_ui_in(dac0_sel=dac0_sel, dac1_sel=dac1_sel)
    dut.uio_in.value = pack_uio_in(mode=mode)
    dut.ua_in.value = 0
    await ClockCycles(dut.clk, 4)
    return adc, dac


@cocotb.test()
async def test_reset_and_standby_power_gating(dut):
    """Verify rst_n=0 and combinational ena=0 clamp all 4 ADC, 2 DAC ladders, and uo_out[4] to 0."""
    adc, dac = await init_dut(dut, dac0_sel=2, dac1_sel=1)

    # During reset (even at t == 0): all 4 ADC ladders, both DAC ladders, and bar_out clamped to 0.
    assert int(dut.uio_oe.value) == 0x00
    assert int(dut.uio_out.value) == 0x00
    assert adc.ladder_codes() == [0] * 4
    assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
    assert int(dut.ua.value[4]) == 0 and int(dut.ua.value[5]) == 0
    assert read_dbg_out(dut) == 0

    # Release reset and drive CV inputs so the synth produces non-zero DAC codes.
    adc.set_codes([10, 2, 10, 0])
    adc.start()
    try:
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 3 * SAMPLE_CLKS + SAMPLE_CLKS // 2)
        assert any(c != 0 for c in dac.codes()), f"Expected active DAC output, got {dac.codes()}"
        assert read_dbg_out(dut) == 1  # t == 3 (< 128) -> bar_out HIGH
        assert int(dut.uio_oe.value) == 0x00 and int(dut.uio_out.value) == 0x00

        # Deselecting project (ena=0) combinationally clamps DACs, ADCs, and uo_out[4] without a clock edge.
        dut.ena.value = 0
        await Timer(10, unit="ns")
        assert adc.ladder_codes() == [0] * 4
        assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
        assert int(dut.ua.value[4]) == 0 and int(dut.ua.value[5]) == 0
        assert read_dbg_out(dut) == 0
        dut.ena.value = 1
        await Timer(10, unit="ns")
        assert read_dbg_out(dut) == 1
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
        pwm_frame: list[int],
        pwm_phase: int,
        dac_mid: list[int],
        ua_mid: list[int],
        v_spice_mid: list[float] | None,
        cur_sels: tuple[int, int],
        exp_bar_out: int,
    ) -> tuple[float, float]:
        bar_mask = (exp_bar_out & 1) << DBG_OUT_PIN
        exp_frame = [
            bar_mask
            | sum(
                (((pwm_phase + k) % PWM_PERIOD) < exp_sample[ch]) << ch
                for ch in range(len(FORMULAS))
            )
            for k in range(PWM_PERIOD)
        ]
        assert pwm_frame == exp_frame, f"{label} PWM mismatch:\n" + "\n".join(
            difflib.unified_diff(
                pprint.pformat(exp_frame).splitlines(),
                pprint.pformat(pwm_frame).splitlines(),
                fromfile="golden",
                tofile=SIM_SUFFIX,
                lineterm="",
            )
        )
        exp_tracks = [exp_sample[p] for p in PWM_PINS]
        exp_dacs = [exp_tracks[cur_sels[0]], exp_tracks[cur_sels[1]]]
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

    async def _run_frame(mid_cv: list[int] | None = None):
        pwm_frame: list[int] = []
        dac_mid: list[int] = []
        ua_mid: list[int] = []
        v_spice_mid: list[float] | None = None
        for cyc in range(SAMPLE_CLKS):
            await RisingEdge(dut.clk)
            # Capture one complete 256-clock PWM cycle inside this 1000-clock audio sample
            # (skipping cyc=0 for pwm_audio's 1-clock output register latency; 1000 % 256 != 0).
            if 1 <= cyc <= PWM_PERIOD:
                assert dut.uo_out.value.is_resolvable
                pwm_frame.append(int(dut.uo_out.value))
            # Mid-tick CV update (clock 125, before tick_en at clock 249): verifies registered
            # State.pcm holds the in-flight PWM/DAC frame glitch-free while the new sweep starts.
            if mid_cv is not None and cyc == TICK_DIV // 2:
                _drive_cv(mid_cv)
            if cyc == SAMPLE_CLKS // 2:
                dac_mid = dac.codes()
                ua_mid = [int(dut.ua.value[4]), int(dut.ua.value[5])]
                if mixed_ams is not None and dac_ams is not None:
                    v_spice_mid = dac_ams.voltages()
        return pwm_frame, dac_mid, ua_mid, v_spice_mid

    _drive_cv([5, 1, 3, 0])
    if mixed_ams is not None:
        await mixed_ams.start(duration_ns=4_000_000.0, analog_vcd=analog_vcd)
    else:
        adc_py.start()

    try:
        dut.rst_n.value = 1
        await RisingEdge(dut.clk)

        # Frame 0: reset State.pcm = 0; Sweep 1 (Frames 0..3) latches CV1=(5,1,3,0) on tick 15.
        # Frames 1..3: t=0..2 with init params (10,2,10,0).
        # Frame 4: mid-frame CV toggle to edge-case (0,0,0,0) (ab==0 guard); DAC sel -> (0,4).
        # Frames 4..7: t=3..6 with (5,1,3,0); Sweep 2 latches (0,0,0,0) on tick 31.
        # Frame 8: mid-frame CV toggle to edge-case (15,15,15,15) (max nibbles).
        # Frames 8..11: t=7..10 with (0,0,0,0); Sweep 3 latches (15,15,15,15) on tick 47.
        # Frames 12..15: t=11..14 with (15,15,15,15); DAC sel -> (2,1) (untitleddroid=255, fractaltrees=11..14).
        max_err_lsb = 0.0
        max_tran_vs_lut_lsb = 0.0
        for frame_idx in range(16):
            mid_cv: list[int] | None = None
            if frame_idx == 4:
                mid_cv = [0, 0, 0, 0]
                dac0_sel, dac1_sel = 0, 4  # the42melody on DAC0, sierpinskiharmony on DAC1
                dut.ui_in.value = ((dac1_sel & 0x7) << 4) | ((dac0_sel & 0x7) << 1)
            elif frame_idx == 8:
                mid_cv = [15, 15, 15, 15]
            elif frame_idx == 12:
                dac0_sel, dac1_sel = 2, 1  # untitleddroid (255) on DAC0, fractaltrees on DAC1
                dut.ui_in.value = ((dac1_sel & 0x7) << 4) | ((dac0_sel & 0x7) << 1)

            pwm_frame, dac_mid, ua_mid, v_spice_mid = await _run_frame(mid_cv=mid_cv)
            if frame_idx == 0:
                exp_sample = [0] * len(FORMULAS)
            else:
                t_idx = frame_idx - 1
                if frame_idx <= 3:
                    params = (10, 2, 10, 0)
                elif frame_idx <= 7:
                    params = (5, 1, 3, 0)
                elif frame_idx <= 11:
                    params = (0, 0, 0, 0)
                else:
                    params = (15, 15, 15, 15)
                exp_sample = [fn(t_idx, *params) for fn in FORMULAS]

            w_tran, w_ideal = _check_frame(
                f"Frame {frame_idx}",
                exp_sample,
                pwm_frame,
                (frame_idx * SAMPLE_CLKS + 1) % PWM_PERIOD,
                dac_mid,
                ua_mid,
                v_spice_mid,
                (dac0_sel, dac1_sel),
                bar_out_bit(frame_idx),
            )
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, w_tran)
            max_err_lsb = max(max_err_lsb, w_ideal)

        # Live ena=0 -> 1 standby clamp & full-scale recovery within the same active frame.
        active_codes = dac.codes()
        assert any(c > 0 for c in active_codes), f"Expected non-zero DAC codes: {active_codes}"
        dut.ena.value = 0
        await ClockCycles(dut.clk, 1)
        assert adc_py.ladder_codes() == [0] * 4
        assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
        assert int(dut.ua.value[4]) == 0 and int(dut.ua.value[5]) == 0
        assert read_dbg_out(dut) == 0
        max_standby_mv = 0.0
        if mixed_ams is not None and dac_ams is not None:
            await ClockCycles(dut.clk, 200)  # 25 us @ 8.000 MHz (< 1 core tick = 250 clks)
            standby_v = dac_ams.voltages()
            max_standby_mv = max(abs(v) for v in standby_v) * 1e3
            assert max_standby_mv < 1.0, f"Standby V_spice={standby_v} exceeds 1 mV"

        dut.ena.value = 1
        await ClockCycles(dut.clk, 1)
        assert dac.codes() == active_codes, (
            f"ena=1 recovery DAC codes mismatch: got {dac.codes()}, expected {active_codes}"
        )
        assert [int(dut.ua.value[4]), int(dut.ua.value[5])] == [(c >> 7) & 1 for c in active_codes]
        assert read_dbg_out(dut) == 1  # t == 16 (< 128) -> bar_out HIGH
        max_ena_recover_lsb = 0.0
        if mixed_ams is not None and dac_ams is not None:
            await ClockCycles(dut.clk, 200)  # 25 us @ 8.000 MHz (still within same audio frame)
            lsb = dac_ams.vdd / 256.0
            for ch, (code, v_got) in enumerate(zip(active_codes, dac_ams.voltages(), strict=True)):
                err_lsb = abs(v_got - code * lsb) / lsb
                max_ena_recover_lsb = max(max_ena_recover_lsb, err_lsb)
                max_err_lsb = max(max_err_lsb, err_lsb)
                assert err_lsb < 0.5, (
                    f"ena=1 recovery ch{ch} code={code}: "
                    f"V_spice={v_got:.4f}V vs ideal={code * lsb:.4f}V ({err_lsb:.4f} LSB >= 0.5)"
                )

        # Mid-stream rst_n=0 clamps all ladders and uo_out[4] to 0 and restarts cleanly at Frame 0 / t=0.
        _drive_cv([5, 1, 3, 0])
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 3)
        assert adc_py.ladder_codes() == [0] * 4
        assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
        assert int(dut.ua.value[4]) == 0 and int(dut.ua.value[5]) == 0
        assert read_dbg_out(dut) == 0
        max_reset_mv = 0.0
        if mixed_ams is not None and dac_ams is not None:
            await ClockCycles(dut.clk, 200)  # 25 us @ 8.000 MHz
            reset_v = dac_ams.voltages()
            max_reset_mv = max(abs(v) for v in reset_v) * 1e3
            assert max_reset_mv < 1.0, f"Mid-stream rst_n=0 V_spice={reset_v} exceeds 1 mV"

        dut.rst_n.value = 1
        await RisingEdge(dut.clk)
        for restart_idx in range(4):
            pwm_frame, dac_mid, ua_mid, v_spice_mid = await _run_frame()
            exp_sample = (
                [0] * len(FORMULAS)
                if restart_idx == 0
                else [fn(restart_idx - 1, 10, 2, 10, 0) for fn in FORMULAS]
            )
            w_tran, w_ideal = _check_frame(
                f"Restart frame {restart_idx}",
                exp_sample,
                pwm_frame,
                (restart_idx * SAMPLE_CLKS + 1) % PWM_PERIOD,
                dac_mid,
                ua_mid,
                v_spice_mid,
                (dac0_sel, dac1_sel),
                bar_out_bit(restart_idx),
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
        await ClockCycles(dut.clk, 1)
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
        await ClockCycles(dut.clk, 1)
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
    await adc_ams.start(duration_ns=1_600_000.0, analog_vcd=None)
    try:
        dut.rst_n.value = 1
        await RisingEdge(dut.clk)

        # Wait through Frames 0..3 (Sweep 1), switch to Sweep 2 at Frame 4, verify Frame 4 (t=3) & Frame 8 (t=7).
        for frame in range(9):
            if frame == 4:
                adc_ams.set_voltages(vin2)
                vsums = adc_ams.vsum_voltages()
                assert all(-0.1 <= vs <= vdd + 0.1 for vs in vsums), (
                    f"Out-of-range vsum voltages: {vsums}"
                )

            pwm_ones = [0] * len(FORMULAS)
            dac_mid = None
            for cyc in range(SAMPLE_CLKS):
                await RisingEdge(dut.clk)
                if frame in (4, 8):
                    # Count high clocks over one complete 256-clock PWM cycle inside this
                    # 1000-clock audio sample (cyc=0 holds the prior sample's registered PWM bit).
                    if 1 <= cyc <= PWM_PERIOD:
                        uo = int(dut.uo_out.value)
                        for ch in range(len(FORMULAS)):
                            pwm_ones[ch] += (uo >> ch) & 1
                    if cyc == SAMPLE_CLKS // 2:
                        dac_mid = dac.codes()

            if frame == 4:
                exp_f4 = [FORMULAS[p](3, *exp_codes1) for p in PWM_PINS]
                got_f4 = [pwm_ones[p] for p in PWM_PINS]
                assert got_f4 == exp_f4, (
                    f"[{corner}/{rcorner} {vdd}V {temp}C] Sweep 1 Frame 4 PWM mismatch: "
                    f"got {got_f4}, expected {exp_f4} (codes={exp_codes1})"
                )
                assert pwm_ones[DBG_OUT_PIN] == PWM_PERIOD
                assert pwm_ones[5] == 0 and pwm_ones[6] == 0
                assert dac_mid == [exp_f4[2], exp_f4[1]]
            elif frame == 8:
                exp_f8 = [FORMULAS[p](7, *exp_codes2) for p in PWM_PINS]
                got_f8 = [pwm_ones[p] for p in PWM_PINS]
                assert got_f8 == exp_f8, (
                    f"[{corner}/{rcorner} {vdd}V {temp}C] Sweep 2 Frame 8 PWM mismatch: "
                    f"got {got_f8}, expected {exp_f8} (codes={exp_codes2})"
                )
                assert pwm_ones[DBG_OUT_PIN] == PWM_PERIOD
                assert pwm_ones[5] == 0 and pwm_ones[6] == 0
                assert dac_mid == [exp_f8[2], exp_f8[1]]
    finally:
        await adc_ams.stop()

    dut._log.info(
        f"ADC AMS PVT check ({corner}/{rcorner} @ {vdd:.1f}V {temp:.0f}C, ladder={adc_ams.r2r_spice.name}): "
        f"Vtrip={trips[0]:.3f}..{trips[-1]:.3f}V, max|DNL|={lin.max_dnl:.4f} LSB, "
        f"max|INL|={lin.max_inl:.4f} LSB, live sweeps {exp_codes1} & {exp_codes2} bit-exact"
    )


@cocotb.test()
async def test_wav(dut):
    """Render 8 kHz WAV audio for all 5 PWM tracks + 2 selected R-2R DACs (and AMS SPICE LUT)."""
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
        # Advance to the first posedge sampling rst_n == 1, then skip Frame 0 (reset State.pcm == 0).
        await ClockCycles(dut.clk, 1 + SAMPLE_CLKS)

        pwm_task = cocotb.start_soon(_collect(collect_sample(dut, num_samples)))
        dac_task = cocotb.start_soon(_collect(collect_dac(dut, dac, num_samples)))
        samples = await pwm_task
        dac_frames = await dac_task
    finally:
        adc.stop()

    for i, s in enumerate(samples):
        exp_bar = PWM_PERIOD if bar_out_bit(i + 1) else 0
        assert s[DBG_OUT_PIN] == exp_bar, (
            f"bar_out mismatch at sample {i} (t={i + 1}): got {s[DBG_OUT_PIN]}, exp {exp_bar}"
        )
        assert s[5] == 0 and s[6] == 0, f"Unused uo_out[6:5] non-zero at sample {i}: {s[5:7]}"

    expected = list(golden_sample(num_samples, a, b, c, d))

    out_dir = Path(__file__).resolve().parent / "output"
    for track_ch in PWM_PINS:
        fn = FORMULAS[track_ch]
        write_wav(
            out_dir / f"{fn.__name__}_{SIM_SUFFIX}.wav",
            bytes([s[track_ch] for s in samples]),
        )
        write_wav(
            out_dir / f"{fn.__name__}_golden.wav",
            bytes([s[track_ch] for s in expected]),
        )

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

    for track_ch in PWM_PINS:
        fn = FORMULAS[track_ch]
        pwm_wav = out_dir / f"{fn.__name__}_{SIM_SUFFIX}.wav"
        golden_wav = out_dir / f"{fn.__name__}_golden.wav"
        assert filecmp.cmp(pwm_wav, golden_wav, shallow=False), (
            f"{pwm_wav.name} differs from {golden_wav.name}"
        )

    for track_ch in dac_pins:
        fn = FORMULAS[track_ch]
        pwm_wav = out_dir / f"{fn.__name__}_{SIM_SUFFIX}.wav"
        dac_wav = out_dir / f"{fn.__name__}_{SIM_SUFFIX}_dac.wav"
        golden_wav = out_dir / f"{fn.__name__}_golden.wav"
        assert filecmp.cmp(dac_wav, pwm_wav, shallow=False), (
            f"{dac_wav.name} differs from {pwm_wav.name}"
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
    """Async coroutine harness for /TICK_DIV-tick transport tests with bit-exact DAC checking."""

    def __init__(self, dut, dac0_sel: int = 0, dac1_sel: int = 1):
        self.dut = dut
        self.dac0_sel = dac0_sel
        self.dac1_sel = dac1_sel
        self._sel_bits = ((dac1_sel & 0x7) << 4) | ((dac0_sel & 0x7) << 1)
        self._adc = None
        self._dac = None
        self._tick = 0
        self._prev_step_high = False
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
        await RisingEdge(self.dut.clk)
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
        mode: int = 0,
    ) -> None:
        """Advance `count` core ticks while driving transport pins and checking DAC/bar_out."""
        half_tick = TICK_DIV // 2
        rem_tick = TICK_DIV - half_tick
        pulse_clks = 4
        mode_bit = 0x80 if step_mode else 0
        step_in = short_step or hold_step
        t_rst = short_rst or hold_rst

        for _ in range(count):
            self.dut.ui_in.value = mode_bit | self._sel_bits | (1 if step_in else 0)
            self.dut.uio_in.value = pack_uio_in(t_reset=t_rst, mode=mode)

            if short_step or short_rst:
                await ClockCycles(self.dut.clk, pulse_clks)
                self.dut.ui_in.value = mode_bit | self._sel_bits | (1 if hold_step else 0)
                self.dut.uio_in.value = pack_uio_in(t_reset=hold_rst, mode=mode)
                await ClockCycles(self.dut.clk, half_tick - pulse_clks)
            else:
                await ClockCycles(self.dut.clk, half_tick)

            exp_dacs = [self._held_pcm[self.dac0_sel], self._held_pcm[self.dac1_sel]]
            got_dacs = self._dac.codes()
            assert got_dacs == exp_dacs, (
                f"Transport DAC mismatch at tick={self._tick} t=0x{self.t:08x}: "
                f"got {got_dacs}, expected {exp_dacs}"
            )
            if mode == 0:
                exp_bar = bar_out_bit(self.t)
                got_bar = read_dbg_out(self.dut)
                assert got_bar == exp_bar, (
                    f"bar_out mismatch at tick={self._tick} t=0x{self.t:08x}: "
                    f"got {got_bar}, expected {exp_bar}"
                )
            self.seen_grains.add((self.t >> 8) & 0xFFFFFF)

            await ClockCycles(self.dut.clk, rem_tick)

            # Advance golden state at tick_en (clock TICK_DIV - 1 of this tick)
            if (self._tick % 16) == 15:
                self._active_params = (10, 2, 10, 0)
            sample_tick = (self._tick % 4) == 3
            if sample_tick:
                self._held_pcm = [FORMULAS[p](self.t, *self._active_params) for p in PWM_PINS]

            step_rising = step_in and not self._prev_step_high
            if t_rst:
                self.t = 0
            elif step_mode:
                grain = ((self.t >> 8) + (1 if step_rising else 0)) & 0xFFFFFF
                osc = ((self.t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
                self.t = (grain << 8) | osc
            else:
                self.t = (self.t + (1 if sample_tick else 0)) & 0xFFFFFFFF
            self._prev_step_high = hold_step
            self._tick += 1


@cocotb.test()
async def test_step_mode_freeze(dut):
    """Verify ui_in[7] step_mode=1 freezes grain while low byte t[7:0] keeps advancing."""
    async with _TransportHarness(dut) as tr:
        await tr.run_ticks(16, step_mode=False)
        await tr.run_ticks(16, step_mode=True)
        assert tr.seen_grains == {0}
        assert tr.t == 8


@cocotb.test()
async def test_step_in_short_pulse(dut):
    """Verify a narrow 4-clock ui_in[0] step_in pulse is stretched and steps grain +1 once."""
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
    """Verify narrow uio_in[0] t_reset pulse and multi-tick hold reset/hold t = 0 cleanly."""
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
async def test_bar_out_transport_and_wrap(dut):
    """Verify #58 zero-FF bar_out standby clamp at t=0, 16384-sample wrap via step_in, and t_reset."""
    await init_dut(dut, mode=0)

    # Even with t == 0, rst_n == 0 forces uo_out[4] == 0 combinationally; uio stays all-input.
    assert read_dbg_out(dut) == 0
    assert int(dut.uio_oe.value) == 0x00 and int(dut.uio_out.value) == 0x00

    # Release reset (no clock edge needed): bar_out rises immediately at t == 0.
    dut.rst_n.value = 1
    await Timer(10, unit="ns")
    assert read_dbg_out(dut) == 1

    # Combinational standby clamp at t == 0 (no clock edge).
    dut.ena.value = 0
    await Timer(10, unit="ns")
    assert read_dbg_out(dut) == 0
    dut.ena.value = 1
    await Timer(10, unit="ns")
    assert read_dbg_out(dut) == 1

    # Fast-forward grain 0 -> 64 (t = 0x4010, t[13:7] == 7'b0) via 64 short step_in pulses
    # so 4-state Icarus GL verifies the exact 16384-sample bar wrap in ~70 ticks.
    async with _TransportHarness(dut) as tr:
        await tr.run_ticks(1, step_mode=True)
        assert tr.t == 0 and read_dbg_out(dut) == 1

        # 64 consecutive step_in pulses advance grain 0 -> 64 while osc advances 0 -> 16 (< 128).
        # _TransportHarness asserts bar_out == bar_out_bit(tr.t) on every tick (1 at grain=0, 0 on 1..63).
        await tr.run_ticks(64, step_mode=True, short_step=True)
        assert (tr.t >> 8) == 64 and (tr.t & 0xFF) == 16

        # Tick 65: grain == 64 (t = 0x4010 = 16400, t[13:7] == 0) -> bar_out rises HIGH!
        await tr.run_ticks(1, step_mode=True)
        assert read_dbg_out(dut) == 1

        # Step grain 64 -> 65 -> bar_out falls LOW.
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(1, step_mode=True)
        assert (tr.t >> 8) == 65 and read_dbg_out(dut) == 0

        # Pulse t_reset -> t returns to 0 and bar_out rises HIGH again.
        await tr.run_ticks(1, step_mode=True, short_rst=True)
        await tr.run_ticks(1, step_mode=True)
        assert tr.t == 0 and read_dbg_out(dut) == 1


@cocotb.test()
async def test_debug_mode_adc_bypass(dut):
    """Verify MODE=01 ADC bypass (0x0a2a), Track 0 MSB fallback, ena clamp, and live switch to 00."""
    adc, dac = await init_dut(dut, dac0_sel=0, dac1_sel=2, mode=1)
    adc.set_codes([0, 0, 0, 0])
    adc.start()
    try:
        dut.rst_n.value = 1
        await RisingEdge(dut.clk)

        # Step grain 0 -> 40 (40 ticks = 2.5 ADC sweeps) in MODE=01:
        #   - mode_q latches 1 at end of tick 0.
        #   - Background self.params latches 0x0000 while params_eff remains 0x0a2a.
        #   - After 40 ticks, adc.count == 8 (aligned to start of 4-tick audio frame) and t == 10250.
        half_tick = TICK_DIV // 2
        pulse_clks = 4
        for _ in range(40):
            dut.ui_in.value = pack_ui_in(dac0_sel=0, dac1_sel=2, step_in=True, step_mode=True)
            dut.uio_in.value = pack_uio_in(mode=1)
            await ClockCycles(dut.clk, pulse_clks)
            dut.ui_in.value = pack_ui_in(dac0_sel=0, dac1_sel=2, step_in=False, step_mode=True)
            await ClockCycles(dut.clk, TICK_DIV - pulse_clks)

        # Release step_mode=0; advance 3 audio frames (t = 10250, 10251, 10252).
        dut.ui_in.value = pack_ui_in(dac0_sel=0, dac1_sel=2, step_mode=False)
        await _wait_frames(dut, 3)

        # Frame after t=10252 (self.t == 10253, pcm == samples(10252, 0x0a2a)):
        # the42melody(10252, 0x0a2a) = 120 (0x78, MSB=0), untitleddroid = 10.
        await Timer((SAMPLE_CLKS // 2) * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)
        assert dac.codes() == [120, 10], f"MODE=01 t=10252 DAC mismatch: {dac.codes()}"
        assert read_dbg_out(dut) == 0
        await Timer((SAMPLE_CLKS - SAMPLE_CLKS // 2) * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)

        # Frame after t=10253 (self.t == 10254, pcm == samples(10253, 0x0a2a)):
        # the42melody(10253, 0x0a2a) = 130 (0x82, MSB=1), untitleddroid = 10.
        await ClockCycles(dut.clk, half_tick)
        assert dac.codes() == [130, 10], f"MODE=01 t=10253 DAC mismatch: {dac.codes()}"
        assert read_dbg_out(dut) == 1

        # Combinational standby clamp while pcm[0][7] == 1 and DACs are active.
        dut.ena.value = 0
        await Timer(10, unit="ns")
        assert dac.codes() == [0, 0] and read_dbg_out(dut) == 0
        dut.ena.value = 1
        await Timer(10, unit="ns")
        assert dac.codes() == [130, 10] and read_dbg_out(dut) == 1

        # Switch MODE 01 -> 00 during tick 0 of this frame; latches into mode_q at end of tick 0.
        dut.uio_in.value = pack_uio_in(mode=0)
        await ClockCycles(dut.clk, TICK_DIV)  # now mid tick 1 of same frame (t still 10254)
        assert read_dbg_out(dut) == bar_out_bit(10254) == 0

        # Finish remaining clocks of this frame; tick 3 computes samples(10254, live 0x0000).
        rem_frame = SAMPLE_CLKS - half_tick - TICK_DIV
        await Timer(rem_frame * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)

        # Next frame (pcm == samples(10254, 0x0000)): the42melody=0, untitleddroid=242.
        # Proves background self.params=0x0000 was kept live during MODE=01 (no 16-tick stall).
        await ClockCycles(dut.clk, half_tick)
        assert dac.codes() == [0, 242], f"MODE=00 live restore mismatch: {dac.codes()}"
        assert read_dbg_out(dut) == 0

        # Switch MODE 00 -> 01 during tick 0; tick 0 latches mode_q=1, tick 3 computes samples(10255, 0x0a2a).
        dut.uio_in.value = pack_uio_in(mode=1)
        await Timer((SAMPLE_CLKS - half_tick) * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)

        # Next frame (pcm == samples(10255, 0x0a2a)): the42melody=150 (0x96, MSB=1), untitleddroid=10.
        await ClockCycles(dut.clk, half_tick)
        assert dac.codes() == [150, 10], f"MODE=01 re-entry mismatch: {dac.codes()}"
        assert read_dbg_out(dut) == 1
        assert int(dut.uio_oe.value) == 0x00 and int(dut.uio_out.value) == 0x00
    finally:
        adc.stop()


@cocotb.test()
async def test_debug_mode_adc_loopback_and_serial(dut):
    """Verify MODE=11 ADC DAC loopback ({adc[sel], 4'b0} + fallback) and 16-bit 32 kHz serial readout."""
    adc, dac = await init_dut(dut, dac0_sel=0, dac1_sel=1, mode=3)
    cv1 = [5, 9, 12, 3]  # 0x3C95
    cv2 = [15, 0, 10, 5]  # 0x5A0F (rail codes 0x0 and 0xF)
    adc.set_codes(cv1)
    adc.start()
    try:
        dut.rst_n.value = 1
        await RisingEdge(dut.clk)

        half_tick = TICK_DIV // 2
        rem_tick = TICK_DIV - half_tick

        # Sweep 1 (ticks 0..15): tick 0 has mode_q=0 (bar_out=1) and latches mode_q=3;
        # ticks 1..15 stream bits 1..15 of reset params_reg=0x0A2A while capturing CV1=0x3C95.
        for tick in range(16):
            await ClockCycles(dut.clk, half_tick)
            if tick == 0:
                assert read_dbg_out(dut) == 1
            else:
                assert dac.codes() == [0xA0, 0x20], f"Sweep 1 tick {tick} DAC: {dac.codes()}"
                assert read_dbg_out(dut) == ((0x0A2A >> tick) & 1), (
                    f"Sweep 1 serial mismatch at bit {tick}"
                )
            await ClockCycles(dut.clk, rem_tick)

        # Sweep 2 (ticks 16..31): read back latched CV1=0x3C95 across all 16 bits while capturing CV2.
        adc.set_codes(cv2)
        bits_16_31: list[int] = []
        sel_windows = [
            ((0, 1), [0x50, 0x90]),
            ((2, 3), [0xC0, 0x30]),
            ((5, 6), [0x50, 0x90]),  # out-of-range fallback -> adc[0], adc[1]
            ((4, 7), [0x50, 0x90]),  # out-of-range fallback -> adc[0], adc[1]
        ]
        for tick in range(16):
            (s0, s1), exp_codes = sel_windows[tick // 4]
            dut.ui_in.value = pack_ui_in(dac0_sel=s0, dac1_sel=s1)
            await ClockCycles(dut.clk, half_tick)
            assert dac.codes() == exp_codes, (
                f"MODE=11 tick {16 + tick} sel=({s0},{s1}) DAC: got {dac.codes()}, exp {exp_codes}"
            )
            assert [int(dut.ua.value[4]), int(dut.ua.value[5])] == [(c >> 7) & 1 for c in exp_codes]
            bit = read_dbg_out(dut)
            bits_16_31.append(bit)

            # On tick 16 (adc.count == 0, bit 0 of 0x3C95 is 1): test combinational ena=0 clamp.
            if tick == 0:
                assert bit == 1
                dut.ena.value = 0
                await Timer(10, unit="ns")
                assert dac.codes() == [0, 0] and read_dbg_out(dut) == 0
                dut.ena.value = 1
                await Timer(10, unit="ns")
                assert dac.codes() == exp_codes and read_dbg_out(dut) == 1

            await ClockCycles(dut.clk, rem_tick)

        word1 = sum(b << i for i, b in enumerate(bits_16_31))
        assert word1 == 0x3C95, f"Sweep 2 serial readout mismatch: got 0x{word1:04x}, exp 0x3c95"

        # Sweep 3 (ticks 32..47): read back latched CV2=0x5A0F (verifying rail codes 0x0 & 0xF).
        bits_32_47: list[int] = []
        for tick in range(16):
            if tick < 8:
                dut.ui_in.value = pack_ui_in(dac0_sel=0, dac1_sel=1)
                exp_codes = [0xF0, 0x00]
            else:
                dut.ui_in.value = pack_ui_in(dac0_sel=2, dac1_sel=3)
                exp_codes = [0xA0, 0x50]
            await ClockCycles(dut.clk, half_tick)
            assert dac.codes() == exp_codes, (
                f"MODE=11 Sweep 3 tick {tick} DAC: got {dac.codes()}, exp {exp_codes}"
            )
            bits_32_47.append(read_dbg_out(dut))
            await ClockCycles(dut.clk, rem_tick)

        word2 = sum(b << i for i, b in enumerate(bits_32_47))
        assert word2 == 0x5A0F, f"Sweep 3 serial readout mismatch: got 0x{word2:04x}, exp 0x5a0f"
        assert int(dut.uio_oe.value) == 0x00 and int(dut.uio_out.value) == 0x00
    finally:
        adc.stop()


@cocotb.test()
async def test_debug_mode_dac_ramp_and_bar_pulse(dut):
    """Verify MODE=10 full 256-code DAC ramp BIST, 31.25 Hz sync, ena clamp, t_reset, and bar_out 127->128."""
    _, dac = await init_dut(dut, dac0_sel=3, dac1_sel=4, mode=2)

    # Reset clamps both DACs and dbg_out to 0.
    assert dac.codes() == [0, 0]
    assert read_dbg_out(dut) == 0
    assert int(dut.uio_oe.value) == 0x00 and int(dut.uio_out.value) == 0x00

    dut.rst_n.value = 1
    await RisingEdge(dut.clk)

    prev_v: float | None = None
    mid_tick1 = TICK_DIV + TICK_DIV // 2  # 375 clks: inside tick 1 (mode_q == 2 even on frame 0!)
    for frame in range(257):
        await Timer(mid_tick1 * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)
        used_clks = mid_tick1

        exp_code = frame & 0xFF
        exp_sync = (exp_code >> 7) & 1
        assert dac.codes() == [exp_code, exp_code], (
            f"MODE=10 ramp mismatch at frame {frame}: got {dac.codes()}, exp {[exp_code, exp_code]}"
        )
        assert [int(dut.ua.value[4]), int(dut.ua.value[5])] == [exp_sync, exp_sync]
        assert read_dbg_out(dut) == exp_sync, (
            f"MODE=10 sync mismatch at frame {frame}: got {read_dbg_out(dut)}, exp {exp_sync}"
        )
        volts = dac.voltages()
        exp_v = exp_code * 3.3 / 256.0
        assert all(abs(v - exp_v) < 1e-9 for v in volts)
        if 1 <= frame <= 255 and prev_v is not None:
            assert volts[0] > prev_v, f"DAC ramp non-monotonic at code {frame}"
        prev_v = volts[0]

        # Spot-check #58 bar_out at t = 0, 127, 128, 255 inside ticks 2..3 of the same frame
        # (t only increments at the end of tick 3, so switching mode for 1 tick preserves t == frame!).
        if frame in (0, 127, 128, 255):
            dut.uio_in.value = pack_uio_in(mode=0)
            await Timer(TICK_DIV * PERIOD_PS - PERIOD_PS // 2, unit="ps")
            await RisingEdge(dut.clk)
            used_clks += TICK_DIV
            assert read_dbg_out(dut) == bar_out_bit(frame), (
                f"bar_out spot-check failed at t={frame}: got {read_dbg_out(dut)}, exp {bar_out_bit(frame)}"
            )
            dut.uio_in.value = pack_uio_in(mode=2)
            await Timer(TICK_DIV * PERIOD_PS - PERIOD_PS // 2, unit="ps")
            await RisingEdge(dut.clk)
            used_clks += TICK_DIV
            assert read_dbg_out(dut) == exp_sync
            assert dac.codes() == [exp_code, exp_code]

        # Combinational standby clamp during active MODE=10 ramp (when sync == 1 and code != 0).
        if frame in (128, 255):
            dut.ena.value = 0
            await Timer(10, unit="ns")
            assert dac.codes() == [0, 0] and dac.voltages() == [0.0, 0.0]
            assert read_dbg_out(dut) == 0
            dut.ena.value = 1
            await Timer(10, unit="ns")
            assert dac.codes() == [exp_code, exp_code] and read_dbg_out(dut) == 1

        rem_clks = SAMPLE_CLKS - used_clks
        await Timer(rem_clks * PERIOD_PS - PERIOD_PS // 2, unit="ps")
        await RisingEdge(dut.clk)

    # Frame 257 (t == 257 -> code 1): pulse t_reset=1 for 4 clocks to reset ramp back to code 0.
    await ClockCycles(dut.clk, TICK_DIV // 2)
    assert dac.codes() == [1, 1] and read_dbg_out(dut) == 0
    dut.uio_in.value = pack_uio_in(t_reset=True, mode=2)
    await ClockCycles(dut.clk, 4)
    dut.uio_in.value = pack_uio_in(mode=2)
    await ClockCycles(dut.clk, TICK_DIV)
    assert dac.codes() == [0, 0] and read_dbg_out(dut) == 0
    assert int(dut.uio_oe.value) == 0x00 and int(dut.uio_out.value) == 0x00
