# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Single parametric cocotb + pytest WAV verification suite spanning all top-level variants.

Variants:
  - `tt`:      Tiny Tapeout `tt_um_proppy_megabytebeat` (5 tracks, 2 muxed 3.3 V DACs, direct 32 kHz)
  - `ishikai`: ISHI-KAI `megabytebeat_macro` (24 tracks across Side A/B/Bonus + DMM, 8 simultaneous
               5.0 V DACs, 8 MHz /250)

Renders 8 kHz 8-bit unsigned WAVs for every track of each variant into `test/output/<variant>/`,
asserts bit-for-bit parity (`filecmp.cmp`) against `test/formulas.py`, and when `AMS_NGSPICE=1`
is set also verifies live `libngspice0` `DacAmsBridge` (`cocotbext-ams`) DC-LUT WAVs at the
variant's native VDD (3.3 V TT / 5.0 V ISHI-KAI, with optional post-PnR `SPEF_FILE`).
"""

from __future__ import annotations

import array
from dataclasses import dataclass
import filecmp
import math
import os
from pathlib import Path
import sys
import wave

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer
from cocotb_tools.runner import get_runner
import pytest

TEST_DIR = Path(__file__).resolve().parent
if str(TEST_DIR) not in sys.path:
    sys.path.insert(0, str(TEST_DIR))

from analog_model import DacAmsBridge, R2RAdcModel, R2RDacModel  # noqa: E402
from formulas import TRACK_NAMES_24, eval_tracks_24  # noqa: E402

REPO_ROOT = TEST_DIR.parent
SRC_DIR = REPO_ROOT / "src"
ISHIKAI_DIR = REPO_ROOT / "ishikai"

SAMPLE_RATE = 8000
_INIT_PARAMS = (0xA, 0x2, 0xA, 0x0)  # matches AdcState reset default 0x0a2a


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


def _pack_tt_ui(dac0_sel: int, dac1_sel: int) -> int:
    return ((dac1_sel & 0x7) << 5) | ((dac0_sel & 0x7) << 2)


@dataclass(frozen=True)
class _WavVariant:
    name: str
    rtl_env: str
    rtl_default: Path
    hdl_toplevel: str
    vdd: float
    n_tracks: int
    n_dacs: int
    out_nets: tuple[str, ...]
    verilator_samples: int
    icarus_samples: int


VARIANTS: tuple[_WavVariant, ...] = (
    _WavVariant(
        name="tt",
        rtl_env="TT_CORE_RTL",
        rtl_default=SRC_DIR / "megabytebeat.sv",
        hdl_toplevel="tb",
        vdd=3.3,
        n_tracks=5,
        n_dacs=2,
        out_nets=("ua[4]", "ua[5]"),
        verilator_samples=8 * SAMPLE_RATE,
        icarus_samples=128,
    ),
    _WavVariant(
        name="ishikai",
        rtl_env="ISHIKAI_CORE_RTL",
        rtl_default=SRC_DIR / "megabytebeat.v",
        hdl_toplevel="ishikai_macro_tb",
        vdd=5.0,
        n_tracks=24,
        n_dacs=8,
        out_nets=tuple(f"ua[{k}]" for k in range(4, 12)),
        verilator_samples=256,
        icarus_samples=32,
    ),
)
VARIANTS_BY_NAME = {v.name: v for v in VARIANTS}


async def _init_variant(dut, variant: _WavVariant):
    """Reset the DUT for `variant`, start its clock + ADC model, and return `(adc, dac, core_clk)`."""
    adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=variant.vdd)
    dac = R2RDacModel(dut, expected_channels=variant.n_dacs, vdd=variant.vdd)
    assert dac.channels == variant.n_dacs
    adc.set_codes(list(_INIT_PARAMS))

    if variant.name == "tt":
        cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
        dut.ena.value = 1
        dut.rst_n.value = 0
        dut.ui_in.value = _pack_tt_ui(0, 1)
        dut.uio_in.value = 0
        dut.ua_in.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        adc.start()
        return adc, dac, dut.clk

    if variant.name == "ishikai":
        cocotb.start_soon(Clock(dut.clk, 125, unit="ns").start())
        dut.rst_n.value = 0
        dut.ena.value = 0
        dut.step_in.value = 0
        dut.step_mode.value = 0
        dut.t_reset.value = 0
        dut.side.value = 0
        dut.ua_in.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        await FallingEdge(dut.clk)
        adc.start()
        dut.ena.value = 1
        return adc, dac, dut.u_dut.gclk

    raise ValueError(f"Unknown WAV variant: {variant.name}")


async def _capture_frame(
    dut, variant: _WavVariant, dac: R2RDacModel
) -> tuple[list[int], int | None]:
    """Capture all `variant.n_tracks` DAC codes across the 4 core-clock ticks of 1 audio sample."""
    core_clk = dut.u_dut.gclk if variant.name == "ishikai" else dut.clk

    if variant.name == "tt":
        # Cycle the 2 muxed DACs across phases 0..2 of the held 4-tick PCM frame to capture all 5 tracks.
        tracks = [0] * 5
        dut.ui_in.value = _pack_tt_ui(0, 1)
        await Timer(10, unit="ns")
        c0 = dac.codes()
        tracks[0], tracks[1] = c0[0], c0[1]
        uo_byte = int(dut.uo_out.value)
        await RisingEdge(core_clk)

        dut.ui_in.value = _pack_tt_ui(2, 3)
        await Timer(10, unit="ns")
        c1 = dac.codes()
        tracks[2], tracks[3] = c1[0], c1[1]
        await RisingEdge(core_clk)

        dut.ui_in.value = _pack_tt_ui(4, 0)
        await Timer(10, unit="ns")
        tracks[4] = dac.codes()[0]
        await RisingEdge(core_clk)

        await RisingEdge(core_clk)
        return tracks, uo_byte

    if variant.name == "ishikai":
        # `side` passes through a 2-FF `input_sync` on `gclk`. Drive the next side ahead of the
        # pipeline: with `side=1` driven during Frame 0's last 2 ticks, phases 0..3 observe
        # Side A (0), Side B (1), Bonus (2), and DMM (3) in a single 4-tick audio frame!
        # Simpler & 2-FF-safe: pipeline side 2 ticks ahead across phases 0..3:
        #   Before phase 0: side_sync == 0 (SIDE_A), ff0 == 1 (SIDE_B), input == 2 (BONUS)
        #   After phase 0 edge: side_sync == 1 (SIDE_B), ff0 == 2 (BONUS), input == 3 (DMM)
        #   After phase 1 edge: side_sync == 2 (BONUS),  ff0 == 3 (DMM),   input == 0 (SIDE_A)
        #   After phase 2 edge: side_sync == 3 (DMM),    ff0 == 0 (SIDE_A), input == 1 (SIDE_B)
        #   After phase 3 edge: side_sync == 0 (SIDE_A), ff0 == 1 (SIDE_B) -> ready for next frame!
        dut.side.value = 2
        await Timer(20, unit="ns")
        side_a = dac.codes()
        await RisingEdge(core_clk)

        dut.side.value = 3
        await Timer(20, unit="ns")
        side_b = dac.codes()
        await RisingEdge(core_clk)

        dut.side.value = 0
        await Timer(20, unit="ns")
        bonus = dac.codes()
        await RisingEdge(core_clk)

        dut.side.value = 1
        await Timer(20, unit="ns")
        dmm = dac.codes()
        assert dmm == [bonus[7]] * 8, f"Side::DMM expected {[bonus[7]] * 8}, got {dmm}"
        await RisingEdge(core_clk)
        return side_a + side_b + bonus, None

    raise ValueError(f"Unknown WAV variant: {variant.name}")


@cocotb.test()
async def cocotb_render_and_verify_wav(dut):
    """Capture 8 kHz WAVs for every track of `WAV_VARIANT` and assert byte-exact golden parity."""
    variant = VARIANTS_BY_NAME[os.environ["WAV_VARIANT"]]
    num_samples = int(os.environ["WAV_NUM_SAMPLES"])

    adc, dac, core_clk = await _init_variant(dut, variant)
    ams = DacAmsBridge.create(
        dut, expected_channels=variant.n_dacs, vdd=variant.vdd, out_nets=variant.out_nets
    )
    dac_luts = ams.measure_dc_luts() if ams is not None else None
    if dac_luts is not None:
        for ch, lut in enumerate(dac_luts):
            assert all(lut[k + 1] > lut[k] for k in range(255)), (
                f"[{variant.name}] libngspice0 256-code DC LUT non-monotonic on ch{ch}"
            )

    captured = [bytearray() for _ in range(variant.n_tracks)]
    uo_frames = bytearray()

    try:
        # Skip Frame 0 (4 core ticks: tick 3 latches State.pcm = f(t=0)).
        # For `ishikai`, prime the 2-FF `side` synchronizer during ticks 2..3 so phase 0 of
        # sample 0 observes side_sync=0 (SIDE_A) with ff0=1 (SIDE_B) queued next.
        for tick in range(4):
            if variant.name == "ishikai":
                dut.side.value = 1 if tick == 3 else 0
            await RisingEdge(core_clk)

        for _ in range(num_samples):
            frame, uo_byte = await _capture_frame(dut, variant, dac)
            for idx, sample in enumerate(frame):
                captured[idx].append(sample)
            if uo_byte is not None:
                uo_frames.append(uo_byte)
    finally:
        adc.stop()

    golden = [bytearray() for _ in range(variant.n_tracks)]
    for t in range(num_samples):
        vals = eval_tracks_24(t, *_INIT_PARAMS)
        for idx in range(variant.n_tracks):
            golden[idx].append(vals[idx])

    out_dir = TEST_DIR / "output" / variant.name
    max_ams_err_lsb = 0.0
    sum_sq_err_lsb = 0.0
    total_ams_pts = 0
    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_sim_dac.wav"
        write_wav(golden_wav, bytes(golden[idx]))
        write_wav(dac_wav, bytes(captured[idx]))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {dac_wav.name} differs from {golden_wav.name} ({num_samples} samples)"
        )
        if ams is not None and dac_luts is not None:
            dac_ch = idx % variant.n_dacs
            lsb = ams.vdd / 256.0
            v_track: list[float] = []
            for code in captured[idx]:
                v_val = dac_luts[dac_ch][code]
                v_track.append(v_val)
                err = abs(v_val - code * lsb) / lsb
                max_ams_err_lsb = max(max_ams_err_lsb, err)
                sum_sq_err_lsb += err * err
                total_ams_pts += 1
            ams_wav = out_dir / f"{stem}_sim_ams.wav"
            write_wav(ams_wav, bytes([max(0, min(255, round(v / lsb))) for v in v_track]))
            write_wav_16bit(out_dir / f"{stem}_sim_ams_16bit.wav", v_track, vdd=ams.vdd)
            assert filecmp.cmp(ams_wav, golden_wav, shallow=False), (
                f"[{variant.name}] {ams_wav.name} differs from {golden_wav.name}"
            )

    if variant.name == "tt":
        stem0 = f"00_{TRACK_NAMES_24[0]}"
        uo_wav = out_dir / f"{stem0}_sim.wav"
        write_wav(uo_wav, bytes(uo_frames))
        assert filecmp.cmp(uo_wav, out_dir / f"{stem0}_golden.wav", shallow=False), (
            f"[tt] {uo_wav.name} differs from {stem0}_golden.wav"
        )

    ams_msg = ""
    if ams is not None and total_ams_pts > 0:
        rms_err_lsb = math.sqrt(sum_sq_err_lsb / total_ams_pts)
        ams_msg = f" [AMS {ams.vdd:.1f}V: max={max_ams_err_lsb:.4f} LSB, rms={rms_err_lsb:.4f} LSB]"
    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} track WAVs x {num_samples} samples "
        f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz){ams_msg} -> {out_dir}"
    )


def _resolve_rtl(env_var: str, default_path: Path) -> Path:
    path = Path(os.environ.get(env_var, str(default_path)))
    if not path.is_file():
        raise FileNotFoundError(f"Missing {path} (generate XLS RTL first or set {env_var})")
    return path


def _variant_sources(variant: _WavVariant, sim: str) -> tuple[list[Path], list[str]]:
    core_rtl = _resolve_rtl(variant.rtl_env, variant.rtl_default)
    common = [
        SRC_DIR / "sc_adc_ramp_1ch_4b.v",
        SRC_DIR / "r2r_ladder_4bit_sum.v",
        SRC_DIR / "sc_r2r_dac_8bit.v",
        SRC_DIR / "r2r_ladder_8bit.v",
    ]
    if variant.name == "tt":
        sources: list[Path] = []
        build_args: list[str] = []
        if sim == "verilator":
            sources.append(TEST_DIR / "verilator.vlt")
            build_args = ["--no-public-flat-rw", "--no-timing", "--comp-limit-syms", "256"]
        sources.extend(
            [
                TEST_DIR / "tb.v",
                SRC_DIR / "tt_um_proppy_megabytebeat.v",
                SRC_DIR / "input_sync.v",
                core_rtl,
                *common,
            ]
        )
        return sources, build_args

    if variant.name == "ishikai":
        clk_div_v = _resolve_rtl("ISHIKAI_CLK_DIV_RTL", SRC_DIR / "clk_div.v")
        sources = [
            TEST_DIR / "tb_ishikai_macro.v",
            ISHIKAI_DIR / "megabytebeat_macro.sv",
            SRC_DIR / "input_sync.v",
            clk_div_v,
            core_rtl,
            *common,
        ]
        build_args = ["--comp-limit-syms", "256"] if sim == "verilator" else []
        return sources, build_args

    raise ValueError(f"Unknown WAV variant: {variant.name}")


@pytest.mark.parametrize("variant", VARIANTS, ids=lambda v: v.name)
def test_wav(variant: _WavVariant, tmp_path: Path) -> None:
    """Render and golden-check 8 kHz WAVs for every track of `variant`."""
    sim = os.environ.get("SIM", "verilator")
    default_samples = variant.verilator_samples if sim == "verilator" else variant.icarus_samples
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    sources, build_args = _variant_sources(variant, sim)

    runner = get_runner(sim)
    build_dir = tmp_path / f"build_{variant.name}"
    runner.build(
        sources=sources,
        defines={"SIM": 1},
        includes=[SRC_DIR],
        build_args=build_args,
        hdl_toplevel=variant.hdl_toplevel,
        timescale=("1ns", "1ps"),
        build_dir=build_dir,
        always=True,
    )
    runner.test(
        hdl_toplevel=variant.hdl_toplevel,
        test_module="test_wav",
        build_dir=build_dir,
        extra_env={
            "PYTHONPATH": str(TEST_DIR),
            "WAV_VARIANT": variant.name,
            "WAV_NUM_SAMPLES": str(num_samples),
        },
    )
