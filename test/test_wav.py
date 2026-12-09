# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Single parametric cocotb + pytest WAV verification suite spanning all MegaBytebeat variants.

Variants:
  - `tt`:        Tiny Tapeout `tt_um_proppy_megabytebeat` (5 tracks, 2 muxed 3.3 V DACs, direct 32 kHz)
  - `ishikai`:   ISHI-KAI `megabytebeat_macro` (5 tracks, 5 simultaneous 5.0 V DACs, 8 MHz /250)
  - `ishikai16`: ISHI-KAI `megabytebeat16` (16 tracks, 8 simultaneous 5.0 V DACs + A/B side, 32 kHz)

Renders 8 kHz 8-bit unsigned WAVs for every track of each variant into `test/output/<variant>/`
and verifies bit-for-bit parity (`filecmp.cmp`) against the shared Python reference in
`test/formulas.py`.
"""

from __future__ import annotations

import array
from dataclasses import dataclass
import filecmp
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

from analog_model import R2RAdcModel, R2RDacModel  # noqa: E402
from formulas import TRACK_NAMES_16, eval_tracks_16  # noqa: E402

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
    verilator_samples: int
    icarus_samples: int
    needs_clk_div: bool = False
    is_tt: bool = False


VARIANTS: tuple[_WavVariant, ...] = (
    _WavVariant(
        name="tt",
        rtl_env="TT_CORE_RTL",
        rtl_default=SRC_DIR / "megabytebeat.sv",
        hdl_toplevel="tb",
        vdd=3.3,
        n_tracks=5,
        n_dacs=2,
        verilator_samples=8 * SAMPLE_RATE,
        icarus_samples=128,
        is_tt=True,
    ),
    _WavVariant(
        name="ishikai",
        rtl_env="ISHIKAI_CORE_RTL",
        rtl_default=SRC_DIR / "megabytebeat.v",
        hdl_toplevel="ishikai_macro_tb",
        vdd=5.0,
        n_tracks=5,
        n_dacs=5,
        verilator_samples=256,
        icarus_samples=32,
        needs_clk_div=True,
    ),
    _WavVariant(
        name="ishikai16",
        rtl_env="ISHIKAI16_CORE_RTL",
        rtl_default=SRC_DIR / "megabytebeat16.v",
        hdl_toplevel="ishikai16_tb",
        vdd=5.0,
        n_tracks=16,
        n_dacs=8,
        verilator_samples=8 * SAMPLE_RATE,
        icarus_samples=128,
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
        dut.ua_in.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        await FallingEdge(dut.clk)
        adc.start()
        dut.ena.value = 1
        return adc, dac, dut.u_dut.gclk

    if variant.name == "ishikai16":
        cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
        dut.rst.value = 1
        dut.en.value = 1
        dut.step_in.value = 0
        dut.step_mode.value = 0
        dut.t_rst.value = 0
        dut.ua_in.value = 0
        dut.side.value = 0
        for _ in range(4):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.rst.value = 0
        adc.start()
        return adc, dac, dut.clk

    raise ValueError(f"Unknown WAV variant: {variant.name}")


async def _capture_frame(
    dut, variant: _WavVariant, dac: R2RDacModel
) -> tuple[list[int], int | None]:
    """Capture all `variant.n_tracks` DAC codes across the 4 core-clock ticks of 1 audio sample."""
    core_clk = dut.u_dut.gclk if variant.name == "ishikai" else dut.clk
    uo_byte: int | None = None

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
        await Timer(20, unit="ns")
        tracks = dac.codes()
        for _ in range(4):
            await RisingEdge(core_clk)
        return tracks, None

    if variant.name == "ishikai16":
        # Toggle 1-bit A/B side across phases 0..1 of the held 4-tick PCM frame to capture all 16 tracks.
        dut.side.value = 0
        await Timer(10, unit="ns")
        side_a = dac.codes()
        await RisingEdge(core_clk)

        dut.side.value = 1
        await Timer(10, unit="ns")
        side_b = dac.codes()
        await RisingEdge(core_clk)

        await RisingEdge(core_clk)
        await RisingEdge(core_clk)
        return side_a + side_b, None

    raise ValueError(f"Unknown WAV variant: {variant.name}")


@cocotb.test()
async def cocotb_render_and_verify_wav(dut):
    """Capture 8 kHz WAVs for every track of `WAV_VARIANT` and assert byte-exact golden parity."""
    variant = VARIANTS_BY_NAME[os.environ["WAV_VARIANT"]]
    num_samples = int(os.environ["WAV_NUM_SAMPLES"])

    adc, dac, core_clk = await _init_variant(dut, variant)
    captured = [bytearray() for _ in range(variant.n_tracks)]
    uo_frames = bytearray()

    try:
        # Skip Frame 0 (4 core ticks: tick 3 latches State.pcm = f(t=0)).
        for _ in range(4):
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
        vals = eval_tracks_16(t, *_INIT_PARAMS)
        for idx in range(variant.n_tracks):
            golden[idx].append(vals[idx])

    out_dir = TEST_DIR / "output" / variant.name
    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_16[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_sim_dac.wav"
        write_wav(golden_wav, bytes(golden[idx]))
        write_wav(dac_wav, bytes(captured[idx]))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {dac_wav.name} differs from {golden_wav.name} ({num_samples} samples)"
        )

    if variant.name == "tt":
        stem0 = f"00_{TRACK_NAMES_16[0]}"
        uo_wav = out_dir / f"{stem0}_sim.wav"
        write_wav(uo_wav, bytes(uo_frames))
        assert filecmp.cmp(uo_wav, out_dir / f"{stem0}_golden.wav", shallow=False), (
            f"[tt] {uo_wav.name} differs from {stem0}_golden.wav"
        )

    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} track WAVs x {num_samples} samples "
        f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz) -> {out_dir}"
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

    if variant.name == "ishikai16":
        sources = [
            TEST_DIR / "tb_ishikai_16tracks.v",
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
