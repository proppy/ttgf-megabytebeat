# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared lowering-integrity digital WAV cocotb testbase (`model <-> sv` RTL and `model <-> gl` post-PnR).

Instantiated per target in `ttgf/test_ttgf_cocotb.py` and `ishikai/test_ishikai_cocotb.py`.
Writes `gen/output/<variant>/<track>_{sim,glsim}_dac.wav` and asserts bit-exact `filecmp`
parity against Python reference golden WAVs (`bytebeat/formulas.py`).
"""

from __future__ import annotations

import filecmp
import os

import cocotb

from bytebeat.formulas import TRACK_NAMES_24, eval_tracks_24
from stuff.harness import TopDutAdapter, capture_wav_tracks, current_variant
from stuff.runner import (
    INIT_PARAMS,
    OUTPUT_DIR,
    VARIANTS,
    is_gates_mode,
    run_cocotb_test,
    sim_suffix,
)
from stuff.wav import (
    DEFAULT_PARAM_SWEEP_DWELL,
    PARAM_SWEEP_STEPS,
    SAMPLE_RATE,
    param_sweep_cv_events,
    param_sweep_schedule,
    render_param_sweep_golden,
    write_wav,
)


@cocotb.test()
async def cocotb_render_and_verify_wav(dut):
    """Capture 8 kHz digital WAVs for every track of `TOP_VARIANT` and assert bit-exact golden parity."""
    variant = current_variant()
    num_samples = int(os.environ["WAV_NUM_SAMPLES"])
    suffix = sim_suffix()

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1, side=0)
    captured, uo_frames = await capture_wav_tracks(adapter, num_samples, INIT_PARAMS)

    golden = [bytearray() for _ in range(variant.n_tracks)]
    for t in range(num_samples):
        vals = eval_tracks_24(t, *INIT_PARAMS)
        for idx in range(variant.n_tracks):
            golden[idx].append(vals[idx])

    out_dir = OUTPUT_DIR / variant.name
    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_{suffix}_dac.wav"
        write_wav(golden_wav, bytes(golden[idx]))
        write_wav(dac_wav, bytes(captured[idx]))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {dac_wav.name} differs from {golden_wav.name} ({num_samples} samples)"
        )

    if variant.name == "tt":
        assert list(uo_frames) == list(captured[0]), (
            f"[tt] uo_out raw 8-bit PCM diverged from DAC0 across {num_samples} samples"
        )
        stem0 = f"00_{TRACK_NAMES_24[0]}"
        uo_wav = out_dir / f"{stem0}_{suffix}.wav"
        write_wav(uo_wav, bytes(uo_frames))
        assert filecmp.cmp(uo_wav, out_dir / f"{stem0}_golden.wav", shallow=False), (
            f"[tt] {uo_wav.name} differs from {stem0}_golden.wav"
        )

    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} digital track WAVs x {num_samples} samples "
        f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz, {suffix}) -> {out_dir}"
    )


@cocotb.test()
async def cocotb_render_and_verify_param_sweep_wav(dut):
    """Capture 8 kHz CV-step parameter-transition digital WAVs and assert bit-exact golden parity."""
    variant = current_variant()
    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    suffix = sim_suffix()
    schedule = param_sweep_schedule(frames_per_step=dwell)
    cv_events = param_sweep_cv_events(frames_per_step=dwell)
    num_samples = len(schedule)

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1, side=0)
    captured, uo_frames = await capture_wav_tracks(
        adapter,
        num_samples,
        PARAM_SWEEP_STEPS[0],
        cv_events=cv_events,
    )

    golden = render_param_sweep_golden(schedule, variant.n_tracks, eval_tracks_24)
    static_golden = render_param_sweep_golden(
        [INIT_PARAMS] * num_samples, variant.n_tracks, eval_tracks_24
    )

    out_dir = OUTPUT_DIR / variant.name / "param_sweep"
    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_{suffix}_dac.wav"
        write_wav(golden_wav, golden[idx])
        write_wav(dac_wav, bytes(captured[idx]))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"[{variant.name}] param-sweep {dac_wav.name} differs from {golden_wav.name} "
            f"({num_samples} samples)"
        )
        if idx < 23:
            assert bytes(captured[idx]) != static_golden[idx], (
                f"[{variant.name}] param-sweep track {stem} did not diverge from static INIT_PARAMS"
            )

    if variant.name == "tt":
        assert list(uo_frames) == list(captured[0]), (
            f"[tt] param-sweep uo_out diverged from DAC0 across {num_samples} samples"
        )
        stem0 = f"00_{TRACK_NAMES_24[0]}"
        uo_wav = out_dir / f"{stem0}_{suffix}.wav"
        write_wav(uo_wav, bytes(uo_frames))
        assert filecmp.cmp(uo_wav, out_dir / f"{stem0}_golden.wav", shallow=False), (
            f"[tt] param-sweep {uo_wav.name} differs from {stem0}_golden.wav"
        )

    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} param-sweep digital WAVs x {num_samples} "
        f"samples ({len(PARAM_SWEEP_STEPS)} CV steps, {suffix}) -> {out_dir}"
    )


def run_wav(variant: str) -> None:
    """Render and golden-verify digital 8 kHz WAVs for every track of `variant`."""
    cfg = VARIANTS[variant]
    sim = os.environ.get("SIM", "verilator").strip() or "verilator"
    gates = is_gates_mode()
    default_samples = cfg.default_wav_samples(sim=sim, gates=gates)
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    run_cocotb_test(
        variant,
        test_module="stuff.wav_cocotb",
        test_filter="cocotb_render_and_verify_wav",
        min_tests=1,
        extra_env={"WAV_NUM_SAMPLES": str(num_samples)},
    )


def run_wav_param_sweep(variant: str) -> None:
    """Render and golden-verify CV-step parameter-transition 8 kHz digital WAVs for `variant`."""
    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    run_cocotb_test(
        variant,
        test_module="stuff.wav_cocotb",
        test_filter="cocotb_render_and_verify_param_sweep_wav",
        min_tests=1,
        extra_env={"PARAM_SWEEP_DWELL": str(dwell)},
    )
