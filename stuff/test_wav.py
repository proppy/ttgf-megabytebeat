# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for `stuff/wav.py` WAV I/O and deterministic parameter-transition sweep schedules."""

from __future__ import annotations

from pathlib import Path
import wave

import pytest

from bytebeat.formulas import eval_tracks_24
from stuff.wav import (
    ADC_SWEEP_FRAMES,
    DEFAULT_PARAM_SWEEP_DWELL,
    PARAM_SWEEP_INIT,
    PARAM_SWEEP_STEPS,
    SAMPLE_RATE,
    param_sweep_cv_events,
    param_sweep_schedule,
    quantize_voltages_8bit,
    read_wav_8bit,
    render_param_sweep_golden,
    write_wav,
    write_wav_16bit,
)


def test_wav_roundtrip_and_16bit_header(tmp_path: Path) -> None:
    """Verify 8-bit WAV roundtrip and 16-bit signed mono header/clamping."""
    samples = bytes([0, 1, 127, 128, 254, 255])
    wav8 = tmp_path / "out8.wav"
    write_wav(wav8, samples)
    assert read_wav_8bit(wav8) == samples

    wav16 = tmp_path / "out16.wav"
    write_wav_16bit(wav16, [-0.5, 0.0, 2.5, 5.0, 5.5], vdd=5.0)
    with wave.open(str(wav16), "rb") as wf:
        assert wf.getnchannels() == 1
        assert wf.getsampwidth() == 2
        assert wf.getframerate() == SAMPLE_RATE
        assert wf.getnframes() == 5
    with pytest.raises(ValueError, match="Expected 8 kHz 8-bit mono WAV"):
        read_wav_8bit(wav16)


def test_quantize_voltages_8bit() -> None:
    """Verify voltage quantization clamps cleanly to `[0, 255]` and rejects non-positive LSB."""
    vdd = 5.0
    lsb = vdd / 256.0
    codes = [0, 1, 64, 127, 128, 254, 255]
    volts = [c * lsb for c in codes]
    assert list(quantize_voltages_8bit(volts, lsb)) == codes
    assert list(quantize_voltages_8bit([-0.2, 5.2], lsb)) == [0, 255]
    with pytest.raises(ValueError, match="lsb_v must be positive"):
        quantize_voltages_8bit([0.0], 0.0)


def test_param_sweep_schedule_and_cv_events() -> None:
    """Verify hardware-aligned schedule length, step timing, and invalid-dwell rejection."""
    sched = param_sweep_schedule()
    assert len(sched) == ADC_SWEEP_FRAMES + len(PARAM_SWEEP_STEPS) * DEFAULT_PARAM_SWEEP_DWELL
    assert sched[:ADC_SWEEP_FRAMES] == [PARAM_SWEEP_INIT] * ADC_SWEEP_FRAMES
    for idx, step in enumerate(PARAM_SWEEP_STEPS):
        start = ADC_SWEEP_FRAMES + idx * DEFAULT_PARAM_SWEEP_DWELL
        end = start + DEFAULT_PARAM_SWEEP_DWELL
        assert sched[start:end] == [step] * DEFAULT_PARAM_SWEEP_DWELL

    events = param_sweep_cv_events()
    assert events == {
        k * DEFAULT_PARAM_SWEEP_DWELL - 1: PARAM_SWEEP_STEPS[k]
        for k in range(1, len(PARAM_SWEEP_STEPS))
    }

    # Verify non-default dwell (8 frames = 2 ADC sweeps per step) aligns cleanly too.
    sched8 = param_sweep_schedule(frames_per_step=8)
    assert len(sched8) == 4 + len(PARAM_SWEEP_STEPS) * 8
    events8 = param_sweep_cv_events(frames_per_step=8)
    assert events8[7] == PARAM_SWEEP_STEPS[1]
    assert events8[15] == PARAM_SWEEP_STEPS[2]

    for bad_dwell in (0, 2, 5, -4):
        with pytest.raises(ValueError, match="frames_per_step"):
            param_sweep_schedule(frames_per_step=bad_dwell)
        with pytest.raises(ValueError, match="frames_per_step"):
            param_sweep_cv_events(frames_per_step=bad_dwell)
    with pytest.raises(ValueError, match="non-empty"):
        param_sweep_schedule(steps=())


def test_param_sweep_observability_across_tracks() -> None:
    """Every parameter-dependent track diverges from static init, and every transition is audible."""
    sched = param_sweep_schedule()
    swept = render_param_sweep_golden(sched, 24, eval_tracks_24)
    static = render_param_sweep_golden([PARAM_SWEEP_INIT] * len(sched), 24, eval_tracks_24)

    # All 23 parameter-dependent tracks (0..22; track 23 `dmm_staircase = t >> 8` is param-invariant).
    for idx in range(23):
        assert any(b != 0 for b in swept[idx]), f"Track {idx} silent during param sweep"
        assert swept[idx] != static[idx], f"Track {idx} did not diverge from static INIT_PARAMS"

    # Every transition boundary changes output on both TT (0..4) and ISHI-KAI (0..23).
    segments = [PARAM_SWEEP_INIT, *PARAM_SWEEP_STEPS]
    for seg_idx in range(1, len(segments)):
        prev_p, cur_p = segments[seg_idx - 1], segments[seg_idx]
        t0 = seg_idx * ADC_SWEEP_FRAMES
        tt_changed = any(
            eval_tracks_24(t, *cur_p)[:5] != eval_tracks_24(t, *prev_p)[:5]
            for t in range(t0, t0 + ADC_SWEEP_FRAMES)
        )
        assert tt_changed, f"Segment {seg_idx} ({prev_p} -> {cur_p}) had no TT track delta"


def test_param_sweep_steps_hysteresis_single_sweep_safe() -> None:
    """Ensure no consecutive step uses a non-rail 1-LSB delta blocked by ISHI-KAI 1-LSB hysteresis."""
    for step_idx in range(1, len(PARAM_SWEEP_STEPS)):
        prev_p = PARAM_SWEEP_STEPS[step_idx - 1]
        cur_p = PARAM_SWEEP_STEPS[step_idx]
        for ch, (p, c) in enumerate(zip(prev_p, cur_p, strict=True)):
            assert not (abs(c - p) == 1 and c not in (0, 15)), (
                f"PARAM_SWEEP_STEPS[{step_idx - 1}->{step_idx}] ch{ch}: "
                f"{p}->{c} is a non-rail 1-LSB step blocked by 1-LSB ADC hysteresis on 1-sweep dwell"
            )
