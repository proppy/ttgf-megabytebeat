# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Minimal 8 kHz mono WAV I/O and parameter-transition sweep helpers shared across all lowering tiers."""

from __future__ import annotations

import array
from collections.abc import Callable
from pathlib import Path
import wave

SAMPLE_RATE = 8000
ADC_SWEEP_FRAMES = (
    4  # 16 core ticks @ 32 kHz = 4 audio samples @ 8 kHz (0.5 ms per 4-bit ADC sweep)
)
PARAM_SWEEP_INIT: tuple[int, int, int, int] = (0xA, 0x2, 0xA, 0x0)  # AdcState reset default 0x0a2a
# Deterministic 4-bit CV step sequence shared across XLS IR-JIT, RTL/GL cocotb, and cocotbext-ams:
#   - Steps 0..1 mirror `ishikai/test_cosim.spice`'s Sweep 1/2 -> mid-run CV step (`[5,1,2,0] -> [5,10,4,15]`)
#   - Steps 2..3 cover boundary corners (`0x0000` mod/shift-by-0 guard and `0xFFFF` max LUT nibbles)
#   - Steps 4..6 exercise multi-channel mid-range modulation across all 23 parameter-dependent tracks
#     with `|delta| >= 2` (or rail) on every changing channel so 1-sweep dwell is bit-exact under
#     ISHI-KAI's 1-LSB digital ADC hysteresis (`HYSTERESIS=true`) as well as TT (`HYSTERESIS=false`).
PARAM_SWEEP_STEPS: tuple[tuple[int, int, int, int], ...] = (
    (0x5, 0x1, 0x2, 0x0),
    (0x5, 0xA, 0x4, 0xF),
    (0x0, 0x0, 0x0, 0x0),
    (0xF, 0xF, 0xF, 0xF),
    (0x3, 0x1, 0x2, 0x4),
    (0x6, 0x3, 0x0, 0x2),
    (0x9, 0x5, 0x2, 0x6),
)
DEFAULT_PARAM_SWEEP_DWELL = ADC_SWEEP_FRAMES  # 4 frames/step -> 32 samples (4.0 ms @ 8 kHz)


def write_wav(path: Path, samples: bytes) -> None:
    """Write an 8 kHz 8-bit unsigned mono WAV file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(1)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(samples)


def read_wav_8bit(path: Path) -> bytes:
    """Read raw frames from an 8 kHz 8-bit unsigned mono WAV file."""
    with wave.open(str(path), "rb") as wf:
        if wf.getnchannels() != 1 or wf.getsampwidth() != 1 or wf.getframerate() != SAMPLE_RATE:
            raise ValueError(
                f"Expected 8 kHz 8-bit mono WAV at {path}, got "
                f"ch={wf.getnchannels()} width={wf.getsampwidth()} rate={wf.getframerate()}"
            )
        return wf.readframes(wf.getnframes())


def write_wav_16bit(path: Path, voltages: list[float], vdd: float) -> None:
    """Write an 8 kHz 16-bit signed mono WAV file scaled from `[0, vdd]` voltages."""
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


def quantize_voltages_8bit(voltages: list[float], lsb_v: float) -> bytes:
    """Quantize analog voltages into unsigned 8-bit PCM bytes (`0..255`) using `lsb_v`."""
    if lsb_v <= 0.0:
        raise ValueError(f"lsb_v must be positive, got {lsb_v}")
    return bytes(max(0, min(255, round(v / lsb_v))) for v in voltages)


def param_sweep_schedule(
    steps: tuple[tuple[int, int, int, int], ...] = PARAM_SWEEP_STEPS,
    *,
    frames_per_step: int = DEFAULT_PARAM_SWEEP_DWELL,
    init_params: tuple[int, int, int, int] = PARAM_SWEEP_INIT,
) -> list[tuple[int, int, int, int]]:
    """Return the per-sample active `(a, b, c, d)` schedule matching hardware 4-bit ADC latency.

    Hardware starts at `init_params` for the first `ADC_SWEEP_FRAMES` (4) audio samples while
    Sweep 0 captures `steps[0]`, then activates each `steps[k]` for `frames_per_step` samples.
    """
    if frames_per_step < ADC_SWEEP_FRAMES or frames_per_step % ADC_SWEEP_FRAMES != 0:
        raise ValueError(
            f"frames_per_step must be a positive multiple of {ADC_SWEEP_FRAMES}, "
            f"got {frames_per_step}"
        )
    if not steps:
        raise ValueError("steps must be non-empty")
    schedule: list[tuple[int, int, int, int]] = [init_params] * ADC_SWEEP_FRAMES
    for params in steps:
        schedule.extend([params] * frames_per_step)
    return schedule


def param_sweep_cv_events(
    steps: tuple[tuple[int, int, int, int], ...] = PARAM_SWEEP_STEPS,
    *,
    frames_per_step: int = DEFAULT_PARAM_SWEEP_DWELL,
) -> dict[int, tuple[int, int, int, int]]:
    """Return `{sample_idx: cv_params}` update schedule aligned to 16-tick 4-bit ADC boundaries.

    Assumes `steps[0]` is driven prior to reset release so Sweep 0 commits it at `tick = 16`
    (active starting at sample `t = 4`). Each subsequent `steps[k]` (`k >= 1`) is driven at the
    start of sample `k * frames_per_step - 1` (immediately before `tick = 4 * k * frames_per_step`),
    sweeping cleanly across the 16-tick window and committing for sample `4 + k * frames_per_step`.
    """
    if frames_per_step < ADC_SWEEP_FRAMES or frames_per_step % ADC_SWEEP_FRAMES != 0:
        raise ValueError(
            f"frames_per_step must be a positive multiple of {ADC_SWEEP_FRAMES}, "
            f"got {frames_per_step}"
        )
    return {k * frames_per_step - 1: steps[k] for k in range(1, len(steps))}


def render_param_sweep_golden(
    schedule: list[tuple[int, int, int, int]],
    n_tracks: int,
    eval_fn: Callable[[int, int, int, int, int], list[int]],
) -> list[bytes]:
    """Evaluate `eval_fn(t, a, b, c, d)` across `schedule` into per-track 8-bit PCM byte strings."""
    tracks = [bytearray() for _ in range(n_tracks)]
    for t, params in enumerate(schedule):
        vals = eval_fn(t, *params)
        for idx in range(n_tracks):
            tracks[idx].append(vals[idx])
    return [bytes(buf) for buf in tracks]
