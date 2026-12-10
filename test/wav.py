# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Minimal 8 kHz mono WAV I/O helpers shared by lowering-integrity audio tests."""

from __future__ import annotations

import array
from pathlib import Path
import wave

SAMPLE_RATE = 8000


def write_wav(path: Path, samples: bytes) -> None:
    """Write an 8 kHz 8-bit unsigned mono WAV file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(1)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(samples)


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
