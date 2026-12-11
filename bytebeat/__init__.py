# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""24-track bytebeat synthesizer block (DSLX formulas, MegaBytebeat core, Python model, IR-JIT)."""

from __future__ import annotations

from pathlib import Path

from bytebeat.formulas import (
    TRACK_NAMES_24,
    eval_tracks,
    eval_tracks_24,
    eval_tracks_24_adc8b,
    select_side_dacs,
)

BYTEBEAT_DIR = Path(__file__).resolve().parent

__all__ = [
    "BYTEBEAT_DIR",
    "TRACK_NAMES_24",
    "eval_tracks",
    "eval_tracks_24",
    "eval_tracks_24_adc8b",
    "select_side_dacs",
]
