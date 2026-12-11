# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Tiny Tapeout (TTGF26c 2x2 analog tile) target driver and TT-specific tests."""

from __future__ import annotations

from pathlib import Path

TT_DIR = Path(__file__).resolve().parent

__all__ = ["TT_DIR"]
