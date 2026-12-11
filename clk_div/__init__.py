# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Clock divider (`clk_div.x`) and 2-FF input synchronizer (`input_sync.v`) block."""

from __future__ import annotations

from pathlib import Path

CLK_DIV_DIR = Path(__file__).resolve().parent

__all__ = ["CLK_DIV_DIR"]
