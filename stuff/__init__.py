# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared PDK, analog EDA, simulation, and test substrate for ttgf-megabytebeat."""

from __future__ import annotations

from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
DSLX_SEARCH_PATHS: tuple[Path, ...] = (
    REPO_ROOT / "adc",
    REPO_ROOT / "dac",
    REPO_ROOT / "bytebeat",
    REPO_ROOT / "clk_div",
    REPO_ROOT / "src",
    REPO_ROOT / "ishikai",
)
DSLX_SEARCH_PATH_STR = ":".join(str(p) for p in DSLX_SEARCH_PATHS)
