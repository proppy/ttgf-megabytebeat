# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared PDK, analog EDA, simulation, and test substrate for ttgf-megabytebeat."""

from __future__ import annotations

import os
from pathlib import Path
import re
import shutil

REPO_ROOT = Path(__file__).resolve().parent.parent
DSLX_SEARCH_PATHS: tuple[Path, ...] = (
    REPO_ROOT / "adc",
    REPO_ROOT / "dac",
    REPO_ROOT / "bytebeat",
    REPO_ROOT / "ttgf",
    REPO_ROOT / "ishikai",
)
DSLX_SEARCH_PATH_STR = ":".join(str(p) for p in DSLX_SEARCH_PATHS)


def xls_version_key(text: str) -> list[int | str]:
    """Natural numeric sort key for XLS release tags and `/tmp/xls-*` paths."""
    return [int(t) if t.isdigit() else t for t in re.split(r"([0-9]+)", text)]


def find_xls_stdlib() -> Path | None:
    """Locate XLS DSLX stdlib dir via `XLS_STDLIB_PATH`, alongside `interpreter_main`, or `/tmp/xls-*`."""
    explicit = os.environ.get("XLS_STDLIB_PATH", "").strip()
    if explicit:
        path = Path(explicit).expanduser()
        if not path.is_dir():
            raise FileNotFoundError(f"XLS_STDLIB_PATH set but not found: {path}")
        return path.resolve()

    interp = shutil.which("interpreter_main")
    if interp:
        cand = Path(interp).resolve().parent / "xls/dslx/stdlib"
        if cand.is_dir():
            return cand
    for cand in sorted(
        Path("/tmp").glob("xls-*/xls/dslx/stdlib"),
        key=lambda p: xls_version_key(str(p)),
        reverse=True,
    ):
        if cand.is_dir():
            return cand
    return None
