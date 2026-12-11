# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""CLI entrypoint for `python -m stuff` (runs pytest stuff/)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

STUFF_DIR = Path(__file__).resolve().parent


def main(argv: list[str] | None = None) -> int:
    return int(pytest.main([str(STUFF_DIR), *(argv or [])]))


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
