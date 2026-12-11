# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""CLI entrypoint for `python -m ishikai` (builds passive macros & emits ISHI-KAI LibreLane config)."""

from __future__ import annotations

import sys

from stuff.chip import main as chip_main


def main(argv: list[str] | None = None) -> None:
    args = list(sys.argv[1:] if argv is None else argv)
    chip_main(["--target", "ishikai", *args])


if __name__ == "__main__":
    main()
