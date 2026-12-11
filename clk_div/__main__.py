# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""CLI entrypoint for `python -m clk_div` (runs clk_div.x DSLX tests if available + pytest clk_div/)."""

from __future__ import annotations

import shutil
import subprocess
import sys

import pytest

from clk_div import CLK_DIV_DIR
from stuff import DSLX_SEARCH_PATH_STR


def main(argv: list[str] | None = None) -> int:
    interp = shutil.which("interpreter_main")
    if interp:
        subprocess.run(
            [
                interp,
                "--compare=jit",
                f"--dslx_path={DSLX_SEARCH_PATH_STR}",
                str(CLK_DIV_DIR / "clk_div.x"),
            ],
            check=True,
        )
    return int(pytest.main([str(CLK_DIV_DIR), *(argv or [])]))


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
