# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""CLI entrypoint for `python -m bytebeat` (runs DSLX unit tests if available + pytest bytebeat/)."""

from __future__ import annotations

import shutil
import subprocess
import sys

import pytest

from bytebeat import BYTEBEAT_DIR
from stuff import DSLX_SEARCH_PATH_STR, find_xls_stdlib


def main(argv: list[str] | None = None) -> int:
    interp = shutil.which("interpreter_main")
    if interp:
        stdlib = find_xls_stdlib()
        stdlib_args = [f"--dslx_stdlib_path={stdlib}"] if stdlib is not None else []
        for dslx in ("bytebeat.x", "megabytebeat.x"):
            cmd = [
                interp,
                "--compare=jit",
                *stdlib_args,
                f"--dslx_path={DSLX_SEARCH_PATH_STR}",
                str(BYTEBEAT_DIR / dslx),
            ]
            subprocess.run(cmd, check=True)
    return int(pytest.main([str(BYTEBEAT_DIR), *(argv or [])]))


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
