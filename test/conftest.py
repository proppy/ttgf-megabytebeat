# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Pytest hooks for the converged mixed-signal verification suite."""

from __future__ import annotations

import os

import pytest


def pytest_collection_modifyitems(items: list[pytest.Item]) -> None:
    """Dynamically attach `pytest.mark.gl` to cocotb simulation tests when `GATES=yes`."""
    if os.environ.get("GATES") != "yes":
        return
    gl_mark = pytest.mark.gl
    for item in items:
        if item.get_closest_marker("cocotb") or item.get_closest_marker("cocotb_extams"):
            item.add_marker(gl_mark)
