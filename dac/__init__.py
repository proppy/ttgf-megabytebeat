# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""8-bit poly R-2R DAC block (DSLX, Verilog, kfactory, PEX/PVT/MC, SPEF)."""

from __future__ import annotations

from pathlib import Path

from dac import macro
from dac.macro import (
    AMS_SUBCKT,
    BITS,
    CELL_NAME,
    L_1R,
    L_2R,
    W_RES,
    ChannelParasitics,
    DacCornerResult,
    ams_block,
    build,
    build_dac,
    build_r2r,
    check_dac_parasitics,
    compare_dac_corners,
    export_ams_spice,
    export_cosim_spice,
    find_spef,
    find_spice,
    format_parasitics_summary,
    ideal_voltage,
    main,
    measure_dc_lut,
    measure_dc_luts,
    prepare_ams_spice,
    r2r_schematic,
    simulate_dac_corners,
    simulate_dac_mc,
    verify,
)

DAC_DIR = Path(__file__).resolve().parent

__all__ = [
    "AMS_SUBCKT",
    "BITS",
    "CELL_NAME",
    "DAC_DIR",
    "L_1R",
    "L_2R",
    "W_RES",
    "ChannelParasitics",
    "DacCornerResult",
    "ams_block",
    "build",
    "build_dac",
    "build_r2r",
    "check_dac_parasitics",
    "compare_dac_corners",
    "export_ams_spice",
    "export_cosim_spice",
    "find_spef",
    "find_spice",
    "format_parasitics_summary",
    "ideal_voltage",
    "macro",
    "main",
    "measure_dc_lut",
    "measure_dc_luts",
    "prepare_ams_spice",
    "r2r_schematic",
    "simulate_dac_corners",
    "simulate_dac_mc",
    "verify",
]
