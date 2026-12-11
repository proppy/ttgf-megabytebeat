# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""4-bit & 8-bit resistive-summing ramp ADC block (DSLX, Verilog, kfactory, PEX/PVT/MC)."""

from __future__ import annotations

from pathlib import Path

from adc import macro
from adc.macro import (
    ADC_8B_TARGET_CELLS,
    AMS_SUBCKT,
    BITS,
    BITS_8,
    BUF_2_CELL,
    CANONICAL_PINS_8B,
    CELL_NAME,
    CELL_NAME_8B,
    CHANNELS,
    CLKINV_4_CELL,
    L_1R,
    L_1R_8B,
    L_2R,
    L_2R_8B,
    W_RES,
    W_RES_8B,
    AdcChannelParasitics,
    AdcCornerResult,
    ams_block,
    build,
    build_adc,
    check_adc_parasitics,
    export_ams_spice,
    export_cosim_spice,
    find_spice,
    format_parasitics_summary,
    main,
    measure_trip_points,
    prepare_ams_spice,
    simulate_adc_8b_transient,
    simulate_adc_corners,
    simulate_adc_mc,
    verify,
)

ADC_DIR = Path(__file__).resolve().parent

__all__ = [
    "ADC_8B_TARGET_CELLS",
    "ADC_DIR",
    "AMS_SUBCKT",
    "BITS",
    "BITS_8",
    "BUF_2_CELL",
    "CANONICAL_PINS_8B",
    "CELL_NAME",
    "CELL_NAME_8B",
    "CHANNELS",
    "CLKINV_4_CELL",
    "L_1R",
    "L_1R_8B",
    "L_2R",
    "L_2R_8B",
    "W_RES",
    "W_RES_8B",
    "AdcChannelParasitics",
    "AdcCornerResult",
    "ams_block",
    "build",
    "build_adc",
    "check_adc_parasitics",
    "export_ams_spice",
    "export_cosim_spice",
    "find_spice",
    "format_parasitics_summary",
    "macro",
    "main",
    "measure_trip_points",
    "prepare_ams_spice",
    "simulate_adc_8b_transient",
    "simulate_adc_corners",
    "simulate_adc_mc",
    "verify",
]
