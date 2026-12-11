# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""ISHI-KAI (5.0 V) `cocotbext-ams` (`libngspice0`, `AMS_NGSPICE=1`) pytest suite.

Instantiates the shared AMS mixed-signal & WAV testbases in `stuff/top_cocotb_extams.py`
and `stuff/wav_cocotb_extams.py` for the `ishikai` (`megabytebeat_macro`) target.
"""

from __future__ import annotations

import pytest

from stuff.top_cocotb_extams import (
    run_adc_ams_pvt,
    run_dac_ams_dc_vs_tran,
    run_dac_ams_pvt,
    run_mixed_signal_ams_end_to_end,
)
from stuff.wav_cocotb_extams import run_wav_ams, run_wav_param_sweep_ams

pytestmark = [pytest.mark.cocotb, pytest.mark.cocotb_extams]


def test_ishikai_mixed_signal_ams_end_to_end() -> None:
    """Run live 5.0 V `MixedSignalAmsBridge` end-to-end sweep + clamps + `analog_vcd` for ISHI-KAI."""
    run_mixed_signal_ams_end_to_end("ishikai")


def test_ishikai_dac_ams_dc_vs_tran() -> None:
    """Verify 5.0 V 256-code BSIM3v3 DC LUT vs live transient across 3 windows for ISHI-KAI."""
    run_dac_ams_dc_vs_tran("ishikai")


def test_ishikai_dac_ams_pvt() -> None:
    """Verify 5.0 V DAC transient settling & 127<->128 MSB carry across PVT corners for ISHI-KAI."""
    run_dac_ams_pvt("ishikai")


def test_ishikai_adc_ams_pvt() -> None:
    """Verify 5.0 V 4x ramp ADC trip linearity & live 2-sweep transient across PVT corners for ISHI-KAI."""
    run_adc_ams_pvt("ishikai")


def test_ishikai_wav_ams() -> None:
    """Render and golden-verify 5.0 V 8-bit & 16-bit AMS WAVs across all 24 ISHI-KAI tracks."""
    run_wav_ams("ishikai")


def test_ishikai_wav_param_sweep_ams() -> None:
    """Render and golden-verify live 5.0 V MixedSignalAmsBridge CV-step WAVs across all 24 ISHI-KAI tracks."""
    run_wav_param_sweep_ams("ishikai")
