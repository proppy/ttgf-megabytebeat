# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Tiny Tapeout (3.3 V) `cocotbext-ams` (`libngspice0`, `AMS_NGSPICE=1`) pytest suite.

Instantiates the shared AMS mixed-signal & WAV testbases in `stuff/top_cocotb_extams.py`
and `stuff/wav_cocotb_extams.py` for the `tt` (`tt_um_proppy_megabytebeat`) target.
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


def test_ttgf_mixed_signal_ams_end_to_end() -> None:
    """Run live 3.3 V `MixedSignalAmsBridge` end-to-end sweep + clamps + `analog_vcd` for TT."""
    run_mixed_signal_ams_end_to_end("tt")


def test_ttgf_dac_ams_dc_vs_tran() -> None:
    """Verify 3.3 V 256-code BSIM3v3 DC LUT vs live transient across 3 windows for TT."""
    run_dac_ams_dc_vs_tran("tt")


def test_ttgf_dac_ams_pvt() -> None:
    """Verify 3.3 V DAC transient settling & 127<->128 MSB carry across PVT corners for TT."""
    run_dac_ams_pvt("tt")


def test_ttgf_adc_ams_pvt() -> None:
    """Verify 3.3 V 4x ramp ADC trip linearity & live 2-sweep transient across PVT corners for TT."""
    run_adc_ams_pvt("tt")


def test_ttgf_wav_ams() -> None:
    """Render and golden-verify 3.3 V 8-bit & 16-bit AMS WAVs across all 5 TT tracks."""
    run_wav_ams("tt")


def test_ttgf_wav_param_sweep_ams() -> None:
    """Render and golden-verify live 3.3 V MixedSignalAmsBridge CV-step WAVs across all 5 TT tracks."""
    run_wav_param_sweep_ams("tt")
