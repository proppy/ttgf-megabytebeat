# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Lowering-integrity analog AMS WAV tests (`model <-> ams`, `libngspice0`, `AMS_NGSPICE=1`).

Parameterized over `tt` (3.3 V / 5 tracks / 2 DACs) and `ishikai` (5.0 V / 24 tracks / 8 DACs):
  - `test_wav_ams[tt|ishikai]` measures a monotonic 256-code BSIM3v3 DC LUT on Magic-extracted
    `r2r_ladder_8bit.pex.spice` + post-PnR SPEF, renders 8-bit & 16-bit AMS WAVs into
    `test/output/<variant>/`, and asserts bit-exact 8-bit parity with `test/formulas.py`.
"""

from __future__ import annotations

import filecmp
import math
import os

import cocotb
import pytest

from bytebeat.formulas import TRACK_NAMES_24, eval_tracks_24
from stuff.analog_model import DacAmsBridge
from stuff.harness import TopDutAdapter, capture_wav_tracks, current_variant
from stuff.runner import (
    INIT_PARAMS,
    TEST_DIR,
    VARIANT_NAMES,
    VARIANTS,
    is_gates_mode,
    resolve_variant_spef,
    run_cocotb_test,
    sim_suffix,
)
from stuff.wav import SAMPLE_RATE, write_wav, write_wav_16bit

pytestmark = [pytest.mark.cocotb, pytest.mark.cocotb_extams]


@cocotb.test()
async def cocotb_wav_ams(dut):
    """Verify 256-code monotonic DC LUT + render/verify 8-bit & 16-bit AMS WAVs at variant VDD."""
    variant = current_variant()
    num_samples = int(os.environ["WAV_NUM_SAMPLES"])
    suffix = sim_suffix()
    spef_path = resolve_variant_spef(variant)

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1, side=0)
    ams = DacAmsBridge.create(
        dut,
        expected_channels=variant.n_dacs,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        out_nets=variant.dac_out_nets,
    )
    assert ams is not None, f"[{variant.name}] AMS_NGSPICE=1 required: DacAmsBridge returned None"

    dac_luts = ams.measure_dc_luts()
    for ch, lut in enumerate(dac_luts):
        assert all(lut[k + 1] > lut[k] for k in range(255)), (
            f"[{variant.name}] libngspice0 256-code DC LUT is non-monotonic on ch{ch}"
        )

    captured, _ = await capture_wav_tracks(adapter, num_samples, INIT_PARAMS)

    golden = [bytearray() for _ in range(variant.n_tracks)]
    for t in range(num_samples):
        vals = eval_tracks_24(t, *INIT_PARAMS)
        for idx in range(variant.n_tracks):
            golden[idx].append(vals[idx])

    out_dir = TEST_DIR / "output" / variant.name
    lsb = ams.vdd / 256.0
    max_ams_err_lsb = 0.0
    sum_sq_err_lsb = 0.0
    total_ams_pts = 0

    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        write_wav(golden_wav, bytes(golden[idx]))

        dac_ch = idx % variant.n_dacs
        v_track: list[float] = []
        for code in captured[idx]:
            v_val = dac_luts[dac_ch][code]
            v_track.append(v_val)
            err = abs(v_val - code * lsb) / lsb
            max_ams_err_lsb = max(max_ams_err_lsb, err)
            sum_sq_err_lsb += err * err
            total_ams_pts += 1

        ams_wav = out_dir / f"{stem}_{suffix}_ams.wav"
        write_wav(ams_wav, bytes([max(0, min(255, round(v / lsb))) for v in v_track]))
        write_wav_16bit(out_dir / f"{stem}_{suffix}_ams_16bit.wav", v_track, vdd=ams.vdd)
        assert filecmp.cmp(ams_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {ams_wav.name} differs from {golden_wav.name}"
        )

    rms_err_lsb = math.sqrt(sum_sq_err_lsb / total_ams_pts)
    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} AMS track WAVs x {num_samples} samples "
        f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz, {ams.vdd:.1f}V, {suffix}): "
        f"max|V_ams - V_ideal|={max_ams_err_lsb:.4f} LSB, rms={rms_err_lsb:.4f} LSB -> {out_dir}"
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_wav_ams(variant: str) -> None:
    """Render and golden-verify 8-bit & 16-bit AMS WAVs at variant VDD (+ optional SPEF)."""
    cfg = VARIANTS[variant]
    sim = os.environ.get("SIM", "verilator").strip() or "verilator"
    gates = is_gates_mode()
    default_samples = cfg.default_wav_samples(sim=sim, gates=gates)
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    run_cocotb_test(
        variant,
        test_module="test_wav_cocotb_extams",
        test_filter="cocotb_wav_ams",
        min_tests=1,
        extra_env={"AMS_NGSPICE": "1", "WAV_NUM_SAMPLES": str(num_samples)},
    )
