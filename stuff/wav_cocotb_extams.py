# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared lowering-integrity analog AMS WAV testbase (`model <-> ams`, `libngspice0`, `AMS_NGSPICE=1`).

Instantiated per target in `ttgf/test_ttgf_cocotb_extams.py` and `ishikai/test_ishikai_cocotb_extams.py`.
Measures a monotonic 256-code BSIM3v3 DC LUT on Magic-extracted `r2r_ladder_8bit.pex.spice` +
post-PnR SPEF, renders 8-bit & 16-bit AMS WAVs into `gen/output/<variant>/`, and asserts bit-exact
8-bit parity with `bytebeat/formulas.py`.
"""

from __future__ import annotations

import filecmp
import math
import os

import cocotb

from bytebeat.formulas import TRACK_NAMES_24, eval_tracks_24
from stuff.analog_model import AdcAmsBridge, DacAmsBridge, MixedSignalAmsBridge
from stuff.harness import (
    TopDutAdapter,
    capture_wav_tracks,
    capture_wav_tracks_ams,
    current_variant,
)
from stuff.runner import (
    CORE_PERIOD_PS,
    INIT_PARAMS,
    OUTPUT_DIR,
    SAMPLE_TICKS,
    VARIANTS,
    is_gates_mode,
    resolve_variant_spef,
    run_cocotb_test,
    sim_suffix,
)
from stuff.wav import (
    DEFAULT_PARAM_SWEEP_DWELL,
    PARAM_SWEEP_STEPS,
    SAMPLE_RATE,
    param_sweep_cv_events,
    param_sweep_schedule,
    quantize_voltages_8bit,
    render_param_sweep_golden,
    write_wav,
    write_wav_16bit,
)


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

    out_dir = OUTPUT_DIR / variant.name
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
        write_wav(ams_wav, quantize_voltages_8bit(v_track, lsb))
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


@cocotb.test()
async def cocotb_wav_param_sweep_ams(dut):
    """Live `MixedSignalAmsBridge` (4x ADC + Nx DAC) CV-step parameter-transition AMS WAV sweep."""
    variant = current_variant()
    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    suffix = sim_suffix()
    spef_path = resolve_variant_spef(variant)

    schedule = param_sweep_schedule(frames_per_step=dwell)
    cv_events = param_sweep_cv_events(frames_per_step=dwell)
    num_samples = len(schedule)

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1, side=0)
    adc_ams = AdcAmsBridge.create(
        dut,
        drive_handle=dut.ua_in,
        expected_channels=4,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        in_nets=variant.adc_in_nets,
    )
    dac_ams = DacAmsBridge.create(
        dut,
        expected_channels=variant.n_dacs,
        vdd=variant.vdd,
        spef_path=spef_path,
        auto_spef=False,
        out_nets=variant.dac_out_nets,
    )
    assert adc_ams is not None and dac_ams is not None, (
        f"[{variant.name}] AMS_NGSPICE=1 required: AdcAmsBridge/DacAmsBridge returned None"
    )

    adc_trips = adc_ams.measure_trip_points()
    assert all(adc_trips[k + 1] > adc_trips[k] for k in range(len(adc_trips) - 1)), (
        f"[{variant.name}] libngspice0 15-step ADC trip curve is non-monotonic: {adc_trips}"
    )
    dac_luts = dac_ams.measure_dc_luts()
    for ch, lut in enumerate(dac_luts):
        assert all(lut[k + 1] > lut[k] for k in range(255)), (
            f"[{variant.name}] libngspice0 256-code DC LUT is non-monotonic on ch{ch}"
        )

    mixed_ams = MixedSignalAmsBridge(dut, adc_ams, dac_ams)
    adc_ams.set_codes(list(PARAM_SWEEP_STEPS[0]), trips=adc_trips)
    duration_ns = (num_samples + 4) * SAMPLE_TICKS * CORE_PERIOD_PS / 1000.0
    await mixed_ams.start(duration_ns=duration_ns, analog_vcd=None)
    try:
        captured, voltages, uo_frames = await capture_wav_tracks_ams(
            adapter,
            adc_ams,
            dac_ams,
            num_samples,
            adc_trips=adc_trips,
            cv_events=cv_events,
        )
    finally:
        await mixed_ams.stop()

    golden = render_param_sweep_golden(schedule, variant.n_tracks, eval_tracks_24)
    static_golden = render_param_sweep_golden(
        [INIT_PARAMS] * num_samples, variant.n_tracks, eval_tracks_24
    )

    out_dir = OUTPUT_DIR / variant.name / "param_sweep"
    lsb = dac_ams.vdd / 256.0
    max_tran_vs_lut_lsb = 0.0
    max_ams_err_lsb = 0.0
    sum_sq_err_lsb = 0.0
    total_ams_pts = 0

    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        write_wav(golden_wav, golden[idx])

        dac_ch = idx % variant.n_dacs
        v_track = voltages[idx]
        for s_idx, (code, v_val) in enumerate(zip(captured[idx], v_track, strict=True)):
            v_lut = dac_luts[dac_ch][code]
            tran_err = abs(v_val - v_lut) / lsb
            max_tran_vs_lut_lsb = max(max_tran_vs_lut_lsb, tran_err)
            assert tran_err < 0.05, (
                f"[{variant.name}] param-sweep {stem} s={s_idx} code={code}: "
                f"live V_tran={v_val:.5f}V vs DC LUT={v_lut:.5f}V ({tran_err:.4f} LSB >= 0.05)"
            )
            err = abs(v_val - code * lsb) / lsb
            max_ams_err_lsb = max(max_ams_err_lsb, err)
            sum_sq_err_lsb += err * err
            total_ams_pts += 1

        ams_wav = out_dir / f"{stem}_{suffix}_ams.wav"
        write_wav(ams_wav, quantize_voltages_8bit(v_track, lsb))
        write_wav_16bit(out_dir / f"{stem}_{suffix}_ams_16bit.wav", v_track, vdd=dac_ams.vdd)
        assert filecmp.cmp(ams_wav, golden_wav, shallow=False), (
            f"[{variant.name}] param-sweep {ams_wav.name} differs from {golden_wav.name}"
        )
        if idx < 23:
            assert bytes(captured[idx]) != static_golden[idx], (
                f"[{variant.name}] param-sweep track {stem} did not diverge from static INIT_PARAMS"
            )

    if variant.name == "tt":
        assert list(uo_frames) == list(captured[0]), (
            f"[tt] param-sweep AMS uo_out diverged from DAC0 across {num_samples} samples"
        )

    rms_err_lsb = math.sqrt(sum_sq_err_lsb / total_ams_pts)
    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} live MixedSignalAmsBridge param-sweep WAVs "
        f"x {num_samples} samples ({len(PARAM_SWEEP_STEPS)} CV steps @ {dac_ams.vdd:.1f}V, {suffix}): "
        f"max|V_tran - V_lut|={max_tran_vs_lut_lsb:.4f} LSB, "
        f"max|V_tran - V_ideal|={max_ams_err_lsb:.4f} LSB, rms={rms_err_lsb:.4f} LSB -> {out_dir}"
    )


def run_wav_ams(variant: str) -> None:
    """Render and golden-verify 8-bit & 16-bit AMS WAVs at variant VDD (+ optional SPEF)."""
    cfg = VARIANTS[variant]
    sim = os.environ.get("SIM", "verilator").strip() or "verilator"
    gates = is_gates_mode()
    default_samples = cfg.default_wav_samples(sim=sim, gates=gates)
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    run_cocotb_test(
        variant,
        test_module="stuff.wav_cocotb_extams",
        test_filter="cocotb_wav_ams",
        min_tests=1,
        extra_env={"AMS_NGSPICE": "1", "WAV_NUM_SAMPLES": str(num_samples)},
    )


def run_wav_param_sweep_ams(variant: str) -> None:
    """Render and golden-verify live `MixedSignalAmsBridge` CV-step parameter-transition AMS WAVs."""
    dwell = int(os.environ.get("PARAM_SWEEP_DWELL", str(DEFAULT_PARAM_SWEEP_DWELL)))
    run_cocotb_test(
        variant,
        test_module="stuff.wav_cocotb_extams",
        test_filter="cocotb_wav_param_sweep_ams",
        min_tests=1,
        extra_env={"AMS_NGSPICE": "1", "PARAM_SWEEP_DWELL": str(dwell)},
    )
