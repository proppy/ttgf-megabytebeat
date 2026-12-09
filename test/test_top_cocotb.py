# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Parametric top-level cocotb + pytest suite spanning all chip/macro variants (`tt` & `ishikai`).

Supports RTL (Verilator/Icarus), post-PnR Gate-Level (Verilator/Icarus), and post-PnR SDF GL
(Icarus `-gspecify -DSDF_ANNOTATE` at `max`/`min` corners):
  - `test_reset_and_standby[tt|ishikai]`
  - `test_end_to_end_mixed_signal[tt|ishikai]` (uses focused 12-core-tick window on ISHI-KAI SDF GL)
  - `test_transport[tt|ishikai]` (step_mode freeze, short pulse, held-HIGH single edge, t_reset)
  - `test_wav[tt|ishikai]` (all 5 TT tracks + `uo_out`; all 24 ISHI-KAI tracks + DMM)
"""

from __future__ import annotations

import filecmp
import os

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer
import pytest

from formulas import TRACK_NAMES_24, eval_tracks_24
from sim_utils import (
    INIT_PARAMS,
    SAMPLE_RATE,
    SAMPLE_TICKS,
    TEST_DIR,
    VARIANT_NAMES,
    VARIANTS,
    TopDutAdapter,
    TransportHarness,
    VariantConfig,
    current_variant,
    is_gates_mode,
    is_sdf_mode,
    pack_tt_ui,
    run_cocotb_test,
    side_dacs,
    sim_suffix,
    write_wav,
)

pytestmark = pytest.mark.cocotb


@cocotb.test()
async def cocotb_reset_and_standby(dut):
    """Verify `rst_n=0` and `ena=0` clamp all 4 ADC ladders, all N DAC ladders, and digital outputs."""
    variant = current_variant()
    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=2, dac1_sel=1, side=0)

    # During reset: all ADC/DAC ladders and outputs clamped to 0 (and ISHI-KAI ties valid).
    if variant.name == "tt":
        assert int(dut.uio_oe.value) == 0x00
        assert int(dut.uio_out.value) == 0x00
        assert int(dut.uo_out.value) == 0x00
        assert adapter.read_ua_msbs() == [0, 0]
    else:
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0
    assert adapter.adc.ladder_codes() == [0] * 4
    assert adapter.dac.codes() == [0] * variant.n_dacs
    assert adapter.dac.voltages() == [0.0] * variant.n_dacs

    # Release reset and drive CV inputs so the synth produces non-zero DAC codes.
    adapter.adc.set_codes(list(INIT_PARAMS))
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)
        # On ISHI-KAI SDF GL, 8 core ticks (2,000 clk cycles) reaches Frame 2 (t=1: ch2=255, ch7=144).
        active_ticks = (
            8
            if (variant.name == "ishikai" and is_sdf_mode())
            else (3 * SAMPLE_TICKS + SAMPLE_TICKS // 2)
        )
        await adapter.wait_core_ticks(active_ticks)
        await Timer(500, unit="ns")
        assert any(c != 0 for c in adapter.dac.codes()), (
            f"[{variant.name}] Expected active DAC output, got {adapter.dac.codes()}"
        )

        # Deselecting project (`ena=0`) clamps all DACs, all 4 ADCs, and digital outputs.
        await adapter.set_ena(0)
        if variant.name == "ishikai":
            await ClockCycles(dut.clk, 4)
        await Timer(500, unit="ns")
        if variant.name == "tt":
            assert int(dut.uo_out.value) == 0x00
            assert adapter.read_ua_msbs() == [0, 0]
        else:
            assert int(dut.vdd_bb_hi_s.value) == 1
            assert int(dut.vss_lo_s.value) == 0
        assert adapter.adc.ladder_codes() == [0] * 4
        assert adapter.dac.codes() == [0] * variant.n_dacs
        assert adapter.dac.voltages() == [0.0] * variant.n_dacs
        await adapter.set_ena(1)
    finally:
        adapter.adc.stop()


async def _run_ishikai_sdf_short_window(dut, variant: VariantConfig) -> None:
    """Focused 12-core-tick (3,000 clk cycle) SDF GL check exercising /250, u_icg, and 2-FF side sync."""
    async with TransportHarness(dut, variant) as h:
        # 3 frames = 12 core ticks = 3,000 8 MHz clk cycles exercising Side A/B/Bonus & ena clamp.
        for side in (0, 1, 2):
            await h.run_ticks(4, side=side)
        assert int(dut.vdd_bb_hi_s.value) == 1
        assert int(dut.vss_lo_s.value) == 0

        # Deassert ena -> 1 flush pulse + full clamp of all 8 DACs & 4 ADCs.
        dut.ena.value = 0
        await ClockCycles(dut.clk, 4)
        await Timer(500, unit="ns")
        assert h.adc.ladder_codes() == [0] * 4
        assert h.dac.codes() == [0] * variant.n_dacs


@cocotb.test()
async def cocotb_end_to_end_mixed_signal(dut):
    """Bit-exact mixed-signal sweep: 4x4b ADC, mid-frame CV/mux toggles, `ena` clamp & `rst_n` restart."""
    variant = current_variant()
    if variant.name == "ishikai" and is_sdf_mode():
        await _run_ishikai_sdf_short_window(dut, variant)
        return

    dac0_sel, dac1_sel = 2, 1  # untitleddroid on DAC0, fractaltrees on DAC1 (TT)
    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=dac0_sel, dac1_sel=dac1_sel, side=0)

    def _expected_dacs(samples_24: list[int], cur_sels: tuple[int, int]) -> list[int]:
        if variant.name == "tt":
            return [samples_24[cur_sels[0]], samples_24[cur_sels[1]]]
        return side_dacs(samples_24, 0)

    def _check_frame(
        label: str,
        exp_24: list[int],
        uo_mid: int | None,
        dac_mid: list[int],
        ua_mid: list[int],
        cur_sels: tuple[int, int],
    ) -> None:
        exp_dacs = _expected_dacs(exp_24, cur_sels)
        if variant.name == "tt":
            assert uo_mid == exp_dacs[0], (
                f"{label} uo_out raw 8-bit PCM mismatch: got 0x{uo_mid:02x}, exp 0x{exp_dacs[0]:02x}"
            )
            assert ua_mid == [(c >> 7) & 1 for c in exp_dacs]
        else:
            assert int(dut.vdd_bb_hi_s.value) == 1
            assert int(dut.vss_lo_s.value) == 0
        assert dac_mid == exp_dacs, (
            f"[{variant.name}] {label} DAC 8-bit mismatch: got {dac_mid}, exp {exp_dacs}"
        )

    async def _run_frame(
        mid_cv: list[int] | None = None, ui_val: int | None = None
    ) -> tuple[int | None, list[int], list[int]]:
        uo_mid: int | None = None
        dac_mid: list[int] = []
        ua_mid: list[int] = []
        for cyc in range(SAMPLE_TICKS):
            if cyc == 0 and (mid_cv is not None or ui_val is not None):
                await FallingEdge(dut.clk)
                if ui_val is not None and variant.name == "tt":
                    dut.ui_in.value = ui_val
                if mid_cv is not None:
                    adapter.adc.set_codes(mid_cv)
            await RisingEdge(adapter.core_clk)
            if cyc == SAMPLE_TICKS // 2:
                await Timer(500, unit="ns")
                if variant.name == "tt":
                    assert dut.uo_out.value.is_resolvable
                    assert int(dut.uio_oe.value) == 0x00
                    assert int(dut.uio_out.value) == 0x00
                    uo_mid = int(dut.uo_out.value)
                    ua_mid = adapter.read_ua_msbs()
                dac_mid = adapter.dac.codes()
        return uo_mid, dac_mid, ua_mid

    adapter.adc.set_codes([5, 1, 3, 0])
    adapter.adc.start()
    try:
        await adapter.release_reset(enable=True)

        # Frame 0: reset pcm = 0; Sweep 1 latches [5,1,3,0] on tick 16.
        # Frames 1..4: t=0..3 with init (10,2,10,0); Frame 4 toggles CV -> [0,0,0,0] (ab==0 guard).
        # Frames 5..8: t=4..7 with (5,1,3,0); Frame 8 toggles CV -> [15,15,15,15] (max nibbles).
        # Frames 9..12: t=8..11 with (0,0,0,0).
        # Frames 13..16: t=12..15 with (15,15,15,15).
        for frame_idx in range(17):
            mid_cv: list[int] | None = None
            ui_val: int | None = None
            if frame_idx == 4:
                mid_cv = [0, 0, 0, 0]
                dac0_sel, dac1_sel = 0, 4
                ui_val = pack_tt_ui(dac0_sel, dac1_sel)
            elif frame_idx == 8:
                mid_cv = [15, 15, 15, 15]
            elif frame_idx == 13:
                dac0_sel, dac1_sel = 2, 1
                ui_val = pack_tt_ui(dac0_sel, dac1_sel)

            uo_mid, dac_mid, ua_mid = await _run_frame(mid_cv=mid_cv, ui_val=ui_val)
            if frame_idx == 0:
                exp_24 = [0] * 24
            else:
                t_idx = frame_idx - 1
                if frame_idx <= 4:
                    params = INIT_PARAMS
                elif frame_idx <= 8:
                    params = (5, 1, 3, 0)
                elif frame_idx <= 12:
                    params = (0, 0, 0, 0)
                else:
                    params = (15, 15, 15, 15)
                exp_24 = eval_tracks_24(t_idx, *params)

            _check_frame(
                f"Frame {frame_idx}", exp_24, uo_mid, dac_mid, ua_mid, (dac0_sel, dac1_sel)
            )

        # Live ena=0 -> 1 standby clamp & variant-specific recovery/restart.
        await adapter.wait_core_ticks(1)  # settle into Frame 17 (t=16)
        await Timer(500, unit="ns")
        active_codes = adapter.dac.codes()
        active_uo = int(dut.uo_out.value) if variant.name == "tt" else None
        assert any(c > 0 for c in active_codes), f"Expected non-zero DAC codes: {active_codes}"

        await adapter.set_ena(0)
        await Timer(25, unit="us")
        assert adapter.adc.ladder_codes() == [0] * 4
        assert adapter.dac.codes() == [0] * variant.n_dacs
        assert adapter.dac.voltages() == [0.0] * variant.n_dacs
        if variant.name == "tt":
            assert int(dut.uo_out.value) == 0x00
            assert adapter.read_ua_msbs() == [0, 0]

        if variant.name == "tt":
            # TT ena=0 only clamps outputs combinationally; restoring ena=1 recovers in-flight Frame 17.
            dut.ena.value = 1
            await Timer(25, unit="us")
            assert int(dut.uo_out.value) == active_uo
            assert adapter.dac.codes() == active_codes, (
                f"ena=1 recovery DAC codes mismatch: got {adapter.dac.codes()}, exp {active_codes}"
            )
            assert adapter.read_ua_msbs() == [(c >> 7) & 1 for c in active_codes]
        else:
            # ISHI-KAI ena=0 fires 1 flush gclk pulse to synchronously reset the core to Frame 0.
            adapter.adc.set_codes([5, 1, 3, 0])
            await adapter.set_ena(1)
            for restart_idx in range(4):
                uo_mid, dac_mid, ua_mid = await _run_frame()
                exp_24 = (
                    [0] * 24 if restart_idx == 0 else eval_tracks_24(restart_idx - 1, *INIT_PARAMS)
                )
                _check_frame(
                    f"ena-restart frame {restart_idx}",
                    exp_24,
                    uo_mid,
                    dac_mid,
                    ua_mid,
                    (dac0_sel, dac1_sel),
                )

        # Mid-stream rst_n=0 clamps all ladders and restarts cleanly at Frame 0 / t=0.
        adapter.adc.set_codes([5, 1, 3, 0])
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 2 * variant.tick_div)
        await Timer(500, unit="ns")
        assert adapter.adc.ladder_codes() == [0] * 4
        assert adapter.dac.codes() == [0] * variant.n_dacs
        assert adapter.dac.voltages() == [0.0] * variant.n_dacs
        if variant.name == "tt":
            assert int(dut.uo_out.value) == 0x00
            assert adapter.read_ua_msbs() == [0, 0]

        await adapter.release_reset(enable=True)
        for restart_idx in range(4):
            uo_mid, dac_mid, ua_mid = await _run_frame()
            exp_24 = [0] * 24 if restart_idx == 0 else eval_tracks_24(restart_idx - 1, *INIT_PARAMS)
            _check_frame(
                f"Restart frame {restart_idx}",
                exp_24,
                uo_mid,
                dac_mid,
                ua_mid,
                (dac0_sel, dac1_sel),
            )
    finally:
        adapter.adc.stop()


@cocotb.test()
async def cocotb_step_mode_freeze(dut):
    """Verify `step_mode=1` freezes grain while low byte `t[7:0]` keeps advancing."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(16, step_mode=False)
        await tr.run_ticks(16, step_mode=True)
        assert tr.seen_grains == {0}
        assert tr.t == 8


@cocotb.test()
async def cocotb_step_in_short_pulse(dut):
    """Verify a 1-tick `step_in` pulse steps grain +1 once after 2-FF CDC."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(15, step_mode=True)
        assert tr.seen_grains == {0, 1}
        assert (tr.t >> 8) == 1


@cocotb.test()
async def cocotb_step_in_held_high_single_edge(dut):
    """Verify a multi-tick held-HIGH `step_in` advances grain once per rising edge."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(4, step_mode=True, hold_step=True)
        await tr.run_ticks(4, step_mode=True)
        await tr.run_ticks(4, step_mode=True, hold_step=True)
        await tr.run_ticks(8, step_mode=True)
        assert tr.seen_grains == {0, 1, 2}
        assert (tr.t >> 8) == 2


@cocotb.test()
async def cocotb_t_reset_pulse_and_hold(dut):
    """Verify 1-tick `t_reset` pulse and multi-tick hold reset/hold `t = 0` cleanly."""
    async with TransportHarness(dut, current_variant()) as tr:
        await tr.run_ticks(8, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(7, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_rst=True)
        await tr.run_ticks(3, step_mode=True)
        await tr.run_ticks(1, step_mode=True, short_step=True)
        await tr.run_ticks(3, step_mode=True)
        await tr.run_ticks(8, step_mode=True, hold_rst=True)
        await tr.run_ticks(8, step_mode=True)
        assert tr.seen_grains == {0, 1}
        assert tr.t == 2


async def capture_wav_frame(adapter: TopDutAdapter) -> tuple[list[int], int | None]:
    """Capture all `variant.n_tracks` DAC codes across the 4 core-clock ticks of 1 audio sample."""
    dut = adapter.dut
    variant = adapter.variant
    core_clk = adapter.core_clk

    if variant.name == "tt":
        # Cycle the 2 muxed DACs across phases 0..2 of the held 4-tick PCM frame to capture all 5 tracks.
        tracks = [0] * 5
        dut.ui_in.value = pack_tt_ui(0, 1)
        await Timer(500, unit="ns")
        c0 = adapter.dac.codes()
        tracks[0], tracks[1] = c0[0], c0[1]
        uo_byte = int(dut.uo_out.value)
        await RisingEdge(core_clk)

        dut.ui_in.value = pack_tt_ui(2, 3)
        await Timer(500, unit="ns")
        c1 = adapter.dac.codes()
        tracks[2], tracks[3] = c1[0], c1[1]
        await RisingEdge(core_clk)

        dut.ui_in.value = pack_tt_ui(4, 0)
        await Timer(500, unit="ns")
        tracks[4] = adapter.dac.codes()[0]
        await RisingEdge(core_clk)

        await RisingEdge(core_clk)
        return tracks, uo_byte

    # ISHI-KAI: pipeline `side` 2 ticks ahead across phases 0..3 so a single 4-tick frame observes
    # Side A (0), Side B (1), Bonus (2), and DMM (3) through the 2-FF `input_sync`.
    await FallingEdge(dut.clk)
    dut.side.value = 2
    await Timer(500, unit="ns")
    side_a = adapter.dac.codes()
    await RisingEdge(core_clk)

    await FallingEdge(dut.clk)
    dut.side.value = 3
    await Timer(500, unit="ns")
    side_b = adapter.dac.codes()
    await RisingEdge(core_clk)

    await FallingEdge(dut.clk)
    dut.side.value = 0
    await Timer(500, unit="ns")
    bonus = adapter.dac.codes()
    await RisingEdge(core_clk)

    await FallingEdge(dut.clk)
    dut.side.value = 1
    await Timer(500, unit="ns")
    dmm = adapter.dac.codes()
    assert dmm == [bonus[7]] * 8, f"Side::DMM expected {[bonus[7]] * 8}, got {dmm}"
    await RisingEdge(core_clk)
    return side_a + side_b + bonus, None


@cocotb.test()
async def cocotb_render_and_verify_wav(dut):
    """Capture 8 kHz digital WAVs for every track of `TOP_VARIANT` and assert bit-exact golden parity."""
    variant = current_variant()
    num_samples = int(os.environ["WAV_NUM_SAMPLES"])
    suffix = sim_suffix()

    adapter = TopDutAdapter(dut, variant)
    await adapter.init_in_reset(dac0_sel=0, dac1_sel=1, side=0)
    adapter.adc.set_codes(list(INIT_PARAMS))
    adapter.adc.start()

    captured = [bytearray() for _ in range(variant.n_tracks)]
    uo_frames = bytearray()
    try:
        await adapter.release_reset(enable=True)
        # Skip Frame 0 (4 core ticks: tick 3 latches State.pcm = f(t=0)).
        # For `ishikai`, prime 2-FF `side` sync on tick 3 so phase 0 of sample 0 sees side_sync=0
        # with ff0=1 queued next.
        for tick in range(SAMPLE_TICKS):
            if variant.name == "ishikai":
                await FallingEdge(dut.clk)
                dut.side.value = 1 if tick == 3 else 0
            await RisingEdge(adapter.core_clk)

        for _ in range(num_samples):
            frame, uo_byte = await capture_wav_frame(adapter)
            for idx, sample in enumerate(frame):
                captured[idx].append(sample)
            if uo_byte is not None:
                uo_frames.append(uo_byte)
    finally:
        adapter.adc.stop()

    golden = [bytearray() for _ in range(variant.n_tracks)]
    for t in range(num_samples):
        vals = eval_tracks_24(t, *INIT_PARAMS)
        for idx in range(variant.n_tracks):
            golden[idx].append(vals[idx])

    out_dir = TEST_DIR / "output" / variant.name
    for idx in range(variant.n_tracks):
        stem = f"{idx:02d}_{TRACK_NAMES_24[idx]}"
        golden_wav = out_dir / f"{stem}_golden.wav"
        dac_wav = out_dir / f"{stem}_{suffix}_dac.wav"
        write_wav(golden_wav, bytes(golden[idx]))
        write_wav(dac_wav, bytes(captured[idx]))
        assert filecmp.cmp(dac_wav, golden_wav, shallow=False), (
            f"[{variant.name}] {dac_wav.name} differs from {golden_wav.name} ({num_samples} samples)"
        )

    if variant.name == "tt":
        assert list(uo_frames) == list(captured[0]), (
            f"[tt] uo_out raw 8-bit PCM diverged from DAC0 across {num_samples} samples"
        )
        stem0 = f"00_{TRACK_NAMES_24[0]}"
        uo_wav = out_dir / f"{stem0}_{suffix}.wav"
        write_wav(uo_wav, bytes(uo_frames))
        assert filecmp.cmp(uo_wav, out_dir / f"{stem0}_golden.wav", shallow=False), (
            f"[tt] {uo_wav.name} differs from {stem0}_golden.wav"
        )

    dut._log.info(
        f"[{variant.name}] Verified {variant.n_tracks} digital track WAVs x {num_samples} samples "
        f"({num_samples / SAMPLE_RATE:.3f}s @ {SAMPLE_RATE} Hz, {suffix}) -> {out_dir}"
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_reset_and_standby(variant: str) -> None:
    """Verify `rst_n=0` and `ena=0` standby power-gating clamps for `variant`."""
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb",
        test_filter="cocotb_reset_and_standby",
        min_tests=1,
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_end_to_end_mixed_signal(variant: str) -> None:
    """Verify end-to-end digital mixed-signal sweep, CV toggles, standby & reset for `variant`."""
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb",
        test_filter="cocotb_end_to_end_mixed_signal",
        min_tests=1,
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_transport(variant: str) -> None:
    """Verify all 4 transport control tests (`step_mode`, `step_in`, `t_reset`) for `variant`."""
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb",
        test_filter=(
            "cocotb_(step_mode_freeze|step_in_short_pulse|"
            "step_in_held_high_single_edge|t_reset_pulse_and_hold)"
        ),
        min_tests=4,
    )


@pytest.mark.parametrize("variant", VARIANT_NAMES)
def test_wav(variant: str) -> None:
    """Render and golden-verify digital 8 kHz WAVs for every track of `variant`."""
    cfg = VARIANTS[variant]
    sim = os.environ.get("SIM", "verilator").strip() or "verilator"
    gates = is_gates_mode()
    default_samples = cfg.default_wav_samples(sim=sim, gates=gates)
    num_samples = int(os.environ.get("NUM_SAMPLES", str(default_samples)))
    run_cocotb_test(
        variant,
        test_module="test_top_cocotb",
        test_filter="cocotb_render_and_verify_wav",
        min_tests=1,
        extra_env={"WAV_NUM_SAMPLES": str(num_samples)},
    )
