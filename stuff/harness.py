# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Cocotb-side GL/SDF-safe DUT adapters, transport scoreboard, and WAV frame capture."""

from __future__ import annotations

import os

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from bytebeat.formulas import GRAIN_SEL_DEFAULT, advance_grain, eval_tracks_24
from stuff.analog_model import R2RAdcModel, R2RDacModel
from stuff.runner import (
    INIT_PARAMS,
    SAMPLE_TICKS,
    VARIANTS,
    VariantConfig,
    is_gates_mode,
    is_sdf_mode,
    pack_tt_ui,
    side_dacs,
    unpack_pcm_bus,
)


def current_variant() -> VariantConfig:
    """Return the active `VariantConfig` inside a cocotb test (from `TOP_VARIANT`)."""
    return VARIANTS[os.environ.get("TOP_VARIANT", "tt")]


def core_clock_signal(dut, variant: VariantConfig):
    """Return the 32.000 kHz core clock signal (`dut.clk` for TT, `dut.u_dut.gclk` for ISHI-KAI)."""
    if variant.name == "tt":
        return dut.clk
    return dut.u_dut.gclk


class TopDutAdapter:
    """Unified, GL/SDF-safe async adapter for both `tt` and `ishikai` DUTs inside cocotb."""

    def __init__(self, dut, variant: VariantConfig, *, vdd: float | None = None) -> None:
        self.dut = dut
        self.variant = variant
        self.vdd = variant.vdd if vdd is None else vdd
        self.adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=self.vdd)
        self.adc8 = (
            R2RAdcModel(dut, drive_handle=dut.ua_in_8b, expected_channels=4, vdd=self.vdd, bits=8)
            if variant.name == "ishikai"
            else None
        )
        self.dac = R2RDacModel(dut, expected_channels=variant.n_dacs, vdd=self.vdd)
        self.core_clk = core_clock_signal(dut, variant)
        self.is_gates = is_gates_mode()
        self.is_sdf = is_sdf_mode()

    async def init_in_reset(
        self,
        *,
        dac0_sel: int = 0,
        dac1_sel: int = 1,
        side: int = 0,
        adc_mode: int = 0,
        ena_during_reset: bool | None = None,
    ) -> None:
        """Start the DUT clock and hold `rst_n = 0` for 4 input-clock cycles."""
        clock = Clock(self.dut.clk, self.variant.clk_period_ps, unit="ps", impl="gpi")
        cocotb.start_soon(clock.start())
        self.dut.rst_n.value = 0
        self.dut.ua_in.value = 0
        if self.variant.name == "tt":
            self.dut.ena.value = 1 if ena_during_reset is None else int(ena_during_reset)
            self.dut.ui_in.value = pack_tt_ui(dac0_sel, dac1_sel)
            self.dut.uio_in.value = 0
        else:
            self.dut.ena.value = 0 if ena_during_reset is None else int(ena_during_reset)
            self.dut.step_in.value = 0
            self.dut.step_mode.value = 0
            self.dut.t_reset.value = 0
            self.dut.grain_up.value = 0
            self.dut.grain_down.value = 0
            self.dut.side.value = side & 0x3
            self.dut.adc_mode.value = adc_mode & 0x3
            self.dut.ua_in_8b.value = 0
        await ClockCycles(self.dut.clk, 4)

    async def release_reset(self, *, enable: bool = True) -> None:
        """Release `rst_n` on `FallingEdge(dut.clk)` (SDF-safe) and optionally assert `ena`."""
        await FallingEdge(self.dut.clk)
        self.dut.rst_n.value = 1
        if self.variant.name == "ishikai":
            # Wait 2 clk edges for the 2-FF `rst_n_s0/s1` reset synchronizer to release cleanly.
            await ClockCycles(self.dut.clk, 2)
            await FallingEdge(self.dut.clk)
            self.dut.ena.value = 1 if enable else 0
            if enable:
                # Wait 2 clk edges for the 2-FF `ena_s0/s1` synchronizer so `u_clk_div` starts cleanly.
                await ClockCycles(self.dut.clk, 2)
                await FallingEdge(self.dut.clk)
        elif not enable:
            self.dut.ena.value = 0

    async def set_ena(self, value: int) -> None:
        """Drive `ena` cleanly on `FallingEdge(dut.clk)`."""
        await FallingEdge(self.dut.clk)
        self.dut.ena.value = value

    async def wait_core_ticks(self, count: int) -> None:
        """Advance `count` 32.000 kHz core clock rising edges."""
        for _ in range(count):
            await RisingEdge(self.core_clk)

    async def wait_frames(self, num_frames: int) -> None:
        """Advance `num_frames` 8 kHz audio frames (`4 * num_frames` core ticks)."""
        await self.wait_core_ticks(num_frames * SAMPLE_TICKS)

    def read_ua_msbs(self) -> list[int]:
        """Read DAC MSB bits directly from `dut.ua[4..]` (TT only; ISHI-KAI exposes `u_r2r`)."""
        if self.variant.name == "tt":
            return [int(self.dut.ua.value[4]), int(self.dut.ua.value[5])]
        return [(c >> 7) & 1 for c in self.dac.codes()]

    def has_pcm_bus(self) -> bool:
        """True on ISHI-KAI RTL (fails loudly if `pcm_bus` is missing); False in GL or TT."""
        if self.variant.name != "ishikai" or self.is_gates:
            return False
        assert hasattr(self.dut.u_dut, "pcm_bus"), (
            "[ishikai] Expected dut.u_dut.pcm_bus to be exposed in RTL "
            "(check stuff/verilator.vlt public_flat_rd)"
        )
        return True


class TransportHarness:
    """Unified golden-checked transport harness for both `tt` and `ishikai` (RTL & GL/SDF-safe)."""

    def __init__(
        self,
        dut,
        variant: VariantConfig,
        *,
        dac0_sel: int = 0,
        dac1_sel: int = 1,
        side: int = 0,
        adc_mode: int = 0,
        enable: bool = True,
    ) -> None:
        self.dut = dut
        self.variant = variant
        self.dac0_sel = dac0_sel
        self.dac1_sel = dac1_sel
        self._init_side = side & 0x3
        self._init_adc_mode = adc_mode & 0x3
        self._enable = enable
        self.adapter = TopDutAdapter(dut, variant)
        self.adc = self.adapter.adc
        self.adc8 = self.adapter.adc8
        self.dac = self.adapter.dac
        self.tick = 0
        self.t = 0
        self.grain_base = 0
        self.grain_off = 0
        self.grain_sel = GRAIN_SEL_DEFAULT
        self._active_params = INIT_PARAMS
        self._in_flight_params = INIT_PARAMS
        self._sweep_params = INIT_PARAMS
        self._held_pcm = [0] * 24
        self._step_ff0 = False
        self._step_ff1 = False
        self._step_prev = False
        self._mode_ff0 = False
        self._mode_ff1 = False
        self._trst_ff0 = False
        self._trst_ff1 = False
        self._grain_up_ff0 = False
        self._grain_up_ff1 = False
        self._grain_up_prev = False
        self._grain_down_ff0 = False
        self._grain_down_ff1 = False
        self._grain_down_prev = False
        self._side_ff0 = 0
        self._side_ff1 = 0
        self._sync_arm_cnt = 0
        self.seen_grains: set[int] = set()

    def reset_golden_state(self) -> None:
        self.tick = 0
        self.t = 0
        self.grain_base = 0
        self.grain_off = 0
        self.grain_sel = GRAIN_SEL_DEFAULT
        self._active_params = INIT_PARAMS
        self._in_flight_params = INIT_PARAMS
        self._sweep_params = INIT_PARAMS
        self._held_pcm = [0] * 24
        self._step_ff0 = self._step_ff1 = self._step_prev = False
        self._mode_ff0 = self._mode_ff1 = False
        self._trst_ff0 = self._trst_ff1 = False
        self._grain_up_ff0 = self._grain_up_ff1 = self._grain_up_prev = False
        self._grain_down_ff0 = self._grain_down_ff1 = self._grain_down_prev = False
        self._side_ff0 = self._side_ff1 = 0
        self._sync_arm_cnt = 0
        self.seen_grains.clear()

    async def __aenter__(self) -> TransportHarness:
        await self.adapter.init_in_reset(
            dac0_sel=self.dac0_sel,
            dac1_sel=self.dac1_sel,
            side=self._init_side,
            adc_mode=self._init_adc_mode,
        )
        self.adc.set_codes(list(INIT_PARAMS))
        if self.adc8 is not None:
            self.adc8.set_codes([0, 0, 0, 0])
        if self._enable:
            self.adc.start()
            if self.adc8 is not None:
                self.adc8.start()
        await self.adapter.release_reset(enable=self._enable)
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        self.adc.stop()
        if self.adc8 is not None:
            self.adc8.stop()

    def set_knobs(self, params: tuple[int, int, int, int]) -> None:
        self._sweep_params = params
        self.adc.set_codes(list(params))

    def set_knobs_8b(self, params_8b: tuple[int, int, int, int]) -> None:
        assert self.adc8 is not None
        self.adc8.set_codes(list(params_8b))

    def set_adc_mode(self, mode: int) -> None:
        self.dut.adc_mode.value = mode & 0x3

    async def run_ticks(
        self,
        count: int,
        *,
        step_mode: bool = False,
        short_step: bool = False,
        hold_step: bool = False,
        step_in: bool = False,
        short_rst: bool = False,
        hold_rst: bool = False,
        t_reset: bool = False,
        grain_up: bool = False,
        grain_down: bool = False,
        side: int = 0,
    ) -> None:
        """Advance `count` 32.000 kHz core ticks checking DACs (+ `uo_out` / RTL `pcm_bus`) bit-exact."""
        step_val = step_in or short_step or hold_step
        trst_val = t_reset or short_rst or hold_rst
        sample_ns = 500

        for _ in range(count):
            if self.variant.name == "tt":
                self.dut.ui_in.value = pack_tt_ui(
                    self.dac0_sel, self.dac1_sel, step_mode=step_mode, step_in=step_val
                )
                self.dut.uio_in.value = 1 if trst_val else 0
            else:
                self.dut.step_in.value = 1 if step_val else 0
                self.dut.step_mode.value = 1 if step_mode else 0
                self.dut.t_reset.value = 1 if trst_val else 0
                self.dut.grain_up.value = 1 if grain_up else 0
                self.dut.grain_down.value = 1 if grain_down else 0
                self.dut.side.value = side & 0x3

            await Timer(sample_ns, unit="ns")

            got_dacs = self.dac.codes()
            if self.variant.name == "tt":
                exp_dacs = [self._held_pcm[self.dac0_sel], self._held_pcm[self.dac1_sel]]
                assert got_dacs == exp_dacs, (
                    f"[tt] Transport DAC mismatch at tick={self.tick} t=0x{self.t:08x}: "
                    f"got {got_dacs}, expected {exp_dacs}"
                )
                got_uo = int(self.dut.uo_out.value)
                assert got_uo == exp_dacs[0], (
                    f"[tt] Transport uo_out mismatch at tick={self.tick} t=0x{self.t:08x}: "
                    f"got 0x{got_uo:02x}, expected 0x{exp_dacs[0]:02x}"
                )
            else:
                if self.adapter.has_pcm_bus():
                    got_pcm = unpack_pcm_bus(int(self.dut.u_dut.pcm_bus.value))
                    assert got_pcm == self._held_pcm, (
                        f"[ishikai] PCM mismatch at tick={self.tick} t=0x{self.t:08x}: "
                        f"got {got_pcm}, expected {self._held_pcm}"
                    )
                exp_dacs = side_dacs(self._held_pcm, self._side_ff1)
                assert got_dacs == exp_dacs, (
                    f"[ishikai] 8-DAC mismatch (side_sync={self._side_ff1}) "
                    f"at tick={self.tick} t=0x{self.t:08x}: got {got_dacs}, expected {exp_dacs}"
                )

            self.seen_grains.add((self.t >> 8) & 0xFFFFFF)

            await RisingEdge(self.adapter.core_clk)

            sync_armed = self.variant.name != "ishikai" or self._sync_arm_cnt == 3
            step_rising = self._step_ff1 and not self._step_prev and sync_armed
            step_mode_now = self._mode_ff1
            t_rst_now = self._trst_ff1

            if (self.tick % 16) == 0:
                if self.tick > 0:
                    self._active_params = self._in_flight_params
                self._in_flight_params = self._sweep_params

            sample_tick = (self.tick % 4) == 3
            if sample_tick:
                self._held_pcm = eval_tracks_24(self.t, *self._active_params)

            if self.variant.name == "ishikai":
                grain_up_rising = self._grain_up_ff1 and not self._grain_up_prev and sync_armed
                grain_down_rising = (
                    self._grain_down_ff1 and not self._grain_down_prev and sync_armed
                )
                grain_both_high = self._grain_up_ff1 and self._grain_down_ff1
                self.grain_base, self.grain_off, self.grain_sel = advance_grain(
                    self.grain_base,
                    self.grain_off,
                    self.grain_sel,
                    sample_tick=sample_tick,
                    step_rising=step_rising,
                    step_mode=step_mode_now,
                    t_rst=t_rst_now,
                    grain_up_rising=grain_up_rising,
                    grain_down_rising=grain_down_rising,
                    grain_both_high=grain_both_high,
                )
                self.t = (self.grain_base + self.grain_off) & 0xFFFFFFFF
            elif t_rst_now:
                self.t = 0
            elif step_mode_now:
                grain = ((self.t >> 8) + (1 if step_rising else 0)) & 0xFFFFFF
                osc = ((self.t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
                self.t = (grain << 8) | osc
            else:
                self.t = (self.t + (1 if sample_tick else 0)) & 0xFFFFFFFF

            self._step_prev = self._step_ff1
            self._step_ff1 = self._step_ff0
            self._step_ff0 = step_val
            self._mode_ff1 = self._mode_ff0
            self._mode_ff0 = step_mode
            self._trst_ff1 = self._trst_ff0
            self._trst_ff0 = trst_val
            self._grain_up_prev = self._grain_up_ff1
            self._grain_up_ff1 = self._grain_up_ff0
            self._grain_up_ff0 = grain_up
            self._grain_down_prev = self._grain_down_ff1
            self._grain_down_ff1 = self._grain_down_ff0
            self._grain_down_ff0 = grain_down
            self._side_ff1 = self._side_ff0
            self._side_ff0 = side & 0x3
            if self._sync_arm_cnt < 3:
                self._sync_arm_cnt += 1
            self.tick += 1

            await FallingEdge(self.dut.clk)


async def capture_wav_frame(adapter: TopDutAdapter) -> tuple[list[int], int | None]:
    """Capture all `variant.n_tracks` held PCM samples in one 4-tick 8 kHz frame (RTL & GL-safe)."""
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


async def capture_wav_tracks(
    adapter: TopDutAdapter,
    num_samples: int,
    params: tuple[int, int, int, int] = INIT_PARAMS,
    *,
    cv_events: dict[int, tuple[int, int, int, int]] | None = None,
) -> tuple[list[bytearray], bytearray]:
    """Release reset from `init_in_reset()` state, skip Frame 0, and capture `num_samples` frames.

    When `cv_events` is provided, updates the 4-bit ADC CV inputs on `FallingEdge(dut.clk)`
    immediately before each listed `sample_idx` frame (aligned to 16-tick ADC sweep boundaries).
    """
    variant = adapter.variant
    dut = adapter.dut
    adapter.adc.set_codes(list(params))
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

        for sample_idx in range(num_samples):
            if cv_events and sample_idx in cv_events:
                await FallingEdge(dut.clk)
                adapter.adc.set_codes(list(cv_events[sample_idx]))
            frame, uo_byte = await capture_wav_frame(adapter)
            for idx, sample in enumerate(frame):
                captured[idx].append(sample)
            if uo_byte is not None:
                uo_frames.append(uo_byte)
    finally:
        adapter.adc.stop()
    return captured, uo_frames


async def capture_wav_frame_ams(
    adapter: TopDutAdapter,
    dac_ams,
    *,
    settle_ns: int = 10_000,
) -> tuple[list[int], list[float], int | None]:
    """Capture digital DAC codes and live `DacAmsBridge` voltages across one 4-tick 8 kHz frame."""
    dut = adapter.dut
    variant = adapter.variant
    core_clk = adapter.core_clk

    if variant.name == "tt":
        tracks = [0] * 5
        volts = [0.0] * 5
        dut.ui_in.value = pack_tt_ui(0, 1)
        await Timer(settle_ns, unit="ns")
        c0 = adapter.dac.codes()
        v0 = dac_ams.voltages()
        tracks[0], tracks[1] = c0[0], c0[1]
        volts[0], volts[1] = v0[0], v0[1]
        uo_byte = int(dut.uo_out.value)
        await RisingEdge(core_clk)

        dut.ui_in.value = pack_tt_ui(2, 3)
        await Timer(settle_ns, unit="ns")
        c1 = adapter.dac.codes()
        v1 = dac_ams.voltages()
        tracks[2], tracks[3] = c1[0], c1[1]
        volts[2], volts[3] = v1[0], v1[1]
        await RisingEdge(core_clk)

        dut.ui_in.value = pack_tt_ui(4, 0)
        await Timer(settle_ns, unit="ns")
        tracks[4] = adapter.dac.codes()[0]
        volts[4] = dac_ams.voltages()[0]
        await RisingEdge(core_clk)

        await RisingEdge(core_clk)
        return tracks, volts, uo_byte

    await FallingEdge(dut.clk)
    dut.side.value = 2
    await Timer(settle_ns, unit="ns")
    side_a = adapter.dac.codes()
    v_a = dac_ams.voltages()
    await RisingEdge(core_clk)

    await FallingEdge(dut.clk)
    dut.side.value = 3
    await Timer(settle_ns, unit="ns")
    side_b = adapter.dac.codes()
    v_b = dac_ams.voltages()
    await RisingEdge(core_clk)

    await FallingEdge(dut.clk)
    dut.side.value = 0
    await Timer(settle_ns, unit="ns")
    bonus = adapter.dac.codes()
    v_bonus = dac_ams.voltages()
    await RisingEdge(core_clk)

    await FallingEdge(dut.clk)
    dut.side.value = 1
    await Timer(settle_ns, unit="ns")
    dmm = adapter.dac.codes()
    assert dmm == [bonus[7]] * 8, f"Side::DMM expected {[bonus[7]] * 8}, got {dmm}"
    await RisingEdge(core_clk)
    return side_a + side_b + bonus, v_a + v_b + v_bonus, None


async def capture_wav_tracks_ams(
    adapter: TopDutAdapter,
    adc_ams,
    dac_ams,
    num_samples: int,
    *,
    adc_trips: list[float],
    cv_events: dict[int, tuple[int, int, int, int]] | None = None,
    settle_ns: int = 10_000,
) -> tuple[list[bytearray], list[list[float]], bytearray]:
    """Capture digital codes and live `MixedSignalAmsBridge` analog voltages across `num_samples`.

    Caller must initialize `adc_ams.set_codes(...)` and start `MixedSignalAmsBridge` before
    calling this helper, and stop the bridge in a `finally` block.
    """
    variant = adapter.variant
    dut = adapter.dut
    captured = [bytearray() for _ in range(variant.n_tracks)]
    voltages = [[] for _ in range(variant.n_tracks)]
    uo_frames = bytearray()

    await adapter.release_reset(enable=True)
    for tick in range(SAMPLE_TICKS):
        if variant.name == "ishikai":
            await FallingEdge(dut.clk)
            dut.side.value = 1 if tick == 3 else 0
        await RisingEdge(adapter.core_clk)

    for sample_idx in range(num_samples):
        if cv_events and sample_idx in cv_events:
            await FallingEdge(dut.clk)
            adc_ams.set_codes(list(cv_events[sample_idx]), trips=adc_trips)
        frame, volts, uo_byte = await capture_wav_frame_ams(adapter, dac_ams, settle_ns=settle_ns)
        for idx, (sample, v_val) in enumerate(zip(frame, volts, strict=True)):
            captured[idx].append(sample)
            voltages[idx].append(v_val)
        if uo_byte is not None:
            uo_frames.append(uo_byte)
    return captured, voltages, uo_frames
