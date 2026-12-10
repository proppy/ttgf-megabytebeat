# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Closed-loop Eurorack + GF180MCU 5 V padring ngspice d_cosim + Verilator pytest suite.

Compiles the real ISHI-KAI macro (`ishikai/megabytebeat_macro.sv`) + XLS `megabytebeat`
RTL via `ngspice vlnggen`, runs `test/test_cosim.spice` ONCE in a module-scoped fixture
(memoized transient simulation with GF180MCU Schmitt/analog pads, Magic PEX ADC/DAC
ladders, optional post-PnR ADC+DAC SPEF RC, 0.15 Ohm bondwires, and 220 pF cable loads),
and evaluates each mixed-signal check as an independent pytest test.
"""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

import pytest

pytestmark = pytest.mark.ngspice

TEST_DIR = Path(__file__).resolve().parent
REPO_ROOT = TEST_DIR.parent
SRC_DIR = REPO_ROOT / "src"
for _path in (TEST_DIR, SRC_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import adc  # noqa: E402
import analog  # noqa: E402
import chip  # noqa: E402
import dac  # noqa: E402
from formulas import eval_tracks_24 as _eval_tracks_py  # noqa: E402
import gf180  # noqa: E402

TRACKS = 8
# Expected Eurorack divider gain: R_load / (R_dac_out + R_prot + R_load) = 100k / (20.70k + 1k + 100k)
EURO_GAIN = 100_000.0 / (20_700.0 + 1_000.0 + 100_000.0)
EURO_LSB_V = (4.9803 * EURO_GAIN) / 255.0

# 1-cycle behavioral pass-through for `clk_div` so `ishikai/megabytebeat_macro.sv` runs
# unmodified at exact 32.000 kHz `gclk` (8.000 MHz / 250) in a ~2.1 ms ngspice transient
# without simulating 16,640 8 MHz clock edges through the full BSIM3v3 + PEX + SPEF matrix.
_CLK_DIV_BYPASS_V = """\
module clk_div (
    input  wire clk,
    input  wire reset,
    input  wire _en_r,
    input  wire _en_r_vld,
    output wire _en_r_rdy,
    output wire _tick_s,
    output wire _tick_s_vld,
    input  wire _tick_s_rdy
);
    wire _unused = &{clk, reset, _en_r_vld, _tick_s_rdy, 1'b0};
    assign _en_r_rdy   = 1'b1;
    assign _tick_s     = _en_r;
    assign _tick_s_vld = 1'b1;
endmodule
"""


@dataclass
class CosimRun:
    rows: list[list[float]]
    adc_ladder: str
    dac_ladder: str
    spef_file: str | None

    def sig(self, row: list[float], idx: int) -> float:
        return row[2 * idx + 1]

    def row_at(self, t_us: float) -> list[float]:
        return min(self.rows, key=lambda r: abs(r[0] * 1e6 - t_us))

    def decode_abcd(self, row: list[float]) -> list[int]:
        out = []
        for ch in range(4):
            base = 6 + ch * 4
            val = 0
            for bit in range(4):
                val = (val << 1) | (1 if self.sig(row, base + bit) > 2.5 else 0)
            out.append(val)
        return out

    def sample_tick_times_us(self) -> list[float]:
        return [
            self.rows[i][0] * 1e6
            for i in range(1, len(self.rows))
            if self.rows[i][0] * 1e6 > 60.0
            and self.sig(self.rows[i - 1], 5) < 2.5 <= self.sig(self.rows[i], 5)
        ]


def _resolve_core_rtl(gen_dir: Path) -> Path:
    explicit = os.environ.get("COSIM_CORE_RTL", "").strip()
    if explicit:
        path = Path(explicit).expanduser()
        if not path.is_file() and not path.is_absolute():
            repo_cand = REPO_ROOT / path
            if repo_cand.is_file():
                return repo_cand.resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Missing COSIM_CORE_RTL: {path}")
        return path.resolve()
    for cand in (
        SRC_DIR / "megabytebeat.v",
        SRC_DIR / "megabytebeat.sv",
        gen_dir / "xls/megabytebeat_core.v",
        gen_dir / "xls/megabytebeat_core.sv",
    ):
        if cand.is_file():
            return cand
    raise FileNotFoundError(
        "Missing XLS-generated megabytebeat RTL; set COSIM_CORE_RTL or generate src/megabytebeat.v"
    )


def _resolve_ladder_spice(base_dir: Path, cell_name: str, prefer_pex: bool = True) -> Path:
    suffixes = (".pex.spice", ".spice") if prefer_pex else (".spice", ".pex.spice")
    for suf in suffixes:
        cand = base_dir / f"{cell_name}{suf}"
        if cand.is_file():
            return cand
    raise FileNotFoundError(f"Missing {cell_name}.spice (or .pex.spice) in {base_dir}")


def _resolve_cosim_spef(gen_dir: Path) -> Path | None:
    env_spef = os.environ.get("SPEF_FILE", "").strip()
    if env_spef.lower() in ("0", "none", "off", "false"):
        return None
    if env_spef:
        cand = Path(env_spef).expanduser()
        found = dac.find_spef(cand)
        if found is None and not cand.is_absolute():
            found = dac.find_spef(REPO_ROOT / cand)
        return found.resolve() if found is not None else None
    for cand in (REPO_ROOT / "ishikai/final/spef", gen_dir / "final/spef"):
        if cand.is_dir():
            found = dac.find_spef(cand)
            if found is not None:
                return found
    return None


def _build_verilator_cosim_so(
    cosim_dir: Path,
    core_v: Path,
) -> tuple[Path, list[str], list[tuple[str, int, int]]]:
    """Assemble `test_cosim_tb.v` + `ishikai/megabytebeat_macro.sv` + XLS RTL into a d_cosim `.so`."""
    macro_sv = (REPO_ROOT / "ishikai/megabytebeat_macro.sv").read_text()
    adc_insts = chip.find_adc_macro_instances(core_v, "u_dut.u_megabytebeat")
    if not adc_insts:
        raise RuntimeError(f"No sc_adc_ramp_1ch_4b instances found in {core_v}")
    adc0_inst = adc_insts[0].removesuffix(".u_r2r")
    defines = ["`define SIM 1", f"`define COSIM_ADC0_INST {adc0_inst}"]

    combined_v = cosim_dir / "test_cosim_tb.v"
    combined_v.write_text(
        "\n\n".join(
            [
                "\n".join(defines),
                (TEST_DIR / "test_cosim_tb.v").read_text(),
                macro_sv,
                (SRC_DIR / "input_sync.v").read_text(),
                _CLK_DIV_BYPASS_V,
                core_v.read_text(),
                (SRC_DIR / "sc_adc_ramp_1ch_4b.v").read_text(),
                (SRC_DIR / "r2r_ladder_4bit_sum.v").read_text(),
                (SRC_DIR / "sc_r2r_dac_8bit.v").read_text(),
                (SRC_DIR / "r2r_ladder_8bit.v").read_text(),
            ]
        )
    )
    obj_dir = cosim_dir / "test_cosim_tb_obj_dir"
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    res = subprocess.run(
        ["ngspice", "vlnggen", "test_cosim_tb.v"],
        cwd=cosim_dir,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        tail = "\n".join((res.stdout + "\n" + res.stderr).splitlines()[-40:])
        raise RuntimeError(f"ngspice vlnggen failed (exit {res.returncode}):\n{tail}")

    in_ports = [
        m.group(1)
        for line in (obj_dir / "inputs.h").read_text().splitlines()
        if (m := re.match(r"VL_DATA\(\d+,(\w+),0,0\)", line))
    ]
    out_ports = [
        (m.group(1), int(m.group(2)), int(m.group(3)))
        for line in (obj_dir / "outputs.h").read_text().splitlines()
        if (m := re.match(r"VL_DATA\(\d+,(\w+),(\d+),(\d+)\)", line))
    ]
    return cosim_dir / "test_cosim_tb.so", in_ports, out_ports


def _write_d_cosim_inst(
    out_path: Path,
    so_path: Path,
    in_ports: list[str],
    out_ports: list[tuple[str, int, int]],
) -> None:
    """Emit XSPICE adc_bridge / d_cosim / dac_bridge wiring matching Verilator's headers."""
    a_in_map = {
        "clk": "clk_core",
        "rst_n": "rst_n_core",
        "bpm_in": "bpm_core",
        "cmp_0": "cmp_a_0",
        "cmp_1": "cmp_a_1",
        "cmp_2": "cmp_a_2",
        "cmp_3": "cmp_a_3",
    }
    in_analog_vec = " ".join(a_in_map[p] for p in in_ports)
    in_dig_vec = " ".join(f"d_in_{p}" for p in in_ports)

    out_dig_tokens = []
    out_ana_tokens = []
    for pname, msb, lsb in out_ports:
        for bit in range(msb, lsb - 1, -1):
            suffix = f"_{bit}" if msb > lsb else ""
            out_dig_tokens.append(f"d_out_{pname}{suffix}")
            out_ana_tokens.append(f"a_{pname}{suffix}")

    out_path.write_text(
        "\n".join(
            [
                f"abridge_in [{in_analog_vec}] [{in_dig_vec}] adc_core_b",
                ".model adc_core_b adc_bridge in_low=1.8 in_high=3.2",
                f"adut [{in_dig_vec}] [{' '.join(out_dig_tokens)}] null vlt_chip",
                f'.model vlt_chip d_cosim simulation="{so_path.resolve()}"',
                f"abridge_out [{' '.join(out_dig_tokens)}] [{' '.join(out_ana_tokens)}] dac_core_b",
                ".model dac_core_b dac_bridge out_low=0.0 out_high=5.0 t_rise=0.8n t_fall=0.8n",
                "",
            ]
        )
    )


@pytest.fixture(scope="module")
def cosim_run() -> CosimRun:
    """Memoized 2.08 ms ngspice d_cosim + Verilator simulation shared by all cosim tests."""
    gen_dir = Path(os.environ.get("COSIM_GEN_DIR", str(REPO_ROOT / "gen")))
    cv_r_src = float(os.environ.get("COSIM_CV_R_SRC", "100.0"))
    prefer_pex = os.environ.get("COSIM_NO_PEX", "").strip().lower() not in ("1", "true", "yes")
    raw_nets = os.environ.get("COSIM_OUT_NETS", "").strip()
    out_nets = [n.strip() for n in raw_nets.split(",") if n.strip()] if raw_nets else None

    cosim_dir = gen_dir / "cosim"
    cosim_dir.mkdir(parents=True, exist_ok=True)

    resolved_rtl = _resolve_core_rtl(gen_dir)
    so_path, in_ports, out_ports = _build_verilator_cosim_so(cosim_dir, core_v=resolved_rtl)
    adc_spice = _resolve_ladder_spice(gen_dir / "adc", adc.CELL_NAME, prefer_pex=prefer_pex)
    dac_spice = _resolve_ladder_spice(gen_dir / "dac", dac.CELL_NAME, prefer_pex=prefer_pex)

    adc_cir = cosim_dir / f"{adc.CELL_NAME}_ngspice.cir"
    adc_cir.write_text(analog.spice_to_ngspice(adc_spice))
    dac_cir = cosim_dir / f"{dac.CELL_NAME}_ngspice.cir"
    dac_cir.write_text(analog.spice_to_ngspice(dac_spice))

    found_spef = _resolve_cosim_spef(gen_dir)
    adc_route_rc = None
    dac_route_rc = None
    if found_spef is not None:
        adc_spef_res = adc.check_adc_parasitics(found_spef)
        assert adc_spef_res.ok, "; ".join(adc_spef_res.violations)
        adc_route_rc = adc_spef_res.channels

        dac_ch_count = len(out_nets) if out_nets else TRACKS
        dac_spef_res = dac.check_dac_parasitics(
            found_spef, channels=dac_ch_count, out_nets=out_nets
        )
        assert dac_spef_res.ok, "; ".join(dac_spef_res.violations)
        dac_route_rc = dac_spef_res.channels
    elif os.environ.get("SPEF_FILE", "").strip().lower() not in ("", "0", "none", "off", "false"):
        raise FileNotFoundError(f"SPEF_FILE requested but not found: {os.environ['SPEF_FILE']}")

    adc_wrappers = cosim_dir / "adc_ch_wrappers.spice"
    adc_wrappers.write_text(adc.export_cosim_spice(channels=4, route_rc=adc_route_rc))
    dac_wrappers = cosim_dir / "dac_ch_wrappers.spice"
    dac_wrappers.write_text(dac.export_cosim_spice(channels=TRACKS, route_rc=dac_route_rc))

    env_text = analog.ngspice_env(
        corner="typical",
        rcorner="res_typical",
        includes=[gf180.IO_SPICE, adc_cir, dac_cir, adc_wrappers, dac_wrappers],
        extra_libs=["moscap_typical", "diode_typical"],
    )
    (cosim_dir / "env.spice").write_text(env_text + f".param cv_r_src = {cv_r_src}\n")
    _write_d_cosim_inst(cosim_dir / "d_cosim_inst.spice", so_path, in_ports, out_ports)

    res = subprocess.run(
        ["ngspice", "-b", str(TEST_DIR / "test_cosim.spice")],
        cwd=cosim_dir,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        tail = "\n".join((res.stdout + "\n" + res.stderr).splitlines()[-40:])
        raise RuntimeError(f"ngspice cosim failed (exit {res.returncode}):\n{tail}")

    dat_path = cosim_dir / "test_cosim.dat"
    rows = [
        [float(x) for x in line.split()]
        for line in dat_path.read_text().splitlines()
        if line.strip()
    ]
    assert rows, f"Empty ngspice waveform output: {dat_path}"
    return CosimRun(
        rows=rows,
        adc_ladder=adc_spice.name,
        dac_ladder=dac_spice.name,
        spef_file=found_spef.name if found_spef is not None else None,
    )


def test_reset_standby_power_gating(cosim_run: CosimRun):
    """Verify reset clamps all 8 DAC outputs to ~0 V with < 5 uA total core standby current."""
    r_rst = cosim_run.row_at(45.0)
    reset_v = max(abs(cosim_run.sig(r_rst, 22 + k)) for k in range(TRACKS))
    reset_idd_ua = abs(cosim_run.sig(r_rst, 22 + TRACKS)) * 1e6
    assert reset_v < 0.005, f"Reset standby DAC voltage {reset_v:.4f} V >= 5 mV"
    assert reset_idd_ua < 5.0, f"Reset standby supply current {reset_idd_ua:.2f} uA >= 5 uA"


def test_closed_loop_adc_sweep_alignment(cosim_run: CosimRun):
    """Verify Sweep 1 & Sweep 2 settle identically to [5, 1, 2, 0] with 0 LSB skew."""
    sw1 = cosim_run.decode_abcd(cosim_run.row_at(590.0))
    sw2 = cosim_run.decode_abcd(cosim_run.row_at(1095.0))
    assert sw1 == sw2 == [5, 1, 2, 0], f"Sweep1={sw1}, Sweep2={sw2} (expected [5, 1, 2, 0])"


def test_dynamic_cv_step_and_zero_crosstalk(cosim_run: CosimRun):
    """Verify Ch0 stays pinned at 5 (zero crosstalk) while Ch1..3 slam to [9..10, 4, 15]."""
    sw1 = cosim_run.decode_abcd(cosim_run.row_at(590.0))
    sw3 = cosim_run.decode_abcd(cosim_run.row_at(2095.0))
    assert sw3[0] == sw1[0] == 5, f"Ch0 crosstalk: expected 5, got {sw3[0]}"
    assert sw3[1] in (9, 10) and sw3[2] == 4 and sw3[3] == 15, f"Dynamic step tracking: {sw3}"


def test_eurorack_esd_clamp_and_schmitt_hysteresis(cosim_run: CosimRun):
    """Verify -5 V..+8 V Eurorack input clamps safely (< 1 mA) with chatter-free Schmitt edges."""
    pad_bpm = [cosim_run.sig(r, 0) for r in cosim_run.rows]
    bpm_core = [cosim_run.sig(r, 1) for r in cosim_run.rows]
    esd_ma = [abs(cosim_run.sig(r, 2)) * 1e3 for r in cosim_run.rows]
    bpm_rising = sum(1 for i in range(1, len(bpm_core)) if bpm_core[i - 1] < 2.5 <= bpm_core[i])
    assert -0.8 <= min(pad_bpm) and max(pad_bpm) <= 5.85, (
        f"Pad ESD clamp out of bounds [{min(pad_bpm):.2f} V, {max(pad_bpm):.2f} V]"
    )
    assert max(esd_ma) < 1.0, f"ESD clamp current {max(esd_ma):.2f} mA >= 1.0 mA"
    assert bpm_rising == 2, f"Schmitt pad chattered: expected 2 rising edges, got {bpm_rising}"


def test_end_to_end_bytebeat_analog_waveform(cosim_run: CosimRun):
    """Verify all 8 simultaneous Side A Eurorack DAC outputs match Python reference within < 1.0 LSB."""
    tick_times_us = cosim_run.sample_tick_times_us()
    assert len(tick_times_us) >= 12, f"Expected >=12 sample_tick pulses, got {len(tick_times_us)}"

    max_err_lsb = 0.0
    worst_info = ""
    for sample_t, t_tick in enumerate(tick_times_us[:-2]):
        t_measure = t_tick + 85.0
        if t_measure > 2100.0:
            break
        r_m = cosim_run.row_at(t_measure)
        a, b, c, d = cosim_run.decode_abcd(cosim_run.row_at(t_tick + 5.0))
        exp_codes = _eval_tracks_py(sample_t, a, b, c, d)
        for k in range(TRACKS):
            v_meas = cosim_run.sig(r_m, 22 + k)
            v_exp = (exp_codes[k] / 255.0) * 4.9803 * EURO_GAIN
            err_lsb = abs(v_meas - v_exp) / EURO_LSB_V
            if err_lsb > max_err_lsb:
                max_err_lsb = err_lsb
                worst_info = (
                    f"sample_t={sample_t} t_tick={t_tick:.1f}us k={k} "
                    f"abcd=({a},{b},{c},{d}) exp={exp_codes[k]} "
                    f"v_meas={v_meas:.4f}V v_exp={v_exp:.4f}V"
                )
    assert max_err_lsb < 1.0, f"Analog DAC error {max_err_lsb:.3f} LSB >= 1.0 LSB ({worst_info})"


def test_eurorack_cable_settling_and_no_overshoot(cosim_run: CosimRun):
    """Verify 220 pF Eurorack cable settles to 99% in < 25 us with zero rail overshoot."""
    all_dac_v = [cosim_run.sig(r, 22 + k) for r in cosim_run.rows for k in range(TRACKS)]
    assert -0.05 <= min(all_dac_v) and max(all_dac_v) <= 5.05 * EURO_GAIN + 0.05, (
        f"DAC overshoot: [{min(all_dac_v):.3f} V, {max(all_dac_v):.3f} V]"
    )

    tick_times_us = cosim_run.sample_tick_times_us()
    best_step_dv = 0.0
    settle_99_us = 0.0
    for k in range(TRACKS):
        for t_tick in tick_times_us[:-2]:
            v0 = cosim_run.sig(cosim_run.row_at(t_tick - 2.0), 22 + k)
            v1 = cosim_run.sig(cosim_run.row_at(t_tick + 55.0), 22 + k)
            if abs(v1 - v0) > best_step_dv:
                best_step_dv = abs(v1 - v0)
                sub = [r for r in cosim_run.rows if (t_tick - 2.0) <= r[0] * 1e6 <= (t_tick + 55.0)]
                t_start = next(
                    (
                        r[0] * 1e6
                        for r in sub
                        if abs(cosim_run.sig(r, 22 + k) - v0) > 0.02 * best_step_dv
                    ),
                    t_tick,
                )
                t_end = next(
                    (
                        r[0] * 1e6
                        for r in sub
                        if r[0] * 1e6 >= t_start
                        and abs(cosim_run.sig(r, 22 + k) - v1) <= 0.01 * best_step_dv
                    ),
                    t_tick + 55.0,
                )
                settle_99_us = t_end - t_start
    assert best_step_dv > 3.5 and settle_99_us < 25.0, (
        f"Cable settling {settle_99_us:.2f} us >= 25 us (dv={best_step_dv:.2f} V)"
    )


def test_shared_supply_rail_bounce(cosim_run: CosimRun):
    """Verify shared 0.15 Ohm bondwire VDD/VSS peak droop stays < 50 mV during multi-DAC switching."""
    droops_mv = [
        abs(5.0 - (cosim_run.sig(r, 3) - cosim_run.sig(r, 4))) * 1e3
        for r in cosim_run.rows
        if r[0] * 1e6 > 10.0
    ]
    assert max(droops_mv) < 50.0, f"Shared VDD/VSS droop {max(droops_mv):.2f} mV >= 50 mV"
