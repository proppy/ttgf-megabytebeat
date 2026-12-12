# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Closed-loop Eurorack + GF180MCU 5 V padring ngspice d_cosim + Verilator pytest suite.

Compiles the real ISHI-KAI macro (`ishikai/megabytebeat_macro.sv`) + XLS `megabytebeat` +
`adc_ramp_8b` + `clk_div` RTL via `ngspice vlnggen`, runs closed-loop ngspice transient
simulations with GF180MCU Schmitt/analog pads, Magic PEX 4-bit & 8-bit ADC + 8-bit DAC ladders,
optional post-PnR SPEF RC, 0.15 Ohm bondwires, and 220 pF cable loads, and evaluates:
  1. Untouched `adc_mode=00` baseline (7 tests)
  2. 8-bit ramp ADC modes (`adc_mode=11` loopback & `adc_mode=01` standalone bytebeat, 4 tests)
  3. 8.000 MHz `XPAD_CLK` + real XLS `ClkDiv250` + `u_icg`/`u_icg_adc` stagger & flush (2 tests)
"""

from __future__ import annotations

from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
import os
from pathlib import Path
import re
import subprocess
import sys

import pytest

pytestmark = pytest.mark.ngspice

ISHIKAI_DIR = Path(__file__).resolve().parent
REPO_ROOT = ISHIKAI_DIR.parent
ADC_DIR = REPO_ROOT / "adc"
DAC_DIR = REPO_ROOT / "dac"
STUFF_DIR = REPO_ROOT / "stuff"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import adc  # noqa: E402
from bytebeat import formulas  # noqa: E402
import dac  # noqa: E402
from ishikai import floorplan as ishikai_floorplan  # noqa: E402
from stuff import analog, chip, cosim, gf180  # noqa: E402
from ttgf import floorplan as tt_floorplan  # noqa: E402
from stuff.wav import (  # noqa: E402
    PARAM_SWEEP_INIT,
    quantize_voltages_8bit,
    read_wav_8bit,
    write_wav,
    write_wav_16bit,
)

TRACKS = 8
COSIM_WAV_DIR = REPO_ROOT / "gen" / "output" / "ishikai_cosim" / "param_sweep"
ADC8_CELL_NAME = adc.CELL_NAME_8B
# Expected Eurorack divider gain: R_load / (R_dac_out + R_prot + R_load) = 100k / (20.70k + 1k + 100k)
EURO_GAIN = 100_000.0 / (20_700.0 + 1_000.0 + 100_000.0)
EURO_FULL_SCALE_V = 4.9803 * EURO_GAIN
EURO_LSB_V = EURO_FULL_SCALE_V / 255.0

# Physical GF180MCU 5.0 V `typical / res_typical` 27 C transfer curve of `aoi21_1` (`V_M = 2.4175 V`)
# summing ramp ADC: V_trip[0] = -0.151 V, LSB = 19.59 mV.
ADC8_V_TRIP0 = -0.151
ADC8_LSB_V = 0.01959

# Module-level bindings preserved for `ishikai/test_ishikai_contracts.py` monkeypatching.
_LINEAR_PPOLYF_MODEL = cosim.LINEAR_PPOLYF_MODEL
_SPEF_DISABLED = cosim.SPEF_DISABLED
_write_folded_sc_spice = cosim.write_folded_sc_spice
_write_linear_ppolyf_spice = cosim.write_linear_ppolyf_spice
_write_linear_io_spice = cosim.write_linear_io_spice
_emit_schematic_r2r_spice = cosim.emit_schematic_r2r_spice
_resolve_ladder_spice = cosim.resolve_ladder_spice
_resolve_or_build_ladder_spice = cosim.resolve_or_build_ladder_spice
_find_spef_in_path = cosim.find_spef_in_path
_run_ngspice_deck = cosim.run_ngspice_deck

_A_IN_MAP: dict[str, str] = {
    "clk": "clk_core",
    "rst_n": "rst_n_core",
    "ena": "ena_core",
    "bpm_in": "bpm_core",
    "adc_mode_0": "adc_mode_0_core",
    "adc_mode_1": "adc_mode_1_core",
    "cmp_0": "cmp_a_0",
    "cmp_1": "cmp_a_1",
    "cmp_2": "cmp_a_2",
    "cmp_3": "cmp_a_3",
    "cmp8_0": "cmp8_a_0",
    "cmp8_1": "cmp8_a_1",
    "cmp8_2": "cmp8_a_2",
    "cmp8_3": "cmp8_a_3",
}


def _make_clk_div_bypass_v(*, div10: bool) -> str:
    """Return behavioral `clk_div` matching XLS `ClkDiv250` ports (`_en_r`, `_tick_en_s`, `_tick_adc_s`).

    - `div10=False` (baseline `adc_mode=00` @ 32 kHz): 1:1 pass-through on both ticks so the
      2.185 ms baseline transient runs with bit-identical `gclk` timing and zero ngspice slowdown.
    - `div10=True` (8-bit ADC modes @ 320 kHz): exact `/10` second stage (`tick_adc = 320 kHz`,
      `tick_en = 32 kHz` rising-edge coincident with `tick_adc`).
    """
    if not div10:
        return """\
module clk_div (
    input  wire clk,
    input  wire reset,
    input  wire _en_r,
    input  wire _en_r_vld,
    output wire _en_r_rdy,
    output wire _tick_en_s,
    output wire _tick_en_s_vld,
    input  wire _tick_en_s_rdy,
    output wire _tick_adc_s,
    output wire _tick_adc_s_vld,
    input  wire _tick_adc_s_rdy
);
    wire _unused = &{clk, reset, _en_r_vld, _tick_en_s_rdy, _tick_adc_s_rdy, 1'b0};
    assign _en_r_rdy       = 1'b1;
    assign _tick_en_s      = _en_r;
    assign _tick_en_s_vld  = 1'b1;
    assign _tick_adc_s     = _en_r;
    assign _tick_adc_s_vld = 1'b1;
endmodule
"""
    return """\
module clk_div (
    input  wire clk,
    input  wire reset,
    input  wire _en_r,
    input  wire _en_r_vld,
    output wire _en_r_rdy,
    output wire _tick_en_s,
    output wire _tick_en_s_vld,
    input  wire _tick_en_s_rdy,
    output wire _tick_adc_s,
    output wire _tick_adc_s_vld,
    input  wire _tick_adc_s_rdy
);
    wire _unused = &{_en_r_vld, _tick_en_s_rdy, _tick_adc_s_rdy, 1'b0};
    reg [3:0] main_cnt = 4'd0;
    always @(posedge clk) begin
        if (reset || !_en_r) begin
            main_cnt <= 4'd0;
        end else if (main_cnt == 4'd9) begin
            main_cnt <= 4'd0;
        end else begin
            main_cnt <= main_cnt + 4'd1;
        end
    end
    assign _en_r_rdy       = 1'b1;
    assign _tick_adc_s     = _en_r;
    assign _tick_adc_s_vld = 1'b1;
    assign _tick_en_s      = _en_r && (main_cnt == 4'd9);
    assign _tick_en_s_vld  = 1'b1;
endmodule
"""


@dataclass
class CosimRun:
    rows: list[list[float]]
    adc_ladder: str
    adc8_ladder: str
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

    def decode_p8(self, row: list[float], base_idx: int = 9) -> list[int]:
        out = []
        for ch in range(4):
            base = base_idx + ch * 8
            val = 0
            for bit in range(8):
                val = (val << 1) | (1 if self.sig(row, base + bit) > 2.5 else 0)
            out.append(val)
        return out

    def rising_edge_times_us(
        self,
        sig_idx: int,
        *,
        min_t_us: float = 0.0,
        max_t_us: float | None = None,
        thresh: float = 2.5,
    ) -> list[float]:
        edges: list[float] = []
        for i in range(1, len(self.rows)):
            t_us = self.rows[i][0] * 1e6
            if t_us <= min_t_us:
                continue
            if max_t_us is not None and t_us > max_t_us:
                break
            if self.sig(self.rows[i - 1], sig_idx) < thresh <= self.sig(self.rows[i], sig_idx):
                edges.append(t_us)
        return edges

    def sample_tick_times_us(self, tick_idx: int = 5, min_t_us: float = 60.0) -> list[float]:
        return self.rising_edge_times_us(tick_idx, min_t_us=min_t_us)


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
        gen_dir / "ishikai/megabytebeat.v",
        gen_dir / "xls/megabytebeat_core.v",
        gen_dir / "xls/megabytebeat_core.sv",
    ):
        if cand.is_file():
            return cand
    raise FileNotFoundError(
        "Missing XLS-generated megabytebeat RTL; set COSIM_CORE_RTL or generate gen/ishikai/megabytebeat.v"
    )


def _resolve_adc8_rtl(gen_dir: Path) -> Path:
    for env_name in ("COSIM_ADC8_RTL", "ISHIKAI_ADC_8B_RTL", "ISHIKAI_ADC8B_RTL"):
        explicit = os.environ.get(env_name, "").strip()
        if explicit:
            path = Path(explicit)
            if not path.is_file():
                raise FileNotFoundError(f"Missing {env_name}: {path}")
            return path
    for cand in (
        gen_dir / "ishikai/adc_ramp_8b.v",
        gen_dir / "xls/adc_ramp_8b.v",
        gen_dir / "xls/adc_ramp_8b.sv",
    ):
        if cand.is_file():
            return cand
    raise FileNotFoundError(
        "Missing XLS-generated adc_ramp_8b RTL; set COSIM_ADC8_RTL or generate gen/ishikai/adc_ramp_8b.v"
    )


def _resolve_clk_div_rtl(gen_dir: Path) -> Path:
    for env_name in ("COSIM_CLK_DIV_RTL", "ISHIKAI_CLK_DIV_RTL"):
        explicit = os.environ.get(env_name, "").strip()
        if explicit:
            path = Path(explicit).expanduser()
            if not path.is_file() and not path.is_absolute():
                repo_cand = REPO_ROOT / path
                if repo_cand.is_file():
                    return repo_cand.resolve()
            if not path.is_file():
                raise FileNotFoundError(f"Missing {env_name}: {path}")
            return path.resolve()
    for cand in (
        gen_dir / "ishikai/clk_div.v",
        gen_dir / "xls/clk_div.v",
    ):
        if cand.is_file():
            return cand
    raise FileNotFoundError(
        "Missing XLS-generated clk_div RTL; set COSIM_CLK_DIV_RTL or generate gen/ishikai/clk_div.v"
    )


def _resolve_cosim_spef(gen_dir: Path) -> Path | None:
    return cosim.resolve_cosim_spef((REPO_ROOT / "ishikai/final/spef", gen_dir / "final/spef"))


def _build_verilator_cosim_so(
    work_dir: Path,
    core_v: Path,
    adc8_v: Path,
    *,
    div10: bool = False,
    clk_div_v: Path | None = None,
) -> tuple[Path, list[tuple[str, int, int]], list[tuple[str, int, int]]]:
    """Assemble `test_cosim_tb.v` + `ishikai/megabytebeat_macro.sv` + XLS RTL into a d_cosim `.so`."""
    macro_sv = (REPO_ROOT / "ishikai/megabytebeat_macro.sv").read_text(encoding="utf-8")

    adc_insts = chip.find_adc_macro_instances(core_v, "u_dut.u_megabytebeat")
    if not adc_insts:
        raise RuntimeError(f"No sc_adc_ramp_1ch_4b instances found in {core_v}")
    adc0_inst = adc_insts[0]

    dac_insts = chip.find_dac_macro_instances(core_v, "u_dut.u_megabytebeat")
    if len(dac_insts) < TRACKS:
        raise RuntimeError(f"Expected >= {TRACKS} sc_r2r_dac_8bit instances, found {dac_insts}")

    m_adc8 = re.search(r"\badc_ramp_8b\s+(\w+)\s*\(", macro_sv)
    adc8_top_inst = f"u_dut.{m_adc8.group(1)}" if m_adc8 else "u_dut.u_adc_ramp_8b"
    adc8_insts = chip.find_adc8_macro_instances(adc8_v, adc8_top_inst)
    if not adc8_insts:
        raise RuntimeError(f"No sc_adc_ramp_1ch_8b instances found in {adc8_v}")
    adc8_0_inst = adc8_insts[0]

    defines = [
        "`define SIM 1",
        f"`define COSIM_ADC0_INST {adc0_inst}",
        f"`define COSIM_ADC8_INST {adc8_top_inst}",
        f"`define COSIM_ADC8_0_INST {adc8_0_inst}",
        *(
            f"`define COSIM_DAC{k}_INST {dac_insts[k].removesuffix('.u_r2r')}"
            for k in range(TRACKS)
        ),
    ]

    clk_div_src = (
        clk_div_v.read_text(encoding="utf-8")
        if clk_div_v is not None
        else _make_clk_div_bypass_v(div10=div10)
    )
    combined_v = "\n\n".join(
        [
            "\n".join(defines),
            (ISHIKAI_DIR / "test_cosim_tb.v").read_text(encoding="utf-8"),
            macro_sv,
            (STUFF_DIR / "input_sync.v").read_text(encoding="utf-8"),
            (STUFF_DIR / "xls_fifo_wrapper.v").read_text(encoding="utf-8"),
            clk_div_src,
            adc8_v.read_text(encoding="utf-8"),
            core_v.read_text(encoding="utf-8"),
            (ADC_DIR / "sc_adc_ramp_1ch_4b.v").read_text(encoding="utf-8"),
            (ADC_DIR / "sc_adc_ramp_1ch_8b.v").read_text(encoding="utf-8"),
            (DAC_DIR / "sc_r2r_dac_8bit.v").read_text(encoding="utf-8"),
            (DAC_DIR / "r2r_ladder_8bit.v").read_text(encoding="utf-8"),
        ]
    )
    return cosim.compile_verilator_cosim_so(work_dir, "test_cosim_tb", combined_v)


def _write_d_cosim_inst(
    out_path: Path,
    so_path: Path,
    in_ports: list[tuple[str, int, int]],
    out_ports: list[tuple[str, int, int]],
) -> None:
    """Emit 5.0 V XSPICE adc_bridge / d_cosim / dac_bridge wiring matching Verilator's headers."""
    cosim.write_d_cosim_inst(
        out_path,
        so_path,
        in_ports,
        out_ports,
        _A_IN_MAP,
        vdd=5.0,
        in_low=1.8,
        in_high=3.2,
    )


def _eval_tracks_py(t_idx: int, a: int, b: int, c: int, d: int) -> list[int]:
    return formulas.eval_tracks_24(t_idx, a, b, c, d)[:TRACKS]


def _eval_tracks_mode01_py(t_idx: int, p0: int, p1: int, p2: int, p3: int) -> list[int]:
    return formulas.eval_tracks_24_adc8b(t_idx, 0b01, (0, 0, 0, 0), (p0, p1, p2, p3))[:TRACKS]


def _prepare_cosim_dir(work_dir: Path, *, div10: bool) -> tuple[str, str, str, str | None]:
    """Build `.so`, `env.spice`, and `d_cosim_inst.spice` in `work_dir`."""
    gen_dir = Path(os.environ.get("COSIM_GEN_DIR", str(REPO_ROOT / "gen")))
    cv_r_src = float(os.environ.get("COSIM_CV_R_SRC", "100.0"))
    prefer_pex = os.environ.get("COSIM_NO_PEX", "").strip().lower() not in ("1", "true", "yes")
    raw_nets = os.environ.get("COSIM_OUT_NETS", "").strip()
    out_nets = (
        [n.strip() for n in raw_nets.split(",") if n.strip()]
        if raw_nets
        else [f"ua[{4 + k}]" for k in range(TRACKS)]
    )
    raw_adc8_nets = os.environ.get("COSIM_ADC8_IN_NETS", "").strip()
    adc8_in_nets = (
        tuple(n.strip() for n in raw_adc8_nets.split(",") if n.strip())
        if raw_adc8_nets
        else ("ua[12]", "ua[13]", "ua[14]", "ua[15]")
    )

    work_dir.mkdir(parents=True, exist_ok=True)
    resolved_rtl = _resolve_core_rtl(gen_dir)
    resolved_adc8_rtl = _resolve_adc8_rtl(gen_dir)
    so_path, in_ports, out_ports = _build_verilator_cosim_so(
        work_dir, core_v=resolved_rtl, adc8_v=resolved_adc8_rtl, div10=div10
    )

    adc_spice = _resolve_or_build_ladder_spice(
        gen_dir / "adc",
        adc.CELL_NAME,
        work_dir=work_dir,
        prefer_pex=prefer_pex,
        bits=adc.BITS,
        l_1r=adc.L_1R,
        l_2r=adc.L_2R,
        w=adc.W_RES,
        sum_res=True,
    )
    dac_spice = _resolve_or_build_ladder_spice(
        gen_dir / "dac",
        dac.CELL_NAME,
        work_dir=work_dir,
        prefer_pex=prefer_pex,
        bits=dac.BITS,
        l_1r=dac.L_1R,
        l_2r=dac.L_2R,
        w=dac.W_RES,
        sum_res=False,
    )
    adc8_spice = _resolve_or_build_ladder_spice(
        (gen_dir / "adc", gen_dir / "adc8"),
        ADC8_CELL_NAME,
        work_dir=work_dir,
        prefer_pex=prefer_pex,
        bits=adc.BITS_8,
        l_1r=adc.L_1R_8B,
        l_2r=adc.L_2R_8B,
        w=adc.W_RES_8B,
        sum_res=True,
    )

    sc_folded = _write_folded_sc_spice(work_dir)
    io_lin = _write_linear_io_spice(work_dir)
    _write_linear_ppolyf_spice(work_dir)

    adc_cir = cosim.prepare_cosim_macro_cir(adc_spice, work_dir / f"{adc.CELL_NAME}_ngspice.cir")
    adc8_cir = cosim.prepare_cosim_macro_cir(adc8_spice, work_dir / f"{ADC8_CELL_NAME}_ngspice.cir")
    dac_cir = cosim.prepare_cosim_macro_cir(dac_spice, work_dir / f"{dac.CELL_NAME}_ngspice.cir")

    found_spef = _resolve_cosim_spef(gen_dir)
    adc_route_rc = None
    adc8_route_rc = None
    dac_route_rc = None
    if found_spef is not None:
        adc_spef_res = adc.check_adc_parasitics(found_spef)
        assert adc_spef_res.ok, "; ".join(adc_spef_res.violations)
        adc_route_rc = adc_spef_res.channels

        adc8_spef_res = adc.check_adc_parasitics(
            found_spef, channels=4, bits=8, in_nets=adc8_in_nets
        )
        assert adc8_spef_res.ok, "; ".join(adc8_spef_res.violations)
        adc8_route_rc = adc8_spef_res.channels

        dac_ch_count = len(out_nets) if out_nets else TRACKS
        dac_spef_res = dac.check_dac_parasitics(
            found_spef, channels=dac_ch_count, out_nets=out_nets
        )
        assert dac_spef_res.ok, "; ".join(dac_spef_res.violations)
        dac_route_rc = dac_spef_res.channels
    elif (
        env_spef := os.environ.get("SPEF_FILE", "").strip()
    ) and env_spef.lower() not in _SPEF_DISABLED:
        raise FileNotFoundError(f"SPEF_FILE requested but not found: {os.environ['SPEF_FILE']}")

    adc_wrappers = work_dir / "adc_ch_wrappers.spice"
    adc_wrappers.write_text(adc.export_cosim_spice(channels=4, route_rc=adc_route_rc))
    adc8_wrappers = work_dir / "adc8_ch_wrappers.spice"
    adc8_wrappers.write_text(adc.export_cosim_spice(channels=4, bits=8, route_rc=adc8_route_rc))
    dac_wrappers = work_dir / "dac_ch_wrappers.spice"
    dac_wrappers.write_text(dac.export_cosim_spice(channels=TRACKS, route_rc=dac_route_rc))

    env_text = analog.ngspice_env(
        corner="typical",
        rcorner="res_typical",
        includes=[
            io_lin,
            adc_cir,
            adc8_cir,
            dac_cir,
            adc_wrappers,
            adc8_wrappers,
            dac_wrappers,
        ],
        extra_libs=["moscap_typical", "diode_typical"],
        sc_spice_override=sc_folded,
    )
    (work_dir / "env.spice").write_text(
        env_text + ".include ppolyf_lin.spice\n" + f".param cv_r_src = {cv_r_src}\n"
    )
    # Single-threaded KLU avoids libgomp spin-wait barriers while independent decks run concurrently.
    num_threads = int(os.environ.get("COSIM_NUM_THREADS", "1"))
    (work_dir / ".spiceinit").write_text(f"set num_threads={num_threads}\n", encoding="utf-8")
    _write_d_cosim_inst(work_dir / "d_cosim_inst.spice", so_path, in_ports, out_ports)
    return (
        adc_spice.name,
        adc8_spice.name,
        dac_spice.name,
        found_spef.name if found_spef is not None else None,
    )


def _prepare_clkdiv_cosim_dir(work_dir: Path) -> Path:
    """Build real-XLS `ClkDiv250` `.so`, `env.spice`, and `d_cosim_inst.spice` in `work_dir`."""
    gen_dir = Path(os.environ.get("COSIM_GEN_DIR", str(REPO_ROOT / "gen")))
    work_dir.mkdir(parents=True, exist_ok=True)
    resolved_rtl = _resolve_core_rtl(gen_dir)
    resolved_adc8_rtl = _resolve_adc8_rtl(gen_dir)
    resolved_clk_div_rtl = _resolve_clk_div_rtl(gen_dir)
    so_path, in_ports, out_ports = _build_verilator_cosim_so(
        work_dir,
        core_v=resolved_rtl,
        adc8_v=resolved_adc8_rtl,
        clk_div_v=resolved_clk_div_rtl,
    )
    sc_folded = _write_folded_sc_spice(work_dir)
    io_lin = _write_linear_io_spice(work_dir)
    env_text = analog.ngspice_env(
        corner="typical",
        rcorner="res_typical",
        includes=[io_lin],
        extra_libs=["moscap_typical", "diode_typical"],
        sc_spice_override=sc_folded,
    )
    (work_dir / "env.spice").write_text(env_text, encoding="utf-8")
    # Single-pad 8 MHz transient has ~50 devices; num_threads=1 avoids OpenMP barrier overhead.
    (work_dir / ".spiceinit").write_text("set num_threads=1\n", encoding="utf-8")
    _write_d_cosim_inst(work_dir / "d_cosim_inst.spice", so_path, in_ports, out_ports)
    return resolved_clk_div_rtl


def _make_adc8_spice_deck(
    *,
    adc_mode: int,
    cv8_volts: tuple[float, float, float, float],
    tran_stop_us: int,
    dat_name: str,
) -> str:
    """Build 320 kHz (`/10` bypass) GF180MCU padring SPICE deck for 8-bit ADC modes."""
    v_m0 = 5.0 if (adc_mode & 1) else 0.0
    v_m1 = 5.0 if (adc_mode & 2) else 0.0
    euro_cols = " ".join(f"v(euro_out_{k})" for k in range(TRACKS))
    p8_cols = " ".join(f"v(a_dbg_p{ch}_{bit})" for ch in range(4) for bit in range(7, -1, -1))
    save_vecs = f"v(vdd_core) v(vss_core) i(VSUP) v(a_dbg_sample_tick) {euro_cols} {p8_cols}"
    dac_pads = "\n".join(
        f"XPAD_DAC{k} pad_dac_{k} vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0"
        for k in range(TRACKS)
    )
    dac_insts = "\n".join(
        f"XDAC{k} vdd_core vss_core "
        + " ".join(f"a_dac_d_{k}_{b}" for b in range(7, -1, -1))
        + f" pad_dac_{k} sc_r2r_dac_8bit_ch{k}"
        for k in range(TRACKS)
    )
    dac_loads = "\n\n".join(
        f"R_EURO_PROT{k} pad_dac_{k} euro_out_{k} 1k\n"
        f"C_CABLE{k} euro_out_{k} 0 220p\n"
        f"R_EURO_LOAD{k} euro_out_{k} 0 100k"
        for k in range(TRACKS)
    )
    return f"""\
* Closed-loop 320 kHz gclk_adc / 32 kHz gclk 4x 8-bit Ramp ADC Co-Simulation (adc_mode={adc_mode:02b})
.temp 27
.option klu method=trap reltol=1e-3 vntol=1e-4 abstol=1e-9

.include env.spice
.include d_cosim_inst.spice

VSUP vdd_pcb 0 5.0
VGND vss_pcb 0 0.0
R_BOND_VDD vdd_pcb vdd_core 0.15
R_BOND_VSS vss_pcb vss_core 0.15
C_ONCHIP_DECAP vdd_core vss_core 100p
V_IO_VDD vdd_io 0 5.0
V_IO_VSS vss_io 0 0.0

* Direct core-level digital stimuli: the 5 non-clock digital gf180mcu_fd_io__in_s pads
* (XPAD_BPM, XPAD_RST, XPAD_ENA, XPAD_MODE0, XPAD_MODE1, including PD=vdd_core pull-downs and
* -5 V..+8 V ESD/Schmitt) are physically verified in baseline ishikai/test_cosim.spice; XPAD_CLK
* at 8.000 MHz is physically verified in ishikai/test_cosim_clkdiv.spice; all 8 ADCs, 8 DACs,
* and 16 asig_5p0 analog pads remain full transistor-level.
* 320.000 kHz input clock (T = 3.125 us); /10 bypass produces exact 32.000 kHz gclk
V_CLK clk_core 0 PULSE(0 5.0 5u 20n 20n 1.5625u 3.125u)
* Active-low reset held 0..20us (standby check @ t=15us), released high at 20.1us
V_RST rst_n_core 0 PWL(0 0.0  20u 0.0  20.1u 5.0)
V_ENA ena_core 0 5.0
V_MODE0 adc_mode_0_core 0 {v_m0:.1f}
V_MODE1 adc_mode_1_core 0 {v_m1:.1f}
V_BPM bpm_core 0 0.0

* 4x 4-bit ADC inputs tied 0 V during 8-bit mode checks (zero crowbar during reset)
V_CV0 cv_0 0 0.0
V_CV1 cv_1 0 0.0
V_CV2 cv_2 0 0.0
V_CV3 cv_3 0 0.0
R_CV0 cv_0 pad_adc_0 {{cv_r_src}}
R_CV1 cv_1 pad_adc_1 {{cv_r_src}}
R_CV2 cv_2 pad_adc_2 {{cv_r_src}}
R_CV3 cv_3 pad_adc_3 {{cv_r_src}}

XPAD_ADC0 pad_adc_0 vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0
XPAD_ADC1 pad_adc_1 vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0
XPAD_ADC2 pad_adc_2 vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0
XPAD_ADC3 pad_adc_3 vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0

XADC0 vdd_core vss_core a_adc_step_3 a_adc_step_2 a_adc_step_1 a_adc_step_0 pad_adc_0 cmp_a_0 sc_adc_ramp_1ch_4b_ch0
XADC1 vdd_core vss_core a_adc_step_3 a_adc_step_2 a_adc_step_1 a_adc_step_0 pad_adc_1 cmp_a_1 sc_adc_ramp_1ch_4b_ch1
XADC2 vdd_core vss_core a_adc_step_3 a_adc_step_2 a_adc_step_1 a_adc_step_0 pad_adc_2 cmp_a_2 sc_adc_ramp_1ch_4b_ch2
XADC3 vdd_core vss_core a_adc_step_3 a_adc_step_2 a_adc_step_1 a_adc_step_0 pad_adc_3 cmp_a_3 sc_adc_ramp_1ch_4b_ch3

* 4x 8-bit ADC inputs held 0 V during reset (0..22us) to avoid aoi21_1 mid-rail crowbar,
* then stepped cleanly to target CVs well before adc_mode_sync enables the 8-bit ramp (~86.25us)
V_CV8_0 cv8_0 0 PWL(0 0.0  22u 0.0  23u {cv8_volts[0]:.4f})
V_CV8_1 cv8_1 0 PWL(0 0.0  22u 0.0  23u {cv8_volts[1]:.4f})
V_CV8_2 cv8_2 0 PWL(0 0.0  22u 0.0  23u {cv8_volts[2]:.4f})
V_CV8_3 cv8_3 0 PWL(0 0.0  22u 0.0  23u {cv8_volts[3]:.4f})
R_CV8_0 cv8_0 pad_adc8_0 {{cv_r_src}}
R_CV8_1 cv8_1 pad_adc8_1 {{cv_r_src}}
R_CV8_2 cv8_2 pad_adc8_2 {{cv_r_src}}
R_CV8_3 cv8_3 pad_adc8_3 {{cv_r_src}}

XPAD_ADC8_0 pad_adc8_0 vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0
XPAD_ADC8_1 pad_adc8_1 vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0
XPAD_ADC8_2 pad_adc8_2 vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0
XPAD_ADC8_3 pad_adc8_3 vdd_io vss_io vdd_core vss_core gf180mcu_fd_io__asig_5p0

XADC8_0 vdd_core vss_core a_adc8_step_7 a_adc8_step_6 a_adc8_step_5 a_adc8_step_4 a_adc8_step_3 a_adc8_step_2 a_adc8_step_1 a_adc8_step_0 pad_adc8_0 cmp8_a_0 sc_adc_ramp_1ch_8b_ch0
XADC8_1 vdd_core vss_core a_adc8_step_7 a_adc8_step_6 a_adc8_step_5 a_adc8_step_4 a_adc8_step_3 a_adc8_step_2 a_adc8_step_1 a_adc8_step_0 pad_adc8_1 cmp8_a_1 sc_adc_ramp_1ch_8b_ch1
XADC8_2 vdd_core vss_core a_adc8_step_7 a_adc8_step_6 a_adc8_step_5 a_adc8_step_4 a_adc8_step_3 a_adc8_step_2 a_adc8_step_1 a_adc8_step_0 pad_adc8_2 cmp8_a_2 sc_adc_ramp_1ch_8b_ch2
XADC8_3 vdd_core vss_core a_adc8_step_7 a_adc8_step_6 a_adc8_step_5 a_adc8_step_4 a_adc8_step_3 a_adc8_step_2 a_adc8_step_1 a_adc8_step_0 pad_adc8_3 cmp8_a_3 sc_adc_ramp_1ch_8b_ch3

* 8x East DACs + Doepfer A-100 Eurorack cable loads
{dac_pads}

{dac_insts}

{dac_loads}

.save {save_vecs}

.control
tran 1u {tran_stop_us}u
wrdata {dat_name} {save_vecs}
quit
.endc
.end
"""


_LOOPBACK_CV8_V = (0.50, 1.60, 2.80, 4.10)
# p8 ~= [218.02, 19.96, 19.96, 137.88] -> [0xDA, 0x14, 0x14, 0x8A] (top-5-bit u5 = [27, 2, 2, 17]):
# - p0 (218.02) and p3 (137.88) centered at 4k+2 with b5==c5==2 (p1,p2 centered at 8k+4 in [16..23]):
#   +/-1.5 LSB continuous margin for all 8 Side A tracks strictly non-zero on sample_t in {7, 8}
#   (min peak [7, 8, 255, 16, 1, 7, 1, 184]) while exercising u5 >= 16 on a5=27 and d5=17.
_SYNTH8_CV8_V = (4.12, 0.24, 0.24, 2.55)
_HEAVY_COSIM_FIXTURES = frozenset({"cosim_run", "cosim_run_loopback", "cosim_run_8b_synth"})


def _stage_deck_subdir(src_dir: Path, dst_dir: Path) -> Path:
    """Create an isolated per-deck cwd symlinking compiled `.so` and SPICE files from `src_dir`."""
    dst_dir.mkdir(parents=True, exist_ok=True)
    for item in src_dir.iterdir():
        if item.is_file():
            target = dst_dir / item.name
            if not target.exists():
                target.symlink_to(item)
    return dst_dir


@pytest.fixture(scope="module")
def _heavy_cosim_futures(
    request: pytest.FixtureRequest,
    tmp_path_factory: pytest.TempPathFactory,
):
    """Pre-launch ONLY the selected heavy multi-ms co-sim decks concurrently at `num_threads=1`."""
    needed: set[str] = {
        fname
        for item in request.session.items
        if getattr(item, "module", None) is request.module
        for fname in getattr(item, "fixturenames", ())
        if fname in _HEAVY_COSIM_FIXTURES
    }
    if not needed:
        yield {}
        return

    max_workers = max(1, min(len(needed), 3, os.cpu_count() or 1))
    futures: dict[str, Future[CosimRun]] = {}

    # Allocate all pytest temp dirs on the main thread (`TempPathFactory.getbasetemp()` is not thread-safe).
    cosim_dir = tmp_path_factory.mktemp("cosim") if "cosim_run" in needed else None
    div10_dir = (
        tmp_path_factory.mktemp("cosim_div10")
        if needed & {"cosim_run_loopback", "cosim_run_8b_synth"}
        else None
    )
    loop_dst = tmp_path_factory.mktemp("cosim_loopback") if "cosim_run_loopback" in needed else None
    synth_dst = (
        tmp_path_factory.mktemp("cosim_8b_synth") if "cosim_run_8b_synth" in needed else None
    )

    def _run_baseline(work_dir: Path) -> CosimRun:
        adc_name, adc8_name, dac_name, spef_name = _prepare_cosim_dir(work_dir, div10=False)
        rows = _run_ngspice_deck(work_dir, ISHIKAI_DIR / "test_cosim.spice", "test_cosim.dat")
        return CosimRun(
            rows=rows,
            adc_ladder=adc_name,
            adc8_ladder=adc8_name,
            dac_ladder=dac_name,
            spef_file=spef_name,
        )

    def _run_div10_deck(
        work_dir: Path,
        deck_path: Path,
        dat_name: str,
        adc_name: str,
        adc8_name: str,
        dac_name: str,
        spef_name: str | None,
    ) -> CosimRun:
        rows = _run_ngspice_deck(work_dir, deck_path, dat_name)
        return CosimRun(
            rows=rows,
            adc_ladder=adc_name,
            adc8_ladder=adc8_name,
            dac_ladder=dac_name,
            spef_file=spef_name,
        )

    with ThreadPoolExecutor(max_workers=max_workers) as pool:
        if cosim_dir is not None:
            futures["cosim_run"] = pool.submit(_run_baseline, cosim_dir)

        if div10_dir is not None:
            adc_name, adc8_name, dac_name, spef_name = _prepare_cosim_dir(div10_dir, div10=True)
            if loop_dst is not None:
                loop_dir = _stage_deck_subdir(div10_dir, loop_dst)
                loop_deck = loop_dir / "test_cosim_loopback.spice"
                loop_deck.write_text(
                    _make_adc8_spice_deck(
                        adc_mode=0b11,
                        cv8_volts=_LOOPBACK_CV8_V,
                        tran_stop_us=1120,
                        dat_name="test_cosim_loopback.dat",
                    ),
                    encoding="utf-8",
                )
                futures["cosim_run_loopback"] = pool.submit(
                    _run_div10_deck,
                    loop_dir,
                    loop_deck,
                    "test_cosim_loopback.dat",
                    adc_name,
                    adc8_name,
                    dac_name,
                    spef_name,
                )
            if synth_dst is not None:
                synth_dir = _stage_deck_subdir(div10_dir, synth_dst)
                synth_deck = synth_dir / "test_cosim_8b_synth.spice"
                synth_deck.write_text(
                    _make_adc8_spice_deck(
                        adc_mode=0b01,
                        cv8_volts=_SYNTH8_CV8_V,
                        tran_stop_us=1350,
                        dat_name="test_cosim_8b_synth.dat",
                    ),
                    encoding="utf-8",
                )
                futures["cosim_run_8b_synth"] = pool.submit(
                    _run_div10_deck,
                    synth_dir,
                    synth_deck,
                    "test_cosim_8b_synth.dat",
                    adc_name,
                    adc8_name,
                    dac_name,
                    spef_name,
                )
        yield futures


@pytest.fixture(scope="module")
def cosim_run(_heavy_cosim_futures: dict[str, Future[CosimRun]]) -> CosimRun:
    """Memoized 2.185 ms `adc_mode=00` baseline ngspice d_cosim simulation."""
    return _heavy_cosim_futures["cosim_run"].result()


@pytest.fixture(scope="module")
def cosim_run_loopback(_heavy_cosim_futures: dict[str, Future[CosimRun]]) -> CosimRun:
    """Memoized 1.12 ms `adc_mode=11` (320 kHz `/10`) 8-bit ADC -> 8-bit DAC loopback co-sim."""
    return _heavy_cosim_futures["cosim_run_loopback"].result()


@pytest.fixture(scope="module")
def cosim_run_8b_synth(_heavy_cosim_futures: dict[str, Future[CosimRun]]) -> CosimRun:
    """Memoized 1.35 ms `adc_mode=01` (320 kHz `/10`) 4x 8-bit standalone bytebeat co-sim."""
    return _heavy_cosim_futures["cosim_run_8b_synth"].result()


@pytest.fixture(scope="module")
def _clkdiv_env(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, Path]:
    """Build real-XLS `ClkDiv250` `d_cosim` shared library & SPICE env ONCE for 8 MHz fixtures."""
    work_dir = tmp_path_factory.mktemp("cosim_clkdiv")
    clk_div_rtl = _prepare_clkdiv_cosim_dir(work_dir)
    return work_dir, clk_div_rtl


@pytest.fixture(scope="module")
def cosim_run_xpad_clk(_clkdiv_env: tuple[Path, Path]) -> CosimRun:
    """Memoized 1.0 us 8.000 MHz `R_CLK_PROT` + transistor-level `XPAD_CLK` + real `ClkDiv250` co-sim."""
    work_dir, clk_div_rtl = _clkdiv_env
    rows = _run_ngspice_deck(
        work_dir, ISHIKAI_DIR / "test_cosim_xpad_clk.spice", "test_cosim_xpad_clk.dat"
    )
    return CosimRun(
        rows=rows,
        adc_ladder=clk_div_rtl.name,
        adc8_ladder="",
        dac_ladder="",
        spef_file=None,
    )


@pytest.fixture(scope="module")
def cosim_run_clkdiv(_clkdiv_env: tuple[Path, Path]) -> CosimRun:
    """Memoized 69 us 8.000 MHz real XLS `ClkDiv250` + `u_icg`/`u_icg_adc` transient co-sim."""
    work_dir, clk_div_rtl = _clkdiv_env
    rows = _run_ngspice_deck(
        work_dir, ISHIKAI_DIR / "test_cosim_clkdiv.spice", "test_cosim_clkdiv.dat"
    )
    return CosimRun(
        rows=rows,
        adc_ladder=clk_div_rtl.name,
        adc8_ladder="",
        dac_ladder="",
        spef_file=None,
    )


# =============================================================================
# Untouched Baseline `adc_mode=00` Tests (All 8 ADCs + 8 DACs Physically Wired)
# =============================================================================


def test_reset_standby_power_gating(cosim_run: CosimRun):
    """Verify reset clamps all 8 DAC outputs to ~0 V with < 5 uA total core standby current."""
    r_rst = cosim_run.row_at(45.0)
    reset_v = max(abs(cosim_run.sig(r_rst, 22 + k)) for k in range(TRACKS))
    reset_idd_ua = abs(cosim_run.sig(r_rst, 22 + TRACKS)) * 1e6
    assert reset_v < 0.005, f"Reset standby DAC voltage {reset_v:.4f} V >= 5 mV"
    assert reset_idd_ua < 5.0, f"Reset standby supply current {reset_idd_ua:.2f} uA >= 5 uA"


def test_closed_loop_adc_sweep_alignment(cosim_run: CosimRun):
    """Verify Sweep 1 & Sweep 2 settle identically to [5, 1, 2, 0] with 0 LSB skew."""
    sw1 = cosim_run.decode_abcd(cosim_run.row_at(652.5))
    sw2 = cosim_run.decode_abcd(cosim_run.row_at(1157.5))
    assert sw1 == sw2 == [5, 1, 2, 0], f"Sweep1={sw1}, Sweep2={sw2} (expected [5, 1, 2, 0])"


def test_dynamic_cv_step_and_zero_crosstalk(cosim_run: CosimRun):
    """Verify Ch0 stays pinned at 5 (zero crosstalk) while Ch1..3 slam to [9..10, 4, 15]."""
    sw1 = cosim_run.decode_abcd(cosim_run.row_at(652.5))
    sw3 = cosim_run.decode_abcd(cosim_run.row_at(2157.5))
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
        if t_measure > 2162.5:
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


def test_cv_step_wav_export_and_parity(cosim_run: CosimRun):
    """Export the 2.185 ms CV-step `d_cosim` capture as 8-bit & 16-bit WAVs and compare against `eval_tracks_24`."""
    tick_times_us = cosim_run.sample_tick_times_us()
    assert len(tick_times_us) >= 14, f"Expected >=14 sample_tick pulses, got {len(tick_times_us)}"

    observed_params: list[tuple[int, int, int, int]] = []
    golden_tracks = [bytearray() for _ in range(TRACKS)]
    static_tracks = [bytearray() for _ in range(TRACKS)]
    cosim_voltages: list[list[float]] = [[] for _ in range(TRACKS)]
    max_err_lsb = 0.0
    worst_info = ""

    for sample_t, t_tick in enumerate(tick_times_us):
        t_measure = t_tick + 85.0
        if t_measure > 2172.5:
            break
        r_m = cosim_run.row_at(t_measure)
        a, b, c, d = cosim_run.decode_abcd(cosim_run.row_at(t_tick + 5.0))
        observed_params.append((a, b, c, d))
        exp_codes = _eval_tracks_py(sample_t, a, b, c, d)
        static_codes = _eval_tracks_py(sample_t, *PARAM_SWEEP_INIT)
        for k in range(TRACKS):
            v_meas = cosim_run.sig(r_m, 22 + k)
            v_exp = (exp_codes[k] / 255.0) * EURO_FULL_SCALE_V
            err_lsb = abs(v_meas - v_exp) / EURO_LSB_V
            if err_lsb > max_err_lsb:
                max_err_lsb = err_lsb
                worst_info = (
                    f"sample_t={sample_t} t_tick={t_tick:.1f}us k={k} "
                    f"abcd=({a},{b},{c},{d}) exp={exp_codes[k]} "
                    f"v_meas={v_meas:.4f}V v_exp={v_exp:.4f}V"
                )
            golden_tracks[k].append(exp_codes[k])
            static_tracks[k].append(static_codes[k])
            cosim_voltages[k].append(v_meas)

    num_samples = len(observed_params)
    assert num_samples >= 14, (
        f"Expected >=14 settled WAV frames in 2.185 ms capture, got {num_samples}"
    )
    assert observed_params[0] == PARAM_SWEEP_INIT, (
        f"Expected initial reset params {PARAM_SWEEP_INIT}, got {observed_params[0]}"
    )
    assert (5, 1, 2, 0) in observed_params, (
        f"Expected Sweep 1/2 params (5, 1, 2, 0) in observed schedule: {observed_params}"
    )
    assert any(p[0] == 5 and p[1] in (9, 10) and p[2] == 4 for p in observed_params), (
        f"Expected post-CV-step params (5, 9..10, 4, *) in observed schedule: {observed_params}"
    )
    assert len(set(observed_params)) >= 3, (
        f"Expected >=3 distinct CV regimes in WAV export, got {observed_params}"
    )
    assert max_err_lsb < 1.0, (
        f"Continuous d_cosim WAV error {max_err_lsb:.3f} LSB >= 1.0 LSB ({worst_info})"
    )

    diverged_from_static = 0
    for k in range(TRACKS):
        stem = f"{k:02d}_{formulas.TRACK_NAMES_24[k]}"
        golden_wav = COSIM_WAV_DIR / f"{stem}_golden.wav"
        cosim_wav = COSIM_WAV_DIR / f"{stem}_cosim.wav"
        cosim_wav16 = COSIM_WAV_DIR / f"{stem}_cosim_16bit.wav"

        write_wav(golden_wav, bytes(golden_tracks[k]))
        write_wav(cosim_wav, quantize_voltages_8bit(cosim_voltages[k], EURO_LSB_V))
        write_wav_16bit(cosim_wav16, cosim_voltages[k], vdd=EURO_FULL_SCALE_V)

        got_pcm = read_wav_8bit(cosim_wav)
        exp_pcm = read_wav_8bit(golden_wav)
        assert len(got_pcm) == len(exp_pcm) == num_samples
        max_code_err = max(abs(g - e) for g, e in zip(got_pcm, exp_pcm, strict=True))
        assert max_code_err <= 1, (
            f"[d_cosim] {cosim_wav.name} vs {golden_wav.name}: "
            f"max_code_err={max_code_err} LSB > 1 LSB (got={list(got_pcm)}, exp={list(exp_pcm)})"
        )
        assert cosim_wav16.is_file() and cosim_wav16.stat().st_size > 44
        if got_pcm != bytes(static_tracks[k]):
            diverged_from_static += 1

    assert diverged_from_static >= 6, (
        f"Expected >=6/8 Side A tracks to diverge from static INIT_PARAMS across CV steps, "
        f"got {diverged_from_static}"
    )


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


# =============================================================================
# 4x 8-Bit Ramp ADC Closed-Loop SPICE Tests (`320 kHz` /10)
# =============================================================================


def test_adc8b_standby_power_gating(cosim_run_loopback: CosimRun):
    """Verify reset clamps all 8 ADCs + 8 DACs with < 5 uA total core standby current."""
    r_rst = cosim_run_loopback.row_at(15.0)
    reset_v = max(abs(cosim_run_loopback.sig(r_rst, 4 + k)) for k in range(TRACKS))
    reset_idd_ua = abs(cosim_run_loopback.sig(r_rst, 2)) * 1e6
    assert reset_v < 0.005, f"8b loopback reset DAC voltage {reset_v:.4f} V >= 5 mV"
    assert reset_idd_ua < 5.0, f"8b loopback reset standby current {reset_idd_ua:.2f} uA >= 5 uA"


def test_adc8b_analog_loopback(cosim_run_loopback: CosimRun):
    """Verify closed-loop `adc_mode=11` mirrored loopback `ua[12..15] -> ua[4..11]` (±2 LSB ADC, <1 LSB DAC)."""
    r_end = cosim_run_loopback.row_at(1100.0)
    got_p8 = cosim_run_loopback.decode_p8(r_end, base_idx=4 + TRACKS)
    for ch, vin in enumerate(_LOOPBACK_CV8_V):
        exp_code = max(0, min(255, round((vin - ADC8_V_TRIP0) / ADC8_LSB_V)))
        assert abs(got_p8[ch] - exp_code) <= 2, (
            f"8b ADC ch{ch} (V_in={vin:.2f}V): got code {got_p8[ch]}, "
            f"expected {exp_code} ±2 LSB (physical V_M=2.4175V model)"
        )
    for ch in range(TRACKS):
        code = got_p8[ch % 4]
        v_meas = cosim_run_loopback.sig(r_end, 4 + ch)
        v_exp = (code / 255.0) * 4.9803 * EURO_GAIN
        err_lsb = abs(v_meas - v_exp) / EURO_LSB_V
        assert err_lsb < 1.0, (
            f"8b loopback DAC ch{ch} (code={code}): v_meas={v_meas:.4f}V, "
            f"v_exp={v_exp:.4f}V, err={err_lsb:.3f} LSB >= 1.0 LSB"
        )


def test_adc8b_shared_supply_rail_bounce(cosim_run_loopback: CosimRun):
    """Verify shared 0.15 Ohm bondwire VDD/VSS peak droop < 50 mV with 8 ADCs + 8 DACs active."""
    droops_mv = [
        abs(5.0 - (cosim_run_loopback.sig(r, 0) - cosim_run_loopback.sig(r, 1))) * 1e3
        for r in cosim_run_loopback.rows
        if r[0] * 1e6 > 10.0
    ]
    assert max(droops_mv) < 50.0, f"8b active VDD/VSS droop {max(droops_mv):.2f} mV >= 50 mV"


def test_adc8b_standalone_bytebeat_waveform(cosim_run_8b_synth: CosimRun):
    """Verify closed-loop `adc_mode=01` 8-track Side A bytebeat matches golden formulas (< 1 LSB)."""
    tick_times_us = cosim_run_8b_synth.sample_tick_times_us(tick_idx=3, min_t_us=25.0)
    assert len(tick_times_us) >= 9, f"Expected >= 9 sample_tick pulses, got {len(tick_times_us)}"

    checked_frames = 0
    max_err_lsb = 0.0
    worst_info = ""
    track_nonzero = [False] * TRACKS
    for sample_t, t_tick in enumerate(tick_times_us):
        if t_tick < 910.0:
            continue
        t_measure = t_tick + 85.0
        if t_measure > 1340.0:
            break
        r_m = cosim_run_8b_synth.row_at(t_measure)
        got_p8 = cosim_run_8b_synth.decode_p8(
            cosim_run_8b_synth.row_at(t_tick + 5.0), base_idx=4 + TRACKS
        )
        for ch, vin in enumerate(_SYNTH8_CV8_V):
            exp_code = max(0, min(255, round((vin - ADC8_V_TRIP0) / ADC8_LSB_V)))
            assert abs(got_p8[ch] - exp_code) <= 2, (
                f"Mode 01 8b ADC ch{ch} (sample_t={sample_t}, V_in={vin:.2f}V): "
                f"got code {got_p8[ch]}, expected {exp_code} ±2 LSB (physical V_M=2.4175V model)"
            )
        p0, p1, p2, p3 = got_p8
        assert p2 >= 16, (
            f"Expected p2 >= 16 to exercise c5=2 and non-zero ATuneToShare mask, got p2={p2}"
        )
        exp_codes = _eval_tracks_mode01_py(sample_t, p0, p1, p2, p3)
        for k in range(TRACKS):
            if exp_codes[k] > 0:
                track_nonzero[k] = True
            v_meas = cosim_run_8b_synth.sig(r_m, 4 + k)
            v_exp = (exp_codes[k] / 255.0) * 4.9803 * EURO_GAIN
            err_lsb = abs(v_meas - v_exp) / EURO_LSB_V
            if err_lsb > max_err_lsb:
                max_err_lsb = err_lsb
                worst_info = (
                    f"sample_t={sample_t} t_tick={t_tick:.1f}us k={k} "
                    f"p8=({p0},{p1},{p2},{p3}) exp={exp_codes[k]} "
                    f"v_meas={v_meas:.4f}V v_exp={v_exp:.4f}V"
                )
        checked_frames += 1

    assert checked_frames >= 2, f"Expected >= 2 post-latch 8b synth frames, got {checked_frames}"
    assert all(track_nonzero), (
        f"Mode 01 track(s) stayed 0 across all {checked_frames} checked frames: "
        f"track_nonzero={track_nonzero}"
    )
    assert max_err_lsb < 1.0, (
        f"Mode 01 analog DAC error {max_err_lsb:.3f} LSB >= 1.0 LSB ({worst_info})"
    )


# =============================================================================
# 8.000 MHz `XPAD_CLK` + Real XLS `ClkDiv250` + `u_icg`/`u_icg_adc` Co-Sim Tests
# =============================================================================


def test_clkdiv250_xpad_clk_8mhz_pad_integrity(cosim_run_xpad_clk: CosimRun):
    """Verify `R_CLK_PROT` + transistor-level `XPAD_CLK` (`gf180mcu_fd_io__in_s`) at 8.000 MHz."""
    # Columns: 0=jack_clk, 1=pad_clk, 2=clk_core, 3=gclk, 4=gclk_adc, 5=vdd_core, 6=vss_core
    jack_edges = cosim_run_xpad_clk.rising_edge_times_us(0, min_t_us=0.05, max_t_us=0.98)
    core_edges = cosim_run_xpad_clk.rising_edge_times_us(2, min_t_us=0.05, max_t_us=0.98)
    assert len(jack_edges) >= 7, f"Expected >= 7 8 MHz jack edges in 1.0 us, got {len(jack_edges)}"
    assert len(core_edges) == len(jack_edges), (
        f"XPAD_CLK dropped or chattered edges: jack={len(jack_edges)}, core={len(core_edges)}"
    )
    periods = [core_edges[i + 1] - core_edges[i] for i in range(len(core_edges) - 1)]
    assert all(abs(p - 0.125) < 0.015 for p in periods), (
        f"XPAD_CLK 8 MHz period jitter out of bounds: min={min(periods):.4f}us, max={max(periods):.4f}us"
    )
    delays_ns = [(c - j) * 1e3 for j, c in zip(jack_edges, core_edges)]
    assert all(0.0 < d < 20.0 for d in delays_ns), (
        f"XPAD_CLK propagation delay out of bounds: {delays_ns} ns"
    )
    core_vals = [cosim_run_xpad_clk.sig(r, 2) for r in cosim_run_xpad_clk.rows if r[0] * 1e6 > 0.1]
    assert min(core_vals) < 0.05 and max(core_vals) > 4.95, (
        f"XPAD_CLK clk_core failed rail-to-rail swing: [{min(core_vals):.3f} V, {max(core_vals):.3f} V]"
    )

    # During reset (0..0.5us), ICG passes 8 MHz edges for synchronous FF reset; 2-FF `rst_n_s0/s1`
    # sync-deassert adds exactly 2 clk cycles (~0.570 & ~0.695 us) of flush before gating both ICGs
    # strictly OFF in (0.75, 1.00] us (until count reaches 24 / 237).
    rst_gclk = cosim_run_xpad_clk.rising_edge_times_us(3, min_t_us=0.05, max_t_us=0.50)
    rst_gclk_adc = cosim_run_xpad_clk.rising_edge_times_us(4, min_t_us=0.05, max_t_us=0.50)
    assert len(rst_gclk) >= 3 and len(rst_gclk_adc) >= 3, (
        f"Expected >= 3 reset flush clocks on gclk/gclk_adc, got {len(rst_gclk)}/{len(rst_gclk_adc)}"
    )
    sync_gclk = cosim_run_xpad_clk.rising_edge_times_us(3, min_t_us=0.50, max_t_us=0.75)
    sync_gclk_adc = cosim_run_xpad_clk.rising_edge_times_us(4, min_t_us=0.50, max_t_us=0.75)
    assert len(sync_gclk) == 2 and len(sync_gclk_adc) == 2, (
        f"Expected 2 sync-deassert flush pulses in (0.50, 0.75] us, got {sync_gclk}/{sync_gclk_adc}"
    )
    post_gclk = cosim_run_xpad_clk.rising_edge_times_us(3, min_t_us=0.75, max_t_us=1.00)
    post_gclk_adc = cosim_run_xpad_clk.rising_edge_times_us(4, min_t_us=0.75, max_t_us=1.00)
    assert post_gclk == [] and post_gclk_adc == [], (
        f"Expected ICGs gated off after 2-FF reset release, got {post_gclk}/{post_gclk_adc}"
    )


def test_clkdiv250_8mhz_cadence_and_stagger(cosim_run_clkdiv: CosimRun):
    """Verify real XLS `ClkDiv250` + `u_icg`/`u_icg_adc` produces exact /25 & /250 staggered clocks."""
    # Columns: 0=clk_core, 1=rst_n_core, 2=ena_core, 3=gclk, 4=gclk_adc, 5=vdd_core, 6=vss_core
    clk_edges = cosim_run_clkdiv.rising_edge_times_us(0, min_t_us=1.0, max_t_us=63.48)
    assert len(clk_edges) >= 490, f"Expected >= 490 8 MHz clk_core edges, got {len(clk_edges)}"

    gclk_edges = cosim_run_clkdiv.rising_edge_times_us(3, min_t_us=1.0, max_t_us=63.48)
    gclk_adc_edges = cosim_run_clkdiv.rising_edge_times_us(4, min_t_us=1.0, max_t_us=63.48)

    assert len(gclk_edges) == 2, (
        f"Expected 2 active /250 gclk pulses in [1.0, 63.48] us, got {gclk_edges}"
    )
    gclk_period_us = gclk_edges[1] - gclk_edges[0]
    assert abs(gclk_period_us - 31.25) < 0.10, (
        f"Real ClkDiv250 gclk period {gclk_period_us:.4f} us != 31.25 us (32.000 kHz)"
    )

    assert len(gclk_adc_edges) == 20, (
        f"Expected 20 active /25 gclk_adc pulses in [1.0, 63.48] us, got {len(gclk_adc_edges)}"
    )
    adc_periods = [
        gclk_adc_edges[i + 1] - gclk_adc_edges[i] for i in range(len(gclk_adc_edges) - 1)
    ]
    assert all(abs(p - 3.125) < 0.10 for p in adc_periods), (
        f"Real ClkDiv250 gclk_adc period out of bounds: "
        f"min={min(adc_periods):.4f}us, max={max(adc_periods):.4f}us"
    )

    # Half-phase stagger: every active gclk pulse fires 13 master cycles (1.625 us) after
    # preceding gclk_adc and 12 master cycles (1.500 us) before next gclk_adc (zero overlap).
    for t_core in gclk_edges:
        prev_adc = max(t for t in gclk_adc_edges if t < t_core)
        next_adc = min(t for t in gclk_adc_edges if t > t_core)
        assert abs((t_core - prev_adc) - 1.625) < 0.10, (
            f"Expected 1.625 us stagger after gclk_adc, got {t_core - prev_adc:.4f} us"
        )
        assert abs((next_adc - t_core) - 1.500) < 0.10, (
            f"Expected 1.500 us stagger before next gclk_adc, got {next_adc - t_core:.4f} us"
        )


def test_clkdiv250_ena_disable_flush_and_quiet(cosim_run_clkdiv: CosimRun):
    """Verify `ena 1 -> 0` emits 1 flush pulse on both ICGs then stays quiet."""
    # `V_ENA` drops at 63.50..63.55 us -> 2-FF ena_s0/s1 + 1 flush pulse in (63.5, 64.1] us,
    # then 0 edges through 69.0 us.
    flush_gclk = cosim_run_clkdiv.rising_edge_times_us(3, min_t_us=63.5, max_t_us=64.1)
    flush_gclk_adc = cosim_run_clkdiv.rising_edge_times_us(4, min_t_us=63.5, max_t_us=64.1)
    assert len(flush_gclk) == 1, f"Expected 1 flush gclk pulse on ena 1->0, got {flush_gclk}"
    assert len(flush_gclk_adc) == 1, (
        f"Expected 1 flush gclk_adc pulse on ena 1->0, got {flush_gclk_adc}"
    )

    quiet_gclk = cosim_run_clkdiv.rising_edge_times_us(3, min_t_us=64.1, max_t_us=69.0)
    quiet_gclk_adc = cosim_run_clkdiv.rising_edge_times_us(4, min_t_us=64.1, max_t_us=69.0)
    assert quiet_gclk == [], f"Expected zero gclk pulses while ena=0, got {quiet_gclk}"
    assert quiet_gclk_adc == [], f"Expected zero gclk_adc pulses while ena=0, got {quiet_gclk_adc}"


# =============================================================================
# Calibrated Dynamic Simultaneous-Switching Droop & Decap Adequacy (Issue #53)
# =============================================================================


def _scale_folded_subckt(folded_text: str, short_name: str, scale: int, new_name: str) -> str:
    """Clone a folded GF180MCU stdcell subcircuit with every FET multiplicity multiplied by `scale`."""
    full_name = f"{gf180.SC_LIB}__{short_name}"
    m = re.search(
        rf"(^\.subckt\s+{re.escape(full_name)}\b.*?^\.ends[^\n]*)",
        folded_text,
        flags=re.M | re.S | re.I,
    )
    if m is None:
        raise RuntimeError(f"Missing folded stdcell `{full_name}`")
    lines = m.group(1).splitlines()
    out = [lines[0].replace(full_name, new_name, 1)]
    for ln in lines[1:-1]:
        if re.search(r"\bm=(\d+)", ln):
            ln = re.sub(r"\bm=(\d+)", lambda mm: f"m={int(mm.group(1)) * scale}", ln)
        elif ln.strip().upper().startswith("X"):
            ln = f"{ln} m={scale}"
        out.append(ln)
    out.append(f".ends {new_name}")
    return "\n".join(out)


def _resolve_ishikai_decap_pf() -> tuple[float, Path | None]:
    """Read actual post-PnR `fillcap_*` decap from `megabytebeat_macro.pnl.v` if available."""
    for cand in (
        REPO_ROOT / "ishikai/final/pnl/megabytebeat_macro.pnl.v",
        REPO_ROOT / "ishikai/bundle/final/pnl/megabytebeat_macro.pnl.v",
    ):
        if cand.is_file():
            _, decap_pf = chip.parse_netlist_fillcap_decap_pf(cand)
            return decap_pf, cand
    return ishikai_floorplan.calibrated_pdn_profile()["default_decap_pf"], None


@dataclass(frozen=True)
class DynamicDroopSummary:
    """Measured worst-case FF/-40C simultaneous switching currents, droop, and settling."""

    ishikai_decap_pf: float
    ishikai_decap_source: Path | None
    tt_decap_pf: float
    meas: dict[str, float]


def _parse_ngspice_meas(stdout: str) -> dict[str, float]:
    """Parse `name = value` lines emitted by ngspice `meas tran` statements."""
    parsed: dict[str, float] = {}
    for line in stdout.splitlines():
        m = re.match(
            r"^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", line
        )
        if m:
            parsed[m.group(1)] = float(m.group(2))
    return parsed


@pytest.fixture(scope="module")
def dynamic_droop_run(tmp_path_factory: pytest.TempPathFactory) -> DynamicDroopSummary:
    """Run calibrated FF/-40C simultaneous switching droop transient for ISHI-KAI and TTGF26c."""
    work_dir = tmp_path_factory.mktemp("dynamic_droop")
    ish_prof = ishikai_floorplan.calibrated_pdn_profile()
    tt_prof = tt_floorplan.calibrated_pdn_profile()
    ish_decap_pf, ish_src = _resolve_ishikai_decap_pf()
    tt_decap_pf = tt_prof["default_decap_pf"]

    sc_folded = _write_folded_sc_spice(work_dir)
    folded_txt = sc_folded.read_text(encoding="utf-8")
    n_ish_buf = int(ish_prof["n_clkbuf20_gclk"])
    n_ish_inv = int(ish_prof["n_clkinv12_gclk"])
    n_ish_adc8 = int(ish_prof["n_clkbuf20_adc8"])
    n_tt_buf = int(tt_prof["n_clkbuf20_gclk"])
    n_tt_inv = int(tt_prof["n_clkinv12_gclk"])

    scaled_blocks = [
        _scale_folded_subckt(folded_txt, "clkbuf_20", n_ish_buf, f"clkbuf_20_x{n_ish_buf}"),
        _scale_folded_subckt(folded_txt, "clkbuf_20", n_ish_adc8, f"clkbuf_20_x{n_ish_adc8}"),
        _scale_folded_subckt(folded_txt, "clkbuf_20", n_tt_buf, f"clkbuf_20_x{n_tt_buf}"),
        _scale_folded_subckt(folded_txt, "clkinv_12", n_ish_inv, f"clkinv_12_x{n_ish_inv}"),
    ]
    if n_tt_inv != n_ish_inv:
        scaled_blocks.append(
            _scale_folded_subckt(folded_txt, "clkinv_12", n_tt_inv, f"clkinv_12_x{n_tt_inv}")
        )
    sc_folded.write_text(folded_txt + "\n\n" + "\n\n".join(scaled_blocks) + "\n", encoding="utf-8")

    env_text = analog.ngspice_env(
        corner="ff",
        rcorner="res_ff",
        includes=[],
        sc_spice_override=sc_folded,
    )
    (work_dir / "env_droop.spice").write_text(env_text, encoding="utf-8")
    num_threads = int(os.environ.get("COSIM_NUM_THREADS", str(min(os.cpu_count() or 2, 4))))
    (work_dir / ".spiceinit").write_text(f"set num_threads={num_threads}\n", encoding="utf-8")

    deck = work_dir / "dynamic_droop.spice"
    deck.write_text(
        f"""\
* Calibrated FF/-40C Simultaneous-Switching Droop & Decap Adequacy (ISHI-KAI + TTGF26c)
.temp -40
.option klu method=trap reltol=1e-3 vntol=1e-4
.include env_droop.spice

* 1) ISHI-KAI 5.0 V gclk worst-case: {n_ish_buf}x clkbuf_20 (8 DACs) + {n_ish_inv}x clkinv_12 (4x 4b ADCs)
V_ISH_SUP vdd5_pkg 0 {ish_prof["vdd_v"]:.2f}
V_ISH_GND vss5_pkg 0 0.0
L_ISH_VDD vdd5_pkg vdd5_r {ish_prof["l_per_rail_nh"]:.2f}n
R_ISH_VDD vdd5_r vdd5_core {ish_prof["r_per_rail_ohm"]:.3f}
L_ISH_VSS vss5_pkg vss5_r {ish_prof["l_per_rail_nh"]:.2f}n
R_ISH_VSS vss5_r vss5_core {ish_prof["r_per_rail_ohm"]:.3f}
C_ISH_DEC vdd5_core vss5_core {ish_decap_pf:.2f}p

VS_ISH_DRV vdd5_core vdd5_drv 0
VIN_ISH_B in5_b vss5_core PULSE(0 {ish_prof["vdd_v"]:.2f} 5n 0.5n 0.5n 500n 1u)
VIN_ISH_I in5_i vss5_core PULSE({ish_prof["vdd_v"]:.2f} 0 5n 0.5n 0.5n 500n 1u)
X_ISH_B in5_b out5_b vdd5_drv vdd5_drv vss5_core vss5_core clkbuf_20_x{n_ish_buf}
R_ISH_LB out5_b vss5_core {20000.0 / n_ish_buf:.3f}
C_ISH_LB out5_b vss5_core {50.0 * n_ish_buf:.1f}f
X_ISH_I in5_i out5_i vdd5_drv vdd5_drv vss5_core vss5_core clkinv_12_x{n_ish_inv}
R_ISH_LI out5_i vss5_core {10000.0 / n_ish_inv:.3f}
C_ISH_LI out5_i vss5_core {50.0 * n_ish_inv:.1f}f

* 2) ISHI-KAI 5.0 V gclk_adc worst-case: {n_ish_adc8}x clkbuf_20 (4x 8b ADCs, staggered from gclk)
V_ADC8_SUP vdd8_pkg 0 {ish_prof["vdd_v"]:.2f}
V_ADC8_GND vss8_pkg 0 0.0
L_ADC8_VDD vdd8_pkg vdd8_r {ish_prof["l_per_rail_nh"]:.2f}n
R_ADC8_VDD vdd8_r vdd8_core {ish_prof["r_per_rail_ohm"]:.3f}
L_ADC8_VSS vss8_pkg vss8_r {ish_prof["l_per_rail_nh"]:.2f}n
R_ADC8_VSS vss8_r vss8_core {ish_prof["r_per_rail_ohm"]:.3f}
C_ADC8_DEC vdd8_core vss8_core {ish_decap_pf:.2f}p

VS_ADC8_DRV vdd8_core vdd8_drv 0
VIN_ADC8 in8_b vss8_core PULSE(0 {ish_prof["vdd_v"]:.2f} 5n 0.5n 0.5n 500n 1u)
X_ADC8_B in8_b out8_b vdd8_drv vdd8_drv vss8_core vss8_core clkbuf_20_x{n_ish_adc8}
R_ADC8_LB out8_b vss8_core {20000.0 / n_ish_adc8:.3f}
C_ADC8_LB out8_b vss8_core {50.0 * n_ish_adc8:.1f}f

* 3) Tiny Tapeout TTGF26c 3.3 V single-layer M4: {n_tt_buf}x clkbuf_20 + {n_tt_inv}x clkinv_12
V_TT_SUP vdd3_pkg 0 {tt_prof["vdd_v"]:.2f}
V_TT_GND vss3_pkg 0 0.0
L_TT_VDD vdd3_pkg vdd3_r {tt_prof["l_per_rail_nh"]:.2f}n
R_TT_VDD vdd3_r vdd3_core {tt_prof["r_per_rail_ohm"]:.3f}
L_TT_VSS vss3_pkg vss3_r {tt_prof["l_per_rail_nh"]:.2f}n
R_TT_VSS vss3_r vss3_core {tt_prof["r_per_rail_ohm"]:.3f}
C_TT_DEC vdd3_core vss3_core {tt_decap_pf:.2f}p

VS_TT_DRV vdd3_core vdd3_drv 0
VIN_TT_B in3_b vss3_core PULSE(0 {tt_prof["vdd_v"]:.2f} 5n 0.5n 0.5n 500n 1u)
VIN_TT_I in3_i vss3_core PULSE({tt_prof["vdd_v"]:.2f} 0 5n 0.5n 0.5n 500n 1u)
X_TT_B in3_b out3_b vdd3_drv vdd3_drv vss3_core vss3_core clkbuf_20_x{n_tt_buf}
R_TT_LB out3_b vss3_core {20000.0 / n_tt_buf:.3f}
C_TT_LB out3_b vss3_core {50.0 * n_tt_buf:.1f}f
X_TT_I in3_i out3_i vdd3_drv vdd3_drv vss3_core vss3_core clkinv_12_x{n_tt_inv}
R_TT_LI out3_i vss3_core {10000.0 / n_tt_inv:.3f}
C_TT_LI out3_i vss3_core {50.0 * n_tt_inv:.1f}f

.control
tran 250p 120n
let droop_ish = {ish_prof["vdd_v"]:.2f} - (v(vdd5_core) - v(vss5_core))
let droop_adc8 = {ish_prof["vdd_v"]:.2f} - (v(vdd8_core) - v(vss8_core))
let droop_tt = {tt_prof["vdd_v"]:.2f} - (v(vdd3_core) - v(vss3_core))
let idrv_ish = i(VS_ISH_DRV)
let ipkg_ish = -i(V_ISH_SUP)
let idrv_adc8 = i(VS_ADC8_DRV)
let ipkg_adc8 = -i(V_ADC8_SUP)
let idrv_tt = i(VS_TT_DRV)
let ipkg_tt = -i(V_TT_SUP)

meas tran ish_droop_pk MAX droop_ish from=4n to=80n
meas tran ish_droop_100n FIND droop_ish AT=100n
meas tran ish_droop_dc FIND droop_ish AT=118n
meas tran ish_idrv_pk MAX idrv_ish from=4n to=20n
meas tran ish_ipkg_pk MAX ipkg_ish from=4n to=80n

meas tran adc8_droop_pk MAX droop_adc8 from=4n to=80n
meas tran adc8_droop_100n FIND droop_adc8 AT=100n
meas tran adc8_droop_dc FIND droop_adc8 AT=118n
meas tran adc8_idrv_pk MAX idrv_adc8 from=4n to=20n
meas tran adc8_ipkg_pk MAX ipkg_adc8 from=4n to=80n

meas tran tt_droop_pk MAX droop_tt from=4n to=80n
meas tran tt_droop_100n FIND droop_tt AT=100n
meas tran tt_droop_dc FIND droop_tt AT=118n
meas tran tt_idrv_pk MAX idrv_tt from=4n to=20n
meas tran tt_ipkg_pk MAX ipkg_tt from=4n to=80n
quit
.endc
.end
""",
        encoding="utf-8",
    )
    res = subprocess.run(
        ["ngspice", "-b", str(deck)],
        cwd=work_dir,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        tail = "\n".join((res.stdout + "\n" + res.stderr).splitlines()[-40:])
        raise RuntimeError(f"ngspice dynamic droop sim failed (exit {res.returncode}):\n{tail}")
    meas = _parse_ngspice_meas(res.stdout)
    required = {
        "ish_droop_pk",
        "ish_droop_100n",
        "ish_droop_dc",
        "ish_idrv_pk",
        "ish_ipkg_pk",
        "adc8_droop_pk",
        "adc8_droop_100n",
        "adc8_droop_dc",
        "adc8_idrv_pk",
        "adc8_ipkg_pk",
        "tt_droop_pk",
        "tt_droop_100n",
        "tt_droop_dc",
        "tt_idrv_pk",
        "tt_ipkg_pk",
    }
    missing = sorted(required - set(meas))
    assert not missing, f"Missing ngspice dynamic droop measurements: {missing}"
    return DynamicDroopSummary(
        ishikai_decap_pf=ish_decap_pf,
        ishikai_decap_source=ish_src,
        tt_decap_pf=tt_decap_pf,
        meas=meas,
    )


def test_dynamic_switching_droop_ishikai(dynamic_droop_run: DynamicDroopSummary):
    """Verify ISHI-KAI 5 V FF/-40C simultaneous switching droop, decap attenuation, and <100 ns settling."""
    prof = ishikai_floorplan.calibrated_pdn_profile()
    m = dynamic_droop_run.meas
    assert dynamic_droop_run.ishikai_decap_pf >= prof["min_decap_pf"], (
        f"ISHI-KAI on-chip fillcap decap {dynamic_droop_run.ishikai_decap_pf:.1f} pF "
        f"< {prof['min_decap_pf']:.1f} pF (source={dynamic_droop_run.ishikai_decap_source})"
    )

    # 1) gclk worst-case (64x clkbuf_20 DACs + 16x clkinv_12 4b ADCs switching simultaneously)
    ish_droop_mv = m["ish_droop_pk"] * 1e3
    ish_settle_mv = abs(m["ish_droop_100n"] - m["ish_droop_dc"]) * 1e3
    assert ish_droop_mv < 350.0, (
        f"ISHI-KAI gclk peak dynamic droop {ish_droop_mv:.1f} mV >= 350 mV "
        f"(idrv_pk={m['ish_idrv_pk'] * 1e3:.1f} mA, ipkg_pk={m['ish_ipkg_pk'] * 1e3:.1f} mA)"
    )
    assert m["ish_ipkg_pk"] < 0.5 * m["ish_idrv_pk"], (
        f"On-chip decap failed to attenuate gclk switching spike: "
        f"ipkg_pk={m['ish_ipkg_pk'] * 1e3:.1f} mA vs idrv_pk={m['ish_idrv_pk'] * 1e3:.1f} mA"
    )
    assert ish_settle_mv < 5.0, (
        f"ISHI-KAI gclk droop unsettled at 100 ns ({ish_settle_mv:.2f} mV residual; "
        f"ADC sample period = {prof['adc_sample_period_ns']:.0f} ns)"
    )

    # 2) gclk_adc worst-case (32x clkbuf_20 8b ADCs switching simultaneously @ 320 kHz, T=3125 ns)
    adc8_droop_mv = m["adc8_droop_pk"] * 1e3
    adc8_settle_mv = abs(m["adc8_droop_100n"] - m["adc8_droop_dc"]) * 1e3
    assert adc8_droop_mv < 150.0, (
        f"ISHI-KAI gclk_adc peak dynamic droop {adc8_droop_mv:.1f} mV >= 150 mV "
        f"(idrv_pk={m['adc8_idrv_pk'] * 1e3:.1f} mA, ipkg_pk={m['adc8_ipkg_pk'] * 1e3:.1f} mA)"
    )
    assert adc8_settle_mv < 2.0, (
        f"ISHI-KAI gclk_adc droop unsettled at 100 ns ({adc8_settle_mv:.2f} mV residual; "
        f"8b ADC sample window = {prof['adc_sample_period_ns']:.0f} ns)"
    )


def test_dynamic_switching_droop_tinytapeout(dynamic_droop_run: DynamicDroopSummary):
    """Verify TTGF26c 3.3 V single-layer M4 simultaneous switching droop & settling well before ADC sample."""
    prof = tt_floorplan.calibrated_pdn_profile()
    m = dynamic_droop_run.meas
    assert dynamic_droop_run.tt_decap_pf >= prof["min_decap_pf"]

    tt_droop_mv = m["tt_droop_pk"] * 1e3
    tt_settle_mv = abs(m["tt_droop_100n"] - m["tt_droop_dc"]) * 1e3
    assert tt_droop_mv < 400.0, (
        f"TTGF26c peak dynamic droop {tt_droop_mv:.1f} mV >= 400 mV "
        f"(idrv_pk={m['tt_idrv_pk'] * 1e3:.1f} mA, ipkg_pk={m['tt_ipkg_pk'] * 1e3:.1f} mA)"
    )
    assert m["tt_ipkg_pk"] < m["tt_idrv_pk"], (
        f"TTGF26c on-chip decap failed to attenuate switching spike: "
        f"ipkg_pk={m['tt_ipkg_pk'] * 1e3:.1f} mA vs idrv_pk={m['tt_idrv_pk'] * 1e3:.1f} mA"
    )
    assert tt_settle_mv < 5.0, (
        f"TTGF26c droop unsettled at 100 ns ({tt_settle_mv:.2f} mV residual; "
        f"4b ADC sample window = {prof['adc_sample_period_ns']:.0f} ns)"
    )
