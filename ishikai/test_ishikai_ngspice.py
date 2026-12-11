# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Closed-loop Eurorack + GF180MCU 5 V padring ngspice d_cosim + Verilator pytest suite.

Compiles the real ISHI-KAI macro (`ishikai/megabytebeat_macro.sv`) + XLS `megabytebeat` +
`adc_ramp_8b` RTL via `ngspice vlnggen`, runs closed-loop ngspice transient simulations with
GF180MCU Schmitt/analog pads, Magic PEX 4-bit & 8-bit ADC + 8-bit DAC ladders, optional
post-PnR SPEF RC, 0.15 Ohm bondwires, and 220 pF cable loads, and evaluates both the untouched
`adc_mode=00` baseline (7 tests) and 8-bit ramp ADC modes (`adc_mode=11` loopback & `adc_mode=01`
standalone bytebeat) as independent pytest tests.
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
from stuff import analog, chip, gf180  # noqa: E402

TRACKS = 8
ADC8_CELL_NAME = "r2r_ladder_8bit_sum"
# Expected Eurorack divider gain: R_load / (R_dac_out + R_prot + R_load) = 100k / (20.70k + 1k + 100k)
EURO_GAIN = 100_000.0 / (20_700.0 + 1_000.0 + 100_000.0)
EURO_LSB_V = (4.9803 * EURO_GAIN) / 255.0

# Physical GF180MCU 5.0 V `typical / res_typical` 27 C transfer curve of `aoi21_1` (`V_M = 2.4175 V`)
# summing ramp ADC: V_trip[0] = -0.151 V, LSB = 19.59 mV.
ADC8_V_TRIP0 = -0.151
ADC8_LSB_V = 0.01959


def _make_clk_div_bypass_v(*, div10: bool) -> str:
    """Return behavioral `clk_div` matching XLS `ClkDiv250` ports (`_en_r`, `_tick_en_s`, `_tick_adc_s`).

    - `div10=False` (baseline `adc_mode=00` @ 32 kHz): 1:1 pass-through on both ticks so the
      2.12 ms baseline transient runs with bit-identical `gclk` timing and zero ngspice slowdown.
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


_COSIM_SC_CELLS = (
    "clkbuf_20",
    "clkinv_4",
    "clkinv_12",
    "aoi21_1",
    "inv_1",
    "buf_2",
    "tiel",
    "tieh",
)
_LINEAR_PPOLYF_MODEL = f"{gf180.RES_MODEL}_lin"


def _write_folded_sc_spice(work_dir: Path) -> Path:
    """Fold strictly identical parallel FET fingers in the 8 cosim stdcells into `m=N`.

    Algebraically exact for GF180MCU `nfet_06v0`/`pfet_06v0` subcircuits (which pass `m=m`
    directly to `m0` with `ad=as=pd=ps=0`; verified `vecmax = 1.2e-14 V` in ngspice-42).
    Never modifies PDK files; writes `work_dir / "sc_folded.spice"`.
    """
    sc_joined = re.sub(r"\r?\n\+\s*", " ", gf180.SC_SPICE.read_text(encoding="utf-8"))
    out_blocks = [
        "* Exact m=N parallel-finger folded GF180MCU 7T 5V0 stdcells for closed-loop co-sim",
    ]
    for short_name in _COSIM_SC_CELLS:
        full_name = f"{gf180.SC_LIB}__{short_name}"
        m = re.search(
            rf"(^\.subckt\s+{re.escape(full_name)}\b.*?^\.ends[^\n]*)",
            sc_joined,
            flags=re.M | re.S | re.I,
        )
        if m is None:
            raise RuntimeError(f"Missing stdcell `{full_name}` in {gf180.SC_SPICE}")
        lines = m.group(1).splitlines()
        out_lines = [lines[0]]
        groups: dict[
            tuple[str, tuple[str, str], str, str, tuple[tuple[str, str], ...]],
            list[str],
        ] = {}
        order: list[
            tuple[str, tuple[str, str], str, str, tuple[tuple[str, str], ...]] | tuple[str, str]
        ] = []
        for raw in lines[1:-1]:
            stripped = raw.strip()
            if not stripped or stripped.startswith("*"):
                continue
            toks = stripped.split()
            if (
                toks[0].upper().startswith("X")
                and len(toks) >= 6
                and toks[5].lower() in {"nfet_06v0", "pfet_06v0"}
                and all("=" in t for t in toks[6:])
            ):
                params = [tuple(t.split("=", 1)) for t in toks[6:]]
                if {k.lower() for k, _ in params} <= {"w", "l"}:
                    _, d, g, s, b, model = toks[:6]
                    key = (
                        model.lower(),
                        (min(d.lower(), s.lower()), max(d.lower(), s.lower())),
                        g.lower(),
                        b.lower(),
                        tuple(sorted((k.lower(), v.lower()) for k, v in params)),
                    )
                    if key not in groups:
                        groups[key] = [stripped]
                        order.append(key)
                    else:
                        groups[key].append(stripped)
                    continue
            order.append(("raw", raw))
        for item in order:
            if len(item) == 2 and item[0] == "raw":
                out_lines.append(item[1])
            else:
                insts = groups[item]  # type: ignore[index]
                base = insts[0]
                out_lines.append(f"{base} m={len(insts)}" if len(insts) > 1 else base)
        out_lines.append(lines[-1])
        out_blocks.append("\n".join(out_lines))
    out_path = work_dir / "sc_folded.spice"
    out_path.write_text("\n\n".join(out_blocks) + "\n", encoding="utf-8")
    return out_path


def _write_linear_ppolyf_spice(work_dir: Path) -> Path:
    """Emit exact linear `ppolyf_u_1k_6p0_lin` subcircuit removing only `r_vc1=r_vc2=0` ASRC terms.

    Preserves exact GF180MCU `r_rsh0`, `r_dw`, `r_dl`, `rt1`, `rt2`, `c1`/`c2` (`fox_sub`),
    temperature coefficients (`tc1=-9.39e-4`, `tc2=2.51e-6`, `tnom=25`), and corner/MC parameters
    while letting ngspice compile every poly finger as a native linear resistor instead of a
    nonlinear behavioral `ASRC` (`vecmax < 2.4e-14 V` across -40..125 C).
    """
    out_path = work_dir / "ppolyf_lin.spice"
    out_path.write_text(
        f"""\
* Exact linear-resistor equivalent of GF180MCU {gf180.RES_MODEL} (r_vc1=0, r_vc2=0 identically)
.subckt {_LINEAR_PPOLYF_MODEL} 1 2 3 r_length=l r_width=w dtemp=0 par=1 s=1
.param
+ r_rsh0='rsh_ppolyf_u_1k_6p0*(1 + mc_rsh_ppolyf_u_1k_6p0/(rsh_ppolyf_u_1k_6p0)*res_mc_skew*sw_stat_global)'
+ r_dw='0.0148E-6*(1+ mc_dw_ppolyf_u_1k_6p0*res_mc_skew*sw_stat_global)'
+ r_dl=3.85E-11
+ r_l='s*(r_length-2*r_dl)'
+ r_w='r_width-2*r_dw'
+ r_n='r_l/r_w'
.model ppolyf_u_1k_body r
+ tc1=-9.39e-4
+ tc2=2.51e-6
+ tnom=25
+ af=1
+ kf=2.62e-26
+ noise=1
.model ppolyf_u_1k_t r
+ rsh='85.45+mc_rt_ppolyf_u_1k_6p0*res_mc_skew*sw_stat_global'
+ tc1=-7.92E-3
+ tc2=4.25E-5
+ tnom=25
+ af=1
+ kf=2.62e-26
.model fox_sub c
+ cox=8.85E-05
rt1 1 11 ppolyf_u_1k_t l='s*1u' w=r_w dtemp=dtemp
c1  1 3  fox_sub       l='r_l/2' w=r_w dtemp=dtemp
rb  11 21 ppolyf_u_1k_body r='r_n*r_rsh0' dtemp=dtemp
rt2 21 2 ppolyf_u_1k_t l='s*1u' w=r_w dtemp=dtemp
c2  2 3  fox_sub       l='r_l/2' w=r_w dtemp=dtemp
.ends {_LINEAR_PPOLYF_MODEL}
""",
        encoding="utf-8",
    )
    return out_path


_COSIM_IO_CELLS = (
    "gf180mcu_fd_io__in_s",
    "gf180mcu_fd_io__asig_5p0",
)


def _write_linear_io_spice(work_dir: Path) -> Path:
    """Emit exact linear-element equivalents of GF180MCU IO pad subcircuits (`io_lin.spice`).

    Eliminates behavioral `ASRC` (`B`) and `VCVS` (`E`) sources inside `gf180mcu_fd_io__in_s`
    and `gf180mcu_fd_io__asig_5p0` with zero physical approximation:
    - `ppolyf_u`, `nplus_u_m2`, `pplus_u_m2`: PDK sets `r_vc1=r_vc2=0` identically, so native
      linear resistors preserve exact sheet resistance, corner/MC skew, `tc1`/`tc2`/`tnom=25`,
      and junction diodes (`max|dI| <= 8.33e-17 A` across all 9 PVT corners).
    - `cap_nmos_06v0`: wired exclusively across 5.0 V `DVDD`/`DVSS` where
      `tanh(6.25 * V - 4.1875) == 1.0` to `< 1e-15` for all `V >= 3.5 V`; positional `{c_val}`
      keeps ngspice from compiling a behavioral `B`+`E` source (`max|dI| = 2.58e-16 A`).
    Never modifies PDK files; writes `work_dir / "io_lin.spice"`.
    """
    io_text = gf180.IO_SPICE.read_text(encoding="utf-8")
    subs = (
        (re.compile(r"\bppolyf_u\b", flags=re.I), "ppolyf_u_lin"),
        (re.compile(r"\bnfet_06v0_dss\b", flags=re.I), "nfet_06v0_dss_lin"),
        (re.compile(r"\bpfet_06v0_dss\b", flags=re.I), "pfet_06v0_dss_lin"),
        (re.compile(r"\bcap_nmos_06v0\b", flags=re.I), "cap_nmos_06v0_5v"),
    )
    pad_blocks: list[str] = []
    for cell_name in _COSIM_IO_CELLS:
        m = re.search(
            rf"(^\.subckt\s+{re.escape(cell_name)}\b.*?^\.ends[^\n]*)",
            io_text,
            flags=re.M | re.S | re.I,
        )
        if m is None:
            raise RuntimeError(f"Missing IO pad `{cell_name}` in {gf180.IO_SPICE}")
        block = m.group(1)
        for pat, repl in subs:
            block = pat.sub(repl, block)
        pad_blocks.append(block)

    helpers = """\
* Exact lossless linear-element IO pad helpers for GF180MCU closed-loop co-sim (B=0, E=0)
.subckt ppolyf_u_lin 1 2 3 r_length=l r_width=w dtemp=0 par=1 s=1
.param
+ r_rsh0='rsh_ppolyf_u*(1+mc_rsh_ppolyf_u/(rsh_ppolyf_u)*res_mc_skew*sw_stat_global)'
+ r_dw='2.55E-8*(1+ mc_dw_ppolyf_u*res_mc_skew*sw_stat_global)'
+ r_dl=2E-11
+ r_l='s*(r_length-2*r_dl)'
+ r_w='r_width-2*r_dw'
+ r_n='r_l/r_w'
.model ppolyf_u_body r tc1=-0.9e-4 tc2=7E-7 tnom=25 af=1.79 kf=2.4E-23 noise=1
.model ppolyf_u_t r rsh='60+ mc_rt_ppolyf_u*res_mc_skew*sw_stat_global' tc1=-1.47E-3 tc2=0.82E-6 tnom=25 af=1.79 kf=2.4E-23 noise=1
.model fox_sub c cox=8.85e-05
rt1 1 11 ppolyf_u_t l='s*1u' w=r_w dtemp=dtemp
c1  1 3  fox_sub    l='r_l/2' w=r_w dtemp=dtemp
rb  11 21 ppolyf_u_body r='r_n*r_rsh0' dtemp=dtemp
rt2 21 2 ppolyf_u_t l='s*1u' w=r_w dtemp=dtemp
c2  2 3  fox_sub    l='r_l/2' w=r_w dtemp=dtemp
.ends ppolyf_u_lin

.subckt nplus_u_m2_lin 1 2 3 lr=lr wr=wr dtemp=0
.param r_rsh0=rsh_nplus_u_m r_dw=-5E-8 r_dl=0 r_l='lr-2*r_dl' r_w='wr-2*r_dw' r_n='r_l/r_w'
.model nplus_u_m2_body r tc1=1.36E-3 tc2=6.5E-7 tnom=25
.model np_junction d Level=3 Cj=0.00096797 Mj=0.32071 Pb=0.70172 Cjsw=1.5663e-010 Mjsw=0.1 Php=0.8062 Cta=0.0009438 Ctp=0.00060474 Tpb=0.0018129 Tphp=5e-005 Tlevc=1 Tref=25
d1 3 1 np_junction area='r_w*r_l' pj='2*(r_w+r_l)'
rb 1 2 nplus_u_m2_body r='r_n*r_rsh0' dtemp=dtemp
.ends nplus_u_m2_lin

.subckt pplus_u_m2_lin 1 2 3 lr=lr wr=wr dtemp=0 par=1
.param r_rsh0=rsh_pplus_u_m r_dw=2.75E-8 r_dl=0 r_l='lr-2*r_dl' r_w='wr-2*r_dw' r_n='r_l/r_w'
.model pplus_u_m2_body r tc1=1.375E-3 tc2=1E-6 tnom=25
.model pn_junction d Level=3 Cj=0.00094344 Mj=0.32084 Pb=0.69939 Cjsw=1.5078e-010 Mjsw=0.05 Php=0.8022 Cta=0.00099187 Ctp=0.00063483 Tpb=0.0016906 Tphp=0.0058423 Tlevc=1 Tref=25
d1 1 3 pn_junction area='r_w*r_l' pj='2*(r_w+r_l)'
rb 1 2 pplus_u_m2_body r='r_n*r_rsh0' dtemp=dtemp
.ends pplus_u_m2_lin

.subckt nfet_06v0_dss_lin d g s b w=10u l=0.6u par=1 s_sab=0.28u d_sab=3.78u as=0 ad=0 ps=0 pd=0 nrd=0 nrs=0 dtemp=0 nf=1 sa=0 sb=0 sd=0 m=1
.param par_vth=0.01155 par_k=0.0000 par_l=4e-7 par_w=-5e-7 par_leff='l-par_l' par_weff='par*(w-par_w)' p_sqrtarea='sqrt((par_leff)*(par_weff))' var_k='0.7071*par_k*1e-06/p_sqrtarea' mis_k=agauss(0,var_k,1) var_vth='0.7071*par_vth*1e-06/p_sqrtarea' mis_vth=agauss(0,var_vth,1)
xr1 d d1 b nplus_u_m2_lin wr='w' lr='(d_sab==0) ? 1e-15 : d_sab'
xr2 s s1 b nplus_u_m2_lin wr='w' lr='(s_sab==0) ? 1e-15 : s_sab'
m0 d1 g s1 b nfet_06v0 w='w' l='l' as=as ad=ad ps=ps pd=pd nrd=nrd nrs=nrs nf=nf sa=0 sb=0 sd=0 m=m delvto='mis_vth*sw_stat_mismatch' mulu0='1-mis_k*sw_stat_mismatch'
.ends nfet_06v0_dss_lin

.subckt pfet_06v0_dss_lin d g s b w=10u l=0.5u par=1 s_sab=0.28u d_sab=2.78u as=0 ad=0 ps=0 pd=0 nrd=0 nrs=0 dtemp=0 nf=1 sa=0 sb=0 sd=0 m=1
.param par_vth=0.01051 par_k=0.00517 par_l=3e-7 par_w=-4e-7 par_leff='l-par_l' par_weff='par*(w-par_w)' p_sqrtarea='sqrt((par_leff)*(par_weff))' var_k='0.7071*par_k*1e-06/p_sqrtarea' mis_k=agauss(0,var_k,1) var_vth='0.7071*par_vth*1e-06/p_sqrtarea' mis_vth=agauss(0,var_vth,1)
xr1 d d1 b pplus_u_m2_lin wr='w' lr='(d_sab==0) ? 1e-15 : d_sab'
xr2 s s1 b pplus_u_m2_lin wr='w' lr='(s_sab==0) ? 1e-15 : s_sab'
m0 d1 g s1 b pfet_06v0 w='w' l='l' as=as ad=ad ps=ps pd=pd nrd=nrd nrs=nrs nf=nf sa=0 sb=0 sd=0 m=m delvto='mis_vth*sw_stat_mismatch' mulu0='1-mis_k*sw_stat_mismatch'
.ends pfet_06v0_dss_lin

.subckt cap_nmos_06v0_5v 1 2 c_length=l c_width=w dtemp=0
.param cvar1=0.001107 cvar2=0.00107 cvar3=6.25 cvar4=-4.1875
.param c_val='cap_nmos_06v0_corner*c_length*c_width*(cvar1+cvar2*tanh(cvar3*5.0+cvar4))'
c_moscap 1 2 {c_val} dtemp=dtemp
.ends cap_nmos_06v0_5v
"""
    out_path = work_dir / "io_lin.spice"
    out_path.write_text(helpers + "\n" + "\n\n".join(pad_blocks) + "\n", encoding="utf-8")
    return out_path


def _emit_schematic_r2r_spice(
    *,
    bits: int,
    l_1r: float,
    l_2r: float,
    w: float,
    sum_res: bool,
    cell_name: str,
) -> str:
    """Emit canonical schematic `ppolyf_u_1k_6p0` `.SUBCKT` netlist (no GDS/PNG side effects)."""
    if analog.kf is not None:
        s, _ = dac.r2r_schematic(
            name=cell_name,
            bits=bits,
            l_1r=l_1r,
            l_2r=l_2r,
            w=w,
            sum_res=sum_res,
        )
        pins = [
            "VSS",
            "term",
            *[f"in[{b}]" for b in range(bits - 1, -1, -1)],
            "out",
            *(["sum_in"] if sum_res else []),
        ]
        return analog.export_spice(s.netlist(), cell_name, pins=pins)

    in_pins = " ".join(f"in[{b}]" for b in range(bits - 1, -1, -1))
    sum_pin = " sum_in" if sum_res else ""
    lines = [
        f"* Pure-passive {bits}-bit R-2R ladder (L_1R={l_1r:.2f}um, L_2R={l_2r:.2f}um)",
        f".SUBCKT {cell_name} VSS term {in_pins} out{sum_pin}",
        f"RR_term_0 term n_term_mid VSS ppolyf_u_1k_6p0 W={w}e-6 L={l_2r}e-6",
        f"RR_term_1 n_term_mid tap_0 VSS ppolyf_u_1k_6p0 W={w}e-6 L={l_2r}e-6",
    ]
    for b in range(bits):
        tap = "out" if b == bits - 1 else f"tap_{b}"
        lines.append(f"RR_b{b}_0 in[{b}] n_b{b}_mid VSS ppolyf_u_1k_6p0 W={w}e-6 L={l_2r}e-6")
        lines.append(f"RR_b{b}_1 n_b{b}_mid {tap} VSS ppolyf_u_1k_6p0 W={w}e-6 L={l_2r}e-6")
        if b < bits - 1:
            nxt = "out" if b == bits - 2 else f"tap_{b + 1}"
            lines.append(f"RR_s{b} {tap} {nxt} VSS ppolyf_u_1k_6p0 W={w}e-6 L={l_1r}e-6")
    if sum_res:
        lines.append(f"RR_sum out sum_in VSS ppolyf_u_1k_6p0 W={w}e-6 L={l_1r}e-6")
    lines.append(f".ENDS {cell_name}")
    lines.append("")
    return "\n".join(lines)


def _resolve_or_build_ladder_spice(
    base_dirs: Path | tuple[Path, ...],
    cell_name: str,
    *,
    work_dir: Path,
    prefer_pex: bool,
    bits: int,
    l_1r: float,
    l_2r: float,
    w: float,
    sum_res: bool,
) -> Path:
    """Resolve prebuilt `.pex.spice`/`.spice` from `base_dirs`, or auto-emit into `work_dir` iff `COSIM_NO_PEX=1`."""
    found = _resolve_ladder_spice(base_dirs, cell_name, prefer_pex=prefer_pex)
    if found is not None:
        return found
    if prefer_pex:
        dirs = (base_dirs,) if isinstance(base_dirs, Path) else base_dirs
        loc = " or ".join(str(d) for d in dirs)
        raise FileNotFoundError(f"Missing {cell_name}.pex.spice (or .spice) in {loc}")
    out_spice = work_dir / f"{cell_name}.spice"
    out_spice.write_text(
        _emit_schematic_r2r_spice(
            bits=bits,
            l_1r=l_1r,
            l_2r=l_2r,
            w=w,
            sum_res=sum_res,
            cell_name=cell_name,
        )
    )
    return out_spice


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

    def sample_tick_times_us(self, tick_idx: int = 5, min_t_us: float = 60.0) -> list[float]:
        return [
            self.rows[i][0] * 1e6
            for i in range(1, len(self.rows))
            if self.rows[i][0] * 1e6 > min_t_us
            and self.sig(self.rows[i - 1], tick_idx) < 2.5 <= self.sig(self.rows[i], tick_idx)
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


def _resolve_ladder_spice(
    base_dirs: Path | tuple[Path, ...],
    cell_name: str,
    prefer_pex: bool = True,
) -> Path | None:
    dirs = (base_dirs,) if isinstance(base_dirs, Path) else base_dirs
    suffixes = (".pex.spice", ".spice") if prefer_pex else (".spice", ".pex.spice")
    for suf in suffixes:
        for d in dirs:
            cand = d / f"{cell_name}{suf}"
            if cand.is_file():
                return cand
    return None


_SPEF_DISABLED = frozenset({"0", "none", "off", "false"})


def _find_spef_in_path(path: Path) -> Path | None:
    """Locate a `.spef` file at or inside `path` (max -> nom -> min) without falling back elsewhere."""
    if path.is_file():
        return path
    if path.is_dir():
        for corner in ("max", "nom", "min"):
            for cand in sorted((path / corner).glob("*.spef")):
                if cand.is_file():
                    return cand
        for cand in sorted(path.rglob("*.spef")):
            if cand.is_file():
                return cand
    return None


def _resolve_cosim_spef(gen_dir: Path) -> Path | None:
    env_spef = os.environ.get("SPEF_FILE", "").strip()
    if env_spef.lower() in _SPEF_DISABLED:
        return None
    if env_spef:
        return _find_spef_in_path(Path(env_spef))
    for cand in (REPO_ROOT / "ishikai/final/spef", gen_dir / "final/spef"):
        found = _find_spef_in_path(cand)
        if found is not None:
            return found
    return None


def _build_verilator_cosim_so(
    work_dir: Path,
    core_v: Path,
    adc8_v: Path,
    *,
    div10: bool = False,
) -> tuple[Path, list[tuple[str, int, int]], list[tuple[str, int, int]]]:
    """Assemble `test_cosim_tb.v` + `ishikai/megabytebeat_macro.sv` + XLS RTL into a d_cosim `.so`."""
    macro_sv = (REPO_ROOT / "ishikai/megabytebeat_macro.sv").read_text()

    adc_insts = chip.find_adc_macro_instances(core_v, "u_dut.u_megabytebeat")
    if not adc_insts:
        raise RuntimeError(f"No sc_adc_ramp_1ch_4b instances found in {core_v}")
    adc0_inst = adc_insts[0].removesuffix(".u_r2r")

    dac_insts = chip.find_dac_macro_instances(core_v, "u_dut.u_megabytebeat")
    if len(dac_insts) < TRACKS:
        raise RuntimeError(f"Expected >= {TRACKS} sc_r2r_dac_8bit instances, found {dac_insts}")

    m_adc8 = re.search(r"\badc_ramp_8b\s+(\w+)\s*\(", macro_sv)
    adc8_top_inst = f"u_dut.{m_adc8.group(1)}" if m_adc8 else "u_dut.u_adc_ramp_8b"
    adc8_insts = chip._find_macro_instances(adc8_v, adc8_top_inst, "sc_adc_ramp_1ch_8b")
    if not adc8_insts:
        raise RuntimeError(f"No sc_adc_ramp_1ch_8b instances found in {adc8_v}")
    adc8_0_inst = adc8_insts[0].removesuffix(".u_r2r")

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

    work_dir.mkdir(parents=True, exist_ok=True)
    combined_v = work_dir / "test_cosim_tb.v"
    combined_v.write_text(
        "\n\n".join(
            [
                "\n".join(defines),
                (ISHIKAI_DIR / "test_cosim_tb.v").read_text(),
                macro_sv,
                (STUFF_DIR / "input_sync.v").read_text(),
                _make_clk_div_bypass_v(div10=div10),
                adc8_v.read_text(),
                core_v.read_text(),
                (ADC_DIR / "sc_adc_ramp_1ch_4b.v").read_text(),
                (ADC_DIR / "r2r_ladder_4bit_sum.v").read_text(),
                (ADC_DIR / "sc_adc_ramp_1ch_8b.v").read_text(),
                (ADC_DIR / "r2r_ladder_8bit_sum.v").read_text(),
                (DAC_DIR / "sc_r2r_dac_8bit.v").read_text(),
                (DAC_DIR / "r2r_ladder_8bit.v").read_text(),
            ]
        )
    )
    obj_dir = work_dir / "test_cosim_tb_obj_dir"
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    res = subprocess.run(
        ["ngspice", "vlnggen", "test_cosim_tb.v"],
        cwd=work_dir,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        tail = "\n".join((res.stdout + "\n" + res.stderr).splitlines()[-40:])
        raise RuntimeError(f"ngspice vlnggen failed (exit {res.returncode}):\n{tail}")

    in_ports = [
        (m.group(1), int(m.group(2)), int(m.group(3)))
        for line in (obj_dir / "inputs.h").read_text().splitlines()
        if (m := re.match(r"VL_DATA\(\d+,(\w+),(\d+),(\d+)\)", line))
    ]
    out_ports = [
        (m.group(1), int(m.group(2)), int(m.group(3)))
        for line in (obj_dir / "outputs.h").read_text().splitlines()
        if (m := re.match(r"VL_DATA\(\d+,(\w+),(\d+),(\d+)\)", line))
    ]
    return work_dir / "test_cosim_tb.so", in_ports, out_ports


def _write_d_cosim_inst(
    out_path: Path,
    so_path: Path,
    in_ports: list[tuple[str, int, int]],
    out_ports: list[tuple[str, int, int]],
) -> None:
    """Emit XSPICE adc_bridge / d_cosim / dac_bridge wiring matching Verilator's headers."""
    a_in_map = {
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
    in_ana_tokens = []
    in_dig_tokens = []
    for pname, msb, lsb in in_ports:
        for bit in range(msb, lsb - 1, -1):
            suffix = f"_{bit}" if msb > lsb else ""
            key = f"{pname}{suffix}"
            in_ana_tokens.append(a_in_map[key])
            in_dig_tokens.append(f"d_in_{key}")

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
                f"abridge_in [{' '.join(in_ana_tokens)}] [{' '.join(in_dig_tokens)}] adc_core_b",
                ".model adc_core_b adc_bridge in_low=1.8 in_high=3.2",
                f"adut [{' '.join(in_dig_tokens)}] [{' '.join(out_dig_tokens)}] null vlt_chip",
                f'.model vlt_chip d_cosim simulation="./{so_path.name}"',
                f"abridge_out [{' '.join(out_dig_tokens)}] [{' '.join(out_ana_tokens)}] dac_core_b",
                ".model dac_core_b dac_bridge out_low=0.0 out_high=5.0 t_rise=0.8n t_fall=0.8n",
                "",
            ]
        )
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
    res_pat = re.compile(rf"\b{re.escape(gf180.RES_MODEL)}\b")

    adc_cir = work_dir / f"{adc.CELL_NAME}_ngspice.cir"
    adc_cir.write_text(res_pat.sub(_LINEAR_PPOLYF_MODEL, analog.spice_to_ngspice(adc_spice)))
    adc8_cir = work_dir / f"{ADC8_CELL_NAME}_ngspice.cir"
    adc8_cir.write_text(res_pat.sub(_LINEAR_PPOLYF_MODEL, analog.spice_to_ngspice(adc8_spice)))
    dac_cir = work_dir / f"{dac.CELL_NAME}_ngspice.cir"
    dac_cir.write_text(res_pat.sub(_LINEAR_PPOLYF_MODEL, analog.spice_to_ngspice(dac_spice)))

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
    num_threads = min(os.cpu_count() or 2, 4)
    (work_dir / ".spiceinit").write_text(f"set num_threads={num_threads}\n", encoding="utf-8")
    _write_d_cosim_inst(work_dir / "d_cosim_inst.spice", so_path, in_ports, out_ports)
    return (
        adc_spice.name,
        adc8_spice.name,
        dac_spice.name,
        found_spef.name if found_spef is not None else None,
    )


def _run_ngspice_deck(work_dir: Path, deck_path: Path, dat_name: str) -> list[list[float]]:
    res = subprocess.run(
        ["ngspice", "-b", str(deck_path)],
        cwd=work_dir,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        tail = "\n".join((res.stdout + "\n" + res.stderr).splitlines()[-40:])
        raise RuntimeError(f"ngspice cosim failed (exit {res.returncode}):\n{tail}")
    dat_path = work_dir / dat_name
    rows = [
        [float(x) for x in line.split()]
        for line in dat_path.read_text().splitlines()
        if line.strip()
    ]
    assert rows, f"Empty ngspice waveform output: {dat_path}"
    return rows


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
* -5 V..+8 V ESD/Schmitt) are physically verified in baseline ishikai/test_cosim.spice; all 8 ADCs,
* 8 DACs, and 16 asig_5p0 analog pads remain full transistor-level.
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
* then stepped cleanly to target CVs well before adc_mode_sync enables the 8-bit ramp (~82.5us)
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


@pytest.fixture(scope="module")
def cosim_run(tmp_path_factory: pytest.TempPathFactory) -> CosimRun:
    """Memoized 2.12 ms `adc_mode=00` baseline ngspice d_cosim simulation."""
    cosim_dir = tmp_path_factory.mktemp("cosim")
    adc_name, adc8_name, dac_name, spef_name = _prepare_cosim_dir(cosim_dir, div10=False)
    rows = _run_ngspice_deck(cosim_dir, ISHIKAI_DIR / "test_cosim.spice", "test_cosim.dat")
    return CosimRun(
        rows=rows,
        adc_ladder=adc_name,
        adc8_ladder=adc8_name,
        dac_ladder=dac_name,
        spef_file=spef_name,
    )


@pytest.fixture(scope="module")
def _div10_env(
    tmp_path_factory: pytest.TempPathFactory,
) -> tuple[Path, str, str, str, str | None]:
    """Build `/10` 320 kHz `d_cosim` shared library & SPICE env ONCE for 8-bit fixtures."""
    work_dir = tmp_path_factory.mktemp("cosim_div10")
    adc_name, adc8_name, dac_name, spef_name = _prepare_cosim_dir(work_dir, div10=True)
    return work_dir, adc_name, adc8_name, dac_name, spef_name


_LOOPBACK_CV8_V = (0.50, 1.60, 2.80, 4.10)
# p8 ~= [218.02, 19.96, 19.96, 137.88] -> [0xDA, 0x14, 0x14, 0x8A] (top-5-bit u5 = [27, 2, 2, 17]):
# - p0 (218.02) and p3 (137.88) centered at 4k+2 with b5==c5==2 (p1,p2 centered at 8k+4 in [16..23]):
#   +/-1.5 LSB continuous margin for all 8 Side A tracks strictly non-zero on sample_t in {7, 8}
#   (min peak [7, 8, 255, 16, 1, 7, 1, 184]) while exercising u5 >= 16 on a5=27 and d5=17.
_SYNTH8_CV8_V = (4.12, 0.24, 0.24, 2.55)


@pytest.fixture(scope="module")
def cosim_run_loopback(_div10_env) -> CosimRun:
    """Memoized 1.12 ms `adc_mode=11` (320 kHz `/10`) 8-bit ADC -> 8-bit DAC loopback co-sim."""
    work_dir, adc_name, adc8_name, dac_name, spef_name = _div10_env
    deck_path = work_dir / "test_cosim_loopback.spice"
    deck_path.write_text(
        _make_adc8_spice_deck(
            adc_mode=0b11,
            cv8_volts=_LOOPBACK_CV8_V,
            tran_stop_us=1120,
            dat_name="test_cosim_loopback.dat",
        )
    )
    rows = _run_ngspice_deck(work_dir, deck_path, "test_cosim_loopback.dat")
    return CosimRun(
        rows=rows,
        adc_ladder=adc_name,
        adc8_ladder=adc8_name,
        dac_ladder=dac_name,
        spef_file=spef_name,
    )


@pytest.fixture(scope="module")
def cosim_run_8b_synth(_div10_env) -> CosimRun:
    """Memoized 1.35 ms `adc_mode=01` (320 kHz `/10`) 4x 8-bit standalone bytebeat co-sim."""
    work_dir, adc_name, adc8_name, dac_name, spef_name = _div10_env
    deck_path = work_dir / "test_cosim_8b_synth.spice"
    deck_path.write_text(
        _make_adc8_spice_deck(
            adc_mode=0b01,
            cv8_volts=_SYNTH8_CV8_V,
            tran_stop_us=1350,
            dat_name="test_cosim_8b_synth.dat",
        )
    )
    rows = _run_ngspice_deck(work_dir, deck_path, "test_cosim_8b_synth.dat")
    return CosimRun(
        rows=rows,
        adc_ladder=adc_name,
        adc8_ladder=adc8_name,
        dac_ladder=dac_name,
        spef_file=spef_name,
    )


# =============================================================================
# Untouched Baseline `adc_mode=00` Tests (All 8 ADCs + 5 DACs Physically Wired)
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
    return chip.calibrated_pdn_profile("ishikai")["default_decap_pf"], None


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
    ish_prof = chip.calibrated_pdn_profile("ishikai")
    tt_prof = chip.calibrated_pdn_profile("tinytapeout")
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
    num_threads = min(os.cpu_count() or 2, 4)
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
    prof = chip.calibrated_pdn_profile("ishikai")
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
    prof = chip.calibrated_pdn_profile("tinytapeout")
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
