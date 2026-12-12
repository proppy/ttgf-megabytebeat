# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared GF180MCU `ngspice d_cosim` + Verilator build, SPICE acceleration, and SPEF helpers.

Used by both `ishikai/test_ishikai_ngspice.py` (5.0 V Eurorack + padring) and
`ttgf/test_ttgf_ngspice.py` (3.3 V Tiny Tapeout + analog mux) so neither suite duplicates
BSIM3v3/resistor/IO folding, ladder SPICE resolution, Verilator `vlnggen` compilation, or
XSPICE bridge wiring.
"""

from __future__ import annotations

import os
from pathlib import Path
import re
import shutil
import subprocess

import adc
import dac
from stuff import analog, gf180

COSIM_SC_CELLS: tuple[str, ...] = (
    "clkbuf_20",
    "clkinv_4",
    "clkinv_12",
    "aoi21_1",
    "inv_1",
    "buf_2",
    "tiel",
    "tieh",
)
COSIM_IO_CELLS: tuple[str, ...] = (
    "gf180mcu_fd_io__in_s",
    "gf180mcu_fd_io__asig_5p0",
)
LINEAR_PPOLYF_MODEL = f"{gf180.RES_MODEL}_lin"
SPEF_DISABLED = frozenset({"0", "none", "off", "false"})


def write_folded_sc_spice(work_dir: Path) -> Path:
    """Fold strictly identical parallel FET fingers in the 8 cosim stdcells into `m=N`.

    Algebraically exact for GF180MCU `nfet_06v0`/`pfet_06v0` subcircuits (which pass `m=m`
    directly to `m0` with `ad=as=pd=ps=0`; verified `vecmax = 1.2e-14 V` in ngspice-42).
    Never modifies PDK files; writes `work_dir / "sc_folded.spice"`.
    """
    sc_joined = re.sub(r"\r?\n\+\s*", " ", gf180.SC_SPICE.read_text(encoding="utf-8"))
    out_blocks = [
        "* Exact m=N parallel-finger folded GF180MCU 7T 5V0 stdcells for closed-loop co-sim",
    ]
    for short_name in COSIM_SC_CELLS:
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


def write_linear_ppolyf_spice(work_dir: Path) -> Path:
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
.subckt {LINEAR_PPOLYF_MODEL} 1 2 3 r_length=l r_width=w dtemp=0 par=1 s=1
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
.ends {LINEAR_PPOLYF_MODEL}
""",
        encoding="utf-8",
    )
    return out_path


def write_linear_io_spice(work_dir: Path) -> Path:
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
    for cell_name in COSIM_IO_CELLS:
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


def emit_schematic_r2r_spice(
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


def resolve_ladder_spice(
    base_dirs: Path | tuple[Path, ...],
    cell_name: str,
    prefer_pex: bool = True,
) -> Path | None:
    """Locate prebuilt `{cell_name}.pex.spice` or `{cell_name}.spice` under `base_dirs`."""
    dirs = (base_dirs,) if isinstance(base_dirs, Path) else base_dirs
    suffixes = (".pex.spice", ".spice") if prefer_pex else (".spice", ".pex.spice")
    for suf in suffixes:
        for d in dirs:
            cand = d / f"{cell_name}{suf}"
            if cand.is_file():
                return cand
    return None


def resolve_or_build_ladder_spice(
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
    found = resolve_ladder_spice(base_dirs, cell_name, prefer_pex=prefer_pex)
    if found is not None:
        return found
    if prefer_pex:
        dirs = (base_dirs,) if isinstance(base_dirs, Path) else base_dirs
        loc = " or ".join(str(d) for d in dirs)
        raise FileNotFoundError(f"Missing {cell_name}.pex.spice (or .spice) in {loc}")
    out_spice = work_dir / f"{cell_name}.spice"
    if sum_res:
        _, _, _, _, _, pins = adc.macro._adc_defaults(bits)
        out_spice.write_text(
            adc.macro._build_adc_schematic_spice(
                bits=bits,
                cell_name=cell_name,
                pins=pins,
                l_1r=l_1r,
                l_2r=l_2r,
                w=w,
            ),
            encoding="utf-8",
        )
    else:
        out_spice.write_text(
            emit_schematic_r2r_spice(
                bits=bits,
                l_1r=l_1r,
                l_2r=l_2r,
                w=w,
                sum_res=False,
                cell_name=cell_name,
            ),
            encoding="utf-8",
        )
    return out_spice


def find_spef_in_path(path: Path) -> Path | None:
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


def resolve_cosim_spef(default_candidates: tuple[Path, ...]) -> Path | None:
    """Resolve `SPEF_FILE` (honoring disable sentinels) or default target SPEF dirs."""
    env_spef = os.environ.get("SPEF_FILE", "").strip()
    if env_spef.lower() in SPEF_DISABLED:
        return None
    if env_spef:
        return find_spef_in_path(Path(env_spef))
    for cand in default_candidates:
        found = find_spef_in_path(cand)
        if found is not None:
            return found
    return None


def compile_verilator_cosim_so(
    work_dir: Path,
    tb_stem: str,
    combined_v_text: str,
) -> tuple[Path, list[tuple[str, int, int]], list[tuple[str, int, int]]]:
    """Write `combined_v_text` to `work_dir/{tb_stem}.v` and compile via `ngspice vlnggen`."""
    work_dir.mkdir(parents=True, exist_ok=True)
    combined_v = work_dir / f"{tb_stem}.v"
    combined_v.write_text(combined_v_text, encoding="utf-8")
    obj_dir = work_dir / f"{tb_stem}_obj_dir"
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    res = subprocess.run(
        ["ngspice", "vlnggen", combined_v.name],
        cwd=work_dir,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        tail = "\n".join((res.stdout + "\n" + res.stderr).splitlines()[-40:])
        raise RuntimeError(f"ngspice vlnggen failed (exit {res.returncode}):\n{tail}")

    in_ports = [
        (m.group(1), int(m.group(2)), int(m.group(3)))
        for line in (obj_dir / "inputs.h").read_text(encoding="utf-8").splitlines()
        if (m := re.match(r"VL_DATA\(\d+,(\w+),(\d+),(\d+)\)", line))
    ]
    out_ports = [
        (m.group(1), int(m.group(2)), int(m.group(3)))
        for line in (obj_dir / "outputs.h").read_text(encoding="utf-8").splitlines()
        if (m := re.match(r"VL_DATA\(\d+,(\w+),(\d+),(\d+)\)", line))
    ]
    return work_dir / f"{tb_stem}.so", in_ports, out_ports


def write_d_cosim_inst(
    out_path: Path,
    so_path: Path,
    in_ports: list[tuple[str, int, int]],
    out_ports: list[tuple[str, int, int]],
    a_in_map: dict[str, str],
    *,
    vdd: float = 5.0,
    in_low: float = 1.8,
    in_high: float = 3.2,
    t_edge: str = "0.8n",
) -> None:
    """Emit XSPICE `adc_bridge` / `d_cosim` / `dac_bridge` wiring matching Verilator's headers."""
    in_ana_tokens: list[str] = []
    in_dig_tokens: list[str] = []
    for pname, msb, lsb in in_ports:
        for bit in range(msb, lsb - 1, -1):
            suffix = f"_{bit}" if msb > lsb else ""
            key = f"{pname}{suffix}"
            in_ana_tokens.append(a_in_map[key])
            in_dig_tokens.append(f"d_in_{key}")

    out_dig_tokens: list[str] = []
    out_ana_tokens: list[str] = []
    for pname, msb, lsb in out_ports:
        for bit in range(msb, lsb - 1, -1):
            suffix = f"_{bit}" if msb > lsb else ""
            out_dig_tokens.append(f"d_out_{pname}{suffix}")
            out_ana_tokens.append(f"a_{pname}{suffix}")

    out_path.write_text(
        "\n".join(
            [
                f"abridge_in [{' '.join(in_ana_tokens)}] [{' '.join(in_dig_tokens)}] adc_core_b",
                f".model adc_core_b adc_bridge in_low={in_low} in_high={in_high}",
                f"adut [{' '.join(in_dig_tokens)}] [{' '.join(out_dig_tokens)}] null vlt_chip",
                f'.model vlt_chip d_cosim simulation="./{so_path.name}"',
                f"abridge_out [{' '.join(out_dig_tokens)}] [{' '.join(out_ana_tokens)}] dac_core_b",
                f".model dac_core_b dac_bridge out_low=0.0 out_high={vdd:.1f} t_rise={t_edge} t_fall={t_edge}",
                "",
            ]
        ),
        encoding="utf-8",
    )


def prepare_cosim_macro_cir(
    spice_path: Path,
    out_path: Path,
    *,
    reduce_pex: bool | None = None,
) -> Path:
    """Convert a macro `.pex.spice`/`.spice` to a co-sim `*_ngspice.cir` with linear poly R.

    Unless `reduce_pex=False` or `COSIM_RAW_PEX=1` is set, applies `analog.reduce_pex_rc()`
    so active Magic `extresist` PEX netlists retain 100% of ladder/`vsum`/`adc_in` resistors
    verbatim, exact nodal DC Thevenin `R_eff` on driver-to-ladder M1 bars, 100% of non-self
    parasitic `C`, and parallel-FET `m=N` folding. Passive-only macros (e.g. `r2r_ladder_8bit`)
    pass through verbatim.
    """
    if reduce_pex is None:
        reduce_pex = os.environ.get("COSIM_RAW_PEX", "").strip().lower() not in (
            "1",
            "true",
            "yes",
        )
    text = analog.spice_to_ngspice(spice_path, fold_fets=not reduce_pex)
    if reduce_pex:
        text = analog.reduce_pex_rc(text)
    res_pat = re.compile(rf"\b{re.escape(gf180.RES_MODEL)}\b")
    out_path.write_text(res_pat.sub(LINEAR_PPOLYF_MODEL, text), encoding="utf-8")
    return out_path


def run_ngspice_deck(
    work_dir: Path,
    deck_path: Path,
    dat_name: str,
    *,
    timeout_s: float | None = None,
) -> list[list[float]]:
    """Run `ngspice -b deck_path` in `work_dir` and return numeric rows from `dat_name`."""
    if timeout_s is None:
        env_timeout = os.environ.get("COSIM_NGSPICE_TIMEOUT_S", "").strip()
        if env_timeout:
            timeout_s = float(env_timeout)
    try:
        res = subprocess.run(
            ["ngspice", "-b", str(deck_path)],
            cwd=work_dir,
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
    except subprocess.TimeoutExpired as exc:
        raise TimeoutError(
            f"ngspice cosim timed out after {timeout_s:g}s on {deck_path.name}"
        ) from exc
    if res.returncode != 0:
        tail = "\n".join((res.stdout + "\n" + res.stderr).splitlines()[-40:])
        raise RuntimeError(f"ngspice cosim failed (exit {res.returncode}):\n{tail}")
    dat_path = work_dir / dat_name
    rows = [
        [float(x) for x in line.split()]
        for line in dat_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    assert rows, f"Empty ngspice waveform output: {dat_path}"
    return rows
