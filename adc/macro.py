#!/usr/bin/env python3
"""Self-contained 4-bit & 8-bit Ramp ADC channel macros: builds & verifies `sc_adc_ramp_1ch_{4,8}b`.

Each hardened kfactory macro bakes its active GF180MCU 7T 5V0 standard cells, welltaps,
horizontal Metal3 power rails (`VDD`/`VSS`), deterministic Metal2 internal routing, and
`ppolyf_u_1k_6p0` summing R-2R ladder into a single flat GDS/LEF/LIB/SPICE block with ports
`(VDD, VSS, step[B-1:0], adc_in, cmp)`:
- 4-bit (`sc_adc_ramp_1ch_4b`): `tieh` + 5x `clkinv_12` drivers + 4-bit summing R-2R ladder +
  `tiel` -> `aoi21_1` -> `inv_1` comparator.
- 8-bit (`sc_adc_ramp_1ch_8b`): `tiel` + 8x `clkinv_4` + 9x `clkbuf_20` drivers + 8-bit summing
  R-2R ladder + `tiel` -> `aoi21_1` -> `inv_1` -> `buf_2` 3-stage comparator.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import os
from pathlib import Path
import random
import re
import subprocess
import tempfile

try:
    import kfactory as kf
    from kfactory import kdb
except ImportError:  # pragma: no cover - layout build only needed for GDS generation
    kf = None  # type: ignore[assignment]
    kdb = None  # type: ignore[assignment]

import dac
from stuff import analog, gf180, tools

ADC_DIR = Path(__file__).resolve().parent
REPO_ROOT = ADC_DIR.parent
CHANNELS = 4
BITS = 4
CELL_NAME = "sc_adc_ramp_1ch_4b"
AMS_SUBCKT = "sc_adc_ramp_1ch_4b_ams"
TT_MUX_R_OHM = 0  # Keep 1R summing ratio exact (matching adc_ramp.spice); SPEF in_rc adds route R
TT_PAD_C_PF = 10
W_RES = gf180.HRES_W
L_1R = 6.00  # um; 1R unit finger (~6.3 kOhm)
L_2R = 5.82  # um; 2 * L_2R + clkinv_12 R_on ~= 2 * L_1R across 3.0-5.5 V PVT
CANONICAL_PINS = [
    "VDD",
    "VSS",
    *[f"step[{b}]" for b in range(BITS - 1, -1, -1)],
    "adc_in",
    "cmp",
]

BUF_2_CELL = gf180.BUF_2_CELL
CLKINV_4_CELL = gf180.CLKINV_4_CELL
BITS_8 = 8
CELL_NAME_8B = "sc_adc_ramp_1ch_8b"
AMS_SUBCKT_8B = "sc_adc_ramp_1ch_8b_ams"
W_RES_8B = dac.W_RES
L_1R_8B = dac.L_1R
L_2R_8B = dac.L_2R
CANONICAL_PINS_8B = [
    "VDD",
    "VSS",
    *[f"step[{b}]" for b in range(BITS_8 - 1, -1, -1)],
    "adc_in",
    "cmp",
]
ADC_4B_TARGET_CELLS: tuple[str, ...] = (
    gf180.TIEH_CELL,
    gf180.CLKINV_12_CELL,
    gf180.TIEL_CELL,
    gf180.AOI21_1_CELL,
    gf180.INV_1_CELL,
)
ADC_8B_TARGET_CELLS: tuple[str, ...] = (
    gf180.TIEL_CELL,
    CLKINV_4_CELL,
    gf180.CLKBUF_20_CELL,
    gf180.AOI21_1_CELL,
    gf180.INV_1_CELL,
    BUF_2_CELL,
)

# Conservative Liberty capacitances (pF) and output transition limits (ns) grounded in
# GF180MCU PDK worst corners (`ff_n40C_5v50` max_capacitance & max_transition) + BSIM3v3 PEX.
_CAP_CLKINV_12_IN = 0.048
_CAP_CLKINV_4_IN = 0.016
_CAP_ADC_IN_4B = 0.003
_CAP_ADC_IN_8B = 0.005
_MAX_CAP_INV_1_OUT = 0.226
_MAX_CAP_BUF_2_OUT = 0.469
_MAX_TRAN_CMP_NS = 2.6
_CMP_ARC_4B = (15.0, 1.5)  # (cell_rise/fall ns, rise/fall_transition ns)
_CMP_ARC_8B = (4.0, 0.5)

_DC_SIM = None  # retain libngspice ctypes callback closures until next ngSpice_Init

_DEFAULT_LINEARITY_LIMITS = (0.25, 0.50)
_CORNER_LINEARITY_LIMITS: dict[tuple[str, str, float], tuple[float, float]] = {
    ("ss", "res_ff", 3.0): (0.50, 0.50),
}

# (corner, rcorner, vdd_V, temp_C, max_dnl_lsb, max_inl_lsb)
PVT_CORNERS: tuple[tuple[str, str, float, float, float, float], ...] = tuple(
    (c, rc, vdd, temp, *_CORNER_LINEARITY_LIMITS.get((c, rc, vdd), _DEFAULT_LINEARITY_LIMITS))
    for c, rc, vdd, temp in gf180.PVT_CORNERS
)

# 7-corner 5.0 V +/- 10% ISHI-KAI PVT matrix for 8-bit summing ramp ADC.
PVT_CORNERS_8B: tuple[tuple[str, str, float, float, float, float], ...] = (
    ("typical", "res_typical", 5.0, 27.0, 0.75, 0.50),
    ("ss", "res_ss", 4.5, 125.0, 0.75, 0.50),
    ("ss", "res_ff", 4.5, 125.0, 0.75, 0.50),
    ("ff", "res_ff", 5.5, -40.0, 0.75, 0.50),
    ("ff", "res_ss", 5.5, -40.0, 0.75, 0.50),
    ("sf", "res_typical", 5.0, 27.0, 0.75, 0.50),
    ("fs", "res_typical", 5.0, 27.0, 0.75, 0.50),
)

TRAN_CORNERS_8B: tuple[tuple[str, str, float, float], ...] = (
    ("typical", "res_typical", 5.0, 27.0),
    ("ss", "res_ss", 4.5, 125.0),
)


def _adc_defaults(bits: int) -> tuple[str, str, float, float, float, list[str]]:
    if bits == BITS:
        return CELL_NAME, AMS_SUBCKT, L_1R, L_2R, W_RES, list(CANONICAL_PINS)
    if bits == BITS_8:
        return CELL_NAME_8B, AMS_SUBCKT_8B, L_1R_8B, L_2R_8B, W_RES_8B, list(CANONICAL_PINS_8B)
    raise ValueError(f"Unsupported ADC resolution bits={bits} (expected 4 or 8)")


@dataclass(frozen=True)
class AdcCornerResult:
    """Structured result of one ngspice ramp-ADC comparator sweep."""

    corner: str
    rcorner: str
    vdd: float
    temp: float
    trips: tuple[float, ...]
    linearity: analog.LinearityResult
    max_dnl_limit: float
    max_inl_limit: float
    bits: int = BITS
    vm_v: float | None = None
    i_off_na: float | None = None
    max_i_off_na: float = 10.0
    min_active_codes: int | None = None

    @property
    def expected_steps(self) -> int:
        return (1 << self.bits) - 1

    @property
    def active_codes(self) -> int:
        return sum(1 for v in self.trips if 0.0 <= v <= self.vdd)

    @property
    def trips_in_range(self) -> bool:
        if not self.trips:
            return False
        if self.bits == BITS:
            if self.corner not in ("typical", "ss", "ff"):
                return True
            return 0.0 < self.trips[0] < self.trips[-1] < self.vdd
        min_active = (
            self.min_active_codes
            if self.min_active_codes is not None
            else (240 if self.corner in ("typical", "ss", "ff") else 210)
        )
        return self.trips[0] < self.trips[-1] and self.active_codes >= min_active

    @property
    def standby_ok(self) -> bool:
        if self.i_off_na is None:
            return True
        limit = (
            min(self.max_i_off_na, 2.0)
            if (self.corner == "typical" and self.vdd == 5.0 and self.temp <= 30.0)
            else self.max_i_off_na
        )
        return self.i_off_na < limit

    @property
    def ok(self) -> bool:
        return (
            len(self.trips) == self.expected_steps
            and self.trips_in_range
            and self.standby_ok
            and self.linearity.monotonic
            and self.linearity.max_dnl < self.max_dnl_limit
            and self.linearity.max_inl < self.max_inl_limit
        )


@dataclass(frozen=True)
class AdcTranResult:
    """Structured result of an 8-bit ramp ADC major-carry transient settling simulation."""

    corner: str
    rcorner: str
    vdd: float
    temp: float
    vin: float
    t_resolve_ns: float
    v_final: float
    v_pre: float | None = None
    max_t_resolve_ns: float = 100.0
    max_v_final: float = 0.05

    @property
    def ok(self) -> bool:
        pre_ok = True if self.v_pre is None else (self.v_pre > self.vdd - self.max_v_final)
        return (
            pre_ok
            and 0.0 < self.t_resolve_ns < self.max_t_resolve_ns
            and self.v_final < self.max_v_final
        )


@dataclass(frozen=True)
class AdcChannelParasitics:
    """Post-PnR SPEF routing R/C for one self-contained ADC channel (`ua[ch]` / `adc_in`)."""

    in_rc: tuple[float, float] = (0.0, 0.0)
    in_net: str | None = None


@dataclass(frozen=True)
class AdcSpefCheckResult:
    """Structured result of post-PnR ADC SPEF parasitics verification."""

    spef_path: Path
    channels: dict[int, AdcChannelParasitics]
    violations: tuple[str, ...] = ()

    @property
    def ok(self) -> bool:
        return not self.violations


# ---------------------------------------------------------------------------
# Self-contained kfactory layout + schematic SPICE builder
# ---------------------------------------------------------------------------


def _drop_via1(
    c: kf.DKCell,
    cx: float,
    cy: float,
    *,
    add_m1: bool = False,
    m2_hw: float = 0.19,
    m2_hh: float = 0.19,
    tech=gf180,
) -> None:
    """Drop a DRC-clean 0.26 x 0.26 um Via1 at `(cx, cy)` with Metal2 cap (and optional Metal1)."""
    cx = analog.snap_grid(cx, tech.GRID)
    cy = analog.snap_grid(cy, tech.GRID)
    analog.box(c, cx - 0.13, cy - 0.13, cx + 0.13, cy + 0.13, tech.LAYER.via1)
    if add_m1:
        analog.box(c, cx - 0.20, cy - 0.20, cx + 0.20, cy + 0.20, tech.LAYER.metal1)
    analog.box(c, cx - m2_hw, cy - m2_hh, cx + m2_hw, cy + m2_hh, tech.LAYER.metal2)


def _m2_hbar(c: kf.DKCell, x0: float, x1: float, y: float, w: float = 0.34, tech=gf180) -> None:
    hw = round(w / 2.0, 3)
    y = analog.snap_grid(y, tech.GRID)
    analog.box(
        c,
        analog.snap_grid(min(x0, x1), tech.GRID) - hw,
        y - hw,
        analog.snap_grid(max(x0, x1), tech.GRID) + hw,
        y + hw,
        tech.LAYER.metal2,
    )


def _m2_vbar(c: kf.DKCell, x: float, y0: float, y1: float, w: float = 0.34, tech=gf180) -> None:
    hw = round(w / 2.0, 3)
    x = analog.snap_grid(x, tech.GRID)
    analog.box(
        c,
        x - hw,
        analog.snap_grid(min(y0, y1), tech.GRID) - hw,
        x + hw,
        analog.snap_grid(max(y0, y1), tech.GRID) + hw,
        tech.LAYER.metal2,
    )


def _drop_pg_via_stack(c: kf.DKCell, cx: float, cy: float, tech=gf180) -> None:
    """Drop stacked Via1 + Metal2 landing pad + Via2 connecting Metal1 rail to Metal3 PG stripe."""
    cx = analog.snap_grid(cx, tech.GRID)
    cy = analog.snap_grid(cy, tech.GRID)
    analog.box(c, cx - 0.13, cy - 0.13, cx + 0.13, cy + 0.13, tech.LAYER.via1)
    analog.box(c, cx - 0.28, cy - 0.28, cx + 0.28, cy + 0.28, tech.LAYER.metal2)
    analog.box(c, cx - 0.13, cy - 0.13, cx + 0.13, cy + 0.13, tech.LAYER.via2)


def _filler_sequence(width_um: float, tech=gf180) -> list[str]:
    """Decompose an exact multiple of `SITE_W` into GF180MCU `fill_{8,4,2,1}` cells."""
    sites = int(round(width_um / tech.SITE_W))
    assert abs(sites * tech.SITE_W - width_um) < 1e-4, f"Off-site filler width: {width_um}"
    out: list[str] = []
    for n_sites, cname in (
        (8, tech.FILL_8_CELL),
        (4, tech.FILL_4_CELL),
        (2, tech.FILL_2_CELL),
        (1, tech.FILL_1_CELL),
    ):
        while sites >= n_sites:
            out.append(cname)
            sites -= n_sites
    return out


def _place_stdcell_row(
    cell: kf.DKCell,
    x0: float,
    y: float,
    orient: str,
    specs: list[tuple[str | None, str]],
    *,
    pdk_root: Path | None = None,
    require_pdk: bool = False,
    tech=gf180,
) -> tuple[dict[str, tuple[float, float, str, str]], float]:
    """Place a contiguous row of stdcells starting at `(x0, y)`, returning `(placed_map, x_end)`."""
    placed: dict[str, tuple[float, float, str, str]] = {}
    cur_x = round(x0, 3)
    for inst_name, cname in specs:
        info = tech.STDCELL_INFO[cname]
        tech.copy_stdcell_shapes(
            cell,
            cname,
            cur_x,
            y,
            orient=orient,
            pdk_root=pdk_root,
            require_pdk=require_pdk,
        )
        if inst_name is not None:
            placed[inst_name] = (cur_x, y, orient, cname)
        cur_x = round(cur_x + info.width, 3)
    return placed, cur_x


def _pin_rect_global(
    placed: dict[str, tuple[float, float, str, str]],
    inst: str,
    pin: str,
    tech=gf180,
) -> tuple[float, float, float, float]:
    x, y, orient, cname = placed[inst]
    local_rect = tech.STDCELL_INFO[cname].pins[pin]
    return tech.transform_rect(local_rect, x, y, orient=orient, height=tech.ROW_H)


def _rect_center(rect: tuple[float, float, float, float]) -> tuple[float, float]:
    return (
        analog.snap_grid(0.5 * (rect[0] + rect[2])),
        analog.snap_grid(0.5 * (rect[1] + rect[3])),
    )


def _build_adc_schematic_spice(
    *,
    bits: int,
    cell_name: str,
    pins: list[str],
    l_1r: float,
    l_2r: float,
    w: float,
    tech=gf180,
) -> str:
    """Emit canonical LVS & ngspice `.SUBCKT` for self-contained `sc_adc_ramp_1ch_{4,8}b`."""
    lines = [
        f"* Self-contained {bits}-bit resistive-summing ramp ADC channel macro ({cell_name})",
        f".SUBCKT {cell_name} {' '.join(pins)}",
    ]
    if bits == BITS_8:
        lines.append(f"X_TIEL term_tie VDD VDD VSS VSS {tech.TIEL_CELL}")
        lines.append(f"X_TERM term_tie term_drv VDD VDD VSS VSS {tech.CLKBUF_20_CELL}")
        for b in range(bits):
            lines.append(f"X_PRE{b} step[{b}] pre_drv_{b} VDD VDD VSS VSS {CLKINV_4_CELL}")
            lines.append(f"X_B{b} pre_drv_{b} in_drv_{b} VDD VDD VSS VSS {tech.CLKBUF_20_CELL}")
    else:
        lines.append(f"X_TIEH term_tie VDD VDD VSS VSS {tech.TIEH_CELL}")
        lines.append(f"X_TERM term_tie term_drv VDD VDD VSS VSS {tech.CLKINV_12_CELL}")
        for b in range(bits):
            lines.append(f"X_I{b} step[{b}] in_drv_{b} VDD VDD VSS VSS {tech.CLKINV_12_CELL}")

    # Summing R-2R poly resistor ladder (exact 1:1 match with `dac.r2r_schematic(..., sum_res=True)`).
    lines.append(f"RR_term_0 term_drv n_term_mid VSS {tech.RES_MODEL} W={w}e-6 L={l_2r}e-6")
    lines.append(f"RR_term_1 n_term_mid tap_0 VSS {tech.RES_MODEL} W={w}e-6 L={l_2r}e-6")
    for b in range(bits):
        tap = "vsum" if b == bits - 1 else f"tap_{b}"
        lines.append(
            f"RR_r2r_{b}_0 in_drv_{b} n_b{b}_mid VSS {tech.RES_MODEL} W={w}e-6 L={l_2r}e-6"
        )
        lines.append(f"RR_r2r_{b}_1 n_b{b}_mid {tap} VSS {tech.RES_MODEL} W={w}e-6 L={l_2r}e-6")
        if b < bits - 1:
            nxt = "vsum" if b == bits - 2 else f"tap_{b + 1}"
            lines.append(f"RR_r2r_{b}_2 {tap} {nxt} VSS {tech.RES_MODEL} W={w}e-6 L={l_1r}e-6")
        else:
            lines.append(f"RR_r2r_{b}_2 vsum adc_in VSS {tech.RES_MODEL} W={w}e-6 L={l_1r}e-6")

    lines.append(f"X_TIEL_C cmp_lo VDD VDD VSS VSS {tech.TIEL_CELL}")
    lines.append(f"X_CMP vsum vsum cmp_lo cmp_raw VDD VDD VSS VSS {tech.AOI21_1_CELL}")
    if bits == BITS_8:
        lines.append(f"X_INV_CMP cmp_raw cmp_mid VDD VDD VSS VSS {tech.INV_1_CELL}")
        lines.append(f"X_POST cmp_mid cmp VDD VDD VSS VSS {BUF_2_CELL}")
    else:
        lines.append(f"X_POST cmp_raw cmp VDD VDD VSS VSS {tech.INV_1_CELL}")
    lines.extend([f".ENDS {cell_name}", ""])
    return "\n".join(lines)


def build_adc(
    l_1r: float | None = None,
    l_2r: float | None = None,
    w: float | None = None,
    *,
    bits: int = BITS,
    name: str | None = None,
    pdk_root: Path | None = None,
    require_pdk: bool = False,
    tech=gf180,
) -> tuple[str, kf.DKCell, list[str]]:
    """Build self-contained 4-bit or 8-bit ramp ADC macro `(spice_text, cell, pins)`.

    Places active GF180MCU stdcells (drivers + comparator + endcaps/welltaps + fillers) on the left
    in `bits + 2` alternating `N`/`FS` rows aligned 1:1 with the `ppolyf_u_1k_6p0` summing R-2R
    ladder on the right (`y_pitch = 3.92 um = ROW_H`), routes all internal nets deterministically
    on Metal2, and straps `VDD`/`VSS` on horizontal Metal3 power bars spanning the full macro width.
    """
    default_name, _, default_l1r, default_l2r, default_w, pins = _adc_defaults(bits)
    cell_name = default_name if name is None else name
    resolved_l1r = default_l1r if l_1r is None else l_1r
    resolved_l2r = default_l2r if l_2r is None else l_2r
    resolved_w = default_w if w is None else w

    x_pad = tech.SITE_W  # 0.56 um (> 0.43 um stdcell well/dualgate overhang)
    y_pad = tech.SITE_W  # 0.56 um
    n_rows = bits + 2  # row 0 = term, rows 1..bits = step[0..bits-1], row bits+1 = comparator
    sc_w = 43.68 if bits == BITS_8 else 19.04
    x_lad = round(x_pad + sc_w + 2.80, 3)  # 2.37 um clean gap between stdcell & ladder dualgate
    y_lad_margin = round(y_pad + tech.ROW_H / 2.0, 3)  # 2.52 um (exact centerline of row 0)

    # 1. Build passive summing R-2R ladder on `y_pitch = ROW_H` aligned 1:1 to driver rows.
    s_lad, rows_meta = dac.r2r_schematic(
        name=f"{cell_name}_lad",
        bits=bits,
        l_1r=resolved_l1r,
        l_2r=resolved_l2r,
        w=resolved_w,
        sum_res=True,
        y_pitch=tech.ROW_H,
        x_margin=x_lad,
        y_margin=y_lad_margin,
        tech=tech,
    )
    lad_cell = s_lad.create_cell(
        kf.DKCell,
        routing_strategies={
            "m1_strap": dac.macro.route_m1_strap,
            "m1_spine": dac.macro.route_m1_spine,
        },
    )
    for x0, x1, y in rows_meta:
        tech.add_hres_row_guard(lad_cell, x0, x1, y, w=resolved_w)
    lad_ports = {p.name: (round(p.dx, 3), round(p.dy, 3)) for p in lad_cell.ports}
    lad_cell.flatten()

    max_x1 = max(x1 for _, x1, _ in rows_meta)
    width = round(math.ceil((max_x1 + 0.84) / tech.SITE_W) * tech.SITE_W, 3)
    if bits == BITS and width < 50.40:
        width = 50.40  # 90 sites: clears Tiny Tapeout 38.87 um M4 PDN pitch with margin
    height = round(2 * y_pad + n_rows * tech.ROW_H, 3)

    # 2. Assemble top macro cell and copy flattened ladder shapes into it.
    cell = kf.DKCell(name=cell_name)
    src_ly = lad_cell.kcl.layout
    dst_ly = cell.kcl.layout
    for src_li in src_ly.layer_indexes():
        info = src_ly.get_info(src_li)
        if (info.layer, info.datatype) == (0, 0):
            continue
        shapes = lad_cell.kdb_cell.shapes(src_li)
        if shapes.is_empty():
            continue
        dst_li = dst_ly.layer(info.layer, info.datatype)
        dst_shapes = cell.kdb_cell.shapes(dst_li)
        for sh in shapes.each():
            dst_shapes.insert(sh)

    # 3. Place stdcell rows on the left (alternating N / FS so adjacent rows share VDD/VSS M1 rails).
    placed: dict[str, tuple[float, float, str, str]] = {}
    x_vss_spine = round(x_pad + 0.56, 3)  # left endcap center (1.12 um)
    x_vdd_spine = round(width - 1.12, 3)  # right margin clear of ladder/adc_in
    vss_via_xs: list[float] = [x_vss_spine]
    vdd_via_xs: list[float] = []
    if bits == BITS_8:
        mid_tap_x = round(x_pad + 1.12 + 5.60 + 0.56, 3)  # filltie column center (7.84)
        vss_via_xs.append(mid_tap_x)
        vdd_via_xs.append(mid_tap_x)
    else:
        vdd_via_xs.append(round(x_pad + 1.12 + 1.12, 3))  # 2.80 um (clear on odd VDD rails)
    right_endcap_x = round(x_pad + sc_w - 0.56, 3)
    vss_via_xs.append(right_endcap_x)
    vdd_via_xs.append(right_endcap_x)

    for r in range(n_rows):
        ry = round(y_pad + r * tech.ROW_H, 3)
        orient = "FS" if (r % 2 == 1) else "N"
        if bits == BITS_8:
            if r == 0:
                row_specs: list[tuple[str | None, str]] = [
                    (None, tech.ENDCAP_CELL),
                    (None, tech.FILL_4_CELL),
                    (None, tech.FILL_2_CELL),
                    ("u_tiel", tech.TIEL_CELL),
                    (None, tech.FILLTIE_CELL),
                    ("u_term", tech.CLKBUF_20_CELL),
                    (None, tech.ENDCAP_CELL),
                ]
            elif r <= bits:
                b = r - 1
                row_specs = [
                    (None, tech.ENDCAP_CELL),
                    (f"u_pre_{b}", CLKINV_4_CELL),
                    (None, tech.FILLTIE_CELL),
                    (f"u_buf_{b}", tech.CLKBUF_20_CELL),
                    (None, tech.ENDCAP_CELL),
                ]
            else:
                # Row 9 (FS): comparator trio + tiel + welltaps spaced <= 18 um.
                prefix_specs: list[tuple[str | None, str]] = [
                    (None, tech.ENDCAP_CELL),
                    *[(None, f) for f in _filler_sequence(5.60, tech=tech)],
                    (None, tech.FILLTIE_CELL),
                    *[(None, f) for f in _filler_sequence(7.28, tech=tech)],
                    ("u_post", BUF_2_CELL),
                    ("u_inv_cmp", tech.INV_1_CELL),
                    ("u_cmp", tech.AOI21_1_CELL),
                    ("u_tiel_cmp", tech.TIEL_CELL),
                    (None, tech.FILLTIE_CELL),
                ]
                used_w = sum(tech.STDCELL_INFO[c].width for _, c in prefix_specs) + 1.12
                rem_w = round(sc_w - used_w, 3)
                assert rem_w >= 0.0, f"8-bit comparator row overflow: {rem_w}"
                row_specs = [
                    *prefix_specs,
                    *[(None, f) for f in _filler_sequence(rem_w, tech=tech)],
                    (None, tech.ENDCAP_CELL),
                ]
        else:
            if r == 0:
                row_specs = [
                    (None, tech.ENDCAP_CELL),
                    ("u_tieh", tech.TIEH_CELL),
                    ("u_term", tech.CLKINV_12_CELL),
                    (None, tech.ENDCAP_CELL),
                ]
            elif r <= bits:
                b = r - 1
                row_specs = [
                    (None, tech.ENDCAP_CELL),
                    (None, tech.FILL_4_CELL),
                    (f"u_inv_{b}", tech.CLKINV_12_CELL),
                    (None, tech.ENDCAP_CELL),
                ]
            else:
                # Row 5 (FS): u_post (inv_1) + u_cmp (aoi21_1) + u_tiel (tiel).
                prefix_specs = [
                    (None, tech.ENDCAP_CELL),
                    (None, tech.FILL_4_CELL),
                    ("u_post", tech.INV_1_CELL),
                    ("u_cmp", tech.AOI21_1_CELL),
                    ("u_tiel_cmp", tech.TIEL_CELL),
                ]
                used_w = sum(tech.STDCELL_INFO[c].width for _, c in prefix_specs) + 1.12
                rem_w = round(sc_w - used_w, 3)
                assert rem_w >= 0.0, f"4-bit comparator row overflow: {rem_w}"
                row_specs = [
                    *prefix_specs,
                    *[(None, f) for f in _filler_sequence(rem_w, tech=tech)],
                    (None, tech.ENDCAP_CELL),
                ]

        row_placed, row_x1 = _place_stdcell_row(
            cell,
            x_pad,
            ry,
            orient,
            row_specs,
            pdk_root=pdk_root,
            require_pdk=require_pdk,
            tech=tech,
        )
        assert abs(row_x1 - (x_pad + sc_w)) < 1e-4, (
            f"Row {r} width mismatch: {row_x1 - x_pad:.3f} != {sc_w:.3f}"
        )
        placed.update(row_placed)

    # 4. Horizontal Metal3 VDD/VSS power stripes spanning the full macro width at every row boundary,
    #    stitched into single continuous VSS and VDD nets by vertical Metal2 spines at the left
    #    endcap (VSS) and right margin (VDD) for clean KLayout LVS and Magic PEX extraction.
    m3_x0 = round(x_pad + 0.28, 3)  # 0.84 um (clears left pr_bndry by > 0.8 um)
    m3_x1 = round(width - 0.84, 3)
    m3_hw = 0.40  # 0.80 um wide Metal3 power stripes (3.12 um edge-to-edge gap between rails)
    vdd_rects: list[tuple[float, float, float, float]] = []
    vss_rects: list[tuple[float, float, float, float]] = []
    vdd_ys: list[float] = []
    vss_ys: list[float] = []
    for k in range(n_rows + 1):
        y_rail = round(y_pad + k * tech.ROW_H, 3)
        is_vdd = (k % 2) == 1
        rect = (m3_x0, round(y_rail - m3_hw, 3), m3_x1, round(y_rail + m3_hw, 3))
        analog.box(cell, *rect, tech.LAYER.metal3)
        if is_vdd:
            vdd_ys.append(y_rail)
            for vx in vdd_via_xs:
                _drop_pg_via_stack(cell, vx, y_rail, tech=tech)
            # Via2 + Metal2 pad on right margin to stitch all odd VDD M3 stripes vertically.
            analog.box(
                cell,
                x_vdd_spine - 0.13,
                y_rail - 0.13,
                x_vdd_spine + 0.13,
                y_rail + 0.13,
                tech.LAYER.via2,
            )
            analog.box(
                cell,
                x_vdd_spine - 0.28,
                y_rail - 0.28,
                x_vdd_spine + 0.28,
                y_rail + 0.28,
                tech.LAYER.metal2,
            )
        else:
            vss_ys.append(y_rail)
            for vx in vss_via_xs:
                _drop_pg_via_stack(cell, vx, y_rail, tech=tech)
        pg_name = "VDD" if is_vdd else "VSS"
        (vdd_rects if is_vdd else vss_rects).append(rect)
        analog.add_label(
            cell, pg_name, round(0.5 * (m3_x0 + m3_x1), 3), y_rail, tech.LAYER.metal3_label
        )
    analog.add_label(cell, "VDD", vdd_via_xs[-1], vdd_ys[0], tech.LAYER.metal1_label)
    analog.add_label(cell, "VSS", vss_via_xs[0], vss_ys[0], tech.LAYER.metal1_label)
    _m2_vbar(cell, x_vss_spine, min(vss_ys), max(vss_ys), w=0.44, tech=tech)
    _m2_vbar(cell, x_vdd_spine, min(vdd_ys), max(vdd_ys), w=0.44, tech=tech)

    # 5. Deterministic internal Metal2 routing + external Metal2 signal pins.
    # 5a. Row 0 tie -> term driver input.
    if bits == BITS_8:
        tx, ty = _rect_center(_pin_rect_global(placed, "u_tiel", "ZN", tech=tech))
        ix_r = _pin_rect_global(placed, "u_term", "I", tech=tech)
        ix, iy = analog.snap_grid(ix_r[0] + 0.56), _rect_center(ix_r)[1]
        _drop_via1(cell, tx, ty, tech=tech)
        _drop_via1(cell, ix, iy, tech=tech)
        _m2_vbar(cell, tx, ty, iy, tech=tech)
        _m2_hbar(cell, tx, ix, iy, tech=tech)
    else:
        tx, ty = _rect_center(_pin_rect_global(placed, "u_tieh", "Z", tech=tech))
        ix_r = _pin_rect_global(placed, "u_term", "I", tech=tech)
        ix, iy = analog.snap_grid(ix_r[0] + 0.56), _rect_center(ix_r)[1]
        _drop_via1(cell, tx, ty, tech=tech)
        _drop_via1(cell, ix, iy, tech=tech)
        _m2_vbar(cell, tx, ty, iy, tech=tech)
        _m2_hbar(cell, tx, ix, iy, tech=tech)

    # 5b. Rows 0..bits: driver outputs -> straight horizontal Metal2 straps into R-2R ladder r0.
    drv_out_pin = "Z" if bits == BITS_8 else "ZN"
    for r in range(bits + 1):
        drv_inst = (
            "u_term" if r == 0 else (f"u_buf_{r - 1}" if bits == BITS_8 else f"u_inv_{r - 1}")
        )
        lad_name = "term" if r == 0 else f"in[{r - 1}]"
        out_rect = _pin_rect_global(placed, drv_inst, drv_out_pin, tech=tech)
        lad_x, lad_y = lad_ports[lad_name]
        # Drop multi-via array near right end of driver output bar for < 2 Ohm internal resistance.
        vy = _rect_center(out_rect)[1]
        vx_hi = analog.snap_grid(out_rect[2] - 0.56)
        n_vias = 3 if bits == BITS_8 else 2
        vxs = [analog.snap_grid(vx_hi - k * 0.56) for k in range(n_vias)]
        for vx in vxs:
            _drop_via1(cell, vx, vy, m2_hw=0.22, m2_hh=0.22, tech=tech)
        # Solid Metal2 landing pad across all driver vias and lad_y (zero M2.2a same-net notch).
        analog.box(
            cell,
            analog.snap_grid(min(vxs) - 0.22, tech.GRID),
            analog.snap_grid(min(vy - 0.22, lad_y - 0.28), tech.GRID),
            analog.snap_grid(vx_hi + 0.28, tech.GRID),
            analog.snap_grid(max(vy + 0.22, lad_y + 0.28), tech.GRID),
            tech.LAYER.metal2,
        )
        _m2_hbar(cell, vx_hi, lad_x, lad_y, w=0.56, tech=tech)
        _drop_via1(cell, lad_x, lad_y, add_m1=True, m2_hw=0.28, m2_hh=0.28, tech=tech)

    # 5c. Rows 1..bits: step[b] external pins (and 8-bit pre-inverter -> clkbuf_20 jumper).
    step_gate_area = (
        tech.STDCELL_INFO[CLKINV_4_CELL].antenna_gate["I"]
        if bits == BITS_8
        else tech.STDCELL_INFO[tech.CLKINV_12_CELL].antenna_gate["I"]
    )
    step_cap_pf = _CAP_CLKINV_4_IN if bits == BITS_8 else _CAP_CLKINV_12_IN
    for b in range(bits):
        in_inst = f"u_pre_{b}" if bits == BITS_8 else f"u_inv_{b}"
        in_rect = _pin_rect_global(placed, in_inst, "I", tech=tech)
        px = analog.snap_grid(
            round((0.5 * (in_rect[0] + in_rect[2])) / tech.SITE_W) * tech.SITE_W, tech.GRID
        )
        # Keep pin center strictly inside the M1 input bar for clean Via1 landing.
        px = max(analog.snap_grid(in_rect[0] + 0.28), min(analog.snap_grid(in_rect[2] - 0.28), px))
        py = _rect_center(in_rect)[1]
        _drop_via1(cell, px, py, tech=tech)
        p_step = cell.create_port(
            name=f"step[{b}]",
            center=(px, py),
            width=0.56,
            orientation=180,
            layer=tech.LAYER.metal2,
            port_type="electrical",
        )
        analog.add_m2_pin(
            cell,
            p_step,
            "INPUT",
            analog=False,
            tech=tech,
            draw_via1=False,
            antenna_gate_area=step_gate_area,
            cap_pf=step_cap_pf,
        )
        analog.add_label(cell, p_step.name, px, py, tech.LAYER.metal1_label)

        if bits == BITS_8:
            pre_zn = _pin_rect_global(placed, f"u_pre_{b}", "ZN", tech=tech)
            buf_i = _pin_rect_global(placed, f"u_buf_{b}", "I", tech=tech)
            x1, y1 = _rect_center(pre_zn)
            x2 = analog.snap_grid(buf_i[0] + 0.56)
            y2 = _rect_center(buf_i)[1]
            _drop_via1(cell, x1, y1, tech=tech)
            _drop_via1(cell, x2, y2, tech=tech)
            _m2_vbar(cell, x1, y1, y2, tech=tech)
            _m2_hbar(cell, x1, x2, y2, tech=tech)

    # 5d. Comparator row (Row bits + 1, FS): vsum, cmp_lo, cmp_raw, (cmp_mid), and external cmp pin.
    cmp_row_y = round(y_pad + (bits + 1) * tech.ROW_H, 3)
    vsum_track_y = analog.snap_grid(cmp_row_y + 0.89)  # 0.44 um clear above rail M2 pad
    a2_x, a2_y = _rect_center(_pin_rect_global(placed, "u_cmp", "A2", tech=tech))
    a1_x, a1_y = _rect_center(_pin_rect_global(placed, "u_cmp", "A1", tech=tech))
    b_x, b_y = _rect_center(_pin_rect_global(placed, "u_cmp", "B", tech=tech))
    zn_rect = _pin_rect_global(placed, "u_cmp", "ZN", tech=tech)
    zn_x = _rect_center(zn_rect)[0]
    tiel_x, tiel_y = _rect_center(_pin_rect_global(placed, "u_tiel_cmp", "ZN", tech=tech))
    out_x, out_y = lad_ports["out"]

    # Net vsum: ladder `out` -> lower Y track -> u_cmp.A1 & u_cmp.A2
    _drop_via1(cell, out_x, out_y, add_m1=True, m2_hw=0.22, m2_hh=0.22, tech=tech)
    _drop_via1(cell, a1_x, a1_y, tech=tech)
    _drop_via1(cell, a2_x, a2_y, tech=tech)
    _m2_vbar(cell, out_x, out_y, vsum_track_y, w=0.44, tech=tech)
    _m2_hbar(cell, a2_x, out_x, vsum_track_y, w=0.34, tech=tech)
    _m2_vbar(cell, a1_x, vsum_track_y, a1_y, w=0.34, tech=tech)
    _m2_vbar(cell, a2_x, vsum_track_y, a2_y, w=0.34, tech=tech)

    # Net cmp_lo: u_tiel_cmp.ZN -> u_cmp.B
    _drop_via1(cell, tiel_x, tiel_y, tech=tech)
    _drop_via1(cell, b_x, b_y, tech=tech)
    _m2_vbar(cell, tiel_x, tiel_y, b_y, tech=tech)
    _m2_hbar(cell, b_x, tiel_x, b_y, tech=tech)

    if bits == BITS_8:
        inv_i_rect = _pin_rect_global(placed, "u_inv_cmp", "I", tech=tech)
        inv_zn_rect = _pin_rect_global(placed, "u_inv_cmp", "ZN", tech=tech)
        post_i_x, post_i_y = _rect_center(_pin_rect_global(placed, "u_post", "I", tech=tech))
        post_z_rect = _pin_rect_global(placed, "u_post", "Z", tech=tech)
        post_z_x = _rect_center(post_z_rect)[0]

        # Net cmp_raw: u_cmp.ZN (upper end, 0.50 um clear above u_cmp.A2) -> u_inv_cmp.I
        inv_i_x = _rect_center(inv_i_rect)[0]
        raw_y = analog.snap_grid(cmp_row_y + 2.84)
        inv_i_y = analog.snap_grid(cmp_row_y + 2.40)
        _drop_via1(cell, zn_x, raw_y, tech=tech)
        _drop_via1(cell, inv_i_x, inv_i_y, tech=tech)
        _m2_hbar(cell, inv_i_x, zn_x, raw_y, w=0.38, tech=tech)
        _m2_vbar(cell, inv_i_x, inv_i_y, raw_y, w=0.38, tech=tech)

        # Net cmp_mid: u_inv_cmp.ZN (lower end) -> lower Y track (clear below cmp pin) -> u_post.I
        inv_zn_x = _rect_center(inv_zn_rect)[0]
        mid_y = analog.snap_grid(cmp_row_y + 0.78)
        _drop_via1(cell, inv_zn_x, mid_y, tech=tech)
        _drop_via1(cell, post_i_x, post_i_y, tech=tech)
        _m2_hbar(cell, post_i_x, inv_zn_x, mid_y, tech=tech)
        _m2_vbar(cell, post_i_x, mid_y, post_i_y, tech=tech)

        # External pin `cmp`: pad [y+1.32, y+2.12] clears cmp_mid [y+0.61, y+0.95] by 0.37 um
        # while Via1 at y+1.54 lands cleanly inside u_post.Z [y+1.22, y+1.71].
        cmp_x = post_z_x
        cmp_y = analog.snap_grid(cmp_row_y + 1.72)
        cmp_via_y = analog.snap_grid(cmp_row_y + 1.54)
        _drop_via1(cell, cmp_x, cmp_via_y, tech=tech)
        cmp_diff_area = tech.STDCELL_INFO[BUF_2_CELL].antenna_diff["Z"]
        cmp_max_cap = _MAX_CAP_BUF_2_OUT
        cmp_m1_label_xy = (cmp_x, cmp_via_y)
    else:
        post_i_rect = _pin_rect_global(placed, "u_post", "I", tech=tech)
        post_zn_rect = _pin_rect_global(placed, "u_post", "ZN", tech=tech)

        # Net cmp_raw: u_cmp.ZN (upper end) -> upper Y track -> u_post.I
        raw_y = analog.snap_grid(cmp_row_y + 2.79)
        post_i_x = _rect_center(post_i_rect)[0]
        post_i_y = analog.snap_grid(min(post_i_rect[3] - 0.25, raw_y))
        _drop_via1(cell, zn_x, raw_y, tech=tech)
        _drop_via1(cell, post_i_x, post_i_y, tech=tech)
        _m2_hbar(cell, post_i_x, zn_x, raw_y, tech=tech)
        _m2_vbar(cell, post_i_x, post_i_y, raw_y, tech=tech)

        # External pin `cmp`: tap u_post.ZN at lower end and jog left onto 0.56 grid over fill_4
        post_zn_x = _rect_center(post_zn_rect)[0]
        post_zn_y = analog.snap_grid(cmp_row_y + 1.04)
        cmp_x = analog.snap_grid(round((x_pad + 1.12 + 1.12) / tech.SITE_W) * tech.SITE_W)  # 2.80
        cmp_y = analog.snap_grid(cmp_row_y + 1.40)
        _drop_via1(cell, post_zn_x, post_zn_y, tech=tech)
        _m2_hbar(cell, cmp_x, post_zn_x, post_zn_y, tech=tech)
        _m2_vbar(cell, cmp_x, post_zn_y, cmp_y, tech=tech)
        cmp_diff_area = tech.STDCELL_INFO[tech.INV_1_CELL].antenna_diff["ZN"]
        cmp_max_cap = _MAX_CAP_INV_1_OUT
        cmp_m1_label_xy = (post_zn_x, post_zn_y)

    cmp_delay_ns, cmp_tran_ns = _CMP_ARC_8B if bits == BITS_8 else _CMP_ARC_4B
    cmp_timing_arcs = [
        {
            "related_pin": f"step[{b}]",
            "timing_sense": "negative_unate",
            "timing_type": "combinational",
            "cell_rise": cmp_delay_ns,
            "cell_fall": cmp_delay_ns,
            "rise_transition": cmp_tran_ns,
            "fall_transition": cmp_tran_ns,
        }
        for b in range(bits - 1, -1, -1)
    ]
    p_cmp = cell.create_port(
        name="cmp",
        center=(cmp_x, cmp_y),
        width=0.56,
        orientation=180,
        layer=tech.LAYER.metal2,
        port_type="electrical",
    )
    analog.add_m2_pin(
        cell,
        p_cmp,
        "OUTPUT",
        analog=False,
        tech=tech,
        draw_via1=False,
        antenna_diff_area=cmp_diff_area,
        max_cap_pf=cmp_max_cap,
        max_tran_ns=_MAX_TRAN_CMP_NS,
        timing_arcs=cmp_timing_arcs,
    )
    analog.add_label(cell, "cmp", cmp_m1_label_xy[0], cmp_m1_label_xy[1], tech.LAYER.metal1_label)

    # 5e. External analog pin `adc_in` on ladder `sum_in` (poly resistor on STI -> 0 antenna area).
    sum_x, sum_y = lad_ports["sum_in"]
    p_adc_in = cell.create_port(
        name="adc_in",
        center=(sum_x, sum_y),
        width=0.56,
        orientation=0,
        layer=tech.LAYER.metal2,
        port_type="electrical",
    )
    analog.add_m2_pin(
        cell,
        p_adc_in,
        "INPUT",
        analog=True,
        tech=tech,
        draw_via1=True,
        antenna_gate_area=0.0,
        cap_pf=_CAP_ADC_IN_8B if bits == BITS_8 else _CAP_ADC_IN_4B,
    )

    analog.box(cell, 0.0, 0.0, width, height, tech.LAYER.pr_bndry)
    cell.info["width"] = width
    cell.info["height"] = height
    cell.info["area"] = width * height
    cell.info["adc_in_pin"] = (sum_x, sum_y)
    cell.info["pg_pins"] = [
        {"name": "VDD", "use": "POWER", "layer": "Metal3", "rects": vdd_rects},
        {"name": "VSS", "use": "GROUND", "layer": "Metal3", "rects": vss_rects},
    ]
    cell.info["lef_pin_order"] = list(pins)
    cell.flatten()

    spice_text = _build_adc_schematic_spice(
        bits=bits,
        cell_name=cell_name,
        pins=pins,
        l_1r=resolved_l1r,
        l_2r=resolved_l2r,
        w=resolved_w,
        tech=tech,
    )
    return spice_text, cell, pins


def find_spice(
    explicit: Path | None = None,
    prefer_pex: bool = True,
    *,
    bits: int = BITS,
) -> Path | None:
    """Locate the generated self-contained `sc_adc_ramp_1ch_{4,8}b` SPICE netlist (preferring PEX)."""
    cell_name = _adc_defaults(bits)[0]
    candidates: list[Path] = []
    if explicit is not None:
        candidates.append(Path(explicit))
    env_var = "ADC_R2R_8B_SPICE" if bits == BITS_8 else "ADC_R2R_SPICE"
    env_path = os.environ.get(env_var)
    if env_path:
        candidates.append(Path(env_path))
    suffixes = (".pex.spice", ".spice") if prefer_pex else (".spice", ".pex.spice")
    for suf in suffixes:
        candidates.append(REPO_ROOT / "gen/adc" / f"{cell_name}{suf}")
    for path in candidates:
        if path.is_file():
            return path
    return None


def check_adc_parasitics(
    spef_path: Path,
    channels: int = CHANNELS,
    bits: int = BITS,
    max_in_r_ohm: float | None = None,
    max_in_c_pf: float = 5.0,
    in_nets: tuple[str, ...] | list[str] | None = None,
) -> AdcSpefCheckResult:
    """Verify post-PnR `ua`/`adc_in` external routing R/C into self-contained ADC macros.

    Internal driver (`term_drv`, `in_drv[*]`) and comparator (`vsum`) metal now lives inside the
    hardened `sc_adc_ramp_1ch_{4,8}b` macro and is extracted directly by single-cell Magic PEX.
    """
    resolved_max_in_r = (200.0 if bits >= 8 else 500.0) if max_in_r_ohm is None else max_in_r_ohm

    violations: list[str] = []
    if in_nets is not None:
        if len(in_nets) != channels:
            return AdcSpefCheckResult(
                spef_path=spef_path,
                channels={},
                violations=(f"in_nets length {len(in_nets)} != channels {channels}",),
            )
        candidate_in_nets = set(in_nets)
        prefixes_to_check: tuple[str, ...] = ()
    else:
        prefixes_to_check = ("ua", "adc_in")
        candidate_in_nets = {f"{pfx}[{ch}]" for pfx in prefixes_to_check for ch in range(channels)}

    parsed = analog.parse_spef_net_rc(spef_path, net_names=candidate_in_nets)

    if in_nets is not None:
        resolved_in_nets = list(in_nets)
    else:
        resolved_prefix = next(
            (
                pfx
                for pfx in prefixes_to_check
                if all(f"{pfx}[{ch}]" in parsed for ch in range(channels))
            ),
            prefixes_to_check[0],
        )
        resolved_in_nets = [f"{resolved_prefix}[{ch}]" for ch in range(channels)]
    missing_in = [name for name in resolved_in_nets if name not in parsed]
    if missing_in:
        violations.append(f"{spef_path}: missing analog ADC input net(s) in SPEF: {missing_in}")
        return AdcSpefCheckResult(spef_path=spef_path, channels={}, violations=tuple(violations))

    by_ch: dict[int, AdcChannelParasitics] = {}
    for ch, in_name in enumerate(resolved_in_nets):
        in_r, in_c = parsed[in_name]
        if in_r >= resolved_max_in_r:
            violations.append(
                f"{spef_path}: {in_name} routing R={in_r:.2f} Ohm >= {resolved_max_in_r:.1f} Ohm"
            )
        if in_c >= max_in_c_pf:
            violations.append(
                f"{spef_path}: {in_name} routing C={in_c:.4f} pF >= {max_in_c_pf:.2f} pF"
            )
        by_ch[ch] = AdcChannelParasitics(in_rc=(in_r, in_c), in_net=in_name)
    return AdcSpefCheckResult(spef_path=spef_path, channels=by_ch, violations=tuple(violations))


def format_parasitics_summary(parasitics: dict[int, AdcChannelParasitics]) -> str:
    """Format a compact one-line summary of per-channel external ADC SPEF parasitics."""
    parts: list[str] = []
    for ch, p in sorted(parasitics.items()):
        label = p.in_net or f"ua[{ch}]"
        in_r, in_c = p.in_rc
        parts.append(f"{label}={in_r:.1f}Ohm/{in_c:.3f}pF")
    return ", ".join(parts)


# ---------------------------------------------------------------------------
# AMS & Eurorack d_cosim SPICE wrappers (wrapping self-contained macro directly)
# ---------------------------------------------------------------------------


def _subckt_lines(
    bits: int,
    subckt: str,
    cell_name: str,
    in_rc: tuple[float, float] = (0.0, 0.0),
) -> list[str]:
    """Emit AMS `.subckt` wrapping self-contained `sc_adc_ramp_1ch_{4,8}b` + external pad/route RC."""
    step_pins = " ".join(f"step{b}" for b in range(bits))
    step_msb = " ".join(f"step{b}" for b in range(bits - 1, -1, -1))
    lines = [f".subckt {subckt} {step_pins} cmp adc_in sum_in vdd vss"]

    in_r, in_c = in_rc
    sum_in_node = "adc_in"
    if TT_MUX_R_OHM > 0:
        lines.append(f"R_MUX adc_in ua_pad {TT_MUX_R_OHM}")
        sum_in_node = "ua_pad"
    if TT_PAD_C_PF > 0:
        lines.append(f"C_PAD {sum_in_node} vss {TT_PAD_C_PF}p")
    if in_r > 0.0:
        lines.append(f"R_IN_ROUTE {sum_in_node} sum_in_int {in_r:.4f}")
        sum_in_node = "sum_in_int"
    if in_c > 0.0:
        lines.append(f"C_IN_ROUTE {sum_in_node} vss {in_c:.6f}p")

    lines.append(f"R_SUM_PROBE {sum_in_node} sum_in 1m")
    lines.append(f"XADC vdd vss {step_msb} sum_in cmp {cell_name}")
    lines.append(f".ends {subckt}")
    return lines


def export_ams_spice(
    adc_ng_spice: Path,
    bits: int = BITS,
    subckt: str | None = None,
    cell_name: str | None = None,
    route_rc: dict[int, AdcChannelParasitics] | None = None,
) -> str:
    """Return ngspice `.subckt` wrapper for 4-bit or 8-bit self-contained ADC AMS co-simulation."""
    default_cell, default_subckt = _adc_defaults(bits)[:2]
    resolved_subckt = default_subckt if subckt is None else subckt
    resolved_cell = default_cell if cell_name is None else cell_name
    lines = [
        f"* cocotbext-ams ADC wrapper: self-contained {resolved_cell} + external pad/route RC",
        f".include {adc_ng_spice.resolve()}",
        "",
        *_subckt_lines(bits=bits, subckt=resolved_subckt, cell_name=resolved_cell),
    ]
    if route_rc:
        for ch, p in sorted(route_rc.items()):
            lines.append("")
            lines.extend(
                _subckt_lines(
                    bits=bits,
                    subckt=f"{resolved_subckt}_ch{ch}",
                    cell_name=resolved_cell,
                    in_rc=p.in_rc,
                )
            )
    lines.append("")
    return "\n".join(lines)


def export_cosim_spice(
    channels: int = 4,
    bits: int = BITS,
    subckt: str | None = None,
    cell_name: str | None = None,
    route_rc: dict[int, AdcChannelParasitics] | None = None,
) -> str:
    """Return ngspice `.subckt` per-channel wrappers for full-chip padring co-sim (`_ch0..N-1`)."""
    default_cell = _adc_defaults(bits)[0]
    resolved_subckt = default_cell if subckt is None else subckt
    resolved_cell = default_cell if cell_name is None else cell_name
    parasitics = route_rc or {}
    s_pins = " ".join(f"s{b}" for b in range(bits - 1, -1, -1))

    def _ch_lines(name: str, p: AdcChannelParasitics | None) -> list[str]:
        lines = [f".SUBCKT {name} vdd vss {s_pins} adc_in cmp"]
        in_r, in_c = p.in_rc if p is not None else (0.0, 0.0)
        sum_in_node = "adc_in"
        if in_r > 0.0:
            lines.append(f"R_IN_ROUTE adc_in sum_in_int {in_r:.4f}")
            sum_in_node = "sum_in_int"
        if in_c > 0.0:
            lines.append(f"C_IN_ROUTE {sum_in_node} vss {in_c:.6f}p")
        lines.append(f"XADC vdd vss {s_pins} {sum_in_node} cmp {resolved_cell}")
        lines.append(f".ENDS {name}")
        return lines

    out_lines = [
        f"* Eurorack padring {bits}-bit ADC wrappers: self-contained {resolved_cell} (+ optional SPEF RC)"
    ]
    for ch in range(channels):
        out_lines.append("")
        out_lines.extend(_ch_lines(f"{resolved_subckt}_ch{ch}", parasitics.get(ch)))
    out_lines.append("")
    return "\n".join(out_lines)


def prepare_ams_spice(
    out_dir: Path,
    adc_spice: Path,
    route_rc: dict[int, AdcChannelParasitics] | None = None,
    tech=gf180,
    *,
    bits: int = BITS,
) -> Path:
    """Emit ngspice-ready `sc_adc_ramp_1ch_{4,8}b` + AMS subckt wrapper in `out_dir`."""
    cell_name, ams_subckt = _adc_defaults(bits)[:2]
    out_dir.mkdir(parents=True, exist_ok=True)
    adc_ng = out_dir / f"{cell_name}_ngspice.cir"
    adc_ng.write_text(analog.spice_to_ngspice(adc_spice, tech=tech))
    wrapper = out_dir / f"{ams_subckt}.spice"
    wrapper.write_text(
        export_ams_spice(
            adc_ng,
            bits=bits,
            subckt=ams_subckt,
            cell_name=cell_name,
            route_rc=route_rc,
        )
    )
    return wrapper


def trip_sweep_netlist(
    wrapper_spice: Path,
    vdd: float = 3.3,
    corner: str = "typical",
    rcorner: str = "res_typical",
    temp: float | None = None,
    subckt: str = AMS_SUBCKT,
    pdk_root: Path | None = None,
    tech=gf180,
) -> list[str]:
    """Return ngspice deck lines for a 15-step DC comparator trip-point sweep via `libngspice0`."""
    n_steps = (1 << BITS) - 1
    inst_lines: list[str] = []
    for step in range(n_steps):
        bits_str = " ".join("vhi" if (step >> b) & 1 else "vlo" for b in range(BITS))
        inst_lines.append(
            f"XADC_{step} {bits_str} cmp_{step} adc_in sum_in_{step} vdd vss {subckt}"
        )
    save_line = ".save v(adc_in) " + " ".join(f"v(cmp_{k})" for k in range(n_steps))
    return [
        "* 15-step ADC comparator DC trip-point sweep via libngspice0",
        *analog.ngspice_pdk_lines(
            corner, rcorner, includes=[wrapper_spice], pdk_root=pdk_root, temp=temp, tech=tech
        ),
        f"VDD vdd 0 {vdd}",
        "VSS vss 0 0.0",
        f"VHI vhi 0 {vdd}",
        "VLO vlo 0 0.0",
        "VADC adc_in 0 0.0",
        *inst_lines,
        save_line,
        ".options klu reltol=1e-3 vntol=1e-4 abstol=1e-9",
        ".end",
    ]


def measure_trip_points(
    adc_spice: Path,
    vdd: float = 3.3,
    corner: str = "typical",
    rcorner: str = "res_typical",
    temp: float | None = None,
    route_rc: dict[int, AdcChannelParasitics] | None = None,
    channel: int | None = None,
    pdk_root: Path | None = None,
    tech=gf180,
) -> list[float]:
    """Measure the 15 BSIM3v3 + R-2R (+ SPEF RC) comparator trip voltages in-process via `libngspice0`."""
    global _DC_SIM
    from cocotbext.ams._ngspice import NgspiceInterface

    n_steps = (1 << BITS) - 1
    subckt = (
        f"{AMS_SUBCKT}_ch{channel}"
        if (channel is not None and route_rc and channel in route_rc)
        else AMS_SUBCKT
    )
    with tempfile.TemporaryDirectory(prefix="adc_trip_") as tmp:
        wrapper = prepare_ams_spice(Path(tmp), adc_spice, route_rc=route_rc, tech=tech)
        lines = trip_sweep_netlist(
            wrapper,
            vdd=vdd,
            corner=corner,
            rcorner=rcorner,
            temp=temp,
            subckt=subckt,
            pdk_root=pdk_root,
            tech=tech,
        )
        sim = NgspiceInterface()
        _DC_SIM = sim  # retain callback closures until next ngSpice_Init
        for cmd in gf180.NGSPICE_INIT_COMMANDS:
            sim.command(cmd)
        sim.load_circuit(lines)
        sim.command(f"dc vadc 0.0 {vdd:.3f} 0.015")

        vin_vec = sim._lib.ngGet_Vec_Info(b"adc_in")
        if not vin_vec:
            raise RuntimeError("ngspice ADC trip sweep did not produce adc_in vector")
        vin_vi = vin_vec.contents
        n_pts = vin_vi.v_length
        vin = [float(vin_vi.v_realdata[i]) for i in range(n_pts)]
        vmid = 0.5 * vdd

        trips: list[float] = []
        for k in range(n_steps):
            cvec = sim._lib.ngGet_Vec_Info(f"cmp_{k}".encode())
            if not cvec:
                raise RuntimeError(f"ngspice ADC trip sweep did not produce cmp_{k} vector")
            cvi = cvec.contents
            if cvi.v_length != n_pts:
                raise RuntimeError(
                    f"ngspice ADC trip sweep vector length mismatch: cmp_{k}={cvi.v_length} != {n_pts}"
                )
            vcmp = [float(cvi.v_realdata[i]) for i in range(n_pts)]
            vtrip: float | None = None
            for i in range(n_pts - 1):
                if vcmp[i] <= vmid <= vcmp[i + 1] and vcmp[i + 1] > vcmp[i]:
                    frac = (vmid - vcmp[i]) / (vcmp[i + 1] - vcmp[i])
                    vtrip = vin[i] + frac * (vin[i + 1] - vin[i])
                    break
            if vtrip is None:
                raise RuntimeError(
                    f"ADC step {k} comparator never crossed {vmid:.2f} V "
                    f"(range {min(vcmp):.3f}..{max(vcmp):.3f} V)"
                )
            trips.append(vtrip)
        return trips


def ams_block(
    name: str,
    wrapper_spice: Path,
    handle,
    initial_vin: float = 0.0,
    vdd: float = 3.3,
    corner: str = "typical",
    rcorner: str = "res_typical",
    temp: float | None = None,
    edge_time_ns: float = 5.0,
    tran_step: str = "2u",
    subckt: str | None = None,
    pdk_root: Path | None = None,
    tech=gf180,
    *,
    bits: int = BITS,
):
    """Build a `cocotbext-ams` `AnalogBlock` binding a self-contained `sc_adc_ramp_1ch_{4,8}b` handle."""
    from cocotbext.ams import AnalogBlock, DigitalPin

    resolved_subckt = _adc_defaults(bits)[1] if subckt is None else subckt
    return AnalogBlock(
        name=name,
        spice_file=wrapper_spice,
        subcircuit=resolved_subckt,
        digital_pins={
            "step": DigitalPin(direction="input", width=bits, vdd=vdd, vss=0.0),
            "cmp": DigitalPin(direction="output", width=1, vdd=vdd, vss=0.0),
        },
        analog_inputs={"adc_in": initial_vin},
        analog_outputs=["sum_in"],
        vdd=vdd,
        vss=0.0,
        tran_step=tran_step,
        extra_lines=[
            *analog.ngspice_pdk_lines(corner, rcorner, pdk_root=pdk_root, temp=temp, tech=tech),
            ".options klu method=gear",
        ],
        init_commands=list(gf180.NGSPICE_INIT_COMMANDS),
        edge_time_ns=edge_time_ns,
        handle=handle,
    )


# ---------------------------------------------------------------------------
# 8-bit self-contained ADC ngspice PVT, transient & Monte Carlo verification
# ---------------------------------------------------------------------------


def _find_vsum_node(ng_spice_text: str, tech=gf180) -> str:
    """Locate the internal summing node connected to `adc_in` via `ppolyf_u_1k_6p0`.

    Traverses non-`R_FLT` parasitic metal `R` edges starting from `adc_in` (BFS) so Magic
    `extresist` netlists where `adc_in` is separated from the summing resistor by parasitic
    routing resistors (e.g. `R117 adc_in adc_in.t0 15.64`) resolve the summing node reliably.
    """
    res_pat = re.escape(tech.RES_MODEL)
    par_adj: dict[str, set[str]] = {}
    poly_res: list[tuple[str, str]] = []
    for line in analog._unfold_spice_lines(ng_spice_text):
        stripped = line.strip()
        if not stripped or stripped.startswith(("*", ".", "+")):
            continue
        if re.match(r"^[XR]\S+", stripped, re.I) and re.search(rf"\b{res_pat}\b", stripped, re.I):
            toks = stripped.split()
            if len(toks) >= 5:
                poly_res.append((toks[1], toks[2]))
            continue
        if re.match(r"^R(?!_FLT\d+\b)\S+\s+\S+\s+\S+\s+", stripped, re.I):
            toks = stripped.split()
            if len(toks) >= 4:
                n1_l, n2_l = toks[1].lower(), toks[2].lower()
                par_adj.setdefault(n1_l, set()).add(n2_l)
                par_adj.setdefault(n2_l, set()).add(n1_l)

    adc_in_nodes = {"adc_in"}
    queue = ["adc_in"]
    while queue:
        cur = queue.pop()
        for nxt in par_adj.get(cur, ()):
            if nxt not in adc_in_nodes:
                adc_in_nodes.add(nxt)
                queue.append(nxt)

    for n1, n2 in poly_res:
        n1_in = n1.lower() in adc_in_nodes
        n2_in = n2.lower() in adc_in_nodes
        if n1_in and not n2_in:
            return n2
        if n2_in and not n1_in:
            return n1
    raise RuntimeError(
        f"Could not locate summing node connected to `adc_in` via {tech.RES_MODEL} in ADC netlist"
    )


def _vm_8b_insitu_deck(vdd: float, vsum_node: str, *, cell_name: str = CELL_NAME_8B) -> str:
    """Measure in-situ 3-stage comparator threshold `V_M = v(xadc.<vsum>)` on sealed macro."""
    # Hold step = 8'h7F (0111_1111) so v_dac ~= VDD/2; bracket [0.20*VDD, 0.80*VDD] covers all
    # PVT extremes (sf/fs V_M in [0.36*VDD, 0.58*VDD]) in ~64 DC points (4.5x faster on RC PEX).
    vlo = 0.20 * vdd
    vhi = 0.80 * vdd
    step_c = 0.03 * vdd
    pad_m = 0.035 * vdd
    step_m = 0.003 * vdd
    pad_f = 0.0036 * vdd
    step_f = 0.0002 * vdd
    s_pins = "vlo vhi vhi vhi vhi vhi vhi vhi"
    return "\n".join(
        [
            "* In-situ 3-stage comparator threshold V_M on sealed sc_adc_ramp_1ch_8b",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"VHI vhi 0 {vdd}",
            "VLO vlo 0 0.0",
            "VADC adc_in 0 0.0",
            f"XADC vdd vss {s_pins} adc_in cmp_out {cell_name}",
            ".options klu reltol=1e-3 vntol=1e-4 abstol=1e-9",
            ".control",
            f"let vmid_v = {vdd} / 2",
            "set vmid = $&vmid_v",
            f"dc VADC {vlo:.3f} {vhi:.3f} {step_c:.4f}",
            "meas dc vin0 FIND v(adc_in) WHEN v(cmp_out)=$vmid",
            f"let vlo_f = vin0 - {pad_m:.4f}",
            f"let vhi_f = vin0 + {pad_m:.4f}",
            "set vlo_s = $&vlo_f",
            "set vhi_s = $&vhi_f",
            f"dc VADC $vlo_s $vhi_s {step_m:.4f}",
            "meas dc vin1 FIND v(adc_in) WHEN v(cmp_out)=$vmid",
            f"let vlo_ff = vin1 - {pad_f:.4f}",
            f"let vhi_ff = vin1 + {pad_f:.4f}",
            "set vlo_ss = $&vlo_ff",
            "set vhi_ss = $&vhi_ff",
            f"dc VADC $vlo_ss $vhi_ss {step_f:.4f}",
            f"meas dc vm FIND v(xadc.{vsum_node}) WHEN v(cmp_out)=$vmid",
            "echo $&vm > vm.dat",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _alpha_8b_deck(vdd: float, vsum_node: str, *, cell_name: str = CELL_NAME_8B) -> str:
    """1-point DC op deck measuring exact summing gain `alpha = d(vsum)/d(adc_in)` on sealed macro."""
    s_pins = "vlo vhi vhi vhi vhi vhi vhi vhi"
    return "\n".join(
        [
            "* 1-point op summing gain alpha = d(vsum)/d(adc_in) on sealed sc_adc_ramp_1ch_8b",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"VHI vhi 0 {vdd}",
            "VLO vlo 0 0.0",
            f"XADC_G1 vdd vss {s_pins} vdd cmp_g1 {cell_name}",
            f"XADC_G0 vdd vss {s_pins} vss cmp_g0 {cell_name}",
            ".control",
            "op",
            f"let alpha_v = (v(xadc_g1.{vsum_node}) - v(xadc_g0.{vsum_node})) / {vdd}",
            "echo $&alpha_v > alpha.dat",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _openloop_8b_deck(
    vdd: float,
    vm_v: float,
    vsum_node: str,
    *,
    cell_name: str = CELL_NAME_8B,
    reltol: float = 3e-3,
    vntol: float = 5e-4,
    abstol: float = 1e-8,
) -> str:
    """Open-loop 255-code 8-bit ADC deck driven at V_est(k) ~= V_trip(k) on sealed macro."""
    b_lines = [
        f"B_S{b} s{b} 0 V = (floor(floor(v(vcode)+0.5)/{1 << b}) "
        f"- 2*floor(floor(v(vcode)+0.5)/{1 << (b + 1)})) > 0.5 ? v(vdd) : 0.0"
        for b in range(BITS_8)
    ]
    s_msb = " ".join(f"s{b}" for b in range(BITS_8 - 1, -1, -1))
    v_offset = 2.0 * vm_v - vdd
    return "\n".join(
        [
            "* Open-loop operating-point linearized 255-code sweep on sealed sc_adc_ramp_1ch_8b",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            "VCODE vcode 0 0.0",
            *b_lines,
            f"B_VIN adc_in 0 V = {v_offset:.9f} + {vdd} * v(vcode) / 255.0",
            f"XADC vdd vss {s_msb} adc_in cmp_out {cell_name}",
            f".options klu reltol={reltol} vntol={vntol} abstol={abstol}",
            ".control",
            "set wr_singlescale",
            "dc VCODE 0 254 1",
            f"wrdata out.dat v(xadc.{vsum_node}) v(adc_in)",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _servo_8b_deck(
    vdd: float,
    vm_v: float,
    vsum_node: str,
    *,
    cell_name: str = CELL_NAME_8B,
    reltol: float = 1e-4,
    vntol: float = 1e-5,
    abstol: float = 1e-10,
) -> str:
    """Exact 256-code linear vsum-servo sweep on sealed `sc_adc_ramp_1ch_8b`."""
    b_lines = [
        f"B_S{b} s{b} 0 V = (floor(floor(v(vcode)+0.5)/{1 << b}) "
        f"- 2*floor(floor(v(vcode)+0.5)/{1 << (b + 1)})) > 0.5 ? v(vdd) : 0.0"
        for b in range(BITS_8)
    ]
    s_msb = " ".join(f"s{b}" for b in range(BITS_8 - 1, -1, -1))
    return "\n".join(
        [
            "* Exact 256-code linear vsum-servo sweep on sealed sc_adc_ramp_1ch_8b",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"VREF vref 0 {vm_v:.9f}",
            "VCODE vcode 0 0.0",
            *b_lines,
            f"XADC vdd vss {s_msb} adc_in cmp_out {cell_name}",
            f"E_SERVO adc_in 0 vref xadc.{vsum_node} 1e5",
            f".options klu reltol={reltol} vntol={vntol} abstol={abstol}",
            ".control",
            "set wr_singlescale",
            "dc VCODE 0 255 1",
            f"wrdata out.dat v(adc_in) v(xadc.{vsum_node})",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _standby_8b_deck(vdd: float, *, cell_name: str = CELL_NAME_8B) -> str:
    s_all_hi = " ".join(["vdd"] * BITS_8)
    return "\n".join(
        [
            "* Full 8-bit ADC macro standby leakage at step=8'hFF, adc_in=0V",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"XADC vdd vss {s_all_hi} vss cmp_out {cell_name}",
            ".options klu reltol=1e-4 vntol=1e-5 abstol=1e-12",
            ".control",
            "op",
            "let i_off = abs(i(VDD)) * 1e9",
            "let v_cmp = v(cmp_out)",
            "echo $&i_off $&v_cmp > stby.dat",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _tran_8b_deck(
    vdd: float,
    vin: float,
    *,
    cell_name: str = CELL_NAME_8B,
) -> str:
    step_pulses = [
        f"VS7 s7 0 PULSE(0.0 {vdd} 500n 2n 2n 5u 10u)",
        *[f"VS{b} s{b} 0 PULSE({vdd} 0.0 500n 2n 2n 5u 10u)" for b in range(6, -1, -1)],
    ]
    s_msb = " ".join(f"s{b}" for b in range(BITS_8 - 1, -1, -1))
    return "\n".join(
        [
            "* Worst-case 8-bit major-carry (127->128) -0.5 LSB transient settling on sealed macro",
            ".include env.spice",
            f"VDD vdd 0 {vdd}",
            "VSS vss 0 0.0",
            f"VADC adc_in 0 {vin:.9f}",
            *step_pulses,
            f"XADC vdd vss {s_msb} adc_in cmp_out {cell_name}",
            ".options klu method=gear reltol=1e-4",
            ".control",
            "tran 5n 2500n",
            f"let vmid_v = {vdd} / 2",
            "set vmid = $&vmid_v",
            "meas tran v_pre FIND v(cmp_out) AT=490n",
            "meas tran t_cross WHEN v(cmp_out)=$vmid CROSS=LAST",
            "meas tran v_final FIND v(cmp_out) AT=2400n",
            "echo $&t_cross $&v_final $&v_pre > tran.dat",
            "quit",
            ".endc",
            ".end",
            "",
        ]
    )


def _run_ngspice_batch(td: Path, deck_name: str, expected_out: str, timeout: int = 600) -> Path:
    res = subprocess.run(
        ["ngspice", "-b", deck_name],
        cwd=td,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    out_path = td / expected_out
    if res.returncode != 0 or not out_path.is_file():
        raise RuntimeError(
            f"ngspice failed on {deck_name} (rc={res.returncode}):\n"
            f"{res.stdout[-1000:]}\n{res.stderr[-1000:]}"
        )
    return out_path


def _setup_8b_sim_dir(
    td: Path,
    adc_text: str,
    sc_text: str,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    extra_env_lines: tuple[str, ...] = (),
) -> None:
    (td / ".spiceinit").write_text("\n".join(gf180.NGSPICE_INIT_COMMANDS) + "\n", encoding="utf-8")
    (td / "adc8.cir").write_text(adc_text, encoding="utf-8")
    (td / "sc.spice").write_text(sc_text, encoding="utf-8")
    env_text = analog.ngspice_env(
        corner,
        rcorner,
        includes=[td / "adc8.cir"],
        vdd=vdd,
        temp=temp,
        sc_spice_override=td / "sc.spice",
        extra_lines=extra_env_lines,
    )
    (td / "env.spice").write_text(env_text, encoding="utf-8")


def _run_adc_8b_dc(
    adc_text: str,
    sc_text: str,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    *,
    measure_standby: bool = False,
    reltol: float = 3e-3,
    vntol: float = 5e-4,
    abstol: float = 1e-8,
    extra_env_lines: tuple[str, ...] = (),
) -> tuple[list[float], float, float | None]:
    vsum_node = _find_vsum_node(adc_text)
    with tempfile.TemporaryDirectory(prefix="adc8b_dc_") as tmp:
        td = Path(tmp)
        _setup_8b_sim_dir(
            td, adc_text, sc_text, corner, rcorner, vdd, temp, extra_env_lines=extra_env_lines
        )

        # Deck 1: in-situ 3-stage comparator threshold V_M on sealed macro.
        (td / "vm.spice").write_text(_vm_8b_insitu_deck(vdd, vsum_node), encoding="utf-8")
        vm_path = _run_ngspice_batch(td, "vm.spice", "vm.dat")
        vm_v = float(vm_path.read_text(encoding="utf-8").strip().split()[0])

        # Deck 2: exact 1-point summing gain alpha = d(vsum)/d(adc_in).
        (td / "alpha.spice").write_text(_alpha_8b_deck(vdd, vsum_node), encoding="utf-8")
        alpha_path = _run_ngspice_batch(td, "alpha.spice", "alpha.dat")
        alpha = float(alpha_path.read_text(encoding="utf-8").strip().split()[0])

        # Deck 3: stall-free 255-code open-loop operating-point linearized sweep
        # (matches closed-loop E_SERVO to <= 0.0002 LSB while avoiding RC-mesh feedback stalls).
        (td / "lad.spice").write_text(
            _openloop_8b_deck(
                vdd,
                vm_v,
                vsum_node,
                reltol=reltol,
                vntol=vntol,
                abstol=abstol,
            ),
            encoding="utf-8",
        )
        out_path = _run_ngspice_batch(td, "lad.spice", "out.dat")
        trips: list[float] = []
        for line in out_path.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            if len(parts) >= 3:
                vsum, v_est = float(parts[1]), float(parts[2])
                trips.append(v_est + (vm_v - vsum) / alpha)
        assert len(trips) == 255, f"Expected 255 sweep points, got {len(trips)}"

        i_off_na: float | None = None
        if measure_standby:
            (td / "stby.spice").write_text(_standby_8b_deck(vdd), encoding="utf-8")
            stby_path = _run_ngspice_batch(td, "stby.spice", "stby.dat")
            stby_parts = stby_path.read_text(encoding="utf-8").strip().split()
            i_off_na = float(stby_parts[0])
            v_cmp_stby = float(stby_parts[1])
            assert v_cmp_stby < 0.05, (
                f"8-bit ADC standby {corner}/{rcorner} {vdd:.1f}V {temp:.0f}C: "
                f"cmp_out={v_cmp_stby:.4f} V >= 0.05 V at step=8'hFF, adc_in=0 V"
            )
        return trips, vm_v, i_off_na


def _run_adc_8b_mc_dc(
    adc_text: str,
    sc_text: str,
    corner: str,
    rcorner: str,
    vdd: float,
    temp: float,
    *,
    extra_env_lines: tuple[str, ...] = (),
) -> tuple[list[float], float]:
    """Fast stall-free 3-deck 8-bit MC solver on sealed macro: in-situ V_M + alpha + open-loop."""
    vsum_node = _find_vsum_node(adc_text)
    with tempfile.TemporaryDirectory(prefix="adc8b_mc_") as tmp:
        td = Path(tmp)
        _setup_8b_sim_dir(
            td, adc_text, sc_text, corner, rcorner, vdd, temp, extra_env_lines=extra_env_lines
        )
        (td / "vm.spice").write_text(_vm_8b_insitu_deck(vdd, vsum_node), encoding="utf-8")
        vm_path = _run_ngspice_batch(td, "vm.spice", "vm.dat")
        vm_v = float(vm_path.read_text(encoding="utf-8").strip().split()[0])

        (td / "alpha.spice").write_text(_alpha_8b_deck(vdd, vsum_node), encoding="utf-8")
        alpha_path = _run_ngspice_batch(td, "alpha.spice", "alpha.dat")
        alpha = float(alpha_path.read_text(encoding="utf-8").strip().split()[0])

        (td / "lad.spice").write_text(_openloop_8b_deck(vdd, vm_v, vsum_node), encoding="utf-8")
        out_path = _run_ngspice_batch(td, "lad.spice", "out.dat")
        trips_all: list[float] = []
        for line in out_path.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            if len(parts) >= 3:
                vsum, v_est = float(parts[1]), float(parts[2])
                trips_all.append(v_est + (vm_v - vsum) / alpha)
        assert len(trips_all) == 255, f"Expected 255 MC sweep points, got {len(trips_all)}"
        return trips_all, vm_v


def simulate_adc_8b_transient(
    spice: Path,
    corner_results: list[AdcCornerResult] | None = None,
    *,
    corners: tuple[tuple[str, str, float, float], ...] = TRAN_CORNERS_8B,
) -> list[AdcTranResult]:
    """Run worst-case major-carry `127 -> 128` `-0.5 LSB` transient settling checks on sealed macro."""
    if not corners:
        return []
    adc_text = analog.spice_to_ngspice(spice)
    _, _, sc_spice_path = gf180.ngspice_pdk_files()
    sc_subset = gf180.extract_sc_subckts(
        sc_spice_path.read_text(encoding="utf-8"), ADC_8B_TARGET_CELLS
    )
    by_key = (
        {(r.corner, r.rcorner, r.vdd, r.temp): r for r in corner_results}
        if corner_results is not None
        else {}
    )

    def _run_one(spec: tuple[str, str, float, float]) -> AdcTranResult:
        corner, rcorner, vdd, temp = spec
        dc_res = by_key.get(spec)
        if dc_res is not None:
            trips = list(dc_res.trips)
        else:
            trips, _, _ = _run_adc_8b_dc(adc_text, sc_subset, corner, rcorner, vdd, temp)
        vin = 0.5 * (trips[127] + trips[128])
        with tempfile.TemporaryDirectory(prefix="adc8b_tran_") as tmp:
            td = Path(tmp)
            _setup_8b_sim_dir(td, adc_text, sc_subset, corner, rcorner, vdd, temp)
            (td / "tran.spice").write_text(_tran_8b_deck(vdd, vin), encoding="utf-8")
            tran_path = _run_ngspice_batch(td, "tran.spice", "tran.dat")
            parts = tran_path.read_text(encoding="utf-8").strip().split()
            t_cross = float(parts[0])
            v_final = float(parts[1])
            v_pre = float(parts[2])
        return AdcTranResult(
            corner=corner,
            rcorner=rcorner,
            vdd=vdd,
            temp=temp,
            vin=vin,
            t_resolve_ns=(t_cross - 500e-9) * 1e9,
            v_final=v_final,
            v_pre=v_pre,
        )

    with ThreadPoolExecutor(max_workers=min(len(corners), os.cpu_count() or 4)) as ex:
        return list(ex.map(_run_one, corners))


def simulate_adc_corners(
    spice: Path,
    corners: tuple[tuple[str, str, float, float, float, float], ...] | None = None,
    *,
    bits: int = BITS,
) -> list[AdcCornerResult]:
    """Run parallel multi-corner ngspice comparator sweeps (4-bit 10-corner or 8-bit 7-corner)."""
    _adc_defaults(bits)
    resolved_corners = (
        (PVT_CORNERS_8B if bits == BITS_8 else PVT_CORNERS) if corners is None else corners
    )
    if not resolved_corners:
        return []

    if bits == BITS_8:
        adc_text = analog.spice_to_ngspice(spice)
        _, _, sc_spice_path = gf180.ngspice_pdk_files()
        sc_subset = gf180.extract_sc_subckts(
            sc_spice_path.read_text(encoding="utf-8"), ADC_8B_TARGET_CELLS
        )

        def _run_corner_8b(spec: tuple[str, str, float, float, float, float]) -> AdcCornerResult:
            corner, rcorner, vdd, temp, max_dnl, max_inl = spec
            trips, vm_v, i_off_na = _run_adc_8b_dc(
                adc_text,
                sc_subset,
                corner,
                rcorner,
                vdd,
                temp,
                measure_standby=True,
            )
            return AdcCornerResult(
                corner=corner,
                rcorner=rcorner,
                vdd=vdd,
                temp=temp,
                trips=tuple(trips),
                linearity=analog.measure_linearity(trips),
                max_dnl_limit=max_dnl,
                max_inl_limit=max_inl,
                bits=BITS_8,
                vm_v=vm_v,
                i_off_na=i_off_na,
            )

        with ThreadPoolExecutor(max_workers=min(len(resolved_corners), os.cpu_count() or 4)) as ex:
            return list(ex.map(_run_corner_8b, resolved_corners))

    _, _, sc_spice_path = gf180.ngspice_pdk_files()
    sc_subset_4b = gf180.extract_sc_subckts(
        sc_spice_path.read_text(encoding="utf-8"),
        (*ADC_4B_TARGET_CELLS, f"{gf180.SC_LIB}__buf_1"),
    )
    with tempfile.TemporaryDirectory(prefix="adc4b_sc_") as sc_tmp:
        sc_slim = Path(sc_tmp) / "sc_4b.spice"
        sc_slim.write_text(sc_subset_4b, encoding="utf-8")

        def _run_corner(spec: tuple[str, str, float, float, float, float]) -> AdcCornerResult:
            corner, rcorner, vdd, temp, max_dnl, max_inl = spec
            (trips,) = analog.run_ngspice(
                ADC_DIR / "adc_ramp.spice",
                spice,
                corner,
                rcorner,
                vdd=vdd,
                temp=temp,
                sc_spice_override=sc_slim,
            )
            return AdcCornerResult(
                corner=corner,
                rcorner=rcorner,
                vdd=vdd,
                temp=temp,
                trips=tuple(trips),
                linearity=analog.measure_linearity(trips),
                max_dnl_limit=max_dnl,
                max_inl_limit=max_inl,
                bits=BITS,
            )

        with ThreadPoolExecutor(max_workers=min(len(resolved_corners), os.cpu_count() or 4)) as ex:
            return list(ex.map(_run_corner, resolved_corners))


def simulate_adc_mc(
    spice: Path,
    *,
    trials: int = 50,
    vdd: float | None = None,
    temp: float = 27.0,
    ar_pct_um: float = analog.DEFAULT_RES_AR_PCT_UM,
    seed: int = 42,
    include_global: bool = False,
    bits: int = BITS,
) -> analog.MonteCarloSummary:
    """Run `trials` Monte Carlo ADC sweeps with local Pelgrom + FET mismatch.

    Handles both flattened Magic `.pex.spice` (where every transistor sits directly inside
    `sc_adc_ramp_1ch_{4,8}b` and receives independent `delvto` mismatch) and hierarchical schematic
    `.spice` (where transistors live inside `ADC_{4,8}B_TARGET_CELLS` in `gf180mcu_fd_sc_mcu7t5v0.spice`).
    """
    if trials < 1:
        raise ValueError(f"Expected trials >= 1 for Monte Carlo sweep, got {trials}")
    cell_name = _adc_defaults(bits)[0]
    resolved_vdd = (5.0 if bits == BITS_8 else 3.3) if vdd is None else vdd
    base_netlist = analog.spice_to_ngspice(spice)
    _, _, sc_spice_path = gf180.ngspice_pdk_files()
    sc_base_text = sc_spice_path.read_text(encoding="utf-8")
    corner = "statistical" if include_global else "typical"
    rcorner = "res_statistical" if include_global else "res_typical"

    if bits == BITS_8:
        sc_subset = gf180.extract_sc_subckts(sc_base_text, ADC_8B_TARGET_CELLS)

        def _run_trial_8b(trial_idx: int) -> tuple[analog.LinearityResult, float]:
            rng = random.Random(seed + trial_idx * 1009)
            perturbed_adc, n_res = analog.inject_resistor_mismatch(
                base_netlist, rng, ar_pct_um=ar_pct_um
            )
            assert n_res > 0, (
                f"Expected >=1 {gf180.RES_MODEL} resistors in {spice}, perturbed {n_res}"
            )
            perturbed_adc, n_fet_macro = analog.inject_fet_mismatch(
                perturbed_adc, (cell_name,), rng
            )
            if n_fet_macro > 0:
                perturbed_sc = sc_subset
            else:
                perturbed_sc, n_fet_sc = analog.inject_fet_mismatch(
                    sc_subset, ADC_8B_TARGET_CELLS, rng
                )
                assert n_fet_sc > 0, f"Expected >=1 MOSFETs in 8-bit ADC cells ({sc_spice_path})"
            trips, _ = _run_adc_8b_mc_dc(
                perturbed_adc,
                perturbed_sc,
                corner,
                rcorner,
                resolved_vdd,
                temp,
                extra_env_lines=(f".options seed={seed + trial_idx + 1}",),
            )
            assert len(trips) == (1 << BITS_8) - 1, (
                f"8-bit MC trial {trial_idx}: expected 255 trips, got {len(trips)}"
            )
            return analog.measure_linearity(trips), trips[len(trips) // 2]

        with ThreadPoolExecutor(max_workers=min(trials, os.cpu_count() or 4)) as ex:
            pairs = list(ex.map(_run_trial_8b, range(trials)))
    else:

        def _run_trial_4b(trial_idx: int) -> tuple[analog.LinearityResult, float]:
            rng = random.Random(seed + trial_idx * 1009)
            perturbed_adc, n_res = analog.inject_resistor_mismatch(
                base_netlist, rng, ar_pct_um=ar_pct_um
            )
            assert n_res > 0, (
                f"Expected >=1 {gf180.RES_MODEL} resistors in {spice}, perturbed {n_res}"
            )
            perturbed_adc, n_fet_macro = analog.inject_fet_mismatch(
                perturbed_adc, (cell_name,), rng
            )
            if n_fet_macro > 0:
                sc_override_text = None
            else:
                sc_override_text, n_fet_sc = analog.inject_fet_mismatch(
                    sc_base_text, ADC_4B_TARGET_CELLS, rng
                )
                assert n_fet_sc > 0, f"Expected >=1 MOSFETs in 4-bit ADC cells ({sc_spice_path})"
            with tempfile.TemporaryDirectory() as sc_tmp:
                sc_override: Path | None = None
                if sc_override_text is not None:
                    sc_override = Path(sc_tmp) / "sc_mc.spice"
                    sc_override.write_text(sc_override_text, encoding="utf-8")
                (trips,) = analog.run_ngspice(
                    ADC_DIR / "adc_ramp.spice",
                    spice,
                    corner,
                    rcorner,
                    vdd=resolved_vdd,
                    temp=temp,
                    spice_text_override=perturbed_adc,
                    sc_spice_override=sc_override,
                    extra_env_lines=(f".options seed={seed + trial_idx + 1}",),
                )
            assert len(trips) == (1 << BITS) - 1, (
                f"MC trial {trial_idx}: expected 15 trips, got {len(trips)}"
            )
            return analog.measure_linearity(trips), trips[len(trips) // 2]

        with ThreadPoolExecutor(max_workers=min(trials, os.cpu_count() or 4)) as ex:
            pairs = list(ex.map(_run_trial_4b, range(trials)))

    linearities = [p[0] for p in pairs]
    mid_voltages = [p[1] for p in pairs]
    return analog.summarize_mc(
        linearities,
        vdd=resolved_vdd,
        temp=temp,
        ar_pct_um=ar_pct_um,
        include_global=include_global,
        mid_voltages=mid_voltages,
    )


def extract_adc_pex(
    gds: Path,
    out_dir: Path,
    pins: list[str] | None = None,
    *,
    bits: int = BITS,
) -> analog.PexResult:
    """Extract single-cell Magic PEX (`sc_adc_ramp_1ch_{4,8}b.pex.spice`: FETs + R-2R + C)."""
    cell_name, _, _, _, _, default_pins = _adc_defaults(bits)
    pex_dir = out_dir / ("pex_8b" if bits == BITS_8 else "pex")
    pex_spice = out_dir / f"{cell_name}.pex.spice"
    return analog.run_magic_pex(gds, cell_name, pins or default_pins, pex_spice, pex_dir)


def _report_adc_corners(results: list[AdcCornerResult], label_prefix: str) -> None:
    for r in results:
        label = f"{label_prefix} {r.corner}/{r.rcorner} {r.vdd:.1f}V {r.temp:.0f}C"
        assert len(r.trips) == r.expected_steps, (
            f"{label}: measured {len(r.trips)}/{r.expected_steps} trip points!"
        )
        assert r.trips_in_range, (
            f"{label}: trip points [{r.trips[0]:.3f}..{r.trips[-1]:.3f}]V "
            f"(active={r.active_codes}/{r.expected_steps} in [0, {r.vdd:.1f}V]) out of range!"
        )
        assert r.standby_ok, f"{label}: standby I_off={r.i_off_na:.3f} nA exceeds limit!"
        assert r.linearity.monotonic, f"{label}: non-monotonic!"
        assert r.linearity.max_dnl < r.max_dnl_limit and r.linearity.max_inl < r.max_inl_limit, (
            f"{label}: linearity failed "
            f"(max|DNL|={r.linearity.max_dnl:.4f} >= {r.max_dnl_limit}, "
            f"max|INL|={r.linearity.max_inl:.4f} >= {r.max_inl_limit})"
        )
        extra = ""
        if r.bits == BITS_8:
            extra = f", active={r.active_codes}/{r.expected_steps}"
            if r.vm_v is not None:
                extra += f", V_M={r.vm_v:.3f}V"
            if r.i_off_na is not None:
                extra += f", I_off={r.i_off_na:.3f}nA"
        print(
            f"  [{label_prefix} | {r.corner:7s}/{r.rcorner:11s} {r.vdd:.1f}V {r.temp:4.0f}C] "
            f"{len(r.trips) + 1}-step ngspice OK: "
            f"Vtrip={r.trips[0]:.3f}V..{r.trips[-1]:.3f}V, "
            f"max|DNL|={r.linearity.max_dnl:.4f} LSB, max|INL|={r.linearity.max_inl:.4f} LSB"
            f"{extra}",
            flush=True,
        )


def _report_adc_8b_transients(results: list[AdcTranResult], label_prefix: str) -> None:
    for r in results:
        label = f"{label_prefix} {r.corner}/{r.rcorner} {r.vdd:.1f}V {r.temp:.0f}C"
        assert r.ok, (
            f"{label}: transient settling failed "
            f"(t_resolve={r.t_resolve_ns:.2f} ns >= {r.max_t_resolve_ns:.1f} ns or "
            f"v_final={r.v_final:.4f} V >= {r.max_v_final:.2f} V)"
        )
        print(
            f"  [{label_prefix} | {r.corner:7s}/{r.rcorner:11s} {r.vdd:.1f}V {r.temp:4.0f}C] "
            f"127->128 -0.5 LSB OK: Vin={r.vin:.4f}V, "
            f"t_resolve={r.t_resolve_ns:.2f} ns, V_final={r.v_final:.6f} V",
            flush=True,
        )


def build(out_dir: Path | None = None, *, bits: int = BITS) -> Path:
    """Build self-contained 4-bit or 8-bit ramp ADC macro (GDS/LEF/LIB/SPICE) and render PNG."""
    resolved_dir = out_dir or (REPO_ROOT / "gen/adc")
    spice_text, cell, pins = build_adc(bits=bits, require_pdk=True)
    gds, _, _, _ = analog.emit_macro(None, cell, pins, resolved_dir, spice_text=spice_text)

    png = analog.render_gds(gds, resolved_dir / f"{cell.name}.png", width=1600, height=900)
    print(f"[adc] Rendered {png}")
    print(
        f"{cell.name}: {cell.info['width']:.2f} x {cell.info['height']:.2f} um "
        f"({cell.info['area']:.2f} um^2)"
    )
    return resolved_dir


def compare_adc_corners(
    pex_results: list[AdcCornerResult],
    klayout_results: list[AdcCornerResult],
    *,
    max_delta_inl_lsb: float = analog.MAX_DUAL_EXTRACTOR_DELTA_INL_LSB,
) -> list[tuple[AdcCornerResult, analog.DualExtractorInlDelta]]:
    """Pair Magic PEX and KLayout-extracted ADC corners and compute per-step ΔINL."""
    if len(pex_results) != len(klayout_results):
        raise ValueError(
            f"ADC corner count mismatch: pex={len(pex_results)} vs klayout={len(klayout_results)}"
        )
    by_key = {(r.corner, r.rcorner, r.vdd, r.temp): r for r in klayout_results}
    paired: list[tuple[AdcCornerResult, analog.DualExtractorInlDelta]] = []
    for pex_r in pex_results:
        key = (pex_r.corner, pex_r.rcorner, pex_r.vdd, pex_r.temp)
        kl_r = by_key.get(key)
        if kl_r is None:
            raise ValueError(f"Missing KLayout reference corner {key} for ADC ΔINL comparison")
        paired.append(
            (
                pex_r,
                analog.compare_inl(
                    pex_r.trips,
                    kl_r.trips,
                    max_delta_inl_lsb=max_delta_inl_lsb,
                ),
            )
        )
    return paired


def verify(out_dir: Path | None = None, *, bits: int = BITS) -> Path:
    """Verify built self-contained 4-bit or 8-bit ramp ADC macro (DRC/LVS, Magic extresist PEX, Netgen, PVT/ΔINL)."""
    cell_name, _, _, _, _, pins = _adc_defaults(bits)
    tool_checks = tools.check_native_tools(("klayout", "magic"))
    bad_tools = [c for c in tool_checks if not c.ok]
    assert not bad_tools, (
        "Native tool version mismatch vs LibreLane "
        f"{tools.LIBRELANE_VERSION}: "
        + ", ".join(f"{c.name}={c.actual} (expected {c.expected})" for c in bad_tools)
    )

    resolved_dir = out_dir or (REPO_ROOT / "gen/adc")
    gds = resolved_dir / f"{cell_name}.gds"
    spice = resolved_dir / f"{cell_name}.spice"
    assert gds.is_file(), f"Missing built ADC GDS: {gds} (run adc.build(bits={bits}) first)"
    assert spice.is_file(), f"Missing built ADC SPICE: {spice} (run adc.build(bits={bits}) first)"

    drc_dir = resolved_dir / ("drc_8b" if bits == BITS_8 else "drc")
    lvs_dir = resolved_dir / ("lvs_8b" if bits == BITS_8 else "lvs")
    netgen_dir = resolved_dir / ("netgen_8b" if bits == BITS_8 else "netgen")

    drc = analog.run_klayout_drc(gds, drc_dir)
    assert drc.clean, f"KLayout DRC failed on {gds}:\n{drc.log}"
    print(f"  [Analog check | {cell_name}] KLayout DRC clean.")

    lvs = analog.run_klayout_lvs(gds, spice, lvs_dir, cell_name, pins=pins)
    assert lvs.matched, f"KLayout LVS mismatch on {cell_name}:\n{lvs.log}"
    assert lvs.pins_match, (
        f"LVS extracted pin mismatch on {cell_name}: "
        f"extracted={sorted(lvs.ext_pins)} vs expected={sorted(lvs.expected_pins)}"
    )
    assert lvs.cir_path is not None and lvs.cir_path.is_file(), (
        f"KLayout LVS did not emit extracted netlist for {cell_name}"
    )
    print(f"  [Analog check | {cell_name}] KLayout LVS (transistor+resistor vs GDS) matched.")

    klayout_spice = resolved_dir / f"{cell_name}.klayout.spice"
    klayout_spice.write_text(
        analog.normalize_klayout_lvs_spice(
            lvs.cir_path.read_text(encoding="utf-8"), cell_name, pins
        ),
        encoding="utf-8",
    )

    pex = extract_adc_pex(gds, resolved_dir, pins=pins, bits=bits)
    assert pex.ok and pex.has_extresist and pex.lvs_spice_path is not None, (
        f"Magic RC PEX extraction on {cell_name} incomplete: "
        f"devices={pex.n_res}, n_par_res={pex.n_par_res}, n_cap={pex.n_cap}, "
        f"lvs_spice_path={pex.lvs_spice_path}"
    )
    print(
        f"  [Magic PEX | {cell_name}] Extracted {pex.spice_path} "
        f"(devices={pex.n_res}, R_par={pex.n_par_res}, C={pex.n_cap}, bleed={pex.n_float_bleed})"
    )

    netgen = analog.run_netgen_lvs(pex.lvs_spice_path, klayout_spice, cell_name, netgen_dir)
    assert netgen.bulk_ok, (
        f"Dual-extractor bulk terminal mismatch on {cell_name}: "
        f"res_magic={sorted(set(netgen.magic_bulk_nodes))} vs "
        f"res_klayout={sorted(set(netgen.klayout_bulk_nodes))}, "
        f"nfet_magic={sorted(set(netgen.magic_nfet_bulks))}({len(netgen.magic_nfet_bulks)}) vs "
        f"nfet_klayout={sorted(set(netgen.klayout_nfet_bulks))}({len(netgen.klayout_nfet_bulks)}), "
        f"pfet_magic={sorted(set(netgen.magic_pfet_bulks))}({len(netgen.magic_pfet_bulks)}) vs "
        f"pfet_klayout={sorted(set(netgen.klayout_pfet_bulks))}({len(netgen.klayout_pfet_bulks)})"
    )
    assert netgen.matched_uniquely, (
        f"Netgen dual-extractor LVS (Magic vs KLayout) failed on {cell_name}:\n{netgen.report}"
    )
    print(
        f"  [Dual-extractor | {cell_name}] Netgen LVS matched uniquely "
        f"(Magic vs KLayout, res_bulk=VSS x{len(netgen.magic_bulk_nodes)}, "
        f"nfet_bulk=VSS x{len(netgen.magic_nfet_bulks)}, "
        f"pfet_bulk=VDD x{len(netgen.magic_pfet_bulks)})."
    )

    kl_prefix = "ADC8 KLayout" if bits == BITS_8 else "ADC KLayout"
    kl_results = simulate_adc_corners(klayout_spice, bits=bits)
    _report_adc_corners(kl_results, label_prefix=kl_prefix)
    if bits == BITS_8:
        _report_adc_8b_transients(
            simulate_adc_8b_transient(klayout_spice, kl_results), label_prefix="ADC8 tran"
        )

    pex_prefix = "ADC8 PEX check" if bits == BITS_8 else "ADC PEX check"
    pex_results = simulate_adc_corners(pex.spice_path, bits=bits)
    _report_adc_corners(pex_results, label_prefix=pex_prefix)
    if bits == BITS_8:
        _report_adc_8b_transients(
            simulate_adc_8b_transient(pex.spice_path, pex_results), label_prefix="ADC8 PEX tran"
        )

    steps = 1 << bits
    for r, delta in compare_adc_corners(pex_results, kl_results):
        label = f"{cell_name} {r.corner}/{r.rcorner} {r.vdd:.1f}V {r.temp:.0f}C"
        assert delta.ok, (
            f"{label}: dual-extractor ΔINL failed "
            f"(max|INL_Magic_PEX - INL_KLayout|={delta.max_delta_inl:.4f} LSB "
            f">= {delta.limit_lsb:.2f} LSB at step={delta.worst_code})"
        )
        print(
            f"  [Dual-extractor | {r.corner:7s}/{r.rcorner:11s} {r.vdd:.1f}V {r.temp:4.0f}C] "
            f"{steps}-step ΔINL OK: max|ΔINL|={delta.max_delta_inl:.4f} LSB "
            f"(< {delta.limit_lsb:.2f} LSB, step={delta.worst_code}, "
            f"KLayout={delta.ref_max_inl:.4f}, MagicPEX={delta.pex_max_inl:.4f})",
            flush=True,
        )
    return resolved_dir


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Build & verify self-contained 4-bit or 8-bit Ramp ADC macro."
    )
    ap.add_argument("--out-dir", type=Path, default=REPO_ROOT / "gen/adc")
    ap.add_argument(
        "--bits",
        type=int,
        choices=(BITS, BITS_8),
        default=BITS,
        help=f"ADC resolution in bits (4 or 8, default: {BITS})",
    )
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument(
        "--build-only",
        action="store_true",
        help="Build GDS/LEF/LIB/SPICE and PNG without running DRC/LVS/ngspice/PEX",
    )
    mode.add_argument(
        "--verify-only",
        action="store_true",
        help="Run DRC/LVS/ngspice/PEX verification against existing artifacts in --out-dir",
    )
    ap.add_argument(
        "--check-spef",
        type=Path,
        default=None,
        help="Verify post-PnR ua/adc_in external routing parasitics in SPEF",
    )
    ap.add_argument(
        "--channels",
        type=int,
        default=CHANNELS,
        help=f"Number of ADC channels expected by --check-spef (default: {CHANNELS})",
    )
    ap.add_argument(
        "--in-nets",
        type=str,
        default=None,
        help="Comma-separated analog input net names for --check-spef (e.g. ua[12],ua[13],ua[14],ua[15])",
    )
    ap.add_argument(
        "--mc",
        type=int,
        default=0,
        help="Run N-trial Monte Carlo local-mismatch sweep and exit (e.g. 50)",
    )
    ap.add_argument(
        "--mc-ar",
        type=float,
        default=analog.DEFAULT_RES_AR_PCT_UM,
        help=f"Pelgrom resistor mismatch A_R in %%*um (default: {analog.DEFAULT_RES_AR_PCT_UM})",
    )
    ap.add_argument(
        "--mc-global",
        action="store_true",
        help="Include global statistical/res_statistical process corners in addition to local mismatch",
    )
    args = ap.parse_args()

    if args.mc < 0:
        ap.error(f"--mc must be >= 0 (got {args.mc})")

    if args.mc > 0:
        cell_name = _adc_defaults(args.bits)[0]
        pex_cand = args.out_dir / f"{cell_name}.pex.spice"
        spice_cand = pex_cand if pex_cand.is_file() else (args.out_dir / f"{cell_name}.spice")
        spice = find_spice(
            explicit=spice_cand if spice_cand.is_file() else None,
            prefer_pex=True,
            bits=args.bits,
        )
        assert spice is not None, (
            f"Missing built {args.bits}-bit ADC SPICE/PEX netlist "
            f"(run uv run python -m adc --bits {args.bits} first)"
        )
        if args.bits == BITS_8:
            dnl_limit = 1.75 if args.mc_global else 1.5
            s = simulate_adc_mc(
                spice,
                trials=args.mc,
                vdd=5.0,
                ar_pct_um=args.mc_ar,
                include_global=args.mc_global,
                bits=BITS_8,
            )
            mc_mode = "global+local" if s.include_global else "local"
            off_str = f", Vmid_std={s.offset_mv_std:.2f} mV" if s.offset_mv_std is not None else ""
            print(
                f"  [ADC8 MC | {spice.name} 5.0V N={s.n_trials} {mc_mode} "
                f"A_R={s.ar_pct_um:.2f}%*um] "
                f"monotonic={s.monotonic_count}/{s.n_trials} ({s.monotonic_yield * 100:.1f}%), "
                f"|DNL| mean={s.dnl_mean:.4f} (+3s={s.dnl_p3sigma:.4f}, max={s.dnl_max:.4f}) LSB, "
                f"min_dnl={s.min_dnl_mean:+.4f} (-3s={s.min_dnl_m3sigma:+.4f}, "
                f"min={s.min_dnl_min:+.4f}) LSB, "
                f"|INL| mean={s.inl_mean:.4f} (+3s={s.inl_p3sigma:.4f}, max={s.inl_max:.4f}) LSB"
                f"{off_str}",
                flush=True,
            )
            assert s.monotonic_yield >= 0.96, (
                f"ADC8 5.0V MC monotonic yield {s.monotonic_yield * 100:.1f}% < 96%"
            )
            assert s.min_dnl_m3sigma > -1.0, (
                f"ADC8 5.0V MC signed min_dnl mu-3sigma={s.min_dnl_m3sigma:+.4f} LSB <= -1.0 LSB"
            )
            assert s.dnl_p3sigma < dnl_limit, (
                f"ADC8 5.0V MC |DNL| mu+3sigma={s.dnl_p3sigma:.4f} LSB >= {dnl_limit} LSB"
            )
            assert s.inl_p3sigma < 1.0, (
                f"ADC8 5.0V MC |INL| mu+3sigma={s.inl_p3sigma:.4f} LSB >= 1.0 LSB"
            )
            return

        dnl_limit = 0.75 if args.mc_global else 0.5
        for vdd in (3.3, 5.0):
            s = simulate_adc_mc(
                spice,
                trials=args.mc,
                vdd=vdd,
                ar_pct_um=args.mc_ar,
                include_global=args.mc_global,
                bits=BITS,
            )
            mc_mode = "global+local" if s.include_global else "local"
            off_str = f", Vmid_std={s.offset_mv_std:.2f} mV" if s.offset_mv_std is not None else ""
            print(
                f"  [ADC MC | {spice.name} {vdd:.1f}V N={s.n_trials} {mc_mode} "
                f"A_R={s.ar_pct_um:.2f}%*um] "
                f"monotonic={s.monotonic_count}/{s.n_trials} ({s.monotonic_yield * 100:.1f}%), "
                f"|DNL| mean={s.dnl_mean:.4f} (+3s={s.dnl_p3sigma:.4f}, max={s.dnl_max:.4f}, "
                f"min_dnl={s.min_dnl_min:+.4f}) LSB, "
                f"|INL| mean={s.inl_mean:.4f} (+3s={s.inl_p3sigma:.4f}, max={s.inl_max:.4f}) LSB"
                f"{off_str}",
                flush=True,
            )
            assert s.monotonic_yield == 1.0, (
                f"ADC {vdd:.1f}V MC monotonic yield {s.monotonic_yield * 100:.1f}% < 100%"
            )
            assert s.dnl_p3sigma < dnl_limit, (
                f"ADC {vdd:.1f}V MC |DNL| mu+3sigma={s.dnl_p3sigma:.4f} LSB >= {dnl_limit} LSB"
            )
            assert s.inl_p3sigma < 0.5, (
                f"ADC {vdd:.1f}V MC |INL| mu+3sigma={s.inl_p3sigma:.4f} LSB >= 0.5 LSB"
            )
        return

    if args.check_spef is not None:
        spef_files = (
            [args.check_spef]
            if args.check_spef.is_file()
            else sorted(args.check_spef.rglob("*.spef"))
        )
        assert spef_files, f"No SPEF files found under {args.check_spef}"
        in_nets = (
            tuple(n.strip() for n in args.in_nets.split(",") if n.strip()) if args.in_nets else None
        )
        channels = len(in_nets) if in_nets is not None else args.channels
        tag = f"ADC{args.bits} SPEF check" if args.bits == BITS_8 else "ADC SPEF check"
        for spef in spef_files:
            res = check_adc_parasitics(spef, channels=channels, bits=args.bits, in_nets=in_nets)
            assert res.ok, "; ".join(res.violations)
            print(f"  [{tag} | {spef.name}] OK: {format_parasitics_summary(res.channels)}")
        return

    if not args.verify_only:
        build(out_dir=args.out_dir, bits=args.bits)
    if not args.build_only:
        verify(out_dir=args.out_dir, bits=args.bits)


if __name__ == "__main__":
    main()
