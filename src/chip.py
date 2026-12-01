#!/usr/bin/env python3
"""Top-level mixed-signal chip orchestrator & programmatic LibreLane placement generator.

- `tinytapeout` / `ishikai`: builds/verifies passive `r2r_ladder_4bit_sum` (ADC) and
  `r2r_ladder_8bit` (DAC) macros and derives programmatic macro + tapcell-free `clkbuf_20`
  driver placements directly from XLS-generated Verilog and target pin/floorplan geometry.
- `waferspace`: compiles the 5-track fused XLS DSLX core (`src/megabytebeat.x` top
  `megabytebeat_core`), assembles stock LibreLane configs, and runs cocotb (`analog_model`)
  + Eurorack ngspice `d_cosim` verification.
"""

from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass
import io
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tarfile
from types import SimpleNamespace
from typing import Any
import urllib.request
import zipfile

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge
import yaml

import analog
import gf180
import tools

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = REPO_ROOT / "src"
TEST_DIR = REPO_ROOT / "test"
ISHIKAI_DIR = REPO_ROOT / "ishikai"

XLS_REPO = "proppy/xls"
XLS_VERSION = "v0.0.0-11264-g628b096fe"
_VLT_VER = tools.NATIVE_MIN_TOOL_VERSIONS["verilator"]
VERILATOR_VERSION = f"v{_VLT_VER}"
MIN_VERILATOR_VERSION = tuple(int(x) for x in _VLT_VER.split("."))
RSZ_DONT_TOUCH_RX = (
    r".*(u_tiel|u_tieh|u_term|u_buf|u_inv|u_cmp|u_r2r"
    r"|term_tie|pre_drv|term_drv|in_drv|vsum|cmp_lo|cmp_raw|dac_out|dac_bus|adc_in|^ua\[).*"
)

# Shared GF180MCU 7T 5V0 analog macro & placement constants
SITE_W = 0.56
ROW_H = 3.92
ENDCAP_W = 1.12  # gf180mcu_fd_sc_mcu7t5v0__endcap (2 sites)
TAP_W = 1.12  # gf180mcu_fd_sc_mcu7t5v0__filltie (2 sites)
TAP_PITCH = 39.20  # 70 sites
CLKBUF20_W = 34.72  # gf180mcu_fd_sc_mcu7t5v0__clkbuf_20 (62 sites)

ADC_CELL_NAME = "r2r_ladder_4bit_sum"
ADC_MACRO_W = 28.00
ADC_MACRO_H = 15.12
ADC_SUM_IN_PIN_X = 25.36
ADC_SUM_IN_PIN_Y = 13.16

DAC_CELL_NAME = "r2r_ladder_8bit"
DAC_MACRO_W = 70.00
DAC_MACRO_H = 26.32
DAC_IN_PIN_X = 2.62
DAC_OUT_PIN_X = 45.20
DAC_OUT_PIN_Y = 24.36

FP_MACRO_HORIZONTAL_HALO = 4.8
FP_MACRO_VERTICAL_HALO = 4.0

DLY_EXCLUDED_CELLS = [
    f"gf180mcu_fd_sc_mcu7t5v0__dly{grp}_{drv}" for grp in "abcd" for drv in (1, 2, 4)
]

# Metal3 horizontal pin track pitch (GF180MCU 7T)
M3_PITCH = 0.56


@dataclass(frozen=True)
class _AnalogMacroSpec:
    cell: str
    path: str
    ua_idx: int
    w: float
    h: float
    pin_x: float
    pin_y: float


def _snap_up(val: float, grid: float) -> float:
    return round(math.ceil((val - 1e-9) / grid) * grid, 2)


def _snap_down(val: float, grid: float) -> float:
    return round(math.floor((val + 1e-9) / grid) * grid, 2)


def _snap_nearest(val: float, grid: float) -> float:
    return round(round(val / grid) * grid, 2)


def _xls_inst_key(name: str) -> list[int | str]:
    norm = re.sub(r"__(\d+)_inst$", r"[\1]_inst", name)
    norm = re.sub(r"(?<!\])_inst$", "[0]_inst", norm)
    return [int(tok) if tok.isdigit() else tok for tok in re.split(r"(\d+)", norm)]


def find_adc_macro_instances(verilog_path: Path, core_inst: str) -> list[str]:
    """Discover XLS #[extern_verilog] `sc_adc_ramp_1ch_4b` instance paths in channel order."""
    matches = re.findall(
        r"\bsc_adc_ramp_1ch_4b\s+(\w+)\s*\(", verilog_path.read_text(encoding="utf-8")
    )
    return [f"{core_inst}.{inst}.u_r2r" for inst in sorted(matches, key=_xls_inst_key)]


def find_dac_macro_instances(verilog_path: Path, core_inst: str) -> list[str]:
    """Discover XLS #[extern_verilog] `sc_r2r_dac_8bit` instance paths in natural channel order."""
    matches = re.findall(
        r"\bsc_r2r_dac_8bit\s+(\w+)\s*\(", verilog_path.read_text(encoding="utf-8")
    )
    if not matches:
        raise RuntimeError(f"No sc_r2r_dac_8bit instances found in {verilog_path}")
    return [f"{core_inst}.{inst}.u_r2r" for inst in sorted(matches, key=_xls_inst_key)]


def _build_macro_specs(verilog_path: Path, core_inst: str) -> list[_AnalogMacroSpec]:
    """Return all passive ADC (`ua[0..N_adc-1]`) + DAC (`ua[N_adc..N_total-1]`) macro specs."""
    adc_paths = find_adc_macro_instances(verilog_path, core_inst=core_inst)
    dac_paths = find_dac_macro_instances(verilog_path, core_inst=core_inst)
    specs: list[_AnalogMacroSpec] = []
    for idx, path in enumerate(adc_paths):
        specs.append(
            _AnalogMacroSpec(
                cell=ADC_CELL_NAME,
                path=path,
                ua_idx=idx,
                w=ADC_MACRO_W,
                h=ADC_MACRO_H,
                pin_x=ADC_SUM_IN_PIN_X,
                pin_y=ADC_SUM_IN_PIN_Y,
            )
        )
    offset = len(adc_paths)
    for idx, path in enumerate(dac_paths):
        specs.append(
            _AnalogMacroSpec(
                cell=DAC_CELL_NAME,
                path=path,
                ua_idx=offset + idx,
                w=DAC_MACRO_W,
                h=DAC_MACRO_H,
                pin_x=DAC_OUT_PIN_X,
                pin_y=DAC_OUT_PIN_Y,
            )
        )
    return specs


def _plan_dac_driver_placements(
    dac_paths: list[str],
    dac_coords: list[tuple[float, float]],
    rows: list[tuple[float, bool, float]],
    core_x0: float,
    core_x1: float,
    macro_obstacles: list[tuple[float, float, float, float]] | None = None,
) -> dict[str, dict[str, Any]]:
    """Place all `clkbuf_20` DAC drivers into disjoint, tapcell-free bays near each macro's pins."""
    obstacles = macro_obstacles or []

    bays: list[tuple[float, float, float, bool]] = []
    seen_rows: set[float] = set()
    for row_y, is_fs, tap0 in rows:
        ry = round(row_y, 2)
        if ry in seen_rows:
            continue
        seen_rows.add(ry)
        # Collect tapcell and macro-obstacle X intervals blocking this row
        blocked: list[tuple[float, float]] = []
        tx = tap0
        while tx + TAP_W <= core_x1 + 1e-6:
            if tx >= core_x0 - 1e-6:
                blocked.append((round(tx, 2), round(tx + TAP_W, 2)))
            tx = round(tx + TAP_PITCH, 2)
        for ox0, oy0, ox1, oy1 in obstacles:
            if ry < oy1 - 1e-6 and ry + ROW_H > oy0 + 1e-6:
                blocked.append(
                    (max(core_x0, _snap_down(ox0, SITE_W)), min(core_x1, _snap_up(ox1, SITE_W)))
                )

        # Merge blocked intervals and emit free bays wide enough for clkbuf_20
        blocked.sort()
        merged: list[tuple[float, float]] = []
        for a, b in blocked:
            if a >= b:
                continue
            if merged and a <= merged[-1][1] + 1e-6:
                merged[-1] = (merged[-1][0], max(merged[-1][1], b))
            else:
                merged.append((a, b))

        cursor = core_x0
        for a, b in merged:
            bx0, bx1 = round(cursor, 2), round(min(a, core_x1), 2)
            if bx1 - bx0 >= CLKBUF20_W - 1e-6:
                bays.append((ry, bx0, bx1, is_fs))
            cursor = max(cursor, b)
        if core_x1 - cursor >= CLKBUF20_W - 1e-6:
            bays.append((ry, round(cursor, 2), round(core_x1, 2), is_fs))

    pin_specs = [
        *[(f"gen_drv[{b}].u_buf", 4.76 + 2.80 * b) for b in range(7, -1, -1)],
        ("u_term", 1.96),
    ]
    prefixes = [p.removesuffix(".u_r2r") for p in dac_paths]

    def _best_in_bay(
        bx0: float, bx1: float, row_y: float, is_fs: bool, px: float, py: float
    ) -> tuple[float, float, float, str] | None:
        best = None
        n_steps = int(round((bx1 - CLKBUF20_W - bx0) / SITE_W))
        orients = (("FS", False), ("S", True)) if is_fs else (("N", False), ("FN", True))
        for k in range(n_steps + 1):
            x = round(bx0 + k * SITE_W, 2)
            if x + CLKBUF20_W > bx1 + 1e-6:
                continue
            for orient, flip_x in orients:
                zx0 = x + (CLKBUF20_W - 33.13) if flip_x else x + 12.74
                zx1 = x + (CLKBUF20_W - 12.74) if flip_x else x + 33.13
                dx = 0.0 if zx0 <= px <= zx1 else min(abs(px - zx0), abs(px - zx1))
                z_err = abs(0.5 * (zx0 + zx1) - px)
                dy = abs((row_y + 1.96) - py)
                cand = (round(dx + dy, 4), round(z_err, 4), x, orient)
                if best is None or cand < best:
                    best = cand
        return best

    used_bays: set[int] = set()
    placed: dict[tuple[int, str], tuple[str, float, float, str]] = {}
    for pin_suffix, y_off in pin_specs:
        for ch, (prefix, (mx, my)) in enumerate(zip(prefixes, dac_coords, strict=True)):
            px = mx + DAC_IN_PIN_X
            py = my + y_off
            best = None
            for bi, (row_y, bx0, bx1, is_fs) in enumerate(bays):
                if bi in used_bays:
                    continue
                # Keep drivers close to their own macro (especially vertically stacked ladders)
                if row_y < my + DAC_MACRO_H or row_y > my + DAC_MACRO_H + 55.0:
                    continue
                pos = _best_in_bay(bx0, bx1, row_y, is_fs, px, py)
                if pos is None:
                    continue
                cand = (pos[0], pos[1], row_y, bi, pos)
                if best is None or cand < best:
                    best = cand
            assert best is not None, f"No tapcell-free bay for {prefix}.{pin_suffix}"
            _, _, row_y, bi, (_, _, x, orient) = best
            used_bays.add(bi)
            placed[(ch, pin_suffix)] = (f"{prefix}.{pin_suffix}", x, row_y, orient)

    ordered: dict[str, dict[str, Any]] = {}
    for ch in range(len(prefixes)):
        for pin_suffix, _ in pin_specs:
            inst, x, row_y, orient = placed[(ch, pin_suffix)]
            ordered[inst] = {"location": [x, row_y], "orientation": orient}
    return ordered


def parse_tt_def_template(def_path: Path) -> dict[str, Any]:
    """Parse DBU, die area, ROW grid, and `ua[k]` pin X coordinates from `tt_analog_2x2.def`."""
    txt = def_path.read_text(encoding="utf-8")
    m_dbu = re.search(r"UNITS\s+DISTANCE\s+MICRONS\s+(\d+)", txt)
    if not m_dbu:
        raise RuntimeError(f"UNITS DISTANCE MICRONS not found in {def_path}")
    dbu = int(m_dbu.group(1))

    m_die = re.search(r"DIEAREA\s+\(\s*(-?\d+)\s+(-?\d+)\s*\)\s+\(\s*(-?\d+)\s+(-?\d+)\s*\)", txt)
    if not m_die:
        raise RuntimeError(f"DIEAREA not found in {def_path}")
    die_area = [int(v) / dbu for v in m_die.groups()]

    m_row = re.search(
        r"ROW\s+ROW_0\s+\S+\s+(-?\d+)\s+(-?\d+)\s+(\S+)\s+DO\s+(\d+)\s+BY\s+1\s+STEP\s+(\d+)\s+0",
        txt,
    )
    if not m_row:
        raise RuntimeError(f"ROW_0 not found in {def_path}")
    row_x0 = int(m_row.group(1)) / dbu
    row_y0 = int(m_row.group(2)) / dbu
    row0_is_fs = m_row.group(3) in ("FS", "S")
    row_sites = int(m_row.group(4))
    site_w = int(m_row.group(5)) / dbu
    row_x1 = round(row_x0 + row_sites * site_w, 2)

    ua_pins: dict[int, tuple[float, float]] = {}
    for m_pin in re.finditer(
        r"-\s+ua\[(\d+)\]\s+\+.*?\+\s+PLACED\s+\(\s*(-?\d+)\s+(-?\d+)\s*\)",
        txt,
        re.S,
    ):
        idx = int(m_pin.group(1))
        ua_pins[idx] = (int(m_pin.group(2)) / dbu, int(m_pin.group(3)) / dbu)

    return {
        "dbu": dbu,
        "die_area": die_area,
        "row_x0": row_x0,
        "row_x1": row_x1,
        "row_y0": row_y0,
        "row0_is_fs": row0_is_fs,
        "ua_pins": ua_pins,
    }


def parse_ishikai_pin_order(pin_order_path: Path, die_h: float) -> dict[int, tuple[str, float]]:
    """Compute expected `(side, y_um)` for every `ua[k]` pin from `ishikai/pin_order.cfg`."""
    sides: dict[str, list[str | int]] = {}
    cur_side: str | None = None
    for raw in pin_order_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line:
            continue
        m_side = re.match(r"^#\s*([NEWS])\b", line)
        if m_side:
            cur_side = m_side.group(1)
            sides.setdefault(cur_side, [])
            continue
        if line.startswith("#") or line.startswith("@"):
            continue
        if cur_side is None:
            continue
        m_virt = re.match(r"^\$\s*(\d+)$", line)
        if m_virt:
            sides[cur_side].append(int(m_virt.group(1)))
        else:
            sides[cur_side].append(line)

    n_tracks = int(math.floor(die_h / M3_PITCH))
    ua_positions: dict[int, tuple[str, float]] = {}
    for side in ("W", "E"):
        entries = sides.get(side, [])
        if not entries:
            continue
        total_slots = sum(item if isinstance(item, int) else 1 for item in entries)
        tracks_per_pin = n_tracks // total_slots
        used_tracks = tracks_per_pin * (total_slots - 1) + 1
        cur_track = (n_tracks - used_tracks) // 2
        for item in entries:
            if isinstance(item, int):
                cur_track += tracks_per_pin * item
                continue
            m_ua = re.fullmatch(r"ua\\\[(\d+)\\\]", item) or re.fullmatch(r"ua\[(\d+)\]", item)
            if m_ua:
                ch = int(m_ua.group(1))
                ua_positions[ch] = (side, round(cur_track * M3_PITCH, 2))
            cur_track += tracks_per_pin
    return ua_positions


def plan_tinytapeout_placements(
    verilog_path: Path,
    def_template_path: Path,
    core_inst: str = "u_megabytebeat",
) -> tuple[dict[str, dict[str, dict[str, Any]]], dict[str, dict[str, Any]]]:
    """Compute Tiny Tapeout 2x2 bottom-row ADC+DAC R-2R macro & clkbuf_20 driver placements."""
    specs = _build_macro_specs(verilog_path, core_inst=core_inst)
    tmpl = parse_tt_def_template(def_template_path)
    ua_pins = tmpl["ua_pins"]
    for spec in specs:
        if spec.ua_idx not in ua_pins:
            raise RuntimeError(f"ua[{spec.ua_idx}] pin missing from {def_template_path}")

    # Zero-stranded-site gap between adjacent macros (10.08 - 2*4.8 = 0.48 < 0.56)
    macro_gap = _snap_up(2.0 * FP_MACRO_HORIZONTAL_HALO, SITE_W)  # 10.08 um
    macro_y = round(tmpl["row_y0"] + ROW_H, 2)  # 7.84 um (ROW_1, clears bottom ua pins)

    # Order macros left-to-right matching ua[0..N-1] physical X order
    ltr_specs = sorted(specs, key=lambda s: ua_pins[s.ua_idx][0])
    rel_xs: list[float] = []
    cur_x = 0.0
    for spec in ltr_specs:
        rel_xs.append(round(cur_x, 2))
        cur_x = round(cur_x + spec.w + macro_gap, 2)
    total_w = round(rel_xs[-1] + ltr_specs[-1].w, 2)

    # Center macro analog pins on ua[k] pins, clamped clear of leftmost VPWR/VGND stripe pair
    min_x = 35.84
    max_right = _snap_down(tmpl["row_x1"] - ENDCAP_W - FP_MACRO_HORIZONTAL_HALO, SITE_W)
    desired_left = sum(
        ua_pins[spec.ua_idx][0] - (rx + spec.pin_x)
        for spec, rx in zip(ltr_specs, rel_xs, strict=True)
    ) / len(ltr_specs)
    left_x = max(min_x, _snap_nearest(desired_left, SITE_W))
    if left_x + total_w > max_right + 1e-6:
        left_x = _snap_down(max_right - total_w, SITE_W)

    coords_by_path: dict[str, tuple[float, float]] = {}
    for spec, rx in zip(ltr_specs, rel_xs, strict=True):
        coords_by_path[spec.path] = (round(left_x + rx, 2), macro_y)

    macros_by_cell: dict[str, dict[str, dict[str, Any]]] = {}
    for spec in specs:
        mx, my = coords_by_path[spec.path]
        macros_by_cell.setdefault(spec.cell, {})[spec.path] = {
            "location": [mx, my],
            "orientation": "N",
        }

    # Skip macro-boundary row (y = macro_y + 31.36 = 39.20, double-density taps); use 8 normal rows
    first_drv_y = _snap_up(macro_y + DAC_MACRO_H + FP_MACRO_VERTICAL_HALO, ROW_H) + ROW_H
    row_x0 = tmpl["row_x0"]
    core_x0 = round(row_x0 + ENDCAP_W, 2)
    core_x1 = round(tmpl["row_x1"] - ENDCAP_W, 2)
    rows: list[tuple[float, bool, float]] = []
    for r in range(8):
        ry = round(first_drv_y + r * ROW_H, 2)
        row_idx = int(round((ry - tmpl["row_y0"]) / ROW_H))
        is_fs = (row_idx % 2 == 1) ^ tmpl["row0_is_fs"]
        tap0 = round(row_x0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
        rows.append((ry, is_fs, tap0))

    obstacles = [
        (
            coords_by_path[spec.path][0] - FP_MACRO_HORIZONTAL_HALO,
            coords_by_path[spec.path][1] - FP_MACRO_VERTICAL_HALO,
            coords_by_path[spec.path][0] + spec.w + FP_MACRO_HORIZONTAL_HALO,
            coords_by_path[spec.path][1] + spec.h + FP_MACRO_VERTICAL_HALO,
        )
        for spec in specs
    ]
    dac_specs = [spec for spec in specs if spec.cell == DAC_CELL_NAME]
    drv_placements = _plan_dac_driver_placements(
        [spec.path for spec in dac_specs],
        [coords_by_path[spec.path] for spec in dac_specs],
        rows=rows,
        core_x0=core_x0,
        core_x1=core_x1,
        macro_obstacles=obstacles,
    )
    return macros_by_cell, drv_placements


def plan_ishikai_placements(
    verilog_path: Path,
    base_cfg: dict[str, Any],
    pin_order_path: Path,
    core_inst: str = "u_megabytebeat",
) -> tuple[dict[str, dict[str, dict[str, Any]]], dict[str, dict[str, Any]]]:
    """Compute ISHI-KAI 960x960 macro ADC+DAC R-2R ladder & clkbuf_20 driver placements."""
    specs = _build_macro_specs(verilog_path, core_inst=core_inst)

    die_area = base_cfg["DIE_AREA"]
    core_area = base_cfg["CORE_AREA"]
    die_h = float(die_area[3] - die_area[1])
    ua_pins = parse_ishikai_pin_order(pin_order_path, die_h=die_h)
    for spec in specs:
        if spec.ua_idx not in ua_pins:
            raise RuntimeError(f"ua[{spec.ua_idx}] not found on #W or #E in {pin_order_path}")

    # Exact OpenROAD core row grid (mirrors IFP-0028 snapping of CORE_AREA)
    row_x0 = _snap_up(float(core_area[0]), SITE_W)  # 30.24
    row_y0 = _snap_up(float(core_area[1]), ROW_H)  # 31.36 (ROW_0, N)
    row_x1 = _snap_down(float(core_area[2]), SITE_W)  # 929.60
    row_y1 = _snap_down(float(core_area[3]), ROW_H)  # 929.04 (top of ROW_228)
    core_x0 = round(row_x0 + ENDCAP_W, 2)  # 31.36
    core_x1 = round(row_x1 - ENDCAP_W, 2)  # 928.48

    # Vertical placement constraints:
    # - snap macro Y to even ROW_H (2 * 3.92 = 7.84 um) for uniform row parity above every ladder
    # - keep >= 10 rows above bottom core edge and >= 7 clean rows above top DAC (or 4 above ADC)
    min_my = _snap_up(row_y0 + 10 * ROW_H, 2 * ROW_H)  # 70.56
    max_dac_my = _snap_down(row_y1 - 2 * ROW_H - 14 * ROW_H, 2 * ROW_H)  # 862.40
    max_adc_my = _snap_down(row_y1 - 2 * ROW_H - 8 * ROW_H, 2 * ROW_H)  # 885.92

    coords_by_path: dict[str, tuple[float, float]] = {}
    for side in ("W", "E"):
        side_specs = sorted(
            (s for s in specs if ua_pins[s.ua_idx][0] == side),
            key=lambda s: ua_pins[s.ua_idx][1],
        )
        if not side_specs:
            continue
        max_ys = [max_dac_my if s.cell == DAC_CELL_NAME else max_adc_my for s in side_specs]
        pitches = [
            round((20 if s.cell == DAC_CELL_NAME else 10) * ROW_H, 2) for s in side_specs[:-1]
        ]
        ys = [
            max(min_my, min(max_y, _snap_nearest(ua_pins[s.ua_idx][1] - s.pin_y, 2 * ROW_H)))
            for s, max_y in zip(side_specs, max_ys, strict=True)
        ]
        # Forward pass: enforce minimum vertical pitch going upward
        for i in range(1, len(ys)):
            if ys[i] < ys[i - 1] + pitches[i - 1] - 1e-6:
                ys[i] = round(ys[i - 1] + pitches[i - 1], 2)
        # Backward pass: if top ladder exceeded its ceiling, pull the stack down cleanly
        if ys[-1] > max_ys[-1] + 1e-6:
            ys[-1] = max_ys[-1]
            for i in range(len(ys) - 2, -1, -1):
                if ys[i] > ys[i + 1] - pitches[i] + 1e-6:
                    ys[i] = round(ys[i + 1] - pitches[i], 2)
        if ys[0] < min_my - 1e-6:
            raise RuntimeError(f"Cannot pack {len(side_specs)} ladders on side {side}: {ys}")
        for s, my in zip(side_specs, ys, strict=True):
            mx = round(row_x0 + 30.24, 2) if side == "W" else round(row_x1 - s.w - 38.64, 2)
            coords_by_path[s.path] = (mx, my)

    macros_by_cell: dict[str, dict[str, dict[str, Any]]] = {}
    for spec in specs:
        mx, my = coords_by_path[spec.path]
        macros_by_cell.setdefault(spec.cell, {})[spec.path] = {
            "location": [mx, my],
            "orientation": "N",
        }

    # Build tapcell-free driver row list: 6 normal rows directly above each DAC ladder's boundary
    # row (skipping the macro-boundary row at my + 31.36 where OpenROAD inserts double-density taps).
    dac_specs = [spec for spec in specs if spec.cell == DAC_CELL_NAME]
    rows: list[tuple[float, bool, float]] = []
    top_boundary_y = round(row_y1 - ROW_H, 2)  # ROW_228 (925.12, double-density taps)
    for spec in dac_specs:
        _, my = coords_by_path[spec.path]
        first_drv_y = _snap_up(my + DAC_MACRO_H + FP_MACRO_VERTICAL_HALO, ROW_H) + ROW_H
        for r in range(6):
            ry = round(first_drv_y + r * ROW_H, 2)
            if ry >= top_boundary_y - 1e-6:
                continue
            row_idx = int(round((ry - row_y0) / ROW_H))
            is_fs = row_idx % 2 == 1
            tap0 = round(row_x0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
            rows.append((ry, is_fs, tap0))

    obstacles = [
        (
            coords_by_path[spec.path][0] - FP_MACRO_HORIZONTAL_HALO,
            coords_by_path[spec.path][1] - FP_MACRO_VERTICAL_HALO,
            coords_by_path[spec.path][0] + spec.w + FP_MACRO_HORIZONTAL_HALO,
            coords_by_path[spec.path][1] + spec.h + FP_MACRO_VERTICAL_HALO,
        )
        for spec in specs
    ]
    drv_placements = _plan_dac_driver_placements(
        [spec.path for spec in dac_specs],
        [coords_by_path[spec.path] for spec in dac_specs],
        rows=rows,
        core_x0=core_x0,
        core_x1=core_x1,
        macro_obstacles=obstacles,
    )
    return macros_by_cell, drv_placements


def _rewrite_dir_refs(obj: Any, src_dir: Path, dst_dir: Path) -> Any:
    """Recursively rewrite `dir::...` paths from `src_dir` to be relative to `dst_dir`."""
    if isinstance(obj, str) and obj.startswith("dir::"):
        target = (src_dir / obj[len("dir::") :]).resolve()
        return f"dir::{os.path.relpath(target, dst_dir.resolve())}"
    if isinstance(obj, list):
        return [_rewrite_dir_refs(v, src_dir, dst_dir) for v in obj]
    if isinstance(obj, dict):
        return {k: _rewrite_dir_refs(v, src_dir, dst_dir) for k, v in obj.items()}
    return obj


def generate_config(
    target: str,
    verilog_path: Path,
    out_path: Path,
    base_config_path: Path | None = None,
    def_template_path: Path | None = None,
    pin_order_path: Path | None = None,
    core_inst: str = "u_megabytebeat",
) -> Path:
    """Merge base config with programmatically generated macro & clkbuf_20 driver placements."""
    out_path = out_path.resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    if target == "tinytapeout":
        base_path = (base_config_path or (SRC_DIR / "config.json")).resolve()
        def_path = (def_template_path or (REPO_ROOT / "gen/tt_analog_2x2.def")).resolve()
        # Strip JSON comment keys ("//") while keeping all real config values cleanly
        base_cfg = json.loads(
            base_path.read_text(encoding="utf-8"),
            object_pairs_hook=lambda pairs: {k: v for k, v in pairs if k != "//"},
        )
        cfg = _rewrite_dir_refs(base_cfg, base_path.parent, out_path.parent)
        macros_by_cell, drv_placements = plan_tinytapeout_placements(
            verilog_path=verilog_path,
            def_template_path=def_path,
            core_inst=core_inst,
        )
    elif target == "ishikai":
        base_path = (base_config_path or (ISHIKAI_DIR / "config.yaml")).resolve()
        pin_cfg = (pin_order_path or (ISHIKAI_DIR / "pin_order.cfg")).resolve()
        base_cfg = yaml.safe_load(base_path.read_text(encoding="utf-8"))
        cfg = _rewrite_dir_refs(copy.deepcopy(base_cfg), base_path.parent, out_path.parent)
        macros_by_cell, drv_placements = plan_ishikai_placements(
            verilog_path=verilog_path,
            base_cfg=base_cfg,
            pin_order_path=pin_cfg,
            core_inst=core_inst,
        )
    else:
        raise ValueError(f"Unsupported target: {target}")

    # Inject shared GF180 analog constants and programmatic placements
    cfg["FP_MACRO_HORIZONTAL_HALO"] = FP_MACRO_HORIZONTAL_HALO
    cfg["FP_MACRO_VERTICAL_HALO"] = FP_MACRO_VERTICAL_HALO
    cfg["IGNORE_DISCONNECTED_MODULES"] = [
        cell for cell in (DAC_CELL_NAME, ADC_CELL_NAME) if cell in macros_by_cell
    ]
    cfg["EXTRA_EXCLUDED_CELLS"] = list(DLY_EXCLUDED_CELLS)
    macros_cfg = cfg.setdefault("MACROS", {})
    for cell_name, insts in macros_by_cell.items():
        macros_cfg.setdefault(cell_name, {})["instances"] = insts
    cfg["MANUAL_GLOBAL_PLACEMENTS"] = drv_placements

    if out_path.suffix == ".json":
        out_path.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
    else:
        out_path.write_text(
            yaml.safe_dump(cfg, sort_keys=False, default_flow_style=False),
            encoding="utf-8",
        )

    counts = ", ".join(f"{len(insts)}x {cell}" for cell, insts in macros_by_cell.items())
    print(
        f"[chip] Generated {target} config -> {out_path} "
        f"({counts}, {len(drv_placements)}x clkbuf_20 drivers)"
    )
    for cell_name, insts in macros_by_cell.items():
        for name, info in insts.items():
            print(
                f"  macro [{cell_name}] {name}: loc={info['location']} orient={info['orientation']}"
            )
    return out_path


def _eval_tracks_py(t: int, a: int, b: int, c: int, d: int) -> list[int]:
    ab = (b << 4) | a
    cd = (d << 4) | c
    ab_nz = 1 if ab == 0 else ab
    return [
        (t * (ab & (t >> cd))) & 0xFF,
        (t | (t % ab_nz) | (t % (cd + 2))) & 0xFF,
        ((t >> c) if ((t >> a) & b) != 0 else (((~t & 0xFFFFFFFF) + 1) >> d)) & 0xFF,
        ((t * ((t >> a) | (t >> b))) & cd) & 0xFF,
        (((t * a) & (t >> b)) | ((t * c) & (t >> d))) & 0xFF,
    ]


@cocotb.test()
async def test_megabytebeat_chip_core(dut) -> None:
    """End-to-end cocotb test using Python R-2R analog models (runs identically on RTL & GL)."""
    if str(TEST_DIR) not in sys.path:
        sys.path.insert(0, str(TEST_DIR))
    from analog_model import R2RAdcModel, R2RDacModel

    adc_model = R2RAdcModel(dut, drive_handle=dut.adc_in, expected_channels=4, vdd=5.0)
    dac_model = R2RDacModel(dut, expected_channels=None, vdd=5.0)
    tracks = dac_model.channels
    assert tracks in (2, 5), f"Unexpected DAC channel count: {tracks}"

    for pwr in ("VPWR", "VDD"):
        if hasattr(dut, pwr):
            getattr(dut, pwr).value = 1
    for gnd in ("VGND", "VSS"):
        if hasattr(dut, gnd):
            getattr(dut, gnd).value = 0

    cocotb.start_soon(Clock(dut.clk, 2000, unit="ns").start())
    dut.rst_n.value = 0
    dut.bpm_in.value = 0
    dut.adc_in.value = 0
    for _ in range(4):
        await RisingEdge(dut.clk)

    # Reset standby power-gating: all 4 ADC ladders and all DAC ladders clamped to 0 V.
    assert adc_model.ladder_codes() == [0] * 4
    assert dac_model.codes() == [0] * tracks

    # Drive 4 analog CV voltages (a=5, b=1, c=3, d=0) via event-driven R2RAdcModel.
    adc_model.set_codes([5, 1, 3, 0])
    adc_model.start()
    dut.rst_n.value = 1

    # Verify exact 8-bit DAC codes across 2 sweeps (32 clocks = 8 samples at 120 BPM).
    # First 3 samples (t=0..2) use init params 0x0a2a; tick 15 latches [5,1,3,0] for t>=3.
    # Each sample latches into State.pcm on the rising edge of ticks 3,7,11,15,19,23,27,31.
    t_idx = 0
    for cyc in range(36):
        await RisingEdge(dut.clk)
        if cyc >= 4 and (cyc - 4) % 4 == 0 and t_idx < 8:
            params = (5, 1, 3, 0) if t_idx >= 3 else (10, 2, 10, 0)
            exp = _eval_tracks_py(t_idx, *params)[:tracks]
            got = dac_model.codes()
            assert got == exp, f"t={t_idx} DAC mismatch: got {got}, expected {exp}"
            t_idx += 1
    assert t_idx == 8

    # Run extended closed-loop sweep with live CV change + BPM pulse and check full 8-bit activity.
    adc_model.set_codes([10, 2, 10, 0])
    unique_codes = [set() for _ in range(tracks)]
    for cyc in range(600):
        dut.bpm_in.value = 1 if cyc in (100, 1200) else 0
        await RisingEdge(dut.clk)
        for ch, code in enumerate(dac_model.codes()):
            unique_codes[ch].add(code)

    adc_model.stop()
    dut._log.info(f"{tracks}x 8-bit DAC unique codes seen: {[len(s) for s in unique_codes]}")
    assert all(len(s) >= 4 for s in unique_codes), f"Low DAC activity: {unique_codes}"


def find_or_fetch_xls_bin_dir() -> Path:
    """Locate XLS CLI binaries supporting impl-style procs (caching release tarball if needed)."""
    env_dir = os.environ.get("XLS_BIN_DIR")
    if env_dir and (Path(env_dir) / "ir_converter_main").exists():
        return Path(env_dir)
    in_path = shutil.which("ir_converter_main")
    if in_path:
        return Path(in_path).parent

    cache_dir = Path.home() / ".cache/xls" / f"xls-{XLS_VERSION}-linux-x64"
    if not (cache_dir / "ir_converter_main").exists():
        cache_dir.parent.mkdir(parents=True, exist_ok=True)
        url = (
            f"https://github.com/{XLS_REPO}/releases/download/{XLS_VERSION}/"
            f"xls-{XLS_VERSION}-linux-x64.tar.gz"
        )
        print(f"[xls] Fetching XLS {XLS_VERSION} ({XLS_REPO}) -> {cache_dir} ...")
        with urllib.request.urlopen(url) as resp:
            data = resp.read()
        with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as tf:
            tf.extractall(cache_dir.parent)
    return cache_dir


def _parse_verilator_version(bin_path: str | Path) -> tuple[int, int] | None:
    try:
        out = subprocess.check_output([str(bin_path), "--version"], text=True)
    except (OSError, subprocess.CalledProcessError):
        return None
    m = re.search(r"Verilator\s+(\d+)\.(\d+)", out)
    return (int(m.group(1)), int(m.group(2))) if m else None


def ensure_modern_verilator() -> Path:
    """Ensure Verilator >= 5.054 is on PATH/VERILATOR_ROOT (auto-caching prebuilt zip if needed)."""
    existing = shutil.which("verilator")
    if existing:
        ver = _parse_verilator_version(existing)
        if ver is not None and ver >= MIN_VERILATOR_VERSION:
            return Path(existing).resolve().parent

    cache_dir = Path.home() / ".cache/verilator" / VERILATOR_VERSION
    vlt_bin = cache_dir / "bin/verilator"
    if not vlt_bin.exists():
        asset = (
            "verilator-macos-15.zip" if sys.platform == "darwin" else "verilator-ubuntu-24.04.zip"
        )
        url = (
            f"https://github.com/veryl-lang/verilator-package/releases/download/"
            f"{VERILATOR_VERSION}/{asset}"
        )
        print(f"[verilator] Fetching Verilator {VERILATOR_VERSION} ({asset}) -> {cache_dir} ...")
        cache_dir.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(url) as resp:
            data = resp.read()
        with zipfile.ZipFile(io.BytesIO(data)) as zf:
            for info in zf.infolist():
                target = Path(zf.extract(info, cache_dir))
                mode = info.external_attr >> 16
                if mode:
                    target.chmod(mode)
    vlt_mk = cache_dir / "include/verilated.mk"
    if vlt_mk.exists():
        mk_txt = vlt_mk.read_text()
        if shutil.which("mold") is None:
            mk_txt = mk_txt.replace("-fuse-ld=mold", "")
        if shutil.which("ccache") is None:
            mk_txt = re.sub(r"(?m)^OBJCACHE\s*\?=.*ccache.*$", "OBJCACHE ?=", mk_txt)
        vlt_mk.write_text(mk_txt)

    os.environ["VERILATOR_ROOT"] = str(cache_dir)
    bin_dir = str(cache_dir / "bin")
    if bin_dir not in os.environ.get("PATH", "").split(os.pathsep):
        os.environ["PATH"] = f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '')}"
    return cache_dir / "bin"


def compile_xls_core(
    dslx_path: Path,
    top: str,
    module_name: str,
    out_dir: Path,
    check: bool = True,
    delay_model: str = "gf180mcu_5v0",
) -> Path:
    """Compile fused DSLX proc (with #[extern_verilog] ADC/DAC FFI) -> SystemVerilog via XLS CLI."""
    out_dir.mkdir(parents=True, exist_ok=True)
    xls_bin = find_or_fetch_xls_bin_dir()
    stdlib_dir = xls_bin / "xls/dslx/stdlib"
    stdlib_args = [f"--dslx_stdlib_path={stdlib_dir}"] if stdlib_dir.is_dir() else []

    if check:
        subprocess.run(
            [
                str(xls_bin / "interpreter_main"),
                "--compare=jit",
                *stdlib_args,
                f"--dslx_path={dslx_path.parent}",
                str(dslx_path),
            ],
            check=True,
        )

    ir_path = out_dir / f"{module_name}.ir"
    opt_ir_path = out_dir / f"{module_name}.opt.ir"
    sv_path = out_dir / f"{module_name}.sv"

    ir_path.write_text(
        subprocess.run(
            [
                str(xls_bin / "ir_converter_main"),
                *stdlib_args,
                f"--dslx_path={dslx_path.parent}",
                f"--top={top}",
                str(dslx_path),
            ],
            check=True,
            capture_output=True,
            text=True,
        ).stdout
    )
    opt_ir_path.write_text(
        subprocess.run(
            [
                str(xls_bin / "opt_main"),
                f"--delay_model={delay_model}",
                f"--area_model={delay_model}",
                str(ir_path),
            ],
            check=True,
            capture_output=True,
            text=True,
        ).stdout
    )
    sv_path.write_text(
        subprocess.run(
            [
                str(xls_bin / "codegen_main"),
                f"--delay_model={delay_model}",
                "--clock_period_ps=476837",
                "--ffi_fallback_delay_ps=500",
                f"--module_name={module_name}",
                "--reset=reset",
                "--use_system_verilog=true",
                str(opt_ir_path),
            ],
            check=True,
            capture_output=True,
            text=True,
        ).stdout
    )
    return sv_path


def _rel_dir_ref(path: Path, base_dir: Path) -> str:
    return f"dir::{os.path.relpath(path.resolve(), base_dir.resolve())}"


def emit_librelane_overlays(
    adc_col,
    dac_col,
    core_v: Path,
    out_dir: Path,
) -> Path:
    chip_core_v = SRC_DIR / "megabytebeat_chip_core.v"
    v_files = [
        _rel_dir_ref(chip_core_v, out_dir),
        _rel_dir_ref(core_v, out_dir),
        _rel_dir_ref(adc_col.wrapper_verilog, out_dir),
        _rel_dir_ref(dac_col.wrapper_verilog, out_dir),
    ]
    extra_lefs = [_rel_dir_ref(adc_col.lef, out_dir), _rel_dir_ref(dac_col.lef, out_dir)]
    extra_gds = [_rel_dir_ref(adc_col.gds, out_dir), _rel_dir_ref(dac_col.gds, out_dir)]
    extra_libs = [_rel_dir_ref(adc_col.lib, out_dir), _rel_dir_ref(dac_col.lib, out_dir)]
    extra_v = [
        _rel_dir_ref(adc_col.macro_verilog, out_dir),
        _rel_dir_ref(dac_col.macro_verilog, out_dir),
    ]
    extra_spice = [_rel_dir_ref(adc_col.spice, out_dir), _rel_dir_ref(dac_col.spice, out_dir)]

    (out_dir / "waferspace_config.yaml").write_text(
        "\n".join(
            [
                "# Stock LibreLane overlay for wafer-space/gf180mcu-project-template",
                "VERILOG_FILES:",
                *[f"  - {p}" for p in v_files],
                "EXTRA_LEFS:",
                *[f"  - {p}" for p in extra_lefs],
                "EXTRA_GDS:",
                *[f"  - {p}" for p in extra_gds],
                "EXTRA_LIBS:",
                *[f"  - {p}" for p in extra_libs],
                "EXTRA_VERILOG_MODELS:",
                *[f"  - {p}" for p in extra_v],
                "EXTRA_SPICE_MODELS:",
                *[f"  - {p}" for p in extra_spice],
                f"RSZ_DONT_TOUCH_RX: '{RSZ_DONT_TOUCH_RX}'",
                "DESIGN_REPAIR_BUFFER_INPUT_PORTS: false",
                "DESIGN_REPAIR_BUFFER_OUTPUT_PORTS: false",
                "CLOCK_PERIOD: 30517.5",
                "",
            ]
        )
    )
    return chip_core_v


def run_rtl_and_gl_sim(
    out_dir: Path,
    chip_core_v: Path,
    adc_col,
    dac_col,
    core_v: Path,
    tracks: int,
    gl_netlist: Path | None = None,
    sim_tool: str | None = None,
) -> None:
    """Run in-file @cocotb.test() via cocotb_tools.runner (default: Verilator) on RTL and GL."""
    from cocotb_tools.runner import VerilatorControlFile, get_runner

    sim_name = (sim_tool or os.environ.get("SIM") or "verilator").lower()
    is_verilator = sim_name == "verilator"
    if is_verilator:
        ensure_modern_verilator()
    vlt_cfg = [VerilatorControlFile(TEST_DIR / "verilator.vlt")] if is_verilator else []
    vlt_args = ["--no-public-flat-rw", "--no-timing"] if is_verilator else []

    rtl_sources = [
        *vlt_cfg,
        chip_core_v,
        core_v,
        adc_col.wrapper_verilog,
        dac_col.wrapper_verilog,
        adc_col.macro_verilog,
        dac_col.macro_verilog,
    ]
    rtl_build_dir = out_dir / "sim_build_rtl"
    runner = get_runner(sim_name)
    runner.build(
        sources=rtl_sources,
        hdl_toplevel="megabytebeat_chip_core",
        parameters={"TRACKS": tracks},
        defines={"SIM": 1},
        build_args=vlt_args,
        timescale=("1ns", "1ps"),
        build_dir=rtl_build_dir,
        always=True,
    )
    res_xml = runner.test(
        hdl_toplevel="megabytebeat_chip_core",
        test_module="chip",
        build_dir=rtl_build_dir,
        test_dir=SRC_DIR,
        results_xml=rtl_build_dir / "results.xml",
        extra_env={"R2R_SPICE": str(dac_col.pex_spice.resolve()), "SIM": sim_name},
    )
    assert "<failure" not in Path(res_xml).read_text(), "RTL cocotb test failed!"

    if gl_netlist is not None and gl_netlist.exists():
        sc_v = gf180.SC_DIR / "verilog/gf180mcu_fd_sc_mcu7t5v0.v"
        prim_v = gf180.SC_DIR / "verilog/primitives.v"
        gl_defines: dict[str, int | str] = {"SIM": 1, "FUNCTIONAL": 1}
        if not is_verilator:
            gl_defines["UNIT_DELAY"] = "#1"
        if gl_netlist.name.endswith(".pnl.v"):
            gl_defines["USE_POWER_PINS"] = 1
        gl_build_dir = out_dir / "sim_build_gl"
        runner_gl = get_runner(sim_name)
        runner_gl.build(
            sources=[
                *vlt_cfg,
                gl_netlist,
                adc_col.macro_verilog,
                dac_col.macro_verilog,
                prim_v,
                sc_v,
            ],
            hdl_toplevel="megabytebeat_chip_core",
            defines=gl_defines,
            build_args=vlt_args,
            timescale=("1ns", "1ps"),
            build_dir=gl_build_dir,
            always=True,
        )
        gl_env = {
            "R2R_SPICE": str(dac_col.pex_spice.resolve()),
            "GATES": "yes",
            "SIM": sim_name,
        }
        if (out_dir / "final/spef").is_dir():
            gl_env["SPEF_FILE"] = str((out_dir / "final/spef").resolve())
        res_gl_xml = runner_gl.test(
            hdl_toplevel="megabytebeat_chip_core",
            test_module="chip",
            build_dir=gl_build_dir,
            test_dir=SRC_DIR,
            results_xml=gl_build_dir / "results.xml",
            extra_env=gl_env,
        )
        assert "<failure" not in Path(res_gl_xml).read_text(), "GL cocotb test failed!"


def run_stock_librelane(
    out_dir: Path,
    chip_core_v: Path,
    adc_col,
    dac_col,
    core_v: Path,
    tracks: int,
    dockerized: bool = False,
) -> Path:
    """Emit stock LibreLane Classic config for `megabytebeat_chip_core` and invoke CLI."""
    ll_cfg = out_dir / "librelane_core_config.json"
    v_files = [
        _rel_dir_ref(chip_core_v, out_dir),
        _rel_dir_ref(core_v, out_dir),
        _rel_dir_ref(adc_col.wrapper_verilog, out_dir),
        _rel_dir_ref(dac_col.wrapper_verilog, out_dir),
    ]
    die_w = max(560, 180 + tracks * 56 + 40)
    die_h = 360
    adc_paths = find_adc_macro_instances(core_v, core_inst="u_core")
    adc_insts = {
        path: {"location": [round(18.0 + ch * 38.0, 2), 310.0], "orientation": "N"}
        for ch, path in enumerate(adc_paths)
    }
    dac_paths = find_dac_macro_instances(core_v, core_inst="u_core")[:tracks]
    dac_insts = {
        path: {"location": [round(180.0 + t * 56.0, 2), 298.8], "orientation": "N"}
        for t, path in enumerate(dac_paths)
    }
    sdc_ref = _rel_dir_ref(SRC_DIR / "megabytebeat_chip_core.sdc", out_dir)
    cfg = {
        "DESIGN_NAME": "megabytebeat_chip_core",
        "USE_SLANG": True,
        "VERILOG_FILES": v_files,
        "PNR_SDC_FILE": sdc_ref,
        "SIGNOFF_SDC_FILE": sdc_ref,
        "MACROS": {
            adc_col.cell_name: {
                "gds": [_rel_dir_ref(adc_col.gds, out_dir)],
                "lef": [_rel_dir_ref(adc_col.lef, out_dir)],
                "vh": [_rel_dir_ref(adc_col.macro_verilog, out_dir)],
                "lib": {"*": [_rel_dir_ref(adc_col.lib, out_dir)]},
                "spice": [_rel_dir_ref(adc_col.spice, out_dir)],
                "instances": adc_insts,
            },
            dac_col.cell_name: {
                "gds": [_rel_dir_ref(dac_col.gds, out_dir)],
                "lef": [_rel_dir_ref(dac_col.lef, out_dir)],
                "vh": [_rel_dir_ref(dac_col.macro_verilog, out_dir)],
                "lib": {"*": [_rel_dir_ref(dac_col.lib, out_dir)]},
                "spice": [_rel_dir_ref(dac_col.spice, out_dir)],
                "instances": dac_insts,
            },
        },
        "FP_MACRO_HORIZONTAL_HALO": FP_MACRO_HORIZONTAL_HALO,
        "FP_MACRO_VERTICAL_HALO": FP_MACRO_VERTICAL_HALO,
        "IGNORE_DISCONNECTED_MODULES": [DAC_CELL_NAME, ADC_CELL_NAME],
        "EXTRA_EXCLUDED_CELLS": list(DLY_EXCLUDED_CELLS),
        "CLOCK_PORT": "clk",
        "CLOCK_PERIOD": 30517.5,
        "FP_SIZING": "absolute",
        "DIE_AREA": [0, 0, die_w, die_h],
        "PL_TARGET_DENSITY_PCT": 65,
        "RSZ_DONT_TOUCH_RX": RSZ_DONT_TOUCH_RX,
        "RUN_HEURISTIC_DIODE_INSERTION": False,
        "DESIGN_REPAIR_BUFFER_INPUT_PORTS": False,
        "DESIGN_REPAIR_BUFFER_OUTPUT_PORTS": False,
        "GRT_ALLOW_CONGESTION": True,
    }
    ll_cfg.write_text(json.dumps(cfg, indent=2) + "\n")
    ll_bin = shutil.which("librelane") or str(Path(sys.executable).parent / "librelane")
    use_docker = dockerized or (shutil.which("openroad") is None)
    cmd = [ll_bin]
    if use_docker:
        cmd += [
            "-m",
            str(gf180.PDK_ROOT),
            "-m",
            str(REPO_ROOT),
            "--docker-no-tty",
            "--dockerized",
        ]
    cmd += [
        "--pdk",
        "gf180mcuD",
        "--pdk-root",
        str(gf180.PDK_ROOT),
        "--manual-pdk",
        "--scl",
        "gf180mcu_fd_sc_mcu7t5v0",
        "--save-views-to",
        str(out_dir / "final"),
        str(ll_cfg),
    ]
    print(f"[librelane] Running: {' '.join(cmd)}")
    subprocess.run(cmd, check=True)
    return (
        next((out_dir / "final/pnl").glob("*.pnl.v"))
        if (out_dir / "final/pnl").exists()
        else next((out_dir / "final/nl").glob("*.nl.v"))
    )


def build_waferspace_chip(
    tracks: int = 5,
    adc_channels: int = 4,
    adc_bits: int = 4,
    dac_bits: int = 8,
    out_dir: Path = REPO_ROOT / "gen",
    sim: bool = False,
    sim_tool: str | None = None,
    cosim: bool = False,
    spef_path: Path | None = None,
    run_ll: bool = False,
    dockerized: bool = False,
) -> None:
    """Build/verify analog macros, compile 5-track XLS core, and run waferspace sim/cosim/PnR."""
    import adc
    import dac

    out_dir.mkdir(parents=True, exist_ok=True)
    dac_dir = out_dir / "dac"
    dac.build(out_dir=dac_dir)
    dac.verify(out_dir=dac_dir)
    dac_col = SimpleNamespace(
        cell_name=dac.CELL_NAME,
        bits=dac_bits,
        gds=dac_dir / f"{dac.CELL_NAME}.gds",
        lef=dac_dir / f"{dac.CELL_NAME}.lef",
        lib=dac_dir / f"{dac.CELL_NAME}.lib",
        macro_verilog=SRC_DIR / f"{dac.CELL_NAME}.v",
        wrapper_verilog=SRC_DIR / "sc_r2r_dac_8bit.v",
        spice=dac_dir / f"{dac.CELL_NAME}.spice",
        pex_spice=dac_dir / f"{dac.CELL_NAME}.pex.spice",
    )

    adc_dir = out_dir / "adc"
    adc.build(out_dir=adc_dir)
    adc.verify(out_dir=adc_dir)
    adc_col = SimpleNamespace(
        cell_name=adc.CELL_NAME,
        channels=adc_channels,
        bits=adc_bits,
        gds=adc_dir / f"{adc.CELL_NAME}.gds",
        lef=adc_dir / f"{adc.CELL_NAME}.lef",
        lib=adc_dir / f"{adc.CELL_NAME}.lib",
        macro_verilog=SRC_DIR / f"{adc.CELL_NAME}.v",
        wrapper_verilog=SRC_DIR / "sc_adc_ramp_1ch_4b.v",
        spice=adc_dir / f"{adc.CELL_NAME}.spice",
        pex_spice=adc_dir / f"{adc.CELL_NAME}.pex.spice",
    )

    core_v = compile_xls_core(
        dslx_path=SRC_DIR / "megabytebeat.x",
        top="megabytebeat_core",
        module_name="megabytebeat_core",
        out_dir=out_dir / "xls",
        check=True,
    )

    chip_core_v = emit_librelane_overlays(adc_col, dac_col, core_v, out_dir)
    print(
        f"[chip] Assembled waferspace collateral "
        f"({adc_channels}x{adc_bits}b ADC + {tracks}x{dac_bits}b DAC) -> {out_dir}"
    )

    gl_nl: Path | None = None
    if run_ll:
        gl_nl = run_stock_librelane(
            out_dir,
            chip_core_v,
            adc_col,
            dac_col,
            core_v,
            tracks,
            dockerized=dockerized,
        )
        spef_dir = out_dir / "final/spef"
        if spef_dir.is_dir():
            in_nets = [f"adc_in[{ch}]" for ch in range(adc_channels)]
            out_nets = [f"dac_out[{ch}]" for ch in range(tracks)]
            for spef in sorted(spef_dir.rglob("*.spef")):
                adc_spef_res = adc.check_adc_parasitics(
                    spef, channels=adc_channels, in_nets=in_nets
                )
                assert adc_spef_res.ok, "; ".join(adc_spef_res.violations)
                print(
                    f"  [ADC SPEF check | {spef.name}] OK: "
                    f"{adc.format_parasitics_summary(adc_spef_res.channels)}"
                )
                spef_res = dac.check_dac_parasitics(spef, channels=tracks, out_nets=out_nets)
                assert spef_res.ok, "; ".join(spef_res.violations)
                print(
                    f"  [SPEF check | {spef.name}] OK: "
                    f"{dac.format_parasitics_summary(spef_res.channels)}"
                )

    if sim:
        run_rtl_and_gl_sim(
            out_dir,
            chip_core_v,
            adc_col,
            dac_col,
            core_v,
            tracks,
            gl_netlist=gl_nl,
            sim_tool=sim_tool,
        )

    if cosim:
        ensure_modern_verilator()
        from cosim import run_eurorack_cosim

        run_eurorack_cosim(gen_dir=out_dir, tracks=tracks, spef_path=spef_path)

    chip_gds = out_dir / "megabytebeat_chip_core.gds"
    if not chip_gds.exists() and (out_dir / "final/gds").exists():
        chip_gds = next((out_dir / "final/gds").glob("*.gds"), chip_gds)
    if chip_gds.exists():
        chip_png = analog.render_gds(
            chip_gds, out_dir / "megabytebeat_chip_core.png", width=2400, height=960
        )
        print(f"[chip] Rendered {chip_png}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--target",
        choices=("waferspace", "tinytapeout", "ishikai"),
        default="waferspace",
    )
    ap.add_argument(
        "--verilog",
        type=Path,
        default=None,
        help="Path to XLS-generated megabytebeat.{sv,v} (tinytapeout / ishikai)",
    )
    ap.add_argument("--base-config", type=Path, default=None)
    ap.add_argument("--def-template", type=Path, default=None)
    ap.add_argument("--pin-order", type=Path, default=None)
    ap.add_argument("--core-inst", type=str, default="u_megabytebeat")
    ap.add_argument(
        "--adc-out-dir",
        type=Path,
        default=REPO_ROOT / "gen/adc",
        help="Output directory for passive r2r_ladder_4bit_sum macro build (default: gen/adc)",
    )
    ap.add_argument(
        "--dac-out-dir",
        type=Path,
        default=REPO_ROOT / "gen/dac",
        help="Output directory for passive r2r_ladder_8bit macro build (default: gen/dac)",
    )
    ap.add_argument(
        "--skip-macros",
        "--skip-dac",
        dest="skip_macros",
        action="store_true",
        help="Skip building/verifying passive ADC/DAC macros and only emit LibreLane config",
    )
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument(
        "--tracks",
        type=int,
        default=5,
        help="Number of analog output tracks for waferspace target (default: 5)",
    )
    ap.add_argument("--adc-channels", type=int, default=4)
    ap.add_argument("--adc-bits", type=int, default=4)
    ap.add_argument("--dac-bits", type=int, default=8)
    ap.add_argument("--out-dir", type=Path, default=REPO_ROOT / "gen")
    ap.add_argument(
        "--sim",
        action="store_true",
        help="Run waferspace SystemVerilog RTL simulation (and GL simulation if netlist built)",
    )
    ap.add_argument(
        "--sim-tool",
        choices=("verilator", "icarus"),
        default=None,
        help="cocotb HDL simulator for waferspace target (default: $SIM or verilator)",
    )
    ap.add_argument(
        "--cosim",
        action="store_true",
        help="Run closed-loop Eurorack mixed-signal ngspice d_cosim + Verilator check",
    )
    ap.add_argument(
        "--spef",
        type=Path,
        default=None,
        help="Post-PnR SPEF file or directory to inject into --cosim (default: <out-dir>/final/spef)",
    )
    ap.add_argument(
        "--librelane",
        action="store_true",
        help="Run stock LibreLane hardening flow end-to-end (waferspace target)",
    )
    ap.add_argument("--dockerized", action="store_true", help="Force Dockerized LibreLane run")
    args = ap.parse_args()

    if args.target == "waferspace":
        build_waferspace_chip(
            tracks=args.tracks,
            adc_channels=args.adc_channels,
            adc_bits=args.adc_bits,
            dac_bits=args.dac_bits,
            out_dir=args.out_dir,
            sim=args.sim,
            sim_tool=args.sim_tool,
            cosim=args.cosim,
            spef_path=args.spef,
            run_ll=args.librelane,
            dockerized=args.dockerized,
        )
        return

    if args.target == "tinytapeout":
        verilog = args.verilog or (SRC_DIR / "megabytebeat.sv")
        out = args.out or (REPO_ROOT / "gen/tt_config.json")
    else:
        verilog = args.verilog or (SRC_DIR / "megabytebeat.v")
        out = args.out or (REPO_ROOT / "gen/ishikai_config.yaml")

    if not args.skip_macros:
        if find_adc_macro_instances(verilog, core_inst=args.core_inst):
            import adc

            adc.build(out_dir=args.adc_out_dir)
            adc.verify(out_dir=args.adc_out_dir)
        import dac

        dac.build(out_dir=args.dac_out_dir)
        dac.verify(out_dir=args.dac_out_dir)

    generate_config(
        target=args.target,
        verilog_path=verilog,
        out_path=out,
        base_config_path=args.base_config,
        def_template_path=args.def_template,
        pin_order_path=args.pin_order,
        core_inst=args.core_inst,
    )


if __name__ == "__main__":
    main()
