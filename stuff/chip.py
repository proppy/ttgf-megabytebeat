#!/usr/bin/env python3
"""Programmatic LibreLane placement & config generator for Tiny Tapeout and ISHI-KAI.

Derives passive `r2r_ladder_4bit_sum` (4-bit ADC), `r2r_ladder_8bit_sum` (8-bit ADC), and
`r2r_ladder_8bit` (DAC) macro anchors plus disjoint, tapcell-free `clkbuf_20` driver and
comparator placements directly from XLS-generated Verilog and target pin/floorplan geometry,
eliminating hand-maintained coordinates from `ttgf/config.json` and `ishikai/config.yaml`.
"""

from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass
import json
import math
import os
import re
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
TTGF_DIR = REPO_ROOT / "ttgf"
ISHIKAI_DIR = REPO_ROOT / "ishikai"

# Shared GF180MCU 7T 5V0 analog macro & placement constants
SITE_W = 0.56
ROW_H = 3.92
ENDCAP_W = 1.12  # gf180mcu_fd_sc_mcu7t5v0__endcap (2 sites)
TAP_W = 1.12  # gf180mcu_fd_sc_mcu7t5v0__filltie (2 sites)
TAP_PITCH = 39.20  # 70 sites
CLKBUF20_W = 34.72  # gf180mcu_fd_sc_mcu7t5v0__clkbuf_20 (62 sites)
AOI21_1_W = 4.48  # gf180mcu_fd_sc_mcu7t5v0__aoi21_1 (8 sites)
INV_1_W = 2.24  # gf180mcu_fd_sc_mcu7t5v0__inv_1 (4 sites, 8-bit u_inv_cmp)
INV_4_W = 5.60  # gf180mcu_fd_sc_mcu7t5v0__inv_4 (10 sites, max resize headroom for 4-bit u_post)
BUF_4_W = 7.84  # gf180mcu_fd_sc_mcu7t5v0__buf_4 (14 sites, max resize headroom for 8-bit u_post)
ADC_CMP_PAIR_W = round(AOI21_1_W + INV_4_W, 2)  # 10.08 um (18 sites)
ADC8_CMP_TRIO_W = round(AOI21_1_W + INV_1_W + BUF_4_W, 2)  # 14.56 um (26 sites)

ADC_CELL_NAME = "r2r_ladder_4bit_sum"
ADC_MACRO_W = 28.00
ADC_MACRO_H = 15.12
ADC_OUT_PIN_X = 17.24
ADC_OUT_PIN_Y = 13.16
ADC_SUM_IN_PIN_X = 25.36
ADC_SUM_IN_PIN_Y = 13.16

ADC8_CELL_NAME = "r2r_ladder_8bit_sum"
ADC8_MACRO_W = 70.00
ADC8_MACRO_H = 26.32
ADC8_IN_PIN_X = 2.62
ADC8_OUT_PIN_X = 45.20
ADC8_OUT_PIN_Y = 24.36
ADC8_SUM_IN_PIN_X = 67.32
ADC8_SUM_IN_PIN_Y = 24.36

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


def _find_macro_instances(verilog_path: Path, core_inst: str, cell_name: str) -> list[str]:
    """Walk Verilog module hierarchy from `megabytebeat` to find all `cell_name` instances."""
    text = verilog_path.read_text(encoding="utf-8")
    modules: dict[str, str] = {
        m.group(1): m.group(2)
        for m in re.finditer(r"\bmodule\s+(\w+)\b[\s\S]*?;([\s\S]*?)\bendmodule\b", text)
    }
    top = "megabytebeat" if "megabytebeat" in modules else next(reversed(modules), "")
    found: list[tuple[str, str]] = []

    def _walk(mod_name: str, prefix: str) -> None:
        body = modules.get(mod_name, "")
        for inst in re.findall(rf"\b{re.escape(cell_name)}\s+(\w+)\s*\(", body):
            found.append((inst, f"{prefix}.{inst}.u_r2r"))
        for sub_mod in modules:
            if sub_mod == mod_name:
                continue
            for sub_inst in re.findall(rf"\b{re.escape(sub_mod)}\s+(\w+)\s*\(", body):
                _walk(sub_mod, f"{prefix}.{sub_inst}")

    _walk(top, core_inst)
    return [path for _, path in sorted(found, key=lambda item: _xls_inst_key(item[0]))]


def find_adc_macro_instances(verilog_path: Path, core_inst: str) -> list[str]:
    """Discover XLS #[extern_verilog] `sc_adc_ramp_1ch_4b` instance paths in channel order."""
    return _find_macro_instances(verilog_path, core_inst, "sc_adc_ramp_1ch_4b")


def find_adc8_macro_instances(verilog_path: Path, adc8_inst: str = "u_adc_ramp_8b") -> list[str]:
    """Discover XLS #[extern_verilog] `sc_adc_ramp_1ch_8b` instance paths in channel order."""
    return _find_macro_instances(verilog_path, adc8_inst, "sc_adc_ramp_1ch_8b")


def find_dac_macro_instances(verilog_path: Path, core_inst: str) -> list[str]:
    """Discover XLS #[extern_verilog] `sc_r2r_dac_8bit` instance paths in natural channel order."""
    paths = _find_macro_instances(verilog_path, core_inst, "sc_r2r_dac_8bit")
    if not paths:
        raise RuntimeError(f"No sc_r2r_dac_8bit instances found in {verilog_path}")
    return paths


def _build_macro_specs(
    verilog_path: Path,
    core_inst: str,
    adc8_verilog_path: Path | None = None,
    adc8_inst: str = "u_adc_ramp_8b",
) -> list[_AnalogMacroSpec]:
    """Return passive 4b ADC (`ua[0..3]`), DAC (`ua[4..11]`), and 8b ADC (`ua[12..15]`) specs."""
    adc_paths = find_adc_macro_instances(verilog_path, core_inst=core_inst)
    dac_paths = find_dac_macro_instances(verilog_path, core_inst=core_inst)
    if adc8_verilog_path is not None:
        adc8_paths = find_adc8_macro_instances(adc8_verilog_path, adc8_inst=adc8_inst)
    else:
        adc8_paths = find_adc8_macro_instances(verilog_path, adc8_inst=core_inst)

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
    offset8 = offset + len(dac_paths)
    for idx, path in enumerate(adc8_paths):
        specs.append(
            _AnalogMacroSpec(
                cell=ADC8_CELL_NAME,
                path=path,
                ua_idx=offset8 + idx,
                w=ADC8_MACRO_W,
                h=ADC8_MACRO_H,
                pin_x=ADC8_SUM_IN_PIN_X,
                pin_y=ADC8_SUM_IN_PIN_Y,
            )
        )
    return specs


def _compute_cut_row_layout(
    row_x0: float,
    row_x1: float,
    row_y0: float,
    row_y1: float,
    macro_boxes: list[tuple[float, float, float, float]],
) -> tuple[set[float], dict[float, list[tuple[float, float]]]]:
    """Model OpenROAD `cut_rows` + `tapcell` exactly across all core rows.

    Returns `(boundary_rows, row_blocked)` where:
    - `boundary_rows`: global double-density tap rows (`ROW_0`, top row, and every macro's
      top/bottom boundary row across the full core width).
    - `row_blocked`: per-normal-row blocked X intervals (macro cuts, sub-row endcaps, and
      per-sub-row `TAP_PITCH` tapcells including clamped trailing tapcells).
    """
    n_rows = int(round((row_y1 - row_y0) / ROW_H))
    all_ys = [round(row_y0 + i * ROW_H, 2) for i in range(n_rows)]
    if not all_ys:
        return set(), {}

    boundary_rows: set[float] = {all_ys[0], all_ys[-1]}
    cut_intervals: dict[float, list[tuple[float, float]]] = {y: [] for y in all_ys}
    for mx0, my0, mx1, my1 in macro_boxes:
        hx0 = max(row_x0, _snap_down(mx0 - FP_MACRO_HORIZONTAL_HALO, SITE_W))
        hx1 = min(row_x1, _snap_up(mx1 + FP_MACRO_HORIZONTAL_HALO, SITE_W))
        hy0 = my0 - FP_MACRO_VERTICAL_HALO
        hy1 = my1 + FP_MACRO_VERTICAL_HALO
        cut_ys = [y for y in all_ys if y < hy1 - 1e-6 and y + ROW_H > hy0 + 1e-6]
        for y in cut_ys:
            cut_intervals[y].append((hx0, hx1))
        if cut_ys:
            for b in (round(cut_ys[0] - ROW_H, 2), round(cut_ys[-1] + ROW_H, 2)):
                if b in cut_intervals:
                    boundary_rows.add(b)

    row_blocked: dict[float, list[tuple[float, float]]] = {}
    for idx, y in enumerate(all_ys):
        if y in boundary_rows:
            continue
        is_fs = idx % 2 == 1
        cuts = sorted(cut_intervals[y])
        subs: list[tuple[float, float]] = []
        blocked: list[tuple[float, float]] = []
        cur = row_x0
        for a, b in cuts:
            if a > cur + 1e-6:
                subs.append((round(cur, 2), round(a, 2)))
            blocked.append((round(max(row_x0, a), 2), round(min(row_x1, b), 2)))
            cur = max(cur, b)
        if row_x1 > cur + 1e-6:
            subs.append((round(cur, 2), round(row_x1, 2)))

        for sx0, sx1 in subs:
            blocked.append((sx0, round(sx0 + ENDCAP_W, 2)))
            blocked.append((round(sx1 - ENDCAP_W, 2), sx1))
            right_lim = round(sx1 - ENDCAP_W - TAP_W, 2)
            sub_taps: list[float] = []
            tx = round(sx0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
            while tx <= right_lim + 1e-6:
                sub_taps.append(tx)
                tx = round(tx + TAP_PITCH, 2)
            if (
                sub_taps
                and (sx1 - ENDCAP_W - sub_taps[-1]) > TAP_PITCH - 1e-6
                and right_lim > sub_taps[-1] + 1e-6
            ):
                sub_taps.append(right_lim)
            for tap_x in sub_taps:
                blocked.append((tap_x, round(tap_x + TAP_W, 2)))

        row_blocked[y] = blocked
    return boundary_rows, row_blocked


def _plan_dac_driver_placements(
    dac_paths: list[str],
    dac_coords: list[tuple[float, float]],
    rows: list[tuple[float, bool, float]],
    core_x0: float,
    core_x1: float,
    macro_obstacles: list[tuple[float, float, float, float]] | None = None,
    in_pin_xs: list[float] | None = None,
    row_blocked_map: dict[float, list[tuple[float, float]]] | None = None,
) -> dict[str, dict[str, Any]]:
    """Place all `clkbuf_20` ladder drivers into disjoint, tapcell-free bays near each macro."""
    obstacles = macro_obstacles or []
    pin_xs = in_pin_xs if in_pin_xs is not None else [DAC_IN_PIN_X] * len(dac_paths)

    bays: list[tuple[float, float, float, bool]] = []
    seen_rows: set[float] = set()
    for row_y, is_fs, tap0 in rows:
        ry = round(row_y, 2)
        if ry in seen_rows:
            continue
        seen_rows.add(ry)
        # Collect tapcell and macro-obstacle X intervals blocking this row
        if row_blocked_map is not None:
            if ry not in row_blocked_map:
                continue
            blocked: list[tuple[float, float]] = list(row_blocked_map[ry])
        else:
            blocked = []
            tx = tap0
            while tx + TAP_W <= core_x1 + 1e-6:
                if tx >= core_x0 - 1e-6:
                    blocked.append((round(tx, 2), round(tx + TAP_W, 2)))
                tx = round(tx + TAP_PITCH, 2)
        for ox0, oy0, ox1, oy1 in obstacles:
            if ry < oy1 - 1e-6 and ry + ROW_H > oy0 + 1e-6:
                blocked.append(
                    (
                        max(core_x0, _snap_down(ox0 - ENDCAP_W, SITE_W)),
                        min(core_x1, _snap_up(ox1 + ENDCAP_W, SITE_W)),
                    )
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

    # Alternate top-down and bottom-up pins so mid-ladder bits (4..1) cannot steal the closest
    # below-ladder bays from `u_term` / `gen_drv[0]` and push `u_term` horizontally past 60 Ohm.
    pin_specs = [
        ("gen_drv[7].u_buf", 4.76 + 2.80 * 7),
        ("u_term", 1.96),
        ("gen_drv[6].u_buf", 4.76 + 2.80 * 6),
        ("gen_drv[0].u_buf", 4.76 + 2.80 * 0),
        ("gen_drv[5].u_buf", 4.76 + 2.80 * 5),
        ("gen_drv[1].u_buf", 4.76 + 2.80 * 1),
        ("gen_drv[4].u_buf", 4.76 + 2.80 * 4),
        ("gen_drv[2].u_buf", 4.76 + 2.80 * 2),
        ("gen_drv[3].u_buf", 4.76 + 2.80 * 3),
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
            px = mx + pin_xs[ch]
            py = my + y_off
            best = None
            for bi, (row_y, bx0, bx1, is_fs) in enumerate(bays):
                if bi in used_bays:
                    continue
                # Keep drivers close to their own macro (below for u_term/LSBs, above for MSBs)
                if row_y < my - 25.0 or row_y > my + DAC_MACRO_H + 55.0:
                    continue
                pos = _best_in_bay(bx0, bx1, row_y, is_fs, px, py)
                if pos is None:
                    continue
                cand = (pos[0], pos[1], row_y, bi, pos)
                if best is None or cand < best:
                    best = cand
            if best is None:
                raise RuntimeError(f"No tapcell-free bay for {prefix}.{pin_suffix}")
            _, _, row_y, bi, (_, _, x, orient) = best
            used_bays.add(bi)
            placed[(ch, pin_suffix)] = (f"{prefix}.{pin_suffix}", x, row_y, orient)

    ordered: dict[str, dict[str, Any]] = {}
    for ch in range(len(prefixes)):
        for pin_suffix, _ in pin_specs:
            inst, x, row_y, orient = placed[(ch, pin_suffix)]
            ordered[inst] = {"location": [x, row_y], "orientation": orient}
    return ordered


def _plan_adc_cmp_post_placements(
    adc_paths: list[str],
    adc_coords: list[tuple[float, float]],
    rows: list[tuple[float, bool, float]],
    core_x0: float,
    core_x1: float,
    macro_obstacles: list[tuple[float, float, float, float]] | None = None,
    reserved_placements: list[tuple[float, float, float]] | None = None,
    row_blocked_map: dict[float, list[tuple[float, float]]] | None = None,
) -> dict[str, dict[str, Any]]:
    """Pin each ADC's `(u_cmp, u_post)` pair side-by-side in a tapcell-free bay near `vsum`."""
    obstacles = macro_obstacles or []
    reserved = reserved_placements or []

    row_info: list[tuple[float, bool]] = []
    row_blocked: dict[float, list[tuple[float, float]]] = {}
    for row_y, is_fs, tap0 in rows:
        ry = round(row_y, 2)
        if ry in row_blocked:
            continue
        if row_blocked_map is not None:
            if ry not in row_blocked_map:
                continue
            blocked: list[tuple[float, float]] = list(row_blocked_map[ry])
        else:
            blocked = []
            tx = tap0
            while tx + TAP_W <= core_x1 + 1e-6:
                if tx >= core_x0 - 1e-6:
                    blocked.append((round(tx, 2), round(tx + TAP_W, 2)))
                tx = round(tx + TAP_PITCH, 2)
        row_info.append((ry, is_fs))
        for ox0, oy0, ox1, oy1 in obstacles:
            if ry < oy1 - 1e-6 and ry + ROW_H > oy0 + 1e-6:
                blocked.append(
                    (
                        max(core_x0, _snap_down(ox0 - ENDCAP_W, SITE_W)),
                        min(core_x1, _snap_up(ox1 + ENDCAP_W, SITE_W)),
                    )
                )
        for r_y, rx0, rx1 in reserved:
            if abs(r_y - ry) <= 1e-6:
                blocked.append(
                    (
                        max(core_x0, _snap_down(rx0, SITE_W)),
                        min(core_x1, _snap_up(rx1, SITE_W)),
                    )
                )
        row_blocked[ry] = blocked

    def _free_bays(ry: float) -> list[tuple[float, float]]:
        intervals = sorted(row_blocked[ry])
        merged: list[tuple[float, float]] = []
        for a, b in intervals:
            if a >= b:
                continue
            if merged and a <= merged[-1][1] + 1e-6:
                merged[-1] = (merged[-1][0], max(merged[-1][1], b))
            else:
                merged.append((a, b))
        bays: list[tuple[float, float]] = []
        cursor = core_x0
        for a, b in merged:
            bx0, bx1 = round(cursor, 2), round(min(a, core_x1), 2)
            if bx1 - bx0 >= ADC_CMP_PAIR_W - 1e-6:
                bays.append((bx0, bx1))
            cursor = max(cursor, b)
        if core_x1 - cursor >= ADC_CMP_PAIR_W - 1e-6:
            bays.append((round(cursor, 2), round(core_x1, 2)))
        return bays

    ordered: dict[str, dict[str, Any]] = {}
    for adc_path, (mx, my) in zip(adc_paths, adc_coords, strict=True):
        prefix = adc_path.removesuffix(".u_r2r")
        px = mx + ADC_OUT_PIN_X
        py = my + ADC_OUT_PIN_Y
        min_ry = my + ADC_MACRO_H + FP_MACRO_VERTICAL_HALO
        best: tuple[float, float, float, float, float, bool] | None = None
        for ry, is_fs in row_info:
            if ry <= min_ry - 1e-6:
                continue
            for bx0, bx1 in _free_bays(ry):
                x_min = _snap_up(bx0, SITE_W)
                x_max = _snap_down(bx1 - ADC_CMP_PAIR_W, SITE_W)
                if x_min > x_max + 1e-6:
                    continue
                x_ideal = _snap_nearest(px - 0.5 * AOI21_1_W, SITE_W)
                x = round(min(max(x_ideal, x_min), x_max), 2)
                if x < bx0 - 1e-6 or round(x + ADC_CMP_PAIR_W, 2) > bx1 + 1e-6:
                    continue
                dx = abs((x + 0.5 * AOI21_1_W) - px)
                dy = abs((ry + 0.5 * ROW_H) - py)
                cand = (round(dx + dy, 4), round(dy, 4), round(dx, 4), ry, x, is_fs)
                if best is None or cand < best:
                    best = cand
        if best is None:
            raise RuntimeError(f"No tapcell-free bay for {prefix}.u_cmp/{prefix}.u_post")
        _, _, _, ry, x, is_fs = best
        row_blocked[ry].append((x, round(x + ADC_CMP_PAIR_W, 2)))
        orient = "FS" if is_fs else "N"
        ordered[f"{prefix}.u_cmp"] = {"location": [x, ry], "orientation": orient}
        ordered[f"{prefix}.u_post"] = {
            "location": [round(x + AOI21_1_W, 2), ry],
            "orientation": orient,
        }
    return ordered


def _plan_adc8_cmp_trio_placements(
    adc8_paths: list[str],
    adc8_coords: list[tuple[float, float]],
    adc8_orients: list[str],
    rows: list[tuple[float, bool, float]],
    core_x0: float,
    core_x1: float,
    macro_obstacles: list[tuple[float, float, float, float]] | None = None,
    reserved_placements: list[tuple[float, float, float]] | None = None,
    row_blocked_map: dict[float, list[tuple[float, float]]] | None = None,
) -> dict[str, dict[str, Any]]:
    """Pin each 8-bit ADC `(u_cmp, u_inv_cmp, u_post)` trio abutting in a tapcell-free bay."""
    obstacles = macro_obstacles or []
    reserved = reserved_placements or []

    row_info: list[tuple[float, bool]] = []
    row_blocked: dict[float, list[tuple[float, float]]] = {}
    for row_y, is_fs, tap0 in rows:
        ry = round(row_y, 2)
        if ry in row_blocked:
            continue
        if row_blocked_map is not None:
            if ry not in row_blocked_map:
                continue
            blocked: list[tuple[float, float]] = list(row_blocked_map[ry])
        else:
            blocked = []
            tx = tap0
            while tx + TAP_W <= core_x1 + 1e-6:
                if tx >= core_x0 - 1e-6:
                    blocked.append((round(tx, 2), round(tx + TAP_W, 2)))
                tx = round(tx + TAP_PITCH, 2)
        row_info.append((ry, is_fs))
        for ox0, oy0, ox1, oy1 in obstacles:
            if ry < oy1 - 1e-6 and ry + ROW_H > oy0 + 1e-6:
                blocked.append(
                    (
                        max(core_x0, _snap_down(ox0 - ENDCAP_W, SITE_W)),
                        min(core_x1, _snap_up(ox1 + ENDCAP_W, SITE_W)),
                    )
                )
        for r_y, rx0, rx1 in reserved:
            if abs(r_y - ry) <= 1e-6:
                blocked.append(
                    (
                        max(core_x0, _snap_down(rx0, SITE_W)),
                        min(core_x1, _snap_up(rx1, SITE_W)),
                    )
                )
        row_blocked[ry] = blocked

    def _free_bays(ry: float) -> list[tuple[float, float]]:
        intervals = sorted(row_blocked[ry])
        merged: list[tuple[float, float]] = []
        for a, b in intervals:
            if a >= b:
                continue
            if merged and a <= merged[-1][1] + 1e-6:
                merged[-1] = (merged[-1][0], max(merged[-1][1], b))
            else:
                merged.append((a, b))
        bays: list[tuple[float, float]] = []
        cursor = core_x0
        for a, b in merged:
            bx0, bx1 = round(cursor, 2), round(min(a, core_x1), 2)
            if bx1 - bx0 >= ADC8_CMP_TRIO_W - 1e-6:
                bays.append((bx0, bx1))
            cursor = max(cursor, b)
        if core_x1 - cursor >= ADC8_CMP_TRIO_W - 1e-6:
            bays.append((round(cursor, 2), round(core_x1, 2)))
        return bays

    ordered: dict[str, dict[str, Any]] = {}
    for adc8_path, (mx, my), macro_orient in zip(
        adc8_paths, adc8_coords, adc8_orients, strict=True
    ):
        prefix = adc8_path.removesuffix(".u_r2r")
        out_x = (ADC8_MACRO_W - ADC8_OUT_PIN_X) if macro_orient == "FN" else ADC8_OUT_PIN_X
        px = mx + out_x
        py = my + ADC8_OUT_PIN_Y
        min_ry = my + ADC8_MACRO_H + FP_MACRO_VERTICAL_HALO
        max_ry = my + ADC8_MACRO_H + 35.0
        best: tuple[float, float, float, float, float, bool] | None = None
        for ry, is_fs in row_info:
            if ry <= min_ry - 1e-6 or ry > max_ry + 1e-6:
                continue
            for bx0, bx1 in _free_bays(ry):
                x_min = _snap_up(bx0, SITE_W)
                x_max = _snap_down(bx1 - ADC8_CMP_TRIO_W, SITE_W)
                if x_min > x_max + 1e-6:
                    continue
                x_ideal = _snap_nearest(px - 0.5 * AOI21_1_W, SITE_W)
                x = round(min(max(x_ideal, x_min), x_max), 2)
                if x < bx0 - 1e-6 or round(x + ADC8_CMP_TRIO_W, 2) > bx1 + 1e-6:
                    continue
                dx = abs((x + 0.5 * AOI21_1_W) - px)
                dy = abs((ry + 0.5 * ROW_H) - py)
                cand = (round(dx + dy, 4), round(dy, 4), round(dx, 4), ry, x, is_fs)
                if best is None or cand < best:
                    best = cand
        if best is None:
            raise RuntimeError(
                f"No tapcell-free bay for {prefix}.u_cmp/{prefix}.u_inv_cmp/{prefix}.u_post"
            )
        _, _, _, ry, x, is_fs = best
        row_blocked[ry].append((x, round(x + ADC8_CMP_TRIO_W, 2)))
        orient = "FS" if is_fs else "N"
        ordered[f"{prefix}.u_cmp"] = {"location": [x, ry], "orientation": orient}
        ordered[f"{prefix}.u_inv_cmp"] = {
            "location": [round(x + AOI21_1_W, 2), ry],
            "orientation": orient,
        }
        ordered[f"{prefix}.u_post"] = {
            "location": [round(x + AOI21_1_W + INV_1_W, 2), ry],
            "orientation": orient,
        }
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

    row_ys = [
        int(m.group(1)) / dbu
        for m in re.finditer(r"ROW\s+ROW_\d+\s+\S+\s+-?\d+\s+(-?\d+)\s+\S+", txt)
    ]
    row_y1 = round(max(row_ys) + ROW_H, 2) if row_ys else round(row_y0 + ROW_H, 2)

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
        "row_y1": row_y1,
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

    if die_h <= 0:
        raise RuntimeError(f"Invalid die height for pin order: die_h={die_h}")
    n_tracks = int(math.floor(die_h / M3_PITCH))
    ua_positions: dict[int, tuple[str, float]] = {}
    for side in ("W", "E"):
        entries = sides.get(side, [])
        if not entries:
            continue
        total_slots = sum(item if isinstance(item, int) else 1 for item in entries)
        if total_slots < 1:
            raise RuntimeError(f"Invalid pin order slot count ({total_slots}) on side {side}")
        tracks_per_pin = n_tracks // total_slots
        if tracks_per_pin < 1:
            raise RuntimeError(
                f"Die height {die_h} um has only {n_tracks} M3 tracks "
                f"for {total_slots} pin slots on side {side}"
            )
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
    adc_specs = [spec for spec in specs if spec.cell == ADC_CELL_NAME]
    if adc_specs:
        # Normal rows above the ADC macro-boundary row (y = 27.44) and below DAC driver rows
        first_adc_y = _snap_up(macro_y + ADC_MACRO_H + FP_MACRO_VERTICAL_HALO, ROW_H) + ROW_H
        adc_rows: list[tuple[float, bool, float]] = []
        ry = first_adc_y
        while ry < first_drv_y - 1e-6:
            row_idx = int(round((ry - tmpl["row_y0"]) / ROW_H))
            is_fs = (row_idx % 2 == 1) ^ tmpl["row0_is_fs"]
            tap0 = round(row_x0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
            adc_rows.append((ry, is_fs, tap0))
            ry = round(ry + ROW_H, 2)
        reserved_drv = [
            (
                float(info["location"][1]),
                float(info["location"][0]),
                round(float(info["location"][0]) + CLKBUF20_W, 2),
            )
            for info in drv_placements.values()
        ]
        adc_placements = _plan_adc_cmp_post_placements(
            [spec.path for spec in adc_specs],
            [coords_by_path[spec.path] for spec in adc_specs],
            rows=adc_rows,
            core_x0=core_x0,
            core_x1=core_x1,
            macro_obstacles=obstacles,
            reserved_placements=reserved_drv,
        )
        drv_placements.update(adc_placements)
    return macros_by_cell, drv_placements


def _validate_ishikai_macros(
    specs: list[_AnalogMacroSpec],
    coords_by_path: dict[str, tuple[float, float]],
    ua_pins: dict[int, tuple[str, float]],
    core_x0: float,
    core_x1: float,
    row_y0: float,
    row_y1: float,
) -> None:
    """Fail closed if any macro (with halo + endcaps) exits core or overlaps another macro."""
    boxes: list[tuple[str, float, float, float, float]] = []
    west_right: list[tuple[float, float, str]] = []
    east_left: list[tuple[float, float, str]] = []
    for spec in specs:
        mx, my = coords_by_path[spec.path]
        hx0 = round(mx - FP_MACRO_HORIZONTAL_HALO, 2)
        hy0 = round(my - FP_MACRO_VERTICAL_HALO, 2)
        hx1 = round(mx + spec.w + FP_MACRO_HORIZONTAL_HALO, 2)
        hy1 = round(my + spec.h + FP_MACRO_VERTICAL_HALO, 2)
        ex0 = _snap_down(hx0 - ENDCAP_W, SITE_W)
        ex1 = _snap_up(hx1 + ENDCAP_W, SITE_W)
        if ex0 < core_x0 - 1e-6 or ex1 > core_x1 + 1e-6:
            raise RuntimeError(
                f"Macro {spec.path} halo+endcap X [{ex0:.2f}, {ex1:.2f}] "
                f"exceeds core X [{core_x0:.2f}, {core_x1:.2f}]"
            )
        if hy0 < row_y0 - 1e-6 or hy1 > row_y1 + 1e-6:
            raise RuntimeError(
                f"Macro {spec.path} halo Y [{hy0:.2f}, {hy1:.2f}] "
                f"exceeds core Y [{row_y0:.2f}, {row_y1:.2f}]"
            )
        side = ua_pins[spec.ua_idx][0]
        if side == "W":
            west_right.append((ex1, hx1, spec.path))
        elif side == "E":
            east_left.append((ex0, hx0, spec.path))
        boxes.append((spec.path, ex0, hy0, ex1, hy1))

    for i in range(len(boxes)):
        n1, x0, y0, x1, y1 = boxes[i]
        for j in range(i + 1, len(boxes)):
            n2, ax0, ay0, ax1, ay1 = boxes[j]
            if x0 < ax1 - 1e-6 and x1 > ax0 + 1e-6 and y0 < ay1 - 1e-6 and y1 > ay0 + 1e-6:
                raise RuntimeError(
                    f"Macro halo+endcap overlap between {n1} [{x0:.2f},{y0:.2f},{x1:.2f},{y1:.2f}] "
                    f"and {n2} [{ax0:.2f},{ay0:.2f},{ax1:.2f},{ay1:.2f}]"
                )

    if west_right and east_left:
        max_w_ex1, max_w_hx1, max_w_path = max(west_right)
        min_e_ex0, min_e_hx0, min_e_path = min(east_left)
        if max_w_ex1 > min_e_ex0 + 1e-6:
            raise RuntimeError(
                f"West and East macro columns overlap horizontally: "
                f"{max_w_path} halo_x1={max_w_hx1:.2f} (endcap={max_w_ex1:.2f}) vs "
                f"{min_e_path} halo_x0={min_e_hx0:.2f} (endcap={min_e_ex0:.2f}), "
                f"gap={min_e_hx0 - max_w_hx1:.2f} um"
            )


def _stdcell_max_width(inst_name: str, adc8_post_names: set[str]) -> float:
    """Return worst-case physical width (including resize headroom) for a pinned stdcell."""
    if inst_name.endswith((".u_term", ".u_buf")):
        return CLKBUF20_W
    if inst_name.endswith(".u_cmp"):
        return AOI21_1_W
    if inst_name.endswith(".u_inv_cmp"):
        return INV_1_W
    if inst_name.endswith(".u_post"):
        return BUF_4_W if inst_name in adc8_post_names else INV_4_W
    raise RuntimeError(f"Unrecognized manually placed stdcell instance: {inst_name}")


def _validate_ishikai_stdcells(
    drv_placements: dict[str, dict[str, Any]],
    macro_bdy_obstacles: list[tuple[str, float, float, float, float]],
    row_x0: float,
    row_y0: float,
    core_x0: float,
    core_x1: float,
    bottom_boundary_y: float,
    top_boundary_y: float,
    boundary_rows: set[float] | None = None,
    row_blocked_map: dict[float, list[tuple[float, float]]] | None = None,
) -> None:
    """Fail closed on any stdcell OOB, off-grid, wrong parity, tapcell, macro, or pairwise overlap."""
    adc8_post_names = {
        k.removesuffix(".u_inv_cmp") + ".u_post" for k in drv_placements if k.endswith(".u_inv_cmp")
    }
    bdy_rows = boundary_rows or set()
    std_boxes: list[tuple[str, float, float, float, float]] = []
    for name, info in drv_placements.items():
        x = float(info["location"][0])
        y = float(info["location"][1])
        ry = round(y, 2)
        orient = str(info["orientation"])
        w = _stdcell_max_width(name, adc8_post_names)
        x1 = round(x + w, 2)
        y1 = round(y + ROW_H, 2)

        if x < core_x0 - 1e-6 or x1 > core_x1 + 1e-6:
            raise RuntimeError(
                f"Stdcell {name} X [{x:.2f}, {x1:.2f}] exceeds core X [{core_x0:.2f}, {core_x1:.2f}]"
            )
        if y < bottom_boundary_y - 1e-6 or y >= top_boundary_y - 1e-6:
            raise RuntimeError(
                f"Stdcell {name} Y {y:.2f} outside allowed rows "
                f"[{bottom_boundary_y:.2f}, {top_boundary_y:.2f})"
            )
        if ry in bdy_rows:
            raise RuntimeError(f"Stdcell {name} placed on double-density boundary row y={ry:.2f}")

        sx = (x - row_x0) / SITE_W
        sy = (y - row_y0) / ROW_H
        if abs(sx - round(sx)) > 1e-4 or abs(sy - round(sy)) > 1e-4:
            raise RuntimeError(f"Stdcell {name} off placement grid at ({x:.2f}, {y:.2f})")

        row_idx = int(round(sy))
        is_fs = row_idx % 2 == 1
        valid_orients = ("FS", "S") if is_fs else ("N", "FN")
        if orient not in valid_orients:
            raise RuntimeError(
                f"Stdcell {name} orientation {orient} invalid for row {row_idx} "
                f"(expected {valid_orients})"
            )

        if row_blocked_map is not None:
            if ry not in row_blocked_map:
                raise RuntimeError(f"Stdcell {name} row y={ry:.2f} missing from normal row map")
            for bx0, bx1 in row_blocked_map[ry]:
                if x < bx1 - 1e-6 and x1 > bx0 + 1e-6:
                    raise RuntimeError(
                        f"Stdcell {name} [{x:.2f}, {x1:.2f}] overlaps tap/endcap/cut "
                        f"[{bx0:.2f}, {bx1:.2f}] at y={y:.2f}"
                    )
        else:
            tap0 = round(row_x0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
            tx = tap0
            while tx + TAP_W <= core_x1 + 1e-6:
                if tx >= core_x0 - 1e-6 and x < tx + TAP_W - 1e-6 and x1 > tx + 1e-6:
                    raise RuntimeError(
                        f"Stdcell {name} [{x:.2f}, {x1:.2f}] overlaps tapcell "
                        f"[{tx:.2f}, {tx + TAP_W:.2f}] at y={y:.2f}"
                    )
                tx = round(tx + TAP_PITCH, 2)

        for mname, ex0, by0, ex1, by1 in macro_bdy_obstacles:
            if x < ex1 - 1e-6 and x1 > ex0 + 1e-6 and y < by1 - 1e-6 and y1 > by0 + 1e-6:
                raise RuntimeError(
                    f"Stdcell {name} [{x:.2f},{y:.2f},{x1:.2f},{y1:.2f}] overlaps "
                    f"macro/halo/boundary {mname} [{ex0:.2f},{by0:.2f},{ex1:.2f},{by1:.2f}]"
                )
        std_boxes.append((name, x, y, x1, y1))

    for i in range(len(std_boxes)):
        n1, x0, y0, x1, y1 = std_boxes[i]
        for j in range(i + 1, len(std_boxes)):
            n2, ax0, ay0, ax1, ay1 = std_boxes[j]
            if x0 < ax1 - 1e-6 and x1 > ax0 + 1e-6 and y0 < ay1 - 1e-6 and y1 > ay0 + 1e-6:
                raise RuntimeError(
                    f"Stdcell overlap between {n1} [{x0:.2f},{y0:.2f},{x1:.2f},{y1:.2f}] "
                    f"and {n2} [{ax0:.2f},{ay0:.2f},{ax1:.2f},{ay1:.2f}]"
                )


def plan_ishikai_placements(
    verilog_path: Path,
    base_cfg: dict[str, Any],
    pin_order_path: Path,
    core_inst: str = "u_megabytebeat",
    adc8_verilog_path: Path | None = None,
    adc8_inst: str = "u_adc_ramp_8b",
) -> tuple[dict[str, dict[str, dict[str, Any]]], dict[str, dict[str, Any]]]:
    """Compute ISHI-KAI 960x960 macro ADC+DAC R-2R ladder, driver & comparator placements."""
    resolved_adc8 = adc8_verilog_path
    if resolved_adc8 is None:
        sibling = verilog_path.with_name("adc_ramp_8b.v")
        if sibling.is_file():
            resolved_adc8 = sibling
    specs = _build_macro_specs(
        verilog_path,
        core_inst=core_inst,
        adc8_verilog_path=resolved_adc8,
        adc8_inst=adc8_inst,
    )

    die_area = base_cfg["DIE_AREA"]
    core_area = base_cfg["CORE_AREA"]
    die_x0, die_y0, die_x1, die_y1 = (float(v) for v in die_area)
    ca_x0, ca_y0, ca_x1, ca_y1 = (float(v) for v in core_area)
    if die_x1 <= die_x0 or die_y1 <= die_y0:
        raise RuntimeError(f"Invalid DIE_AREA {die_area}: width and height must be positive")
    if ca_x1 <= ca_x0 or ca_y1 <= ca_y0:
        raise RuntimeError(f"Invalid CORE_AREA {core_area}: width and height must be positive")
    if (
        ca_x0 < die_x0 - 1e-6
        or ca_y0 < die_y0 - 1e-6
        or ca_x1 > die_x1 + 1e-6
        or ca_y1 > die_y1 + 1e-6
    ):
        raise RuntimeError(f"CORE_AREA {core_area} exceeds DIE_AREA {die_area}")
    die_h = die_y1 - die_y0
    ua_pins = parse_ishikai_pin_order(pin_order_path, die_h=die_h)
    for spec in specs:
        if spec.ua_idx not in ua_pins:
            raise RuntimeError(f"ua[{spec.ua_idx}] not found on #W or #E in {pin_order_path}")

    # Exact OpenROAD core row grid (mirrors IFP-0028 snapping of CORE_AREA)
    row_x0 = _snap_up(ca_x0, SITE_W)  # 30.24
    row_y0 = _snap_up(ca_y0, ROW_H)  # 31.36 (ROW_0, N)
    row_x1 = _snap_down(ca_x1, SITE_W)  # 929.60
    row_y1 = _snap_down(ca_y1, ROW_H)  # 929.04 (top of ROW_228)
    core_x0 = round(row_x0 + ENDCAP_W, 2)  # 31.36
    core_x1 = round(row_x1 - ENDCAP_W, 2)  # 928.48
    if core_x1 <= core_x0 + 1e-6 or row_y1 <= row_y0 + 2 * ROW_H + 1e-6:
        raise RuntimeError(
            f"Snapped core region [{core_x0}, {row_y0}, {core_x1}, {row_y1}] is empty or too small"
        )

    # Vertical placement constraints:
    # - snap macro Y to even ROW_H (2 * 3.92 = 7.84 um) for uniform row parity above every ladder
    # - keep >= 10 rows above bottom core edge and >= 7 clean rows above top 8b ladder (4 above 4b)
    min_my = _snap_up(row_y0 + 10 * ROW_H, 2 * ROW_H)  # 70.56
    max_dac_my = _snap_down(row_y1 - 2 * ROW_H - 14 * ROW_H, 2 * ROW_H)  # 862.40
    max_adc_my = _snap_down(row_y1 - 2 * ROW_H - 8 * ROW_H, 2 * ROW_H)  # 885.92
    cells_8b = (DAC_CELL_NAME, ADC8_CELL_NAME)

    coords_by_path: dict[str, tuple[float, float]] = {}
    for side in ("W", "E"):
        side_specs = sorted(
            (s for s in specs if ua_pins[s.ua_idx][0] == side),
            key=lambda s: ua_pins[s.ua_idx][1],
        )
        if not side_specs:
            continue
        max_ys = [max_dac_my if s.cell in cells_8b else max_adc_my for s in side_specs]
        pitches: list[float] = []
        for lower, upper in zip(side_specs[:-1], side_specs[1:], strict=True):
            if lower.cell in cells_8b:
                pitch_rows = 20
            elif upper.cell in cells_8b:
                # 4b below 8b: keep lower's top double-tap boundary & cmp rows disjoint from
                # upper's below-ladder clkbuf_20 driver rows.
                pitch_rows = 14
            else:
                pitch_rows = 10
            pitches.append(round(pitch_rows * ROW_H, 2))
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
        if ys[0] < min_my - 1e-6 or any(
            y > max_y + 1e-6 for y, max_y in zip(ys, max_ys, strict=True)
        ):
            raise RuntimeError(f"Cannot pack {len(side_specs)} ladders on side {side}: {ys}")
        for s, my in zip(side_specs, ys, strict=True):
            mx = round(row_x0 + 30.24, 2) if side == "W" else round(row_x1 - s.w - 38.64, 2)
            coords_by_path[s.path] = (mx, my)

    _validate_ishikai_macros(specs, coords_by_path, ua_pins, core_x0, core_x1, row_y0, row_y1)

    orient_by_path: dict[str, str] = {}
    macros_by_cell: dict[str, dict[str, dict[str, Any]]] = {}
    for spec in specs:
        mx, my = coords_by_path[spec.path]
        orient = "FN" if (spec.cell == ADC8_CELL_NAME and ua_pins[spec.ua_idx][0] == "W") else "N"
        orient_by_path[spec.path] = orient
        macros_by_cell.setdefault(spec.cell, {})[spec.path] = {
            "location": [mx, my],
            "orientation": orient,
        }

    # Model OpenROAD cut_rows + tapcell exactly: any macro's top/bottom boundary row gets
    # double-density taps (19.04 um pitch) across the ENTIRE core width, and rows cut by a
    # West macro restart their right sub-row tapcell phase from the macro's right endcap.
    macro_boxes = [
        (
            coords_by_path[spec.path][0],
            coords_by_path[spec.path][1],
            round(coords_by_path[spec.path][0] + spec.w, 2),
            round(coords_by_path[spec.path][1] + spec.h, 2),
        )
        for spec in specs
    ]
    boundary_rows, row_blocked_map = _compute_cut_row_layout(
        row_x0=row_x0,
        row_x1=row_x1,
        row_y0=row_y0,
        row_y1=row_y1,
        macro_boxes=macro_boxes,
    )

    # Build tapcell-free driver row lists per side: 7 candidate rows above and 4 below each
    # 8-bit ladder's boundary rows, filtered against global double-density boundary rows.
    specs_8b = [spec for spec in specs if spec.cell in cells_8b]
    side_rows: dict[str, list[tuple[float, bool, float]]] = {"W": [], "E": []}
    side_seen_ys: dict[str, set[float]] = {"W": set(), "E": set()}
    bottom_boundary_y = round(row_y0 + ROW_H, 2)  # skip ROW_0 (double-density taps)
    top_boundary_y = round(row_y1 - ROW_H, 2)  # ROW_228 (925.12, double-density taps)
    for spec in specs_8b:
        side = ua_pins[spec.ua_idx][0]
        _, my = coords_by_path[spec.path]
        first_above_y = _snap_up(my + spec.h + FP_MACRO_VERTICAL_HALO, ROW_H) + ROW_H
        for r in range(7):
            ry = round(first_above_y + r * ROW_H, 2)
            if ry >= top_boundary_y - 1e-6 or ry in boundary_rows or ry in side_seen_ys[side]:
                continue
            side_seen_ys[side].add(ry)
            row_idx = int(round((ry - row_y0) / ROW_H))
            is_fs = row_idx % 2 == 1
            tap0 = round(row_x0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
            side_rows[side].append((ry, is_fs, tap0))
        first_below_y = _snap_down(my - FP_MACRO_VERTICAL_HALO - ROW_H, ROW_H) - ROW_H
        for r in range(4):
            ry = round(first_below_y - r * ROW_H, 2)
            if ry < bottom_boundary_y - 1e-6 or ry in boundary_rows or ry in side_seen_ys[side]:
                continue
            side_seen_ys[side].add(ry)
            row_idx = int(round((ry - row_y0) / ROW_H))
            is_fs = row_idx % 2 == 1
            tap0 = round(row_x0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
            side_rows[side].append((ry, is_fs, tap0))

    # Include each macro's top/bottom double-density tap boundary rows over its X halo span so
    # opposite-side stdcells on narrow dies can never land on another macro's boundary taps.
    obstacles = [
        (
            coords_by_path[spec.path][0] - FP_MACRO_HORIZONTAL_HALO,
            _snap_down(coords_by_path[spec.path][1] - FP_MACRO_VERTICAL_HALO - ROW_H, ROW_H),
            coords_by_path[spec.path][0] + spec.w + FP_MACRO_HORIZONTAL_HALO,
            round(
                _snap_up(coords_by_path[spec.path][1] + spec.h + FP_MACRO_VERTICAL_HALO, ROW_H)
                + ROW_H,
                2,
            ),
        )
        for spec in specs
    ]
    drv_placements: dict[str, dict[str, Any]] = {}
    placed_drv_obstacles: list[tuple[float, float, float, float]] = []
    for side in ("W", "E"):
        side_specs_8b = [spec for spec in specs_8b if ua_pins[spec.ua_idx][0] == side]
        if not side_specs_8b:
            continue
        side_in_pin_xs = [
            round(ADC8_MACRO_W - ADC8_IN_PIN_X, 2)
            if orient_by_path[spec.path] == "FN"
            else (ADC8_IN_PIN_X if spec.cell == ADC8_CELL_NAME else DAC_IN_PIN_X)
            for spec in side_specs_8b
        ]
        side_drv = _plan_dac_driver_placements(
            [spec.path for spec in side_specs_8b],
            [coords_by_path[spec.path] for spec in side_specs_8b],
            rows=side_rows[side],
            core_x0=core_x0,
            core_x1=core_x1,
            macro_obstacles=[*obstacles, *placed_drv_obstacles],
            in_pin_xs=side_in_pin_xs,
            row_blocked_map=row_blocked_map,
        )
        drv_placements.update(side_drv)
        placed_drv_obstacles.extend(
            (
                float(info["location"][0]),
                float(info["location"][1]),
                round(float(info["location"][0]) + CLKBUF20_W, 2),
                round(float(info["location"][1]) + ROW_H, 2),
            )
            for info in side_drv.values()
        )
    drv_reserved = [
        (
            float(info["location"][1]),
            float(info["location"][0]),
            round(float(info["location"][0]) + CLKBUF20_W, 2),
        )
        for info in drv_placements.values()
    ]
    adc4_cmp_reserved: list[tuple[float, float, float]] = []
    adc_specs = [spec for spec in specs if spec.cell == ADC_CELL_NAME]
    if adc_specs:
        cmp_rows: list[tuple[float, bool, float]] = []
        for spec in adc_specs:
            _, my = coords_by_path[spec.path]
            first_above_y = _snap_up(my + ADC_MACRO_H + FP_MACRO_VERTICAL_HALO, ROW_H) + ROW_H
            for r in range(3):
                ry = round(first_above_y + r * ROW_H, 2)
                if ry >= top_boundary_y - 1e-6 or ry in boundary_rows:
                    continue
                row_idx = int(round((ry - row_y0) / ROW_H))
                is_fs = row_idx % 2 == 1
                tap0 = round(row_x0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
                cmp_rows.append((ry, is_fs, tap0))
        adc4_placements = _plan_adc_cmp_post_placements(
            [spec.path for spec in adc_specs],
            [coords_by_path[spec.path] for spec in adc_specs],
            rows=cmp_rows,
            core_x0=core_x0,
            core_x1=core_x1,
            macro_obstacles=obstacles,
            reserved_placements=drv_reserved,
            row_blocked_map=row_blocked_map,
        )
        drv_placements.update(adc4_placements)
        adc4_cmp_reserved = [
            (
                float(info["location"][1]),
                float(info["location"][0]),
                round(
                    float(info["location"][0])
                    + (INV_4_W if name.endswith(".u_post") else AOI21_1_W),
                    2,
                ),
            )
            for name, info in adc4_placements.items()
        ]

    adc8_specs = [spec for spec in specs if spec.cell == ADC8_CELL_NAME]
    if adc8_specs:
        adc8_cmp_rows: list[tuple[float, bool, float]] = []
        for spec in adc8_specs:
            _, my = coords_by_path[spec.path]
            first_above_y = _snap_up(my + ADC8_MACRO_H + FP_MACRO_VERTICAL_HALO, ROW_H) + ROW_H
            for r in range(4):
                ry = round(first_above_y + r * ROW_H, 2)
                if ry >= top_boundary_y - 1e-6 or ry in boundary_rows:
                    continue
                row_idx = int(round((ry - row_y0) / ROW_H))
                is_fs = row_idx % 2 == 1
                tap0 = round(row_x0 + (TAP_PITCH if is_fs else TAP_PITCH / 2.0), 2)
                adc8_cmp_rows.append((ry, is_fs, tap0))
        drv_placements.update(
            _plan_adc8_cmp_trio_placements(
                [spec.path for spec in adc8_specs],
                [coords_by_path[spec.path] for spec in adc8_specs],
                [orient_by_path[spec.path] for spec in adc8_specs],
                rows=adc8_cmp_rows,
                core_x0=core_x0,
                core_x1=core_x1,
                macro_obstacles=obstacles,
                reserved_placements=[*drv_reserved, *adc4_cmp_reserved],
                row_blocked_map=row_blocked_map,
            )
        )
    macro_bdy_obstacles = [
        (
            spec.path,
            _snap_down(ox0 - ENDCAP_W, SITE_W),
            oy0,
            _snap_up(ox1 + ENDCAP_W, SITE_W),
            oy1,
        )
        for spec, (ox0, oy0, ox1, oy1) in zip(specs, obstacles, strict=True)
    ]
    _validate_ishikai_stdcells(
        drv_placements=drv_placements,
        macro_bdy_obstacles=macro_bdy_obstacles,
        row_x0=row_x0,
        row_y0=row_y0,
        core_x0=core_x0,
        core_x1=core_x1,
        bottom_boundary_y=bottom_boundary_y,
        top_boundary_y=top_boundary_y,
        boundary_rows=boundary_rows,
        row_blocked_map=row_blocked_map,
    )
    return macros_by_cell, drv_placements


_LEF_TO_OA_ORIENT: dict[str, str] = {
    "N": "R0",
    "S": "R180",
    "W": "R90",
    "E": "R270",
    "FN": "MY",
    "FS": "MX",
    "FW": "MXR90",
    "FE": "MYR90",
}


def _emit_ishikai_pdn_cfg(
    base_pdn_path: Path,
    out_pdn_path: Path,
    drv_placements: dict[str, dict[str, Any]],
) -> Path:
    """Emit `pdn_cfg.tcl` that also locks pinned analog stdcells as `FIRM` after tapcell insertion.

    Running in `OpenROAD.GeneratePDN` (after `CutRows` + `TapEndcapInsertion`, before
    `GlobalPlacement`) avoids `ODB-0386` uncut-row warnings while preventing `NegotiationLegalizer`
    and `optimize_mirroring` from evicting unfixed `PLACED` `clkbuf_20` drivers out of their bays.
    """
    entries: list[str] = []
    for inst, info in drv_placements.items():
        x, y = info["location"]
        ori = _LEF_TO_OA_ORIENT[str(info["orientation"])]
        entries.append(f"    {{{inst} {x} {y} {ori}}}")

    tcl_block = (
        "\n# Pin pre-validated analog driver/comparator stdcells as FIRM\n"
        "# (after CutRows & TapEndcapInsertion, before GlobalPlacement / DetailedPlacement)\n"
        "set _blk [ord::get_db_block]\n"
        "set _dbu [$_blk getDefUnits]\n"
        "set _pinned_cnt 0\n"
        "foreach _entry {\n" + "\n".join(entries) + "\n} {\n"
        "    lassign $_entry _name _x _y _ori\n"
        "    set _inst [$_blk findInst $_name]\n"
        '    if {$_inst eq "NULL"} {\n'
        "        regsub -all {([\\[\\]])} $_name {\\\\\\1} _esc\n"
        "        set _inst [$_blk findInst $_esc]\n"
        "    }\n"
        '    if {$_inst eq "NULL"} {\n'
        '        error "Pinned stdcell instance not found: $_name"\n'
        "    }\n"
        "    $_inst setOrient $_ori\n"
        "    $_inst setLocation [expr {int(round($_x * $_dbu))}] [expr {int(round($_y * $_dbu))}]\n"
        '    $_inst setPlacementStatus "FIRM"\n'
        "    incr _pinned_cnt\n"
        "}\n"
        'puts "\\[INFO\\] Pinned $_pinned_cnt analog stdcells as FIRM."\n'
    )
    out_pdn_path.write_text(
        base_pdn_path.read_text(encoding="utf-8") + tcl_block,
        encoding="utf-8",
    )
    return out_pdn_path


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


# GF180MCU PDK defaults for single-layer Metal4 vertical PDN stripes (Tiny Tapeout 2x2 tile)
TT_PDN_VOFFSET = 16.32  # um from row_x0 to first VPWR stripe center
TT_PDN_VWIDTH = 1.60  # um Metal4 stripe width
TT_PDN_VSPACING = 1.70  # um Metal4 VPWR-to-VGND edge spacing (center delta = 3.30 um)
TT_PDN_RAIL_HALF_W = (
    0.30  # um half-width of Metal1 followpin rail (stripe ends at y0-0.30..y1+0.30)
)


def corner_voltage(cfg: dict[str, Any], default: float = 5.0) -> float:
    """Derive OpenROAD IRDropReport supply voltage matching `DEFAULT_CORNER` operating conditions."""
    corner = str(cfg.get("DEFAULT_CORNER") or "")
    m = re.search(r"(\d+)v(\d+)$", corner)
    if m:
        return float(f"{m.group(1)}.{m.group(2)}")
    if cfg.get("VDD_PIN_VOLTAGE") is not None:
        return float(cfg["VDD_PIN_VOLTAGE"])
    return default


def format_vsrc_loc(points: list[tuple[float, float, float, float]]) -> str:
    """Format `(x_um, y_um, size_um, voltage_V)` entries into strict OpenROAD PSM CSV `.loc` text."""
    if not points:
        raise ValueError("VSRC location list must be non-empty")
    return "\n".join(f"{x:.3f},{y:.3f},{sz:.3f},{v:.3f}" for x, y, sz, v in points) + "\n"


def plan_ishikai_vsrc_locations(
    base_cfg: dict[str, Any],
) -> dict[str, list[tuple[float, float, float, float]]]:
    """Compute realistic Metal5 perimeter core-ring strap feeds for ISHI-KAI (`VDD_BB`, `VSS`).

    Places voltage sources strictly on the macro's perimeter power ring (South/North Metal5 core
    ring straps and West/East Metal5 stripe-to-ring endpoints — zero interior sources) so
    `OpenROAD.IRDropReport` solves current flow across the full Metal5/Metal4/Metal1 PDN mesh.
    """
    ca_x0, ca_y0, ca_x1, ca_y1 = (float(v) for v in base_cfg["CORE_AREA"])
    row_x0 = _snap_up(ca_x0, SITE_W)
    row_y0 = _snap_up(ca_y0, ROW_H)
    row_x1 = _snap_down(ca_x1, SITE_W)
    row_y1 = _snap_down(ca_y1, ROW_H)

    vwidth = float(base_cfg.get("PDN_CORE_RING_VWIDTH", 8.0))
    hwidth = float(base_cfg.get("PDN_CORE_RING_HWIDTH", 8.0))
    vspacing = float(base_cfg.get("PDN_CORE_RING_VSPACING", 2.0))
    hspacing = float(base_cfg.get("PDN_CORE_RING_HSPACING", 2.0))
    voffset = float(base_cfg.get("PDN_CORE_RING_VOFFSET", 4.0))
    hoffset = float(base_cfg.get("PDN_CORE_RING_HOFFSET", 4.0))

    vdd_net = str((base_cfg.get("VDD_NETS") or ["VDD_BB"])[0])
    gnd_net = str((base_cfg.get("GND_NETS") or ["VSS"])[0])
    vdd_v = corner_voltage(base_cfg, default=4.5)

    def _ring_perimeter_points(
        ring_idx: int, voltage: float
    ) -> list[tuple[float, float, float, float]]:
        # ring_idx=0: inner ring (VDD_BB, -starts_with POWER); ring_idx=1: outer ring (VSS)
        dx = voffset + ring_idx * (vwidth + vspacing) + 0.5 * vwidth
        dy = hoffset + ring_idx * (hwidth + hspacing) + 0.5 * hwidth
        x_w = round(row_x0 - dx, 2)
        x_e = round(row_x1 + dx, 2)
        y_s = round(row_y0 - dy, 2)
        y_n = round(row_y1 + dy, 2)
        pts: list[tuple[float, float, float, float]] = []
        # South & North Metal5 core-ring strap entry points (corners + quarter/mid spans)
        for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
            x = round(x_w + frac * (x_e - x_w), 2)
            pts.append((x, y_s, hwidth, voltage))
            pts.append((x, y_n, hwidth, voltage))
        # West & East perimeter Metal5 stripe-to-ring endpoints (25%, 50%, 75% macro height)
        for frac in (0.25, 0.5, 0.75):
            y = round(y_s + frac * (y_n - y_s), 2)
            pts.append((x_w, y, vwidth, voltage))
            pts.append((x_e, y, vwidth, voltage))
        return pts

    return {
        vdd_net: _ring_perimeter_points(0, vdd_v),
        gnd_net: _ring_perimeter_points(1, 0.0),
    }


def plan_tinytapeout_vsrc_locations(
    base_cfg: dict[str, Any],
    def_template_path: Path,
) -> dict[str, list[tuple[float, float, float, float]]]:
    """Compute realistic top & bottom Metal4 stripe entry points for TTGF26c (`VPWR`, `VGND`).

    Tiny Tapeout tiles feed single-layer vertical Metal4 `VPWR`/`VGND` stripes from horizontal
    top/bottom tile rails. Placing `VSRC` boxes strictly at the bottom (`y_bot`) and top (`y_top`)
    stripe endpoints models real current transport along the full vertical Metal4 stripe span.
    """
    tmpl = parse_tt_def_template(def_template_path)
    row_x0 = float(tmpl["row_x0"])
    row_x1 = float(tmpl["row_x1"])
    y_bot = round(float(tmpl["row_y0"]) - TT_PDN_RAIL_HALF_W, 2)
    y_top = round(float(tmpl["row_y1"]) + TT_PDN_RAIL_HALF_W, 2)

    vpitch = float(base_cfg.get("PDN_VPITCH", base_cfg.get("FP_PDN_VPITCH", 38.87)))
    voffset = float(base_cfg.get("PDN_VOFFSET", base_cfg.get("FP_PDN_VOFFSET", TT_PDN_VOFFSET)))
    vwidth = float(base_cfg.get("PDN_VWIDTH", base_cfg.get("FP_PDN_VWIDTH", TT_PDN_VWIDTH)))
    vspacing = float(base_cfg.get("PDN_VSPACING", base_cfg.get("FP_PDN_VSPACING", TT_PDN_VSPACING)))
    pair_dx = round(vwidth + vspacing, 2)
    # Keep box width strictly clear of adjacent rail (pair_dx = 3.30 um -> 2.0 um box leaves 1.30 um gap)
    box_size = round(min(2.0, vwidth + 0.4), 2)

    vdd_net = str(base_cfg.get("VDD_PIN") or "VPWR")
    gnd_net = str(base_cfg.get("GND_PIN") or "VGND")
    vdd_v = corner_voltage(base_cfg, default=3.0)

    vdd_pts: list[tuple[float, float, float, float]] = []
    gnd_pts: list[tuple[float, float, float, float]] = []
    k = 0
    while True:
        x_vdd = round(row_x0 + voffset + k * vpitch, 2)
        x_gnd = round(x_vdd + pair_dx, 2)
        if x_gnd + 0.5 * vwidth > row_x1 + 1e-6:
            break
        vdd_pts.append((x_vdd, y_bot, box_size, vdd_v))
        vdd_pts.append((x_vdd, y_top, box_size, vdd_v))
        gnd_pts.append((x_gnd, y_bot, box_size, 0.0))
        gnd_pts.append((x_gnd, y_top, box_size, 0.0))
        k += 1

    if not vdd_pts:
        raise RuntimeError(
            f"No Metal4 PDN stripes fit inside [{row_x0}, {row_x1}] (vpitch={vpitch})"
        )
    return {vdd_net: vdd_pts, gnd_net: gnd_pts}


def _emit_vsrc_files(
    out_dir: Path,
    vsrc_by_net: dict[str, list[tuple[float, float, float, float]]],
) -> dict[str, str]:
    """Write per-net `.loc` files into `out_dir` and return LibreLane `VSRC_LOC_FILES` map."""
    vsrc_cfg: dict[str, str] = {}
    for net, points in vsrc_by_net.items():
        slug = re.sub(r"[^a-z0-9]+", "_", net.lower()).strip("_")
        loc_path = out_dir / f"vsrc_{slug}.loc"
        loc_path.write_text(format_vsrc_loc(points), encoding="utf-8")
        vsrc_cfg[net] = f"dir::{loc_path.name}"
    return vsrc_cfg


# Measured GF180MCU 7T 5V0 `fillcap_4` MOS decap (ngspice BSIM3v3: 5.18 fF @ 5.0 V, 5.22 fF @ 3.3 V)
FILLCAP_4_CAP_FF = 5.18
FILLCAP_UNIT_WEIGHTS: dict[str, int] = {
    "fillcap_4": 1,
    "fillcap_8": 2,
    "fillcap_16": 4,
    "fillcap_32": 8,
    "fillcap_64": 16,
}


def parse_netlist_fillcap_decap_pf(
    netlist_path: Path,
    *,
    cap_per_unit_ff: float = FILLCAP_4_CAP_FF,
) -> tuple[dict[str, int], float]:
    """Count GF180MCU `fillcap_{4,8,16,32,64}` cells in a `.pnl.v`/`.def` and return `(counts, c_pf)`."""
    text = netlist_path.read_text(encoding="utf-8", errors="replace")
    counts: dict[str, int] = {name: 0 for name in FILLCAP_UNIT_WEIGHTS}
    for m in re.finditer(r"\bgf180mcu_fd_sc_mcu7t5v0__(fillcap_(?:4|8|16|32|64))\b", text):
        counts[m.group(1)] += 1
    total_units = sum(counts[name] * weight for name, weight in FILLCAP_UNIT_WEIGHTS.items())
    return counts, (total_units * cap_per_unit_ff) * 1e-3


def calibrated_pdn_profile(target: str) -> dict[str, float]:
    """Return calibrated PDN RLC + simultaneous-switching profile for `ishikai` or `tinytapeout`."""
    if target == "ishikai":
        return {
            "vdd_v": 5.0,
            "r_per_rail_ohm": 0.25,  # 0.15 Ohm bondwire/padring + 0.10 Ohm M5/M4 macro mesh
            "l_per_rail_nh": 2.0,  # QFN/wirebond package inductance per supply rail
            "default_decap_pf": 225.0,  # ~43,388 fillcap_4-equiv units in 960x960 um macro
            "min_decap_pf": 150.0,
            "n_clkbuf20_gclk": 64.0,  # 8x 8-bit DACs updating simultaneously on gclk (32 kHz)
            "n_clkinv12_gclk": 16.0,  # 4x 4-bit ADCs stepping simultaneously on gclk (32 kHz)
            "n_clkbuf20_adc8": 32.0,  # 4x 8-bit ADCs stepping simultaneously on gclk_adc (320 kHz)
            "adc_sample_period_ns": 3125.0,  # 320 kHz 8-bit ramp period
        }
    if target == "tinytapeout":
        return {
            "vdd_v": 3.3,
            "r_per_rail_ohm": 0.50,  # single-layer M4 vertical stripes + tile rail + bondwire
            "l_per_rail_nh": 2.0,
            "default_decap_pf": 28.0,  # ~5,325 fillcap_4-equiv units in 2x2 TTGF26c tile
            "min_decap_pf": 20.0,
            "n_clkbuf20_gclk": 16.0,  # 2x 8-bit DACs updating simultaneously on clk (32 kHz)
            "n_clkinv12_gclk": 16.0,  # 4x 4-bit ADCs stepping simultaneously on clk (32 kHz)
            "adc_sample_period_ns": 31250.0,  # 32 kHz 4-bit ramp period
        }
    raise ValueError(f"Unsupported PDN profile target: {target}")


def get_net_ir_drop_worst(metrics: dict[str, Any], net: str) -> float | None:
    """Return worst-case static IR drop (V) for `net` across OpenROAD PSM metric keys."""
    direct = metrics.get(f"design_powergrid__drop__worst__net:{net}")
    if direct is not None:
        return float(direct)
    prefix = f"design_powergrid__drop__worst__net:{net}__corner:"
    vals = [float(v) for k, v in metrics.items() if k.startswith(prefix) and v is not None]
    if vals:
        return max(vals)
    return None


def get_net_ir_drop_avg(metrics: dict[str, Any], net: str) -> float | None:
    """Return average static IR drop (V) for `net` across OpenROAD PSM metric keys."""
    direct = metrics.get(f"design_powergrid__drop__average__net:{net}")
    if direct is not None:
        return float(direct)
    prefix = f"design_powergrid__drop__average__net:{net}__corner:"
    vals = [float(v) for k, v in metrics.items() if k.startswith(prefix) and v is not None]
    if vals:
        return max(vals)
    return None


def validate_ir_drop_metrics(
    metrics: dict[str, Any],
    *,
    nets: tuple[str, ...],
    max_drop_v: float,
) -> list[str]:
    """Return signoff failure messages if calibrated static IR-drop metrics are missing or exceed limit."""
    failures: list[str] = []
    worst_ir = metrics.get("ir__drop__worst")
    if worst_ir is None or float(worst_ir) <= 0.0 or float(worst_ir) > max_drop_v:
        failures.append(f"ir__drop__worst={worst_ir} (expected 0 < drop <= {max_drop_v:.3f} V)")
    for net in nets:
        drop_v = get_net_ir_drop_worst(metrics, net)
        if drop_v is None or drop_v <= 0.0 or drop_v > max_drop_v:
            failures.append(
                f"design_powergrid__drop__worst__net:{net}={drop_v} "
                f"(expected 0 < drop <= {max_drop_v:.3f} V)"
            )
    return failures


def generate_config(
    target: str,
    verilog_path: Path,
    out_path: Path,
    base_config_path: Path | None = None,
    def_template_path: Path | None = None,
    pin_order_path: Path | None = None,
    core_inst: str = "u_megabytebeat",
    adc8_verilog_path: Path | None = None,
    adc8_inst: str = "u_adc_ramp_8b",
) -> Path:
    """Merge base config with programmatically generated macro & clkbuf_20 driver placements."""
    out_path = out_path.resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    if target == "tinytapeout":
        base_path = (base_config_path or (TTGF_DIR / "config.json")).resolve()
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
        vsrc_by_net = plan_tinytapeout_vsrc_locations(base_cfg=base_cfg, def_template_path=def_path)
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
            adc8_verilog_path=adc8_verilog_path,
            adc8_inst=adc8_inst,
        )
        vsrc_by_net = plan_ishikai_vsrc_locations(base_cfg=base_cfg)
    else:
        raise ValueError(f"Unsupported target: {target}")

    # Inject shared GF180 analog constants and programmatic placements
    cfg["FP_MACRO_HORIZONTAL_HALO"] = FP_MACRO_HORIZONTAL_HALO
    cfg["FP_MACRO_VERTICAL_HALO"] = FP_MACRO_VERTICAL_HALO
    cfg["IGNORE_DISCONNECTED_MODULES"] = [
        cell for cell in (DAC_CELL_NAME, ADC_CELL_NAME, ADC8_CELL_NAME) if cell in macros_by_cell
    ]
    cfg["EXTRA_EXCLUDED_CELLS"] = list(
        dict.fromkeys([*(cfg.get("EXTRA_EXCLUDED_CELLS") or []), *DLY_EXCLUDED_CELLS])
    )
    macros_cfg = cfg.setdefault("MACROS", {})
    for cell_name, insts in macros_by_cell.items():
        macros_cfg.setdefault(cell_name, {})["instances"] = insts
    cfg["VSRC_LOC_FILES"] = _emit_vsrc_files(out_path.parent, vsrc_by_net)
    if target == "ishikai":
        base_pdn_ref = base_cfg.get("PDN_CFG", "dir::pdn_cfg.tcl")
        base_pdn_path = (
            (base_path.parent / base_pdn_ref[len("dir::") :]).resolve()
            if isinstance(base_pdn_ref, str) and base_pdn_ref.startswith("dir::")
            else (ISHIKAI_DIR / "pdn_cfg.tcl").resolve()
        )
        out_pdn_path = _emit_ishikai_pdn_cfg(
            base_pdn_path=base_pdn_path,
            out_pdn_path=out_path.with_name("pdn_cfg.tcl"),
            drv_placements=drv_placements,
        )
        cfg["PDN_CFG"] = f"dir::{out_pdn_path.name}"
        cfg.pop("MANUAL_GLOBAL_PLACEMENTS", None)
    else:
        cfg["MANUAL_GLOBAL_PLACEMENTS"] = drv_placements

    if out_path.suffix == ".json":
        out_path.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
    else:
        out_path.write_text(
            yaml.safe_dump(cfg, sort_keys=False, default_flow_style=False),
            encoding="utf-8",
        )

    counts = ", ".join(f"{len(insts)}x {cell}" for cell, insts in macros_by_cell.items())
    n_clkbuf = sum(1 for k in drv_placements if k.endswith((".u_term", ".u_buf")))
    n_adc_cmp = sum(1 for k in drv_placements if k.endswith(".u_cmp"))
    n_adc_inv = sum(1 for k in drv_placements if k.endswith(".u_inv_cmp"))
    n_adc_post = sum(1 for k in drv_placements if k.endswith(".u_post"))
    placement_summary = f"{n_clkbuf}x clkbuf_20 drivers"
    if n_adc_inv:
        n_4b_cmp = n_adc_cmp - n_adc_inv
        n_4b_post = n_adc_post - n_adc_inv
        if n_4b_cmp and n_4b_post == n_4b_cmp:
            placement_summary += f", {n_4b_cmp}x 4b ADC u_cmp/u_post pairs"
        elif n_4b_cmp:
            placement_summary += f", {n_4b_cmp}x 4b ADC u_cmp"
        placement_summary += f", {n_adc_inv}x 8b ADC u_cmp/u_inv_cmp/u_post trios"
    elif n_adc_cmp and n_adc_post == n_adc_cmp:
        placement_summary += f", {n_adc_cmp}x ADC u_cmp/u_post pairs"
    elif n_adc_cmp:
        placement_summary += f", {n_adc_cmp}x ADC u_cmp"
    print(f"[chip] Generated {target} config -> {out_path} ({counts}, {placement_summary})")
    for cell_name, insts in macros_by_cell.items():
        for name, info in insts.items():
            print(
                f"  macro [{cell_name}] {name}: loc={info['location']} orient={info['orientation']}"
            )
    return out_path


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--target", choices=("tinytapeout", "ishikai"), required=True)
    ap.add_argument(
        "--verilog",
        type=Path,
        default=None,
        help="Path to XLS-generated megabytebeat.{sv,v}",
    )
    ap.add_argument(
        "--adc8-verilog",
        type=Path,
        default=None,
        help="Path to XLS-generated adc_ramp_8b.v (default for ishikai: gen/ishikai/adc_ramp_8b.v)",
    )
    ap.add_argument("--base-config", type=Path, default=None)
    ap.add_argument("--def-template", type=Path, default=None)
    ap.add_argument("--pin-order", type=Path, default=None)
    ap.add_argument("--core-inst", type=str, default="u_megabytebeat")
    ap.add_argument("--adc8-inst", type=str, default="u_adc_ramp_8b")
    ap.add_argument(
        "--adc-out-dir",
        type=Path,
        default=REPO_ROOT / "gen/adc",
        help="Output directory for passive r2r_ladder_{4,8}bit_sum macro builds (default: gen/adc)",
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
    args = ap.parse_args(argv)

    if args.target == "tinytapeout":
        verilog = args.verilog or (REPO_ROOT / "gen/ttgf/megabytebeat.sv")
        adc8_verilog = None
        out = args.out or (REPO_ROOT / "gen/tt_config.json")
    else:
        gen_ishikai = REPO_ROOT / "gen/ishikai"
        verilog = args.verilog or (gen_ishikai / "megabytebeat.v")
        adc8_verilog = args.adc8_verilog
        if adc8_verilog is None:
            for cand in (
                verilog.with_name("adc_ramp_8b.v"),
                gen_ishikai / "adc_ramp_8b.v",
            ):
                if cand.is_file():
                    adc8_verilog = cand
                    break
        out = args.out or (REPO_ROOT / "gen/ishikai_config.yaml")

    if not args.skip_macros:
        if find_adc_macro_instances(verilog, core_inst=args.core_inst):
            import adc

            adc.build(out_dir=args.adc_out_dir, bits=4)
            adc.verify(out_dir=args.adc_out_dir, bits=4)
        if (
            adc8_verilog is not None
            and adc8_verilog.is_file()
            and find_adc8_macro_instances(adc8_verilog, adc8_inst=args.adc8_inst)
        ):
            import adc

            adc.build(out_dir=args.adc_out_dir, bits=8)
            adc.verify(out_dir=args.adc_out_dir, bits=8)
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
        adc8_verilog_path=adc8_verilog,
        adc8_inst=args.adc8_inst,
    )


if __name__ == "__main__":
    main()
