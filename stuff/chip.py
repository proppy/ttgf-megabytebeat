#!/usr/bin/env python3
"""Target-agnostic LibreLane placement, PDN, VSRC, IR-drop, and netlist utilities.

Provides shared Verilog analog macro instance discovery (`sc_adc_ramp_1ch_{4,8}b`,
`r2r_ladder_8bit`), OpenROAD cut-row/tapcell modeling, DAC `clkbuf_20` driver bay allocation,
LibreLane config emission, VSRC `.loc` formatting, static IR-drop validation, and `fillcap_*`
decap accounting. Target-specific floorplans live in `ttgf/floorplan.py` and `ishikai/floorplan.py`;
GF180MCU 7T 5V0 PDK constants live in `stuff/gf180.py`.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
from typing import Any

from stuff import gf180

# Shared analog macro geometry & pin offsets (project-owned hard macros)
ADC_CELL_NAME = "sc_adc_ramp_1ch_4b"
ADC_MACRO_W = 50.40
ADC_MACRO_H = 24.64
ADC_IN_PIN_X = 46.92
ADC_IN_PIN_Y = 18.20

ADC8_CELL_NAME = "sc_adc_ramp_1ch_8b"
ADC8_MACRO_W = 116.48
ADC8_MACRO_H = 40.32
ADC8_IN_PIN_X = 113.52
ADC8_IN_PIN_Y = 33.88

DAC_CELL_NAME = "r2r_ladder_8bit"
DAC_MACRO_W = 70.00
DAC_MACRO_H = 26.32
DAC_IN_PIN_X = 2.62
DAC_OUT_PIN_X = 45.20
DAC_OUT_PIN_Y = 24.36

FP_MACRO_HORIZONTAL_HALO = 4.8
FP_MACRO_VERTICAL_HALO = 4.0

LEF_TO_OA_ORIENT: dict[str, str] = {
    "N": "R0",
    "S": "R180",
    "W": "R90",
    "E": "R270",
    "FN": "MY",
    "FS": "MX",
    "FW": "MXR90",
    "FE": "MYR90",
}


@dataclass(frozen=True)
class AnalogMacroSpec:
    """Physical dimensions, channel index, and analog pin coordinates for a discovered macro."""

    cell: str
    path: str
    ua_idx: int
    w: float
    h: float
    pin_x: float
    pin_y: float


def snap_up(val: float, grid: float) -> float:
    """Snap `val` upward to the next multiple of `grid` (rounded to 0.01 um)."""
    return round(math.ceil((val - 1e-9) / grid) * grid, 2)


def snap_down(val: float, grid: float) -> float:
    """Snap `val` downward to the previous multiple of `grid` (rounded to 0.01 um)."""
    return round(math.floor((val + 1e-9) / grid) * grid, 2)


def snap_nearest(val: float, grid: float) -> float:
    """Snap `val` to the nearest multiple of `grid` (rounded to 0.01 um)."""
    return round(round(val / grid) * grid, 2)


def _xls_inst_key(name: str) -> list[int | str]:
    norm = re.sub(r"__(\d+)_inst$", r"[\1]_inst", name)
    norm = re.sub(r"(?<!\])_inst$", "[0]_inst", norm)
    return [int(tok) if tok.isdigit() else tok for tok in re.split(r"(\d+)", norm)]


def _find_macro_instances(
    verilog_path: Path,
    core_inst: str,
    cell_name: str,
    *,
    suffix: str = "",
) -> list[str]:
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
            found.append((inst, f"{prefix}.{inst}{suffix}"))
        for sub_mod in modules:
            if sub_mod == mod_name:
                continue
            for sub_inst in re.findall(rf"\b{re.escape(sub_mod)}\s+(\w+)\s*\(", body):
                _walk(sub_mod, f"{prefix}.{sub_inst}")

    _walk(top, core_inst)
    return [path for _, path in sorted(found, key=lambda item: _xls_inst_key(item[0]))]


def find_adc_macro_instances(verilog_path: Path, core_inst: str) -> list[str]:
    """Discover XLS #[extern_verilog] `sc_adc_ramp_1ch_4b` macro instance paths in channel order."""
    return _find_macro_instances(verilog_path, core_inst, "sc_adc_ramp_1ch_4b")


def find_adc8_macro_instances(verilog_path: Path, adc8_inst: str = "u_adc_ramp_8b") -> list[str]:
    """Discover XLS #[extern_verilog] `sc_adc_ramp_1ch_8b` macro instance paths in channel order."""
    return _find_macro_instances(verilog_path, adc8_inst, "sc_adc_ramp_1ch_8b")


def find_dac_macro_instances(verilog_path: Path, core_inst: str) -> list[str]:
    """Discover XLS #[extern_verilog] `sc_r2r_dac_8bit` passive `u_r2r` paths in channel order."""
    paths = _find_macro_instances(verilog_path, core_inst, "sc_r2r_dac_8bit", suffix=".u_r2r")
    if not paths:
        raise RuntimeError(f"No sc_r2r_dac_8bit instances found in {verilog_path}")
    return paths


def build_macro_specs(
    verilog_path: Path,
    core_inst: str,
    adc8_verilog_path: Path | None = None,
    adc8_inst: str = "u_adc_ramp_8b",
) -> list[AnalogMacroSpec]:
    """Return 4b ADC (`ua[0..3]`), DAC (`ua[4..11]`), and 8b ADC (`ua[12..15]`) macro specs."""
    adc_paths = find_adc_macro_instances(verilog_path, core_inst=core_inst)
    dac_paths = find_dac_macro_instances(verilog_path, core_inst=core_inst)
    if adc8_verilog_path is not None:
        adc8_paths = find_adc8_macro_instances(adc8_verilog_path, adc8_inst=adc8_inst)
    else:
        adc8_paths = find_adc8_macro_instances(verilog_path, adc8_inst=core_inst)

    specs: list[AnalogMacroSpec] = []
    for idx, path in enumerate(adc_paths):
        specs.append(
            AnalogMacroSpec(
                cell=ADC_CELL_NAME,
                path=path,
                ua_idx=idx,
                w=ADC_MACRO_W,
                h=ADC_MACRO_H,
                pin_x=ADC_IN_PIN_X,
                pin_y=ADC_IN_PIN_Y,
            )
        )
    offset = len(adc_paths)
    for idx, path in enumerate(dac_paths):
        specs.append(
            AnalogMacroSpec(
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
            AnalogMacroSpec(
                cell=ADC8_CELL_NAME,
                path=path,
                ua_idx=offset8 + idx,
                w=ADC8_MACRO_W,
                h=ADC8_MACRO_H,
                pin_x=ADC8_IN_PIN_X,
                pin_y=ADC8_IN_PIN_Y,
            )
        )
    return specs


def compute_cut_row_layout(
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
      per-sub-row `gf180.TAP_PITCH` tapcells including clamped trailing tapcells).
    """
    n_rows = int(round((row_y1 - row_y0) / gf180.ROW_H))
    all_ys = [round(row_y0 + i * gf180.ROW_H, 2) for i in range(n_rows)]
    if not all_ys:
        return set(), {}

    boundary_rows: set[float] = {all_ys[0], all_ys[-1]}
    cut_intervals: dict[float, list[tuple[float, float]]] = {y: [] for y in all_ys}
    for mx0, my0, mx1, my1 in macro_boxes:
        hx0 = max(row_x0, snap_down(mx0 - FP_MACRO_HORIZONTAL_HALO, gf180.SITE_W))
        hx1 = min(row_x1, snap_up(mx1 + FP_MACRO_HORIZONTAL_HALO, gf180.SITE_W))
        hy0 = my0 - FP_MACRO_VERTICAL_HALO
        hy1 = my1 + FP_MACRO_VERTICAL_HALO
        cut_ys = [y for y in all_ys if y < hy1 - 1e-6 and y + gf180.ROW_H > hy0 + 1e-6]
        for y in cut_ys:
            cut_intervals[y].append((hx0, hx1))
        if cut_ys:
            for b in (round(cut_ys[0] - gf180.ROW_H, 2), round(cut_ys[-1] + gf180.ROW_H, 2)):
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
            blocked.append((sx0, round(sx0 + gf180.ENDCAP_W, 2)))
            blocked.append((round(sx1 - gf180.ENDCAP_W, 2), sx1))
            right_lim = round(sx1 - gf180.ENDCAP_W - gf180.TAP_W, 2)
            sub_taps: list[float] = []
            tx = round(sx0 + (gf180.TAP_PITCH if is_fs else gf180.TAP_PITCH / 2.0), 2)
            while tx <= right_lim + 1e-6:
                sub_taps.append(tx)
                tx = round(tx + gf180.TAP_PITCH, 2)
            if (
                sub_taps
                and (sx1 - gf180.ENDCAP_W - sub_taps[-1]) > gf180.TAP_PITCH - 1e-6
                and right_lim > sub_taps[-1] + 1e-6
            ):
                sub_taps.append(right_lim)
            for tap_x in sub_taps:
                blocked.append((tap_x, round(tap_x + gf180.TAP_W, 2)))

        row_blocked[y] = blocked
    return boundary_rows, row_blocked


def plan_dac_driver_placements(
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
            while tx + gf180.TAP_W <= core_x1 + 1e-6:
                if tx >= core_x0 - 1e-6:
                    blocked.append((round(tx, 2), round(tx + gf180.TAP_W, 2)))
                tx = round(tx + gf180.TAP_PITCH, 2)
        for ox0, oy0, ox1, oy1 in obstacles:
            if ry < oy1 - 1e-6 and ry + gf180.ROW_H > oy0 + 1e-6:
                blocked.append(
                    (
                        max(core_x0, snap_down(ox0 - gf180.ENDCAP_W, gf180.SITE_W)),
                        min(core_x1, snap_up(ox1 + gf180.ENDCAP_W, gf180.SITE_W)),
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
            if bx1 - bx0 >= gf180.CLKBUF20_W - 1e-6:
                bays.append((ry, bx0, bx1, is_fs))
            cursor = max(cursor, b)
        if core_x1 - cursor >= gf180.CLKBUF20_W - 1e-6:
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
        n_steps = int(round((bx1 - gf180.CLKBUF20_W - bx0) / gf180.SITE_W))
        orients = (("FS", False), ("S", True)) if is_fs else (("N", False), ("FN", True))
        for k in range(n_steps + 1):
            x = round(bx0 + k * gf180.SITE_W, 2)
            if x + gf180.CLKBUF20_W > bx1 + 1e-6:
                continue
            for orient, flip_x in orients:
                zx0 = x + (gf180.CLKBUF20_W - 33.13) if flip_x else x + 12.74
                zx1 = x + (gf180.CLKBUF20_W - 12.74) if flip_x else x + 33.13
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


def rewrite_dir_refs(obj: Any, src_dir: Path, dst_dir: Path) -> Any:
    """Recursively rewrite `dir::...` paths from `src_dir` to be relative to `dst_dir`."""
    if isinstance(obj, str) and obj.startswith("dir::"):
        target = (src_dir / obj[len("dir::") :]).resolve()
        return f"dir::{os.path.relpath(target, dst_dir.resolve())}"
    if isinstance(obj, list):
        return [rewrite_dir_refs(v, src_dir, dst_dir) for v in obj]
    if isinstance(obj, dict):
        return {k: rewrite_dir_refs(v, src_dir, dst_dir) for k, v in obj.items()}
    return obj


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


def emit_vsrc_files(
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


def strip_verilog_comments(text: str) -> str:
    """Strip Verilog `/* ... */` block and `// ...` line comments while preserving newlines."""
    return re.sub(r"//[^\n]*|/\*[\s\S]*?\*/", "", text)


def is_finite_number(val: Any) -> bool:
    """Return True iff `val` is an int/float (excluding `bool`) and strictly finite (not NaN/Inf)."""
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False
    return math.isfinite(float(val))


def parse_netlist_fillcap_decap_pf(
    netlist_path: Path,
    *,
    cap_per_unit_ff: float = gf180.FILLCAP_4_CAP_FF,
) -> tuple[dict[str, int], float]:
    """Count GF180MCU `fillcap_{4,8,16,32,64}` cells in a `.pnl.v`/`.def` and return `(counts, c_pf)`."""
    raw_text = netlist_path.read_text(encoding="utf-8", errors="replace")
    text = strip_verilog_comments(raw_text)
    counts: dict[str, int] = {name: 0 for name in gf180.FILLCAP_UNIT_WEIGHTS}
    pattern = rf"\b{re.escape(gf180.SC_LIB)}__(fillcap_(?:4|8|16|32|64))\b"
    for m in re.finditer(pattern, text):
        counts[m.group(1)] += 1
    total_units = sum(counts[name] * weight for name, weight in gf180.FILLCAP_UNIT_WEIGHTS.items())
    return counts, (total_units * cap_per_unit_ff) * 1e-3


def get_net_ir_drop_worst(metrics: dict[str, Any], net: str) -> float | None:
    """Return worst-case static IR drop (V) for `net` across OpenROAD PSM metric keys."""
    direct = metrics.get(f"design_powergrid__drop__worst__net:{net}")
    if direct is not None:
        return float(direct) if is_finite_number(direct) else float("nan")
    prefix = f"design_powergrid__drop__worst__net:{net}__corner:"
    raw_vals = [v for k, v in metrics.items() if k.startswith(prefix) and v is not None]
    if not raw_vals:
        return None
    if any(not is_finite_number(v) for v in raw_vals):
        return float("nan")
    return max(float(v) for v in raw_vals)


def get_net_ir_drop_avg(metrics: dict[str, Any], net: str) -> float | None:
    """Return average static IR drop (V) for `net` across OpenROAD PSM metric keys."""
    direct = metrics.get(f"design_powergrid__drop__average__net:{net}")
    if direct is not None:
        return float(direct) if is_finite_number(direct) else float("nan")
    prefix = f"design_powergrid__drop__average__net:{net}__corner:"
    raw_vals = [v for k, v in metrics.items() if k.startswith(prefix) and v is not None]
    if not raw_vals:
        return None
    if any(not is_finite_number(v) for v in raw_vals):
        return float("nan")
    return max(float(v) for v in raw_vals)


def validate_ir_drop_metrics(
    metrics: dict[str, Any],
    *,
    nets: tuple[str, ...],
    max_drop_v: float,
) -> list[str]:
    """Return signoff failure messages if calibrated static IR-drop metrics are missing, non-finite, or exceed limit."""
    failures: list[str] = []
    worst_ir = metrics.get("ir__drop__worst")
    if not is_finite_number(worst_ir) or not (0.0 < float(worst_ir) <= max_drop_v):
        failures.append(f"ir__drop__worst={worst_ir} (expected 0 < drop <= {max_drop_v:.3f} V)")
    for net in nets:
        drop_v = get_net_ir_drop_worst(metrics, net)
        if not is_finite_number(drop_v) or not (0.0 < float(drop_v) <= max_drop_v):
            failures.append(
                f"design_powergrid__drop__worst__net:{net}={drop_v} "
                f"(expected 0 < drop <= {max_drop_v:.3f} V)"
            )
    return failures


def inject_shared_macro_config(
    cfg: dict[str, Any],
    *,
    out_dir: Path,
    macros_by_cell: dict[str, dict[str, dict[str, Any]]],
    vsrc_by_net: dict[str, list[tuple[float, float, float, float]]],
) -> dict[str, Any]:
    """Inject shared GF180 analog halo, excluded-cell, macro-instance, and VSRC settings."""
    cfg["FP_MACRO_HORIZONTAL_HALO"] = FP_MACRO_HORIZONTAL_HALO
    cfg["FP_MACRO_VERTICAL_HALO"] = FP_MACRO_VERTICAL_HALO
    cfg["IGNORE_DISCONNECTED_MODULES"] = [
        cell for cell in (DAC_CELL_NAME, ADC_CELL_NAME, ADC8_CELL_NAME) if cell in macros_by_cell
    ]
    cfg["EXTRA_EXCLUDED_CELLS"] = list(
        dict.fromkeys([*(cfg.get("EXTRA_EXCLUDED_CELLS") or []), *gf180.DLY_EXCLUDED_CELLS])
    )
    macros_cfg = cfg.setdefault("MACROS", {})
    for cell_name, insts in macros_by_cell.items():
        macros_cfg.setdefault(cell_name, {})["instances"] = insts
    cfg["VSRC_LOC_FILES"] = emit_vsrc_files(out_dir, vsrc_by_net)
    return cfg


def write_librelane_config(
    cfg: dict[str, Any],
    out_path: Path,
    *,
    target: str,
    macros_by_cell: dict[str, dict[str, dict[str, Any]]],
    drv_placements: dict[str, dict[str, Any]],
) -> Path:
    """Serialize LibreLane config to JSON or YAML and print a compact placement summary."""
    if out_path.suffix == ".json":
        out_path.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
    else:
        import yaml

        out_path.write_text(
            yaml.safe_dump(cfg, sort_keys=False, default_flow_style=False),
            encoding="utf-8",
        )

    counts = ", ".join(f"{len(insts)}x {cell}" for cell, insts in macros_by_cell.items())
    n_clkbuf = sum(1 for k in drv_placements if k.endswith((".u_term", ".u_buf")))
    print(
        f"[chip] Generated {target} config -> {out_path} ({counts}, {n_clkbuf}x clkbuf_20 drivers)"
    )
    for cell_name, insts in macros_by_cell.items():
        for name, info in insts.items():
            print(
                f"  macro [{cell_name}] {name}: loc={info['location']} orient={info['orientation']}"
            )
    return out_path


def build_required_macros(
    verilog_path: Path,
    *,
    core_inst: str,
    adc_out_dir: Path,
    dac_out_dir: Path,
    adc8_verilog_path: Path | None = None,
    adc8_inst: str = "u_adc_ramp_8b",
) -> None:
    """Build and verify the passive/hardened ADC & DAC macros referenced by the target RTL."""
    if find_adc_macro_instances(verilog_path, core_inst=core_inst):
        import adc

        adc.build(out_dir=adc_out_dir, bits=4)
        adc.verify(out_dir=adc_out_dir, bits=4)
    if (
        adc8_verilog_path is not None
        and adc8_verilog_path.is_file()
        and find_adc8_macro_instances(adc8_verilog_path, adc8_inst=adc8_inst)
    ):
        import adc

        adc.build(out_dir=adc_out_dir, bits=8)
        adc.verify(out_dir=adc_out_dir, bits=8)
    import dac

    dac.build(out_dir=dac_out_dir)
    dac.verify(out_dir=dac_out_dir)
