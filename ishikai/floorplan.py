# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""ISHI-KAI 960x960 um macro floorplan, VSRC, PDN profile, and LibreLane config generator."""

from __future__ import annotations

import copy
import math
from pathlib import Path
import re
from typing import Any

import yaml

from stuff import chip, gf180

ISHIKAI_DIR = Path(__file__).resolve().parent

_PDN_PROFILE: dict[str, float] = {
    "vdd_v": 5.0,
    "r_per_rail_ohm": 0.25,  # 0.15 Ohm bondwire/padring + 0.10 Ohm M5/M4 macro mesh
    "l_per_rail_nh": 2.0,  # QFN/wirebond package inductance per supply rail
    "default_decap_pf": 195.0,  # ~37,686 fillcap_4-equiv units in 960x960 um macro
    "min_decap_pf": 150.0,
    "n_clkbuf20_gclk": 64.0,  # 8x 8-bit DACs updating simultaneously on gclk (32 kHz)
    "n_clkinv12_gclk": 16.0,  # 4x 4-bit ADCs stepping simultaneously on gclk (32 kHz)
    "n_clkbuf20_adc8": 32.0,  # 4x 8-bit ADCs stepping simultaneously on gclk_adc (320 kHz)
    "adc_sample_period_ns": 3125.0,  # 320 kHz 8-bit ramp period
}


def calibrated_pdn_profile() -> dict[str, float]:
    """Return calibrated PDN RLC + simultaneous-switching profile for ISHI-KAI."""
    return dict(_PDN_PROFILE)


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
    n_tracks = int(math.floor(die_h / gf180.M3_PITCH))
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
                ua_positions[ch] = (side, round(cur_track * gf180.M3_PITCH, 2))
            cur_track += tracks_per_pin
    return ua_positions


def _validate_ishikai_macros(
    specs: list[chip.AnalogMacroSpec],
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
        hx0 = round(mx - chip.FP_MACRO_HORIZONTAL_HALO, 2)
        hy0 = round(my - chip.FP_MACRO_VERTICAL_HALO, 2)
        hx1 = round(mx + spec.w + chip.FP_MACRO_HORIZONTAL_HALO, 2)
        hy1 = round(my + spec.h + chip.FP_MACRO_VERTICAL_HALO, 2)
        ex0 = chip.snap_down(hx0 - gf180.ENDCAP_W, gf180.SITE_W)
        ex1 = chip.snap_up(hx1 + gf180.ENDCAP_W, gf180.SITE_W)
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


def _stdcell_max_width(inst_name: str) -> float:
    """Return worst-case physical width for a pinned DAC `clkbuf_20` driver stdcell."""
    if inst_name.endswith((".u_term", ".u_buf")):
        return gf180.CLKBUF20_W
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
    bdy_rows = boundary_rows or set()
    std_boxes: list[tuple[str, float, float, float, float]] = []
    for name, info in drv_placements.items():
        x = float(info["location"][0])
        y = float(info["location"][1])
        ry = round(y, 2)
        orient = str(info["orientation"])
        w = _stdcell_max_width(name)
        x1 = round(x + w, 2)
        y1 = round(y + gf180.ROW_H, 2)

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

        sx = (x - row_x0) / gf180.SITE_W
        sy = (y - row_y0) / gf180.ROW_H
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
            tap0 = round(row_x0 + (gf180.TAP_PITCH if is_fs else gf180.TAP_PITCH / 2.0), 2)
            tx = tap0
            while tx + gf180.TAP_W <= core_x1 + 1e-6:
                if tx >= core_x0 - 1e-6 and x < tx + gf180.TAP_W - 1e-6 and x1 > tx + 1e-6:
                    raise RuntimeError(
                        f"Stdcell {name} [{x:.2f}, {x1:.2f}] overlaps tapcell "
                        f"[{tx:.2f}, {tx + gf180.TAP_W:.2f}] at y={y:.2f}"
                    )
                tx = round(tx + gf180.TAP_PITCH, 2)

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
    """Compute ISHI-KAI 960x960 macro self-contained ADC & passive DAC + driver placements."""
    resolved_adc8 = adc8_verilog_path
    if resolved_adc8 is None:
        sibling = verilog_path.with_name("adc_ramp_8b.v")
        if sibling.is_file():
            resolved_adc8 = sibling
    specs = chip.build_macro_specs(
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
    row_x0 = chip.snap_up(ca_x0, gf180.SITE_W)  # 30.24
    row_y0 = chip.snap_up(ca_y0, gf180.ROW_H)  # 31.36 (ROW_0, N)
    row_x1 = chip.snap_down(ca_x1, gf180.SITE_W)  # 929.60
    row_y1 = chip.snap_down(ca_y1, gf180.ROW_H)  # 929.04 (top of ROW_228)
    core_x0 = round(row_x0 + gf180.ENDCAP_W, 2)  # 31.36
    core_x1 = round(row_x1 - gf180.ENDCAP_W, 2)  # 928.48
    if core_x1 <= core_x0 + 1e-6 or row_y1 <= row_y0 + 2 * gf180.ROW_H + 1e-6:
        raise RuntimeError(
            f"Snapped core region [{core_x0}, {row_y0}, {core_x1}, {row_y1}] is empty or too small"
        )

    # Vertical placement constraints:
    # - snap macro Y to even ROW_H (2 * 3.92 = 7.84 um) for uniform row parity
    # - keep >= 10 rows above bottom core edge; leave 7 clean driver rows above top East DAC
    min_my = chip.snap_up(row_y0 + 10 * gf180.ROW_H, 2 * gf180.ROW_H)  # 70.56
    max_dac_my = chip.snap_down(
        row_y1 - 2 * gf180.ROW_H - 14 * gf180.ROW_H, 2 * gf180.ROW_H
    )  # 862.40
    max_adc8_my = chip.snap_down(
        row_y1 - 2 * gf180.ROW_H - 12 * gf180.ROW_H, 2 * gf180.ROW_H
    )  # 870.24
    max_adc_my = chip.snap_down(
        row_y1 - 2 * gf180.ROW_H - 8 * gf180.ROW_H, 2 * gf180.ROW_H
    )  # 885.92

    coords_by_path: dict[str, tuple[float, float]] = {}
    for side in ("W", "E"):
        side_specs = sorted(
            (s for s in specs if ua_pins[s.ua_idx][0] == side),
            key=lambda s: ua_pins[s.ua_idx][1],
        )
        if not side_specs:
            continue
        max_ys = [
            max_dac_my
            if s.cell == chip.DAC_CELL_NAME
            else (max_adc8_my if s.cell == chip.ADC8_CELL_NAME else max_adc_my)
            for s in side_specs
        ]
        pitches: list[float] = []
        for lower, _upper in zip(side_specs[:-1], side_specs[1:], strict=True):
            if lower.cell == chip.DAC_CELL_NAME:
                pitch_rows = 20
            elif lower.cell == chip.ADC8_CELL_NAME:
                pitch_rows = 14
            else:
                pitch_rows = 10
            pitches.append(round(pitch_rows * gf180.ROW_H, 2))
        ys = [
            max(
                min_my,
                min(max_y, chip.snap_nearest(ua_pins[s.ua_idx][1] - s.pin_y, 2 * gf180.ROW_H)),
            )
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
            raise RuntimeError(f"Cannot pack {len(side_specs)} macros on side {side}: {ys}")
        for s, my in zip(side_specs, ys, strict=True):
            # West ADCs at x = row_x0 + 11.20 (41.44 um): cleanly straddle Metal4 PDN stripe pair 0
            # ([46.32..56.32]; 8-bit ADCs also straddle stripe pair 1 [106.32..116.32]) while
            # placing FN-flipped `adc_in` ~45 um from West `ua[0..3,12..15]` pins.
            mx = round(row_x0 + 11.20, 2) if side == "W" else round(row_x1 - s.w - 38.64, 2)
            coords_by_path[s.path] = (mx, my)

    _validate_ishikai_macros(specs, coords_by_path, ua_pins, core_x0, core_x1, row_y0, row_y1)

    orient_by_path: dict[str, str] = {}
    macros_by_cell: dict[str, dict[str, dict[str, Any]]] = {}
    for spec in specs:
        mx, my = coords_by_path[spec.path]
        orient = (
            "FN"
            if (
                spec.cell in (chip.ADC_CELL_NAME, chip.ADC8_CELL_NAME)
                and ua_pins[spec.ua_idx][0] == "W"
            )
            else "N"
        )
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
    boundary_rows, row_blocked_map = chip.compute_cut_row_layout(
        row_x0=row_x0,
        row_x1=row_x1,
        row_y0=row_y0,
        row_y1=row_y1,
        macro_boxes=macro_boxes,
    )

    # Build tapcell-free driver row lists for passive East DAC ladders only
    # (ADC drivers and comparators are hardened inside `sc_adc_ramp_1ch_{4,8}b`).
    dac_specs = [spec for spec in specs if spec.cell == chip.DAC_CELL_NAME]
    side_rows: dict[str, list[tuple[float, bool, float]]] = {"W": [], "E": []}
    side_seen_ys: dict[str, set[float]] = {"W": set(), "E": set()}
    bottom_boundary_y = round(row_y0 + gf180.ROW_H, 2)  # skip ROW_0 (double-density taps)
    top_boundary_y = round(row_y1 - gf180.ROW_H, 2)  # ROW_228 (925.12, double-density taps)
    for spec in dac_specs:
        side = ua_pins[spec.ua_idx][0]
        _, my = coords_by_path[spec.path]
        first_above_y = (
            chip.snap_up(my + spec.h + chip.FP_MACRO_VERTICAL_HALO, gf180.ROW_H) + gf180.ROW_H
        )
        for r in range(7):
            ry = round(first_above_y + r * gf180.ROW_H, 2)
            if ry >= top_boundary_y - 1e-6 or ry in boundary_rows or ry in side_seen_ys[side]:
                continue
            side_seen_ys[side].add(ry)
            row_idx = int(round((ry - row_y0) / gf180.ROW_H))
            is_fs = row_idx % 2 == 1
            tap0 = round(row_x0 + (gf180.TAP_PITCH if is_fs else gf180.TAP_PITCH / 2.0), 2)
            side_rows[side].append((ry, is_fs, tap0))
        first_below_y = (
            chip.snap_down(my - chip.FP_MACRO_VERTICAL_HALO - gf180.ROW_H, gf180.ROW_H)
            - gf180.ROW_H
        )
        for r in range(4):
            ry = round(first_below_y - r * gf180.ROW_H, 2)
            if ry < bottom_boundary_y - 1e-6 or ry in boundary_rows or ry in side_seen_ys[side]:
                continue
            side_seen_ys[side].add(ry)
            row_idx = int(round((ry - row_y0) / gf180.ROW_H))
            is_fs = row_idx % 2 == 1
            tap0 = round(row_x0 + (gf180.TAP_PITCH if is_fs else gf180.TAP_PITCH / 2.0), 2)
            side_rows[side].append((ry, is_fs, tap0))

    # Include each macro's top/bottom double-density tap boundary rows over its X halo span so
    # opposite-side stdcells on narrow dies can never land on another macro's boundary taps.
    obstacles = [
        (
            coords_by_path[spec.path][0] - chip.FP_MACRO_HORIZONTAL_HALO,
            chip.snap_down(
                coords_by_path[spec.path][1] - chip.FP_MACRO_VERTICAL_HALO - gf180.ROW_H,
                gf180.ROW_H,
            ),
            coords_by_path[spec.path][0] + spec.w + chip.FP_MACRO_HORIZONTAL_HALO,
            round(
                chip.snap_up(
                    coords_by_path[spec.path][1] + spec.h + chip.FP_MACRO_VERTICAL_HALO,
                    gf180.ROW_H,
                )
                + gf180.ROW_H,
                2,
            ),
        )
        for spec in specs
    ]
    drv_placements: dict[str, dict[str, Any]] = {}
    placed_drv_obstacles: list[tuple[float, float, float, float]] = []
    for side in ("W", "E"):
        side_dac_specs = [spec for spec in dac_specs if ua_pins[spec.ua_idx][0] == side]
        if not side_dac_specs:
            continue
        side_drv = chip.plan_dac_driver_placements(
            [spec.path for spec in side_dac_specs],
            [coords_by_path[spec.path] for spec in side_dac_specs],
            rows=side_rows[side],
            core_x0=core_x0,
            core_x1=core_x1,
            macro_obstacles=[*obstacles, *placed_drv_obstacles],
            in_pin_xs=[chip.DAC_IN_PIN_X] * len(side_dac_specs),
            row_blocked_map=row_blocked_map,
        )
        drv_placements.update(side_drv)
        placed_drv_obstacles.extend(
            (
                float(info["location"][0]),
                float(info["location"][1]),
                round(float(info["location"][0]) + gf180.CLKBUF20_W, 2),
                round(float(info["location"][1]) + gf180.ROW_H, 2),
            )
            for info in side_drv.values()
        )
    macro_bdy_obstacles = [
        (
            spec.path,
            chip.snap_down(ox0 - gf180.ENDCAP_W, gf180.SITE_W),
            oy0,
            chip.snap_up(ox1 + gf180.ENDCAP_W, gf180.SITE_W),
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


def _emit_ishikai_pdn_cfg(
    base_pdn_path: Path,
    out_pdn_path: Path,
    drv_placements: dict[str, dict[str, Any]],
) -> Path:
    """Emit `pdn_cfg.tcl` that also locks pinned DAC `clkbuf_20` stdcells as `FIRM` after tapcell insertion.

    Running in `OpenROAD.GeneratePDN` (after `CutRows` + `TapEndcapInsertion`, before
    `GlobalPlacement`) avoids `ODB-0386` uncut-row warnings while preventing `NegotiationLegalizer`
    and `optimize_mirroring` from evicting unfixed `PLACED` `clkbuf_20` drivers out of their bays.
    """
    entries: list[str] = []
    for inst, info in drv_placements.items():
        x, y = info["location"]
        ori = chip.LEF_TO_OA_ORIENT[str(info["orientation"])]
        entries.append(f"    {{{inst} {x} {y} {ori}}}")

    tcl_block = (
        "\n# Pin pre-validated DAC clkbuf_20 driver stdcells as FIRM\n"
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


def plan_ishikai_vsrc_locations(
    base_cfg: dict[str, Any],
) -> dict[str, list[tuple[float, float, float, float]]]:
    """Compute realistic Metal5 perimeter core-ring strap feeds for ISHI-KAI (`VDD_BB`, `VSS`).

    Places voltage sources strictly on the macro's perimeter power ring (South/North Metal5 core
    ring straps and West/East Metal5 stripe-to-ring endpoints — zero interior sources) so
    `OpenROAD.IRDropReport` solves current flow across the full Metal5/Metal4/Metal1 PDN mesh.
    """
    ca_x0, ca_y0, ca_x1, ca_y1 = (float(v) for v in base_cfg["CORE_AREA"])
    row_x0 = chip.snap_up(ca_x0, gf180.SITE_W)
    row_y0 = chip.snap_up(ca_y0, gf180.ROW_H)
    row_x1 = chip.snap_down(ca_x1, gf180.SITE_W)
    row_y1 = chip.snap_down(ca_y1, gf180.ROW_H)

    vwidth = float(base_cfg.get("PDN_CORE_RING_VWIDTH", 8.0))
    hwidth = float(base_cfg.get("PDN_CORE_RING_HWIDTH", 8.0))
    vspacing = float(base_cfg.get("PDN_CORE_RING_VSPACING", 2.0))
    hspacing = float(base_cfg.get("PDN_CORE_RING_HSPACING", 2.0))
    voffset = float(base_cfg.get("PDN_CORE_RING_VOFFSET", 4.0))
    hoffset = float(base_cfg.get("PDN_CORE_RING_HOFFSET", 4.0))

    vdd_net = str((base_cfg.get("VDD_NETS") or ["VDD_BB"])[0])
    gnd_net = str((base_cfg.get("GND_NETS") or ["VSS"])[0])
    vdd_v = chip.corner_voltage(base_cfg, default=4.5)

    hpitch = float(base_cfg.get("PDN_HPITCH", 60.0))
    # Horizontal Metal5 PDN stripes start at 48.01 um (VDD_BB) and 54.01 um (VSS) on 60 um pitch.
    m5_y0_vdd = 48.01
    m5_y0_gnd = 54.01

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
        # West & East perimeter Metal5 stripe-to-ring endpoints snapped to exact Metal5 stripe
        # centers (k in {3, 7, 11} -> ~25%, ~50%, ~75% macro height; 0 um snap offset in PSM).
        m5_y0 = m5_y0_vdd if ring_idx == 0 else m5_y0_gnd
        for k in (3, 7, 11):
            y = round(m5_y0 + k * hpitch, 2)
            pts.append((x_w, y, vwidth, voltage))
            pts.append((x_e, y, vwidth, voltage))
        return pts

    return {
        vdd_net: _ring_perimeter_points(0, vdd_v),
        gnd_net: _ring_perimeter_points(1, 0.0),
    }


def generate_config(
    verilog_path: Path,
    out_path: Path,
    *,
    base_config_path: Path | None = None,
    pin_order_path: Path | None = None,
    core_inst: str = "u_megabytebeat",
    adc8_verilog_path: Path | None = None,
    adc8_inst: str = "u_adc_ramp_8b",
) -> Path:
    """Merge `ishikai/config.yaml` with programmatic ISHI-KAI macro, driver, PDN, and VSRC placements."""
    out_path = out_path.resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    base_path = (base_config_path or (ISHIKAI_DIR / "config.yaml")).resolve()
    pin_cfg = (pin_order_path or (ISHIKAI_DIR / "pin_order.cfg")).resolve()
    base_cfg = yaml.safe_load(base_path.read_text(encoding="utf-8"))
    cfg = chip.rewrite_dir_refs(copy.deepcopy(base_cfg), base_path.parent, out_path.parent)
    macros_by_cell, drv_placements = plan_ishikai_placements(
        verilog_path=verilog_path,
        base_cfg=base_cfg,
        pin_order_path=pin_cfg,
        core_inst=core_inst,
        adc8_verilog_path=adc8_verilog_path,
        adc8_inst=adc8_inst,
    )
    vsrc_by_net = plan_ishikai_vsrc_locations(base_cfg=base_cfg)

    chip.inject_shared_macro_config(
        cfg,
        out_dir=out_path.parent,
        macros_by_cell=macros_by_cell,
        vsrc_by_net=vsrc_by_net,
    )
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

    return chip.write_librelane_config(
        cfg,
        out_path,
        target="ishikai",
        macros_by_cell=macros_by_cell,
        drv_placements=drv_placements,
    )
