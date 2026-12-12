# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Tiny Tapeout (TTGF26c 2x2 analog tile) floorplan, VSRC, PDN profile, and config generator."""

from __future__ import annotations

import json
from pathlib import Path
import re
from typing import Any

from stuff import REPO_ROOT, chip, gf180

TTGF_DIR = Path(__file__).resolve().parent

# GF180MCU PDK defaults for single-layer Metal4 vertical PDN stripes (Tiny Tapeout 2x2 tile)
TT_PDN_VOFFSET = 16.32  # um from row_x0 to first VPWR stripe center
TT_PDN_VWIDTH = 1.60  # um Metal4 stripe width
TT_PDN_VSPACING = 1.70  # um Metal4 VPWR-to-VGND edge spacing (center delta = 3.30 um)
TT_PDN_RAIL_HALF_W = (
    0.30  # um half-width of Metal1 followpin rail (stripe ends at y0-0.30..y1+0.30)
)

_PDN_PROFILE: dict[str, float] = {
    "vdd_v": 3.3,
    "r_per_rail_ohm": 0.50,  # single-layer M4 vertical stripes + tile rail + bondwire
    "l_per_rail_nh": 2.0,
    "default_decap_pf": 23.0,  # ~4,458 fillcap_4-equiv units in 2x2 TTGF26c tile
    "min_decap_pf": 20.0,
    "n_clkbuf20_gclk": 16.0,  # 2x 8-bit DACs updating simultaneously on clk (32 kHz)
    "n_clkinv12_gclk": 16.0,  # 4x 4-bit ADCs stepping simultaneously on clk (32 kHz)
    "adc_sample_period_ns": 31250.0,  # 32 kHz 4-bit ramp period
}


def calibrated_pdn_profile() -> dict[str, float]:
    """Return calibrated PDN RLC + simultaneous-switching profile for TTGF26c."""
    return dict(_PDN_PROFILE)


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
    row_y1 = round(max(row_ys) + gf180.ROW_H, 2) if row_ys else round(row_y0 + gf180.ROW_H, 2)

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


def plan_tinytapeout_placements(
    verilog_path: Path,
    def_template_path: Path,
    core_inst: str = "u_megabytebeat",
) -> tuple[dict[str, dict[str, dict[str, Any]]], dict[str, dict[str, Any]]]:
    """Compute Tiny Tapeout 2x2 bottom-row ADC+DAC R-2R macro & clkbuf_20 driver placements."""
    specs = chip.build_macro_specs(verilog_path, core_inst=core_inst)
    tmpl = parse_tt_def_template(def_template_path)
    ua_pins = tmpl["ua_pins"]
    for spec in specs:
        if spec.ua_idx not in ua_pins:
            raise RuntimeError(f"ua[{spec.ua_idx}] pin missing from {def_template_path}")

    # Zero-stranded-site gap between adjacent macros (10.08 - 2*4.8 = 0.48 < 0.56)
    macro_gap = chip.snap_up(2.0 * chip.FP_MACRO_HORIZONTAL_HALO, gf180.SITE_W)  # 10.08 um
    macro_y = round(tmpl["row_y0"] + gf180.ROW_H, 2)  # 7.84 um (ROW_1, clears bottom ua pins)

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
    max_right = chip.snap_down(
        tmpl["row_x1"] - gf180.ENDCAP_W - chip.FP_MACRO_HORIZONTAL_HALO, gf180.SITE_W
    )
    desired_left = sum(
        ua_pins[spec.ua_idx][0] - (rx + spec.pin_x)
        for spec, rx in zip(ltr_specs, rel_xs, strict=True)
    ) / len(ltr_specs)
    left_x = max(min_x, chip.snap_nearest(desired_left, gf180.SITE_W))
    if left_x + total_w > max_right + 1e-6:
        left_x = chip.snap_down(max_right - total_w, gf180.SITE_W)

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
    first_drv_y = (
        chip.snap_up(macro_y + chip.DAC_MACRO_H + chip.FP_MACRO_VERTICAL_HALO, gf180.ROW_H)
        + gf180.ROW_H
    )
    row_x0 = tmpl["row_x0"]
    core_x0 = round(row_x0 + gf180.ENDCAP_W, 2)
    core_x1 = round(tmpl["row_x1"] - gf180.ENDCAP_W, 2)
    rows: list[tuple[float, bool, float]] = []
    for r in range(8):
        ry = round(first_drv_y + r * gf180.ROW_H, 2)
        row_idx = int(round((ry - tmpl["row_y0"]) / gf180.ROW_H))
        is_fs = (row_idx % 2 == 1) ^ tmpl["row0_is_fs"]
        tap0 = round(row_x0 + (gf180.TAP_PITCH if is_fs else gf180.TAP_PITCH / 2.0), 2)
        rows.append((ry, is_fs, tap0))

    obstacles = [
        (
            coords_by_path[spec.path][0] - chip.FP_MACRO_HORIZONTAL_HALO,
            coords_by_path[spec.path][1] - chip.FP_MACRO_VERTICAL_HALO,
            coords_by_path[spec.path][0] + spec.w + chip.FP_MACRO_HORIZONTAL_HALO,
            coords_by_path[spec.path][1] + spec.h + chip.FP_MACRO_VERTICAL_HALO,
        )
        for spec in specs
    ]
    dac_specs = [spec for spec in specs if spec.cell == chip.DAC_CELL_NAME]
    drv_placements = chip.plan_dac_driver_placements(
        [spec.path for spec in dac_specs],
        [coords_by_path[spec.path] for spec in dac_specs],
        rows=rows,
        core_x0=core_x0,
        core_x1=core_x1,
        macro_obstacles=obstacles,
    )
    return macros_by_cell, drv_placements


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
    vdd_v = chip.corner_voltage(base_cfg, default=3.0)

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


def generate_config(
    verilog_path: Path,
    out_path: Path,
    *,
    base_config_path: Path | None = None,
    def_template_path: Path | None = None,
    core_inst: str = "u_megabytebeat",
) -> Path:
    """Merge `ttgf/config.json` with programmatic Tiny Tapeout macro, driver, and VSRC placements."""
    out_path = out_path.resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    base_path = (base_config_path or (TTGF_DIR / "config.json")).resolve()
    def_path = (def_template_path or (REPO_ROOT / "gen/tt_analog_2x2.def")).resolve()
    # Strip JSON comment keys ("//") while keeping all real config values cleanly
    base_cfg = json.loads(
        base_path.read_text(encoding="utf-8"),
        object_pairs_hook=lambda pairs: {k: v for k, v in pairs if k != "//"},
    )
    cfg = chip.rewrite_dir_refs(base_cfg, base_path.parent, out_path.parent)
    macros_by_cell, drv_placements = plan_tinytapeout_placements(
        verilog_path=verilog_path,
        def_template_path=def_path,
        core_inst=core_inst,
    )
    vsrc_by_net = plan_tinytapeout_vsrc_locations(base_cfg=base_cfg, def_template_path=def_path)

    chip.inject_shared_macro_config(
        cfg,
        out_dir=out_path.parent,
        macros_by_cell=macros_by_cell,
        vsrc_by_net=vsrc_by_net,
    )
    cfg["MANUAL_GLOBAL_PLACEMENTS"] = drv_placements

    return chip.write_librelane_config(
        cfg,
        out_path,
        target="tinytapeout",
        macros_by_cell=macros_by_cell,
        drv_placements=drv_placements,
    )
