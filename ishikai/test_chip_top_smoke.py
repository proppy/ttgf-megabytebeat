# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Mock `chip_top` drop-in bundle integration smoke test for ISHI-KAI `megabytebeat_macro`.

Validates a staged `ishikai-megabytebeat-macro` drop-in bundle exactly as an external ISHI-KAI
`chip_top` integrator consumes it:
  1. Liberty `.lib` parse & STA smoke (all 9 corners, strict syntax, `clk`/`ena`/`rst_n` arcs,
     plus live OpenSTA `read_liberty` + `link_design` when `sta` is installed).
  2. Hierarchical SPICE & port-parity smoke (strips empty Magic blackbox stubs, asserts 100%
     positional port-count & order parity against `macros/*/*.spice` and PDK stdcells, and
     parses a dummy `chip_top.spice` cleanly in `ngspice -b` with zero warnings).
  3. LEF + GDS physical merge smoke via KLayout (`960 x 960 um` bbox, zero unresolved child
     cells, `.vh` <-> LEF port parity, exact W/S/E pin placement, 0 North pins, Metal4/Metal5 PG).
  4. Verilog `.vh` / `.nl.v` / `.pnl.v` compile smoke (dummy `chip_top.v` named-port compile
     both with and without `-DUSE_POWER_PINS` via `verilator --lint-only` and `iverilog -Wall`).

Usage:
  # Run synthetic unit + mutation tests only (no PnR bundle required):
  uv run pytest ishikai/test_chip_top_smoke.py -v

  # Run live smoke checks against a staged bundle (e.g. in CI after `stage_bundle`):
  ISHIKAI_BUNDLE_DIR=ishikai/bundle uv run pytest ishikai/test_chip_top_smoke.py -v

  # Or invoke directly as a CLI:
  uv run python -m ishikai.test_chip_top_smoke ishikai/bundle
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

import pytest

ISHIKAI_DIR = Path(__file__).resolve().parent
REPO_ROOT = ISHIKAI_DIR.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from ishikai import stage_bundle  # noqa: E402
from stuff import analog, gf180  # noqa: E402

MACRO_NAME = "megabytebeat_macro"
EXPECTED_WIDTH_UM = 960.0
EXPECTED_HEIGHT_UM = 960.0
EDGE_TOL_UM = 1.0


@dataclass(frozen=True)
class VhPort:
    """Single port declaration parsed from `megabytebeat_macro.vh`."""

    direction: str
    name: str
    msb: int | None = None
    lsb: int | None = None
    power: bool = False

    def bit_names(self) -> list[str]:
        if self.msb is None or self.lsb is None:
            return [self.name]
        lo, hi = min(self.msb, self.lsb), max(self.msb, self.lsb)
        return [f"{self.name}[{i}]" for i in range(lo, hi + 1)]


@dataclass(frozen=True)
class LefPin:
    """Single `PIN` block parsed from `megabytebeat_macro.lef`."""

    name: str
    direction: str
    use: str
    rects: tuple[tuple[str, tuple[float, float, float, float]], ...]


@dataclass(frozen=True)
class LefMacro:
    """Parsed `MACRO` boundary & pin metadata from a LEF file."""

    name: str
    width: float
    height: float
    pins: dict[str, LefPin]


def _find_tool(name: str, extra_candidates: tuple[Path, ...] = ()) -> str | None:
    if found := shutil.which(name):
        return found
    for cand in extra_candidates:
        if cand.is_file() and os.access(cand, os.X_OK):
            return str(cand)
    return None


def _find_verilator() -> str | None:
    return _find_tool(
        "verilator",
        (Path.home() / ".cache/verilator/v5.054/bin/verilator",),
    )


def _find_pdk_sc_files() -> tuple[Path | None, tuple[Path, ...]]:
    """Return `(sc_spice_path, (primitives_v, sc_verilog_v))` if GF180MCU PDK is available."""
    roots: list[Path] = []
    if env_root := os.environ.get("PDK_ROOT"):
        roots.append(Path(env_root))
    roots.append(Path.home() / ".ciel")
    for root in roots:
        sc_dir = root / "gf180mcuD" / "libs.ref" / gf180.SC_LIB
        spice = sc_dir / "spice" / f"{gf180.SC_LIB}.spice"
        prim_v = sc_dir / "verilog" / "primitives.v"
        sc_v = sc_dir / "verilog" / f"{gf180.SC_LIB}.v"
        if spice.is_file() or (prim_v.is_file() and sc_v.is_file()):
            return (
                spice if spice.is_file() else None,
                (prim_v, sc_v) if (prim_v.is_file() and sc_v.is_file()) else (),
            )
    return None, ()


# ---------------------------------------------------------------------------
# Parsers & temporary mock `chip_top.v` emitter
# ---------------------------------------------------------------------------


def parse_vh_ports(vh_text: str, module_name: str = MACRO_NAME) -> list[VhPort]:
    """Parse signal and `USE_POWER_PINS` ports from a LibreLane `.vh` header."""
    no_comments = re.sub(r"//[^\n]*", "", re.sub(r"/\*.*?\*/", "", vh_text, flags=re.S))
    m_mod = re.search(
        rf"\bmodule\s+{re.escape(module_name)}\s*\((.*?)\)\s*;",
        no_comments,
        flags=re.S,
    )
    if not m_mod:
        raise RuntimeError(f"Missing 'module {module_name} (...);' declaration in .vh")
    port_re = re.compile(
        r"^(input|output|inout)(?:\s+wire)?(?:\s*\[\s*(\d+)\s*:\s*(\d+)\s*\])?\s+"
        r"([A-Za-z_][A-Za-z0-9_]*)\s*,?$"
    )
    ports: list[VhPort] = []
    in_pg_ifdef = False
    for raw in m_mod.group(1).splitlines():
        s = raw.strip()
        if not s:
            continue
        if re.match(r"^`ifdef\s+USE_POWER_PINS\b", s):
            in_pg_ifdef = True
            continue
        if re.match(r"^`endif\b", s):
            in_pg_ifdef = False
            continue
        if s.startswith("`"):
            continue
        m = port_re.match(s)
        if not m:
            raise RuntimeError(f"Unparseable .vh port declaration: {s!r}")
        msb = int(m.group(2)) if m.group(2) is not None else None
        lsb = int(m.group(3)) if m.group(3) is not None else None
        ports.append(
            VhPort(
                direction=m.group(1),
                name=m.group(4),
                msb=msb,
                lsb=lsb,
                power=in_pg_ifdef,
            )
        )
    return ports


def parse_lef_macro(lef_text: str, macro_name: str = MACRO_NAME) -> LefMacro:
    """Parse `SIZE` and every `PIN` (direction, use, layer rects) for `macro_name` from LEF."""
    width: float | None = None
    height: float | None = None
    pins: dict[str, LefPin] = {}

    in_macro = False
    cur_pin: str | None = None
    cur_dir = ""
    cur_use = "SIGNAL"
    cur_layer = ""
    cur_rects: list[tuple[str, tuple[float, float, float, float]]] = []
    in_obs = False

    for raw in lef_text.splitlines():
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        if not in_macro:
            if s == f"MACRO {macro_name}":
                in_macro = True
            continue
        if s == f"END {macro_name}":
            break
        if s == "OBS":
            in_obs = True
            continue
        if in_obs:
            if s == "END":
                in_obs = False
            continue
        if m := re.match(r"^SIZE\s+([0-9.]+)\s+BY\s+([0-9.]+)\s*;$", s):
            width, height = float(m.group(1)), float(m.group(2))
            continue
        if m := re.match(r"^PIN\s+(\S+)$", s):
            cur_pin = m.group(1)
            cur_dir = ""
            cur_use = "SIGNAL"
            cur_layer = ""
            cur_rects = []
            continue
        if cur_pin is not None:
            if s == f"END {cur_pin}":
                pins[cur_pin] = LefPin(
                    name=cur_pin,
                    direction=cur_dir,
                    use=cur_use,
                    rects=tuple(cur_rects),
                )
                cur_pin = None
            elif m := re.match(r"^DIRECTION\s+(\S+)\s*;$", s):
                cur_dir = m.group(1).upper()
            elif m := re.match(r"^USE\s+(\S+)\s*;$", s):
                cur_use = m.group(1).upper()
            elif m := re.match(r"^LAYER\s+(\S+)\s*;$", s):
                cur_layer = m.group(1)
            elif m := re.match(
                r"^RECT\s+([-0-9.]+)\s+([-0-9.]+)\s+([-0-9.]+)\s+([-0-9.]+)\s*;$", s
            ):
                cur_rects.append(
                    (
                        cur_layer,
                        (
                            float(m.group(1)),
                            float(m.group(2)),
                            float(m.group(3)),
                            float(m.group(4)),
                        ),
                    )
                )

    if not in_macro or width is None or height is None:
        raise RuntimeError(f"LEF is missing MACRO {macro_name} / SIZE statement")
    return LefMacro(name=macro_name, width=width, height=height, pins=pins)


def _parse_pin_order_cfg(cfg_text: str) -> dict[str, list[str]]:
    """Parse `#S`/`#W`/`#E`/`#N` edge assignments from `pin_order.cfg`."""
    edges: dict[str, list[str]] = {"N": [], "S": [], "E": [], "W": []}
    cur_edge: str | None = None
    for raw in cfg_text.splitlines():
        s = raw.strip()
        if not s:
            continue
        if s.startswith("#"):
            tag = s[1:].strip().upper()
            if tag in edges:
                cur_edge = tag
            continue
        if cur_edge is not None:
            edges[cur_edge].append(s.replace(r"\[", "[").replace(r"\]", "]"))
    return edges


def _classify_pin_edge(
    rects: tuple[tuple[str, tuple[float, float, float, float]], ...],
    width: float,
    height: float,
) -> str:
    """Return `'W'`, `'E'`, `'S'`, `'N'`, or `'INTERIOR'` for a signal LEF pin."""
    if not rects:
        return "MISSING"
    _, (x0, y0, x1, y1) = rects[0]
    on_w = x0 <= EDGE_TOL_UM
    on_e = x1 >= width - EDGE_TOL_UM
    on_s = y0 <= EDGE_TOL_UM
    on_n = y1 >= height - EDGE_TOL_UM
    if on_n and not (on_w or on_e):
        return "N"
    if on_s and not (on_w or on_e):
        return "S"
    if on_w:
        return "W"
    if on_e:
        return "E"
    if on_n:
        return "N"
    if on_s:
        return "S"
    return "INTERIOR"


def _emit_mock_chip_top_v(ports: list[VhPort], module_name: str = MACRO_NAME) -> str:
    """Emit a minimal temporary `chip_top.v` instantiating `megabytebeat_macro` by named ports."""
    sig_ports = [p for p in ports if not p.power]
    pg_ports = [p for p in ports if p.power]

    def _decl(p: VhPort) -> str:
        rng = f"[{p.msb}:{p.lsb}] " if p.msb is not None and p.lsb is not None else ""
        return f"    {p.direction:<6s} wire {rng}{p.name}"

    decls = ",\n".join(_decl(p) for p in sig_ports)
    pg_decls = "\n".join(
        f"    {'supply0' if p.name.upper() == 'VSS' else 'supply1'} {p.name};" for p in pg_ports
    )
    pg_conns = "\n".join(f"        .{p.name} ({p.name})," for p in pg_ports)
    sig_conns = ",\n".join(f"        .{p.name} ({p.name})" for p in sig_ports)

    lines = [
        "`default_nettype none",
        "module chip_top (",
        decls,
        ");",
    ]
    if pg_ports:
        lines += ["`ifdef USE_POWER_PINS", pg_decls, "`endif"]
    lines.append(f"    {module_name} u_{module_name} (")
    if pg_ports:
        lines += ["`ifdef USE_POWER_PINS", pg_conns, "`endif"]
    lines += [
        sig_conns,
        "    );",
        "endmodule",
        "`default_nettype wire",
        "",
    ]
    return "\n".join(lines)


def _strip_empty_blackbox_subckts(spice_text: str) -> tuple[str, dict[str, list[str]]]:
    """Strip empty Magic `* Black-box entry subcircuit` stubs and return `(cleaned, stripped_map)`."""
    logical = stage_bundle._unwrap_spice_lines(spice_text)
    stripped: dict[str, list[str]] = {}
    out: list[str] = []
    i = 0
    while i < len(logical):
        s = logical[i].strip()
        m = re.match(r"^\.subckt\s+(\S+)\s+(.*)$", s, re.I)
        if m:
            # Look ahead skipping blank/comment lines for an immediately following `.ends`.
            j = i + 1
            while j < len(logical) and (
                not logical[j].strip() or logical[j].strip().startswith("*")
            ):
                j += 1
            if j < len(logical) and re.match(r"^\.ends\b", logical[j].strip(), re.I):
                stripped[m.group(1)] = m.group(2).split()
                i = j + 1
                continue
        out.append(logical[i])
        i += 1
    return "\n".join(out) + "\n", stripped


# ---------------------------------------------------------------------------
# 4 Core Mock `chip_top` Drop-In Bundle Smoke Checks
# ---------------------------------------------------------------------------


def check_liberty_smoke(bundle_dir: Path, work_dir: Path) -> dict:
    """Validate all 9 Liberty `.lib` files and run OpenSTA `read_liberty` + `link_design` if present."""
    work_dir.mkdir(parents=True, exist_ok=True)
    lib_root = bundle_dir / "final" / "lib"
    checked_corners: list[str] = []
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        lib_path = lib_root / corner / f"{MACRO_NAME}__{corner}.lib"
        if not lib_path.is_file() or lib_path.stat().st_size == 0:
            raise RuntimeError(f"Missing or empty Liberty file: {lib_path}")
        stage_bundle.validate_liberty_text(
            lib_path.read_text(encoding="utf-8"),
            label=str(lib_path.relative_to(bundle_dir)),
        )
        checked_corners.append(corner)

    sta_ran = False
    if sta_bin := _find_tool("sta"):
        vh_path = bundle_dir / "final" / "vh" / f"{MACRO_NAME}.vh"
        ports = parse_vh_ports(vh_path.read_text(encoding="utf-8"))
        chip_top_v = work_dir / "chip_top_sta.v"
        chip_top_v.write_text(_emit_mock_chip_top_v(ports), encoding="utf-8")
        nom_lib = lib_root / "nom_tt_025C_5v00" / f"{MACRO_NAME}__nom_tt_025C_5v00.lib"
        tcl_path = work_dir / "sta_smoke.tcl"
        tcl_path.write_text(
            "\n".join(
                [
                    f"read_liberty {nom_lib}",
                    f"read_verilog {chip_top_v}",
                    "link_design chip_top",
                    "create_clock -name clk -period 125.0 [get_ports clk]",
                    "report_checks -path_delay max",
                    "exit",
                    "",
                ]
            ),
            encoding="utf-8",
        )
        res = subprocess.run(
            [sta_bin, "-no_init", "-exit", str(tcl_path)],
            capture_output=True,
            text=True,
        )
        if res.returncode != 0 or "Error:" in (res.stdout + res.stderr):
            raise RuntimeError(
                f"OpenSTA chip_top smoke failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}"
            )
        sta_ran = True

    return {"corners": len(checked_corners), "opensta_ran": sta_ran}


def check_hierarchical_spice_smoke(bundle_dir: Path, work_dir: Path) -> dict:
    """Verify SPICE port parity + clean hierarchical `ngspice -b` link with zero warnings."""
    work_dir.mkdir(parents=True, exist_ok=True)
    stage_bundle.validate_spice_port_parity(bundle_dir)

    top_spice_path = bundle_dir / "final" / "spice" / f"{MACRO_NAME}.spice"
    top_text = top_spice_path.read_text(encoding="utf-8")
    cleaned_top, stripped_stubs = _strip_empty_blackbox_subckts(top_text)

    # Cross-check stripped PDK stdcell stub pin order against real PDK stdcell SPICE when available.
    sc_spice_path, _ = _find_pdk_sc_files()
    pdk_stdcells_checked = 0
    if sc_spice_path is not None:
        pdk_headers = stage_bundle.parse_spice_subckt_headers(
            sc_spice_path.read_text(encoding="utf-8")
        )
        pg_only = {"VDD", "VSS", "VNW", "VPW"}
        for cell_name, bb_pins in stripped_stubs.items():
            if cell_name in pdk_headers:
                pdk_pins = pdk_headers[cell_name]
                if set(bb_pins) <= pg_only:
                    # Physical-only cells (`endcap`, `filltie`) may expose only `VDD VSS` in LEF
                    # abstracts while PDK SPICE lists `VDD VNW VPW VSS`; still assert PG order.
                    ok = [p for p in pdk_pins if p in bb_pins] == bb_pins
                else:
                    ok = bb_pins == pdk_pins
                if not ok:
                    raise RuntimeError(
                        f"Stdcell SPICE port mismatch for {cell_name}: "
                        f"final/spice={bb_pins} vs PDK={pdk_pins}"
                    )
                pdk_stdcells_checked += 1

    ngspice = _find_tool("ngspice")
    if ngspice is None:
        raise RuntimeError("ngspice is required for hierarchical SPICE smoke test")

    analog_cells = {cell for _, cell in stage_bundle.PASSIVE_ANALOG_MACRO_SPICE}
    include_paths: list[Path] = []

    # Lightweight passive resistor subckt model so ngspice parses staged CDL/LVS poly resistors cleanly.
    res_stub = work_dir / "ppolyf_stub.spice"
    res_stub.write_text(
        f"* Lightweight structural resistor stub for chip_top SPICE link check\n"
        f".subckt {gf180.RES_MODEL} a b bulk r_width=6e-6 r_length=20e-6\n"
        f"R0 a b 10k\n"
        f"C0 a bulk 1f\n"
        f".ends {gf180.RES_MODEL}\n",
        encoding="utf-8",
    )
    include_paths.append(res_stub)

    # Translate and include each real staged `macros/*/*.spice` file.
    for rel_path, cell_name in stage_bundle.PASSIVE_ANALOG_MACRO_SPICE:
        src_path = bundle_dir / "macros" / rel_path
        ng_text = analog.spice_to_ngspice(src_path)
        dst = work_dir / f"{cell_name}.ng.spice"
        dst.write_text(ng_text, encoding="utf-8")
        include_paths.append(dst)

    # Emit lightweight non-empty resistive stubs for stripped stdcells (excluding analog macros!).
    stdcell_lines = ["* Lightweight stdcell stubs matching verified PDK port order"]
    for cell_name, pins in sorted(stripped_stubs.items()):
        if cell_name in analog_cells:
            continue
        stdcell_lines.append(f".subckt {cell_name} {' '.join(pins)}")
        if len(pins) >= 2:
            stdcell_lines.append(f"R_STUB {pins[0]} {pins[-1]} 1Meg")
        stdcell_lines.append(f".ends {cell_name}")
    stdcell_stub = work_dir / "stdcells_stub.spice"
    stdcell_stub.write_text("\n".join(stdcell_lines) + "\n", encoding="utf-8")
    include_paths.append(stdcell_stub)

    cleaned_macro_path = work_dir / f"{MACRO_NAME}.clean.spice"
    cleaned_macro_path.write_text(cleaned_top, encoding="utf-8")
    include_paths.append(cleaned_macro_path)

    top_headers = stage_bundle.parse_spice_subckt_headers(cleaned_top)
    top_pins = top_headers[MACRO_NAME]

    deck_lines = [
        "* Mock chip_top hierarchical SPICE link smoke test",
        ".GLOBAL VSS",
        *(f".include {p}" for p in include_paths),
        f"XMACRO {' '.join(f'pin_{i}' for i in range(len(top_pins)))} {MACRO_NAME}",
        *(f"R_TIE_{i} pin_{i} 0 1Meg" for i in range(len(top_pins))),
        "V_VSS VSS 0 0.0",
        ".control",
        "listing e",
        "quit",
        ".endc",
        ".end",
        "",
    ]
    deck_path = work_dir / "chip_top_spice_smoke.cir"
    deck_path.write_text("\n".join(deck_lines), encoding="utf-8")

    res = subprocess.run([ngspice, "-b", str(deck_path)], capture_output=True, text=True)
    combined = res.stdout + "\n" + res.stderr
    bad_lines = [
        line
        for line in combined.splitlines()
        if any(
            tok in line.lower()
            for tok in (
                "redefinition of .subckt",
                "unknown subckt",
                "error",
                "mismatch",
                "warning:",
            )
        )
    ]
    if res.returncode != 0 or bad_lines:
        raise RuntimeError(
            f"ngspice hierarchical chip_top SPICE smoke failed (rc={res.returncode}):\n"
            + "\n".join(bad_lines[:20])
        )

    return {
        "top_pins": len(top_pins),
        "stripped_stubs": len(stripped_stubs),
        "pdk_stdcells_checked": pdk_stdcells_checked,
    }


def check_lef_and_gds_physical_merge_smoke(
    bundle_dir: Path,
    work_dir: Path,
    *,
    expected_size_um: tuple[float, float] = (EXPECTED_WIDTH_UM, EXPECTED_HEIGHT_UM),
) -> dict:
    """Load GDS into dummy KLayout `chip_top`, verify bbox/cells, and audit LEF pin edges & PG."""
    import klayout.db as kdb

    work_dir.mkdir(parents=True, exist_ok=True)
    gds_path = bundle_dir / "final" / "gds" / f"{MACRO_NAME}.gds"
    lef_path = bundle_dir / "final" / "lef" / f"{MACRO_NAME}.lef"
    vh_path = bundle_dir / "final" / "vh" / f"{MACRO_NAME}.vh"

    # 1. KLayout GDS merge into dummy `chip_top`.
    macro_ly = kdb.Layout()
    macro_ly.read(str(gds_path))
    src_top = macro_ly.cell(MACRO_NAME)
    if src_top is None:
        raise RuntimeError(f"{gds_path}: missing top cell '{MACRO_NAME}'")

    empty_cells = [c.name for c in macro_ly.each_cell() if c.is_empty()]
    if empty_cells:
        raise RuntimeError(f"{gds_path}: unresolved/empty child cells: {empty_cells}")

    chip_ly = kdb.Layout()
    chip_ly.dbu = macro_ly.dbu
    chip_top = chip_ly.create_cell("chip_top")
    dst_macro = chip_ly.create_cell(MACRO_NAME)
    dst_macro.copy_tree(src_top)
    chip_top.insert(kdb.DCellInstArray(dst_macro.cell_index(), kdb.DTrans(0.0, 0.0)))
    merged_gds = work_dir / "mock_chip_top.gds"
    chip_ly.write(str(merged_gds))

    bbox = chip_top.dbbox()
    exp_w, exp_h = expected_size_um
    if abs(bbox.width() - exp_w) > 0.05 or abs(bbox.height() - exp_h) > 0.05:
        raise RuntimeError(
            f"{gds_path}: bbox {bbox.width():.3f} x {bbox.height():.3f} um != "
            f"{exp_w:.3f} x {exp_h:.3f} um"
        )

    # 2. LEF <-> `.vh` port parity, edge placement, 0 North pins, and Metal4/Metal5 PG pins.
    lef = parse_lef_macro(lef_path.read_text(encoding="utf-8"))
    if abs(lef.width - exp_w) > 0.05 or abs(lef.height - exp_h) > 0.05:
        raise RuntimeError(
            f"{lef_path}: LEF SIZE {lef.width:.3f} x {lef.height:.3f} != {exp_w:.3f} x {exp_h:.3f}"
        )

    vh_ports = parse_vh_ports(vh_path.read_text(encoding="utf-8"))
    vh_sig_bits = {bit for p in vh_ports if not p.power for bit in p.bit_names()}
    vh_pg_names = {p.name for p in vh_ports if p.power}

    lef_sig_pins = {
        name: pin for name, pin in lef.pins.items() if pin.use not in ("POWER", "GROUND")
    }
    missing_in_lef = sorted(vh_sig_bits - set(lef_sig_pins))
    extra_in_lef = sorted(set(lef_sig_pins) - vh_sig_bits)
    if missing_in_lef or extra_in_lef:
        raise RuntimeError(
            f"LEF <-> .vh signal pin mismatch: missing_in_lef={missing_in_lef}, "
            f"extra_in_lef={extra_in_lef}"
        )

    north_pins: list[str] = []
    interior_pins: list[str] = []
    edge_map: dict[str, str] = {}
    for name, pin in lef_sig_pins.items():
        edge = _classify_pin_edge(pin.rects, lef.width, lef.height)
        edge_map[name] = edge
        if edge == "N":
            north_pins.append(name)
        elif edge not in ("W", "S", "E"):
            interior_pins.append(f"{name}({edge})")
    if north_pins:
        raise RuntimeError(f"LEF contains forbidden North signal pins: {sorted(north_pins)}")
    if interior_pins:
        raise RuntimeError(f"LEF signal pins not on W/S/E boundary: {sorted(interior_pins)}")

    pin_cfg_path = bundle_dir / "pin_order.cfg"
    if pin_cfg_path.is_file():
        cfg_edges = _parse_pin_order_cfg(pin_cfg_path.read_text(encoding="utf-8"))
        if cfg_edges["N"]:
            raise RuntimeError(f"pin_order.cfg declares North pins: {cfg_edges['N']}")
        for edge in ("S", "W", "E"):
            for pin_name in cfg_edges[edge]:
                if edge_map.get(pin_name) != edge:
                    raise RuntimeError(
                        f"LEF pin {pin_name!r} placed on {edge_map.get(pin_name)!r}, "
                        f"expected edge {edge!r} per pin_order.cfg"
                    )

    for pg_name, exp_use in (("VDD_BB", "POWER"), ("VSS", "GROUND")):
        if pg_name not in vh_pg_names:
            raise RuntimeError(f".vh is missing power port {pg_name!r}")
        if pg_name not in lef.pins:
            raise RuntimeError(f"LEF is missing power PIN {pg_name!r}")
        pg_pin = lef.pins[pg_name]
        if pg_pin.use != exp_use:
            raise RuntimeError(f"LEF PIN {pg_name} has USE {pg_pin.use!r} (expected {exp_use!r})")
        layers = {lyr for lyr, _ in pg_pin.rects}
        if not {"Metal4", "Metal5"}.issubset(layers):
            raise RuntimeError(
                f"LEF PIN {pg_name} must expose both Metal4 and Metal5 shapes (got {sorted(layers)})"
            )

    return {
        "gds_cells": chip_ly.cells(),
        "bbox_um": (round(bbox.width(), 3), round(bbox.height(), 3)),
        "signal_pins": len(lef_sig_pins),
        "north_pins": len(north_pins),
    }


def check_verilog_compile_smoke(bundle_dir: Path, work_dir: Path) -> dict:
    """Compile dummy `chip_top.v` against `.vh`, `.nl.v`, and `.pnl.v` with Verilator & Icarus."""
    work_dir.mkdir(parents=True, exist_ok=True)
    vh_path = bundle_dir / "final" / "vh" / f"{MACRO_NAME}.vh"
    nl_path = bundle_dir / "final" / "nl" / f"{MACRO_NAME}.nl.v"
    pnl_path = bundle_dir / "final" / "pnl" / f"{MACRO_NAME}.pnl.v"

    ports = parse_vh_ports(vh_path.read_text(encoding="utf-8"))
    port_names = {p.name for p in ports}
    for req in ("VDD_BB", "VSS", "clk", "rst_n", "ena", "ua", "vdd_bb_hi_s", "vss_lo_s"):
        if req not in port_names:
            raise RuntimeError(f"{vh_path}: missing required port {req!r}")

    chip_top_v = work_dir / "chip_top_compile.v"
    chip_top_v.write_text(_emit_mock_chip_top_v(ports), encoding="utf-8")

    verilator = _find_verilator()
    iverilog = _find_tool("iverilog")
    if verilator is None and iverilog is None:
        raise RuntimeError("Neither verilator nor iverilog is available for Verilog compile smoke")

    # 1. Compile `.vh` both without and with `-DUSE_POWER_PINS`.
    for mode, defines in (("no_pg", []), ("pg", ["-DUSE_POWER_PINS"])):
        if verilator is not None:
            res = subprocess.run(
                [
                    verilator,
                    "--lint-only",
                    "-Wno-UNUSEDSIGNAL",
                    "-Wno-UNDRIVEN",
                    "--top-module",
                    "chip_top",
                    *defines,
                    str(vh_path),
                    str(chip_top_v),
                ],
                capture_output=True,
                text=True,
            )
            if res.returncode != 0:
                raise RuntimeError(
                    f"verilator --lint-only failed on .vh ({mode}):\n{res.stdout}\n{res.stderr}"
                )
        if iverilog is not None:
            res = subprocess.run(
                [
                    iverilog,
                    "-Wall",
                    "-g2012",
                    "-s",
                    "chip_top",
                    "-o",
                    str(work_dir / f"vh_{mode}.vvp"),
                    *defines,
                    str(vh_path),
                    str(chip_top_v),
                ],
                capture_output=True,
                text=True,
            )
            if res.returncode != 0:
                raise RuntimeError(
                    f"iverilog -Wall failed on .vh ({mode}):\n{res.stdout}\n{res.stderr}"
                )

    # 2. Compile `.nl.v` (no PG) and `.pnl.v` (`-DUSE_POWER_PINS`) when models are available.
    _, pdk_v_files = _find_pdk_sc_files()
    src_dir = bundle_dir / "src"
    macro_v_files = [
        str(src_dir / name)
        for name in (
            "r2r_ladder_4bit_sum.v",
            "r2r_ladder_8bit_sum.v",
            "r2r_ladder_8bit.v",
        )
        if (src_dir / name).is_file()
    ]
    nl_compiled = False
    pnl_compiled = False

    def _compile_netlist(label: str, netlist_path: Path, defines: list[str]) -> bool:
        text = netlist_path.read_text(encoding="utf-8")
        uses_pdk = gf180.SC_LIB in text
        extra_files: list[str] = list(macro_v_files)
        if uses_pdk:
            if not pdk_v_files:
                return False
            extra_files = [*(str(p) for p in pdk_v_files), *extra_files]

        if iverilog is not None:
            res = subprocess.run(
                [
                    iverilog,
                    "-Wall",
                    "-g2012",
                    "-s",
                    "chip_top",
                    "-o",
                    str(work_dir / f"{label}.vvp"),
                    *defines,
                    *extra_files,
                    str(netlist_path),
                    str(chip_top_v),
                ],
                capture_output=True,
                text=True,
            )
            if res.returncode != 0:
                raise RuntimeError(f"iverilog -Wall failed on {label}:\n{res.stdout}\n{res.stderr}")
            return True
        if verilator is not None and not uses_pdk:
            res = subprocess.run(
                [
                    verilator,
                    "--lint-only",
                    "-Wno-UNUSEDSIGNAL",
                    "-Wno-UNDRIVEN",
                    "--top-module",
                    "chip_top",
                    *defines,
                    *extra_files,
                    str(netlist_path),
                    str(chip_top_v),
                ],
                capture_output=True,
                text=True,
            )
            if res.returncode != 0:
                raise RuntimeError(
                    f"verilator --lint-only failed on {label}:\n{res.stdout}\n{res.stderr}"
                )
            return True
        return False

    if nl_path.is_file():
        nl_compiled = _compile_netlist("nl", nl_path, ["-DFUNCTIONAL"])
    if pnl_path.is_file():
        pnl_compiled = _compile_netlist("pnl", pnl_path, ["-DFUNCTIONAL", "-DUSE_POWER_PINS"])

    return {
        "verilator": verilator is not None,
        "iverilog": iverilog is not None,
        "nl_compiled": nl_compiled,
        "pnl_compiled": pnl_compiled,
    }


def run_all_smoke_checks(bundle_dir: Path) -> dict:
    """Run `validate_bundle()` plus all 4 mock `chip_top` drop-in integration smoke checks."""
    metrics = stage_bundle.validate_bundle(bundle_dir)
    with tempfile.TemporaryDirectory(prefix="ishikai_chip_top_smoke_") as tmp:
        work = Path(tmp)
        return {
            "metrics_ok": bool(metrics),
            "liberty": check_liberty_smoke(bundle_dir, work),
            "spice": check_hierarchical_spice_smoke(bundle_dir, work),
            "physical": check_lef_and_gds_physical_merge_smoke(bundle_dir, work),
            "verilog": check_verilog_compile_smoke(bundle_dir, work),
        }


# ---------------------------------------------------------------------------
# Live Drop-In Bundle Pytest Suite (enabled when `ISHIKAI_BUNDLE_DIR` is set)
# ---------------------------------------------------------------------------


def _resolve_live_bundle_dir() -> Path:
    raw = os.environ.get("ISHIKAI_BUNDLE_DIR", "").strip()
    if not raw:
        pytest.skip("ISHIKAI_BUNDLE_DIR not set (live drop-in bundle smoke skipped)")
    path = Path(raw)
    if not path.is_dir():
        pytest.fail(f"ISHIKAI_BUNDLE_DIR does not exist: {path}")
    return path


def test_live_bundle_liberty_parse_and_sta_smoke(tmp_path: Path) -> None:
    """Verify all 9 staged `.lib` files parse cleanly (and link in OpenSTA if installed)."""
    bundle_dir = _resolve_live_bundle_dir()
    res = check_liberty_smoke(bundle_dir, tmp_path)
    assert res["corners"] == 9


def test_live_bundle_hierarchical_spice_and_port_parity_smoke(tmp_path: Path) -> None:
    """Verify staged `final/spice` + `macros/*/*.spice` link in `ngspice -b` with 0 warnings."""
    bundle_dir = _resolve_live_bundle_dir()
    res = check_hierarchical_spice_smoke(bundle_dir, tmp_path)
    assert res["top_pins"] >= 30


def test_live_bundle_lef_and_gds_physical_merge_smoke(tmp_path: Path) -> None:
    """Verify GDS merges cleanly into dummy `chip_top` (960x960 um) and LEF has 0 North pins."""
    bundle_dir = _resolve_live_bundle_dir()
    res = check_lef_and_gds_physical_merge_smoke(bundle_dir, tmp_path)
    assert res["bbox_um"] == (EXPECTED_WIDTH_UM, EXPECTED_HEIGHT_UM)
    assert res["north_pins"] == 0


def test_live_bundle_verilog_vh_nl_pnl_compile_smoke(tmp_path: Path) -> None:
    """Verify dummy `chip_top.v` compiles cleanly against `.vh`, `.nl.v`, and `.pnl.v`."""
    bundle_dir = _resolve_live_bundle_dir()
    res = check_verilog_compile_smoke(bundle_dir, tmp_path)
    assert res["verilator"] or res["iverilog"]


# ---------------------------------------------------------------------------
# Fast Synthetic-Fixture Unit & Negative Mutation Tests (Always Run)
# ---------------------------------------------------------------------------


def _synthetic_lib_text(*, area_semicolon: bool = True, broken_brace: bool = False) -> str:
    semi = ";" if area_semicolon else " "
    tail = "" if broken_brace else "}\n"
    return (
        "library (megabytebeat_macro) {\n"
        "  delay_model : table_lookup;\n"
        '  time_unit : "1ns";\n'
        '  voltage_unit : "1V";\n'
        '  cell ("megabytebeat_macro") {\n'
        f"    area : 783336.938{semi}\n"
        "    is_macro_cell : true;\n"
        '    pin("clk") {\n'
        "      direction : input;\n"
        "      clock : true;\n"
        "      capacitance : 0.045;\n"
        "      timing() {\n"
        "        timing_type : min_clock_tree_path;\n"
        "      }\n"
        "    }\n"
        '    pin("ena") {\n'
        "      direction : input;\n"
        "      capacitance : 0.006;\n"
        "      timing() {\n"
        '        related_pin : "clk";\n'
        "        timing_type : setup_rising;\n"
        "      }\n"
        "    }\n"
        '    pin("rst_n") {\n'
        "      direction : input;\n"
        "      capacitance : 0.006;\n"
        "      timing() {\n"
        '        related_pin : "clk";\n'
        "        timing_type : setup_rising;\n"
        "      }\n"
        "    }\n"
        "  }\n"
        f"{tail}"
    )


def _synthetic_vh_text(*, drop_ena: bool = False, syntax_error: bool = False) -> str:
    ena_line = "" if drop_ena else "  input ena,\n"
    semi = "" if syntax_error else ";"
    return (
        "// Synthetic LibreLane .vh\n"
        "module megabytebeat_macro(\n"
        "`ifdef USE_POWER_PINS\n"
        "  inout VDD_BB,\n"
        "  inout VSS,\n"
        "`endif\n"
        "  input clk,\n"
        "  input rst_n,\n"
        f"{ena_line}"
        "  input step_in,\n"
        "  input step_mode,\n"
        "  input t_reset,\n"
        "  input[1:0] side,\n"
        "  input[1:0] adc_mode,\n"
        "  inout[15:0] ua,\n"
        "  output vdd_bb_hi_s,\n"
        "  output vss_lo_s\n"
        f"){semi}\n"
        "endmodule\n"
    )


def _synthetic_lef_text(*, add_north_pin: bool = False, omit_m5_pg: bool = False) -> str:
    south_pins = [
        "clk",
        "rst_n",
        "ena",
        "vdd_bb_hi_s",
        "vss_lo_s",
        "step_in",
        "step_mode",
        "t_reset",
    ]
    west_pins = [
        "ua[0]",
        "ua[1]",
        "ua[2]",
        "ua[3]",
        "ua[12]",
        "ua[13]",
        "ua[14]",
        "ua[15]",
        "adc_mode[0]",
        "adc_mode[1]",
    ]
    east_pins = [
        "ua[4]",
        "ua[5]",
        "ua[6]",
        "ua[7]",
        "ua[8]",
        "ua[9]",
        "ua[10]",
        "ua[11]",
        "side[0]",
        "side[1]",
    ]
    lines = [
        "VERSION 5.7 ;",
        "MACRO megabytebeat_macro",
        "  CLASS BLOCK ;",
        "  SIZE 960.000 BY 960.000 ;",
    ]
    for pg, use in (("VDD_BB", "POWER"), ("VSS", "GROUND")):
        lines += [
            f"  PIN {pg}",
            "    DIRECTION INOUT ;",
            f"    USE {use} ;",
            "    PORT",
            "      LAYER Metal4 ;",
            "        RECT 18.000 19.000 26.000 941.000 ;",
        ]
        if not omit_m5_pg:
            lines += [
                "      LAYER Metal5 ;",
                "        RECT 18.000 46.000 942.000 50.000 ;",
            ]
        lines += ["    END", f"  END {pg}"]

    for idx, name in enumerate(south_pins):
        x = 50.0 + idx * 95.0
        y0, y1 = (959.440, 960.000) if (add_north_pin and name == "t_reset") else (0.000, 0.560)
        lines += [
            f"  PIN {name}",
            f"    DIRECTION {'OUTPUT' if name.endswith('_s') else 'INPUT'} ;",
            "    USE SIGNAL ;",
            "    PORT",
            "      LAYER Metal2 ;",
            f"        RECT {x:.3f} {y0:.3f} {x + 0.560:.3f} {y1:.3f} ;",
            "    END",
            f"  END {name}",
        ]
    for idx, name in enumerate(west_pins):
        y = 50.0 + idx * 95.0
        lines += [
            f"  PIN {name}",
            f"    DIRECTION {'INOUT' if name.startswith('ua') else 'INPUT'} ;",
            "    USE SIGNAL ;",
            "    PORT",
            "      LAYER Metal3 ;",
            f"        RECT 0.000 {y:.3f} 0.560 {y + 0.560:.3f} ;",
            "    END",
            f"  END {name}",
        ]
    for idx, name in enumerate(east_pins):
        y = 50.0 + idx * 95.0
        lines += [
            f"  PIN {name}",
            f"    DIRECTION {'INOUT' if name.startswith('ua') else 'INPUT'} ;",
            "    USE SIGNAL ;",
            "    PORT",
            "      LAYER Metal3 ;",
            f"        RECT 959.440 {y:.3f} 960.000 {y + 0.560:.3f} ;",
            "    END",
            f"  END {name}",
        ]
    lines += ["END megabytebeat_macro", "END LIBRARY", ""]
    return "\n".join(lines)


def _build_synthetic_bundle(
    root: Path,
    *,
    bbox_um: tuple[float, float] = (960.0, 960.0),
    area_semicolon: bool = True,
    add_north_pin: bool = False,
    scramble_dac_spice: bool = False,
    extra_vss_port: bool = False,
) -> Path:
    """Create a complete synthetic drop-in bundle exercising every view & validator."""
    import klayout.db as kdb

    bdir = root / "bundle"
    final_dir = bdir / "final"
    for sub in ("def", "gds", "lef", "nl", "pnl", "sdc", "spice", "vh"):
        (final_dir / sub).mkdir(parents=True, exist_ok=True)
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        cdir = final_dir / "lib" / corner
        cdir.mkdir(parents=True, exist_ok=True)
        (cdir / f"{MACRO_NAME}__{corner}.lib").write_text(
            _synthetic_lib_text(area_semicolon=area_semicolon), encoding="utf-8"
        )
    (bdir / "src").mkdir(parents=True, exist_ok=True)
    for rel in stage_bundle.REQUIRED_MACRO_FILES:
        p = bdir / "macros" / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("* synthetic macro view\n", encoding="utf-8")

    # Write realistic passive R-2R `.spice` files in layout-boundary `.GLOBAL VSS` form.
    dac_pins = (
        ["term", *(f"in[{b}]" for b in range(8)), "out"]
        if scramble_dac_spice
        else ["term", *(f"in[{b}]" for b in range(7, -1, -1)), "out"]
    )
    if extra_vss_port:
        dac_pins = ["VSS", *dac_pins]
    (bdir / "macros/dac/r2r_ladder_8bit.spice").write_text(
        ".GLOBAL VSS\n"
        f".SUBCKT r2r_ladder_8bit {' '.join(dac_pins)}\n"
        f"RR_0 term out VSS {gf180.RES_MODEL} W=6.0e-6 L=20.0e-6\n"
        ".ENDS r2r_ladder_8bit\n",
        encoding="utf-8",
    )
    adc4_pins = ["term", "in[3]", "in[2]", "in[1]", "in[0]", "out", "sum_in"]
    (bdir / "macros/adc/r2r_ladder_4bit_sum.spice").write_text(
        ".GLOBAL VSS\n"
        f".SUBCKT r2r_ladder_4bit_sum {' '.join(adc4_pins)}\n"
        f"RR_0 term out VSS {gf180.RES_MODEL} W=6.0e-6 L=6.0e-6\n"
        f"RR_1 sum_in out VSS {gf180.RES_MODEL} W=6.0e-6 L=6.0e-6\n"
        ".ENDS r2r_ladder_4bit_sum\n",
        encoding="utf-8",
    )
    adc8_pins = ["term", *(f"in[{b}]" for b in range(7, -1, -1)), "out", "sum_in"]
    (bdir / "macros/adc/r2r_ladder_8bit_sum.spice").write_text(
        ".GLOBAL VSS\n"
        f".SUBCKT r2r_ladder_8bit_sum {' '.join(adc8_pins)}\n"
        f"RR_0 term out VSS {gf180.RES_MODEL} W=6.0e-6 L=20.0e-6\n"
        f"RR_1 sum_in out VSS {gf180.RES_MODEL} W=6.0e-6 L=20.0e-6\n"
        ".ENDS r2r_ladder_8bit_sum\n",
        encoding="utf-8",
    )

    # Matching top-level `final/spice/megabytebeat_macro.spice` with Magic blackbox stubs.
    bb_dac = "term in[7] in[6] in[5] in[4] in[3] in[2] in[1] in[0] out"
    bb_adc4 = " ".join(adc4_pins)
    bb_adc8 = " ".join(adc8_pins)
    top_pins = [
        "VDD_BB",
        "VSS",
        "clk",
        "rst_n",
        "ena",
        "step_in",
        "step_mode",
        "t_reset",
        "side[0]",
        "side[1]",
        "adc_mode[0]",
        "adc_mode[1]",
        *(f"ua[{i}]" for i in range(16)),
        "vdd_bb_hi_s",
        "vss_lo_s",
    ]
    (final_dir / "spice" / f"{MACRO_NAME}.spice").write_text(
        "* Synthetic Magic extracted SPICE\n"
        ".subckt dummy_inv I ZN VDD VNW VPW VSS\n"
        ".ends\n"
        f".subckt r2r_ladder_8bit {bb_dac}\n"
        ".ends\n"
        f".subckt r2r_ladder_4bit_sum {bb_adc4}\n"
        ".ends\n"
        f".subckt r2r_ladder_8bit_sum {bb_adc8}\n"
        ".ends\n"
        f".subckt {MACRO_NAME} {' '.join(top_pins)}\n"
        "XINV clk n_inv VDD_BB VDD_BB VSS VSS dummy_inv\n"
        "Xdac0.u_r2r dac0.u_term/Z dac0.u_r2r/in[7] dac0.u_r2r/in[6] dac0.u_r2r/in[5] "
        "dac0.u_r2r/in[4] dac0.u_r2r/in[3] dac0.u_r2r/in[2] dac0.u_r2r/in[1] dac0.u_r2r/in[0] "
        "ua[4] r2r_ladder_8bit\n"
        "Xadc4_0.u_r2r adc4_0.u_term/Z adc4_0.u_r2r/in[3] adc4_0.u_r2r/in[2] "
        "adc4_0.u_r2r/in[1] adc4_0.u_r2r/in[0] vsum4 ua[0] r2r_ladder_4bit_sum\n"
        "Xadc8_0.u_r2r adc8_0.u_term/Z adc8_0.u_r2r/in[7] adc8_0.u_r2r/in[6] "
        "adc8_0.u_r2r/in[5] adc8_0.u_r2r/in[4] adc8_0.u_r2r/in[3] adc8_0.u_r2r/in[2] "
        "adc8_0.u_r2r/in[1] adc8_0.u_r2r/in[0] vsum8 ua[12] r2r_ladder_8bit_sum\n"
        ".ends\n",
        encoding="utf-8",
    )

    # Valid KLayout GDS with `megabytebeat_macro` cell and exact requested bbox.
    ly = kdb.Layout()
    ly.dbu = 0.001
    top = ly.create_cell(MACRO_NAME)
    child = ly.create_cell("r2r_ladder_8bit")
    lyr = ly.layer(1, 0)
    child.shapes(lyr).insert(kdb.DBox(0.0, 0.0, 10.0, 10.0))
    top.shapes(lyr).insert(kdb.DBox(0.0, 0.0, bbox_um[0], bbox_um[1]))
    top.insert(kdb.DCellInstArray(child.cell_index(), kdb.DTrans(100.0, 100.0)))
    ly.write(str(final_dir / "gds" / f"{MACRO_NAME}.gds"))

    # Valid LEF, `.vh`, `.nl.v`, `.pnl.v`, `.def`, `.sdc`, `pin_order.cfg`, `config.yaml`, `pdn_cfg.tcl`, `metrics.json`.
    (final_dir / "lef" / f"{MACRO_NAME}.lef").write_text(
        _synthetic_lef_text(add_north_pin=add_north_pin), encoding="utf-8"
    )
    vh_text = _synthetic_vh_text()
    (final_dir / "vh" / f"{MACRO_NAME}.vh").write_text(vh_text, encoding="utf-8")
    (final_dir / "nl" / f"{MACRO_NAME}.nl.v").write_text(vh_text, encoding="utf-8")
    (final_dir / "pnl" / f"{MACRO_NAME}.pnl.v").write_text(vh_text, encoding="utf-8")
    (final_dir / "def" / f"{MACRO_NAME}.def").write_text("VERSION 5.8 ;\nEND DESIGN\n")
    (final_dir / "sdc" / f"{MACRO_NAME}.sdc").write_text(
        "create_clock -period 125 [get_ports clk]\n"
    )
    shutil.copy2(ISHIKAI_DIR / "pin_order.cfg", bdir / "pin_order.cfg")
    (bdir / "pdn_cfg.tcl").write_text('setPlacementStatus "FIRM"\n', encoding="utf-8")
    (bdir / "config.yaml").write_text(
        "DESIGN_NAME: megabytebeat_macro\ninstances:\n  u_r2r: {}\n", encoding="utf-8"
    )
    metrics = {
        "flow__errors__count": 0,
        "route__drc_errors": 0,
        "design__xor_difference__count": 0,
        "magic__drc_error__count": 0,
        "klayout__drc_error__count": 0,
        "design__lvs_error__count": 0,
        "design__disconnected_pin__count": 0,
        "route__antenna_violation__count": 0,
        "timing__setup__wns": 0.0,
        "timing__hold__wns": 0.0,
        "timing__setup__wns__corner:max_ss_125C_4v50": 0.0,
        "timing__hold__wns__corner:min_ff_n40C_5v50": 0.0,
        "design__max_slew_violation__count": 0,
        "design__max_cap_violation__count": 0,
    }
    (final_dir / "metrics.json").write_text(json.dumps(metrics), encoding="utf-8")
    return bdir


def test_synthetic_bundle_all_smoke_checks_pass(tmp_path: Path) -> None:
    """Positive test: complete valid synthetic bundle passes `validate_bundle` and all 4 smoke checks."""
    bdir = _build_synthetic_bundle(tmp_path)
    res = run_all_smoke_checks(bdir)
    assert res["metrics_ok"] is True
    assert res["liberty"]["corners"] == 9
    assert res["physical"]["bbox_um"] == (960.0, 960.0)
    assert res["physical"]["north_pins"] == 0
    assert res["verilog"]["verilator"] or res["verilog"]["iverilog"]


def test_smoke_catches_liberty_missing_semicolon_and_unbalanced_braces(tmp_path: Path) -> None:
    """Negative + repair test: catches OpenSTA missing `;` on `area` and unbalanced braces."""
    raw_bad = _synthetic_lib_text(area_semicolon=False)
    with pytest.raises(RuntimeError, match="missing trailing ';'"):
        stage_bundle.validate_liberty_text(raw_bad, label="bad.lib")

    # Normalization fixes the missing semicolon cleanly.
    repaired = stage_bundle.normalize_liberty_text(raw_bad)
    assert "area : 783336.938;" in repaired
    stage_bundle.validate_liberty_text(repaired, label="repaired.lib")

    with pytest.raises(RuntimeError, match="unbalanced braces"):
        stage_bundle.validate_liberty_text(
            _synthetic_lib_text(broken_brace=True), label="unbalanced.lib"
        )

    bdir = _build_synthetic_bundle(tmp_path, area_semicolon=False)
    with pytest.raises(RuntimeError, match="missing trailing ';'"):
        check_liberty_smoke(bdir, tmp_path / "work")


def test_smoke_catches_scrambled_spice_ports_and_vss_mismatch(tmp_path: Path) -> None:
    """Negative + normalization test: catches scrambled `in[0..7]` order and extra `VSS` port."""
    raw_lvs = (
        "* LVS netlist\n"
        ".SUBCKT r2r_ladder_8bit VSS term in[7] in[6] in[5] in[4] in[3] in[2] in[1] in[0] out\n"
        f"RR_0 term out VSS {gf180.RES_MODEL} W=6.0e-6 L=20.0e-6\n"
        ".ENDS r2r_ladder_8bit\n"
    )
    norm = stage_bundle.normalize_passive_macro_spice_for_bundle(raw_lvs, "r2r_ladder_8bit")
    assert ".GLOBAL VSS" in norm
    assert stage_bundle.parse_spice_subckt_headers(norm)["r2r_ladder_8bit"] == [
        "term",
        *(f"in[{b}]" for b in range(7, -1, -1)),
        "out",
    ]

    b_scrambled = _build_synthetic_bundle(tmp_path / "s", scramble_dac_spice=True)
    with pytest.raises(RuntimeError, match="SPICE port mismatch"):
        check_hierarchical_spice_smoke(b_scrambled, tmp_path / "work_s")

    b_vss = _build_synthetic_bundle(tmp_path / "v", extra_vss_port=True)
    with pytest.raises(RuntimeError, match="SPICE port mismatch"):
        check_hierarchical_spice_smoke(b_vss, tmp_path / "work_v")


def test_smoke_catches_lef_north_pin_and_gds_bbox_mismatch(tmp_path: Path) -> None:
    """Negative tests: catches forbidden North pin in LEF, wrong GDS bbox, and missing Metal5 PG."""
    b_north = _build_synthetic_bundle(tmp_path / "n", add_north_pin=True)
    with pytest.raises(RuntimeError, match="North"):
        check_lef_and_gds_physical_merge_smoke(b_north, tmp_path / "wn")

    b_bbox = _build_synthetic_bundle(tmp_path / "b", bbox_um=(500.0, 500.0))
    with pytest.raises(RuntimeError, match="bbox"):
        check_lef_and_gds_physical_merge_smoke(b_bbox, tmp_path / "wb")

    b_pg = _build_synthetic_bundle(tmp_path / "p")
    (b_pg / "final/lef/megabytebeat_macro.lef").write_text(
        _synthetic_lef_text(omit_m5_pg=True), encoding="utf-8"
    )
    with pytest.raises(RuntimeError, match="Metal5"):
        check_lef_and_gds_physical_merge_smoke(b_pg, tmp_path / "wp")


def test_smoke_catches_broken_vh_compile_and_missing_port(tmp_path: Path) -> None:
    """Negative tests: catches missing `ena` port and broken `.vh` Verilog syntax."""
    b_drop = _build_synthetic_bundle(tmp_path / "drop")
    (b_drop / "final/vh/megabytebeat_macro.vh").write_text(
        _synthetic_vh_text(drop_ena=True), encoding="utf-8"
    )
    with pytest.raises(RuntimeError, match="ena"):
        check_verilog_compile_smoke(b_drop, tmp_path / "w_drop")

    b_syn = _build_synthetic_bundle(tmp_path / "syn")
    (b_syn / "final/vh/megabytebeat_macro.vh").write_text(
        _synthetic_vh_text(syntax_error=True), encoding="utf-8"
    )
    with pytest.raises(RuntimeError):
        check_verilog_compile_smoke(b_syn, tmp_path / "w_syn")


def test_validate_bundle_rejects_zero_byte_nan_and_bool_metrics(tmp_path: Path) -> None:
    """Hardening tests: catches 0-byte views, `NaN` WNS, negative corner WNS, and `False` DRC."""
    # 0-byte GDS
    b0 = _build_synthetic_bundle(tmp_path / "b0")
    (b0 / "final/gds/megabytebeat_macro.gds").write_bytes(b"")
    with pytest.raises(RuntimeError, match="0-byte"):
        stage_bundle.validate_bundle(b0)

    # `False` masquerading as 0 in JSON metrics
    b_bool = _build_synthetic_bundle(tmp_path / "b_bool")
    m = json.loads((b_bool / "final/metrics.json").read_text(encoding="utf-8"))
    m["magic__drc_error__count"] = False
    (b_bool / "final/metrics.json").write_text(json.dumps(m), encoding="utf-8")
    with pytest.raises(RuntimeError, match="magic__drc_error__count"):
        stage_bundle.validate_bundle(b_bool)

    # `NaN` WNS
    b_nan = _build_synthetic_bundle(tmp_path / "b_nan")
    m = json.loads((b_nan / "final/metrics.json").read_text(encoding="utf-8"))
    m["timing__setup__wns"] = float("nan")
    (b_nan / "final/metrics.json").write_text(json.dumps(m), encoding="utf-8")
    with pytest.raises(RuntimeError, match="timing__setup__wns"):
        stage_bundle.validate_bundle(b_nan)

    # Negative per-corner WNS
    b_neg = _build_synthetic_bundle(tmp_path / "b_neg")
    m = json.loads((b_neg / "final/metrics.json").read_text(encoding="utf-8"))
    m["timing__hold__wns__corner:min_ff_n40C_5v50"] = -0.05
    (b_neg / "final/metrics.json").write_text(json.dumps(m), encoding="utf-8")
    with pytest.raises(RuntimeError, match="timing__hold__wns__corner:min_ff_n40C_5v50"):
        stage_bundle.validate_bundle(b_neg)


def test_export_lef_aligns_pin_order_to_canonical_spice() -> None:
    """Verify `export_lef(..., pins=pins)` matches staged `macros/*/*.spice` pin order 1:1 (F-01)."""
    import adc
    import dac

    for builder, cell_name in (
        (dac.build_dac, dac.CELL_NAME),
        (lambda: adc.build_adc(bits=4), adc.CELL_NAME),
        (lambda: adc.build_adc(bits=8), adc.CELL_NAME_8B),
    ):
        s, cell, pins = builder()
        lef_text = analog.export_lef(cell, pins=pins)
        lef_pins = re.findall(r"^\s*PIN\s+(\S+)$", lef_text, flags=re.M)
        raw_spice = analog.export_spice(s.netlist(), cell_name, pins=pins)
        staged_spice = stage_bundle.normalize_passive_macro_spice_for_bundle(raw_spice, cell_name)
        spice_pins = stage_bundle.parse_spice_subckt_headers(staged_spice)[cell_name]
        assert lef_pins == spice_pins, (
            f"{cell_name}: LEF PIN order {lef_pins} != staged SPICE order {spice_pins}"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle_dir", type=Path, help="Path to staged ishikai/bundle directory")
    args = parser.parse_args()
    summary = run_all_smoke_checks(args.bundle_dir)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
