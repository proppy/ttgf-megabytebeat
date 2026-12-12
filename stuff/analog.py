# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Reusable analog layout, LEF/Liberty/SPICE export, KLayout DRC/LVS, ngspice, and rendering helpers."""

from __future__ import annotations

from collections import defaultdict, deque
from collections.abc import Iterable, Sequence
import ctypes
import ctypes.util
from dataclasses import dataclass
import math
import os
from pathlib import Path
import random
import re
import shutil
import statistics
import subprocess
import sys
import tempfile

try:
    import kfactory as kf
    from kfactory import kdb
    from kfactory.netlist import NetlistPort
    from kfactory.schematic import PortRef
    from networkx.utils import UnionFind
except ImportError:  # pragma: no cover - layout/netlist export only needed for GDS generation
    kf = kdb = NetlistPort = PortRef = UnionFind = None  # type: ignore[assignment]

from stuff import gf180

Rect = tuple[float, float, float, float]


@dataclass(frozen=True)
class DrcResult:
    """Structured outcome of a KLayout DRC run."""

    clean: bool
    gds_path: Path
    log: str


@dataclass(frozen=True)
class LvsResult:
    """Structured outcome of a KLayout LVS run and extracted pin-set verification."""

    matched: bool
    topcell: str
    ext_pins: tuple[str, ...]
    expected_pins: tuple[str, ...]
    log: str
    cir_path: Path | None = None

    @property
    def pins_match(self) -> bool:
        return set(self.ext_pins) == set(self.expected_pins)

    @property
    def ok(self) -> bool:
        return self.matched and self.pins_match


@dataclass(frozen=True)
class PexResult:
    """Structured outcome of a Magic polygon parasitic RC extraction."""

    spice_path: Path
    cell_name: str
    n_res: int
    n_cap: int
    n_float_bleed: int
    lvs_spice_path: Path | None = None
    n_par_res: int = 0

    @property
    def ok(self) -> bool:
        return self.n_res > 0 and self.n_cap > 0

    @property
    def has_extresist(self) -> bool:
        return self.n_par_res > 0


@dataclass(frozen=True)
class NetgenLvsResult:
    """Structured outcome of a Netgen dual-extractor LVS cross-check (Magic vs KLayout)."""

    matched_uniquely: bool
    cell_name: str
    report_path: Path
    report: str
    log: str
    magic_bulk_nodes: tuple[str, ...] = ()
    klayout_bulk_nodes: tuple[str, ...] = ()
    magic_nfet_bulks: tuple[str, ...] = ()
    klayout_nfet_bulks: tuple[str, ...] = ()
    magic_pfet_bulks: tuple[str, ...] = ()
    klayout_pfet_bulks: tuple[str, ...] = ()

    @property
    def bulk_ok(self) -> bool:
        res_ok = (
            bool(self.magic_bulk_nodes)
            and bool(self.klayout_bulk_nodes)
            and set(self.magic_bulk_nodes) == {"VSS"}
            and set(self.klayout_bulk_nodes) == {"VSS"}
        )
        nfet_present = bool(self.magic_nfet_bulks or self.klayout_nfet_bulks)
        nfet_ok = not nfet_present or (
            len(self.magic_nfet_bulks) == len(self.klayout_nfet_bulks)
            and set(self.magic_nfet_bulks) == {"VSS"}
            and set(self.klayout_nfet_bulks) == {"VSS"}
        )
        pfet_present = bool(self.magic_pfet_bulks or self.klayout_pfet_bulks)
        pfet_ok = not pfet_present or (
            len(self.magic_pfet_bulks) == len(self.klayout_pfet_bulks)
            and set(self.magic_pfet_bulks) == {"VDD"}
            and set(self.klayout_pfet_bulks) == {"VDD"}
        )
        return res_ok and nfet_ok and pfet_ok

    @property
    def ok(self) -> bool:
        return self.matched_uniquely and self.bulk_ok


@dataclass(frozen=True)
class LinearityResult:
    """Measured monotonicity, LSB step, worst-case |DNL|, worst-case |INL|, and signed min DNL."""

    lsb: float
    monotonic: bool
    max_dnl: float
    max_inl: float
    min_dnl: float = 0.0


MAX_DUAL_EXTRACTOR_DELTA_INL_LSB = 0.10


@dataclass(frozen=True)
class DualExtractorInlDelta:
    """Per-code INL discrepancy between Magic RC PEX and KLayout-extracted transfer curves."""

    n_points: int
    pex_max_inl: float
    ref_max_inl: float
    max_delta_inl: float
    worst_code: int
    limit_lsb: float = MAX_DUAL_EXTRACTOR_DELTA_INL_LSB

    @property
    def max_inl_diff(self) -> float:
        return abs(self.pex_max_inl - self.ref_max_inl)

    @property
    def ok(self) -> bool:
        return math.isfinite(self.max_delta_inl) and self.max_delta_inl < self.limit_lsb


def snap_grid(val: float, grid: float = gf180.GRID) -> float:
    """Snap a micron coordinate to the manufacturing `grid`."""
    return round(round(val / grid) * grid, 3)


def box(c: kf.DKCell, x0: float, y0: float, x1: float, y1: float, layer: int) -> None:
    """Insert a rounded micron rectangle into `c` on `layer`."""
    c.shapes(layer).insert(kdb.DBox(round(x0, 3), round(y0, 3), round(x1, 3), round(y1, 3)))


def add_label(c: kf.DKCell, text: str, x: float, y: float, layer: int) -> None:
    """Insert a text label into `c` on `layer` at `(x, y)`."""
    c.shapes(layer).insert(kdb.DText(text, kdb.DTrans(round(x, 3), round(y, 3))))


def add_m2_pin(
    c: kf.DKCell,
    port: kf.DPort,
    direction: str,
    analog: bool = False,
    tech=gf180,
    *,
    draw_via1: bool = True,
    antenna_gate_area: float | None = None,
    antenna_diff_area: float | None = None,
    cap_pf: float | None = None,
    max_cap_pf: float | None = None,
    max_tran_ns: float | None = None,
    timing_arcs: list[dict] | None = None,
) -> None:
    """Drop a 0.56 x 0.80 um Metal2 pin pad (and optional Via1) on `port` with LEF/LIB/LVS metadata."""
    cx, cy = round(port.dx, 3), round(port.dy, 3)
    if draw_via1:
        box(c, cx - 0.13, cy - 0.13, cx + 0.13, cy + 0.13, tech.LAYER.via1)
        box(c, cx - 0.20, cy - 0.20, cx + 0.20, cy + 0.20, tech.LAYER.metal1)
    rect = (round(cx - 0.28, 3), round(cy - 0.40, 3), round(cx + 0.28, 3), round(cy + 0.40, 3))
    box(c, *rect, tech.LAYER.metal2)
    port.info["rect"] = rect
    port.info["direction"] = direction
    port.info["analog"] = analog
    port.info["layer"] = "Metal2"
    if antenna_gate_area is not None:
        port.info["antenna_gate_area"] = float(antenna_gate_area)
    if antenna_diff_area is not None:
        port.info["antenna_diff_area"] = float(antenna_diff_area)
    if cap_pf is not None:
        port.info["cap_pf"] = float(cap_pf)
    if max_cap_pf is not None:
        port.info["max_cap_pf"] = float(max_cap_pf)
    if max_tran_ns is not None:
        port.info["max_tran_ns"] = float(max_tran_ns)
    if timing_arcs is not None:
        port.info["timing_arcs"] = list(timing_arcs)
    add_label(c, port.name, cx, cy, tech.LAYER.metal2_label)
    if draw_via1:
        # GF180MCU KLayout LVS binds metal2_label to disconnected metal2_ncap; also label M1 under Via1.
        add_label(c, port.name, cx, cy, tech.LAYER.metal1_label)


def _format_antenna_area(val: float) -> str:
    return "0" if val == 0.0 else f"{val:.6f}"


def export_lef(c: kf.DKCell, tech=gf180, *, pin_order: Sequence[str] | None = None) -> str:
    """Return OpenROAD CLASS BLOCK LEF abstract with signal/PG pins and M1-M3 obstructions."""
    layer = tech.LAYER
    cell_name = c.name
    total_w = float(c.info["width"])
    total_h = float(c.info["height"])
    dbu = c.kcl.layout.dbu
    kcell = c.kdb_cell

    def _layer_reg(lyr: int) -> kdb.Region:
        return kdb.Region(kcell.begin_shapes_rec(lyr)).merged()

    pin_m2 = kdb.Region()
    pin_m3 = kdb.Region()
    for p in c.ports:
        pin_lyr = p.info.get("layer", "Metal2")
        reg_box = kdb.DBox(*p.info["rect"]).to_itype(dbu)
        if pin_lyr == "Metal2":
            pin_m2.insert(reg_box)
        elif pin_lyr == "Metal3":
            pin_m3.insert(reg_box)
    pg_pins: list[dict] = list(c.info.get("pg_pins") or [])
    for pg in pg_pins:
        pg_lyr = pg.get("layer", "Metal3")
        for r in pg["rects"]:
            reg_box = kdb.DBox(*r).to_itype(dbu)
            if pg_lyr == "Metal2":
                pin_m2.insert(reg_box)
            elif pg_lyr == "Metal3":
                pin_m3.insert(reg_box)

    obs_m2 = _layer_reg(layer.metal2) - pin_m2
    obs_m3 = (_layer_reg(layer.metal3) - pin_m3) if hasattr(layer, "metal3") else kdb.Region()

    lines = [
        "VERSION 5.7 ;",
        '  DIVIDERCHAR "/" ;',
        '  BUSBITCHARS "[]" ;',
        f"MACRO {cell_name}",
        "  CLASS BLOCK ;",
        f"  FOREIGN {cell_name} 0.000 0.000 ;",
        "  ORIGIN 0.000 0.000 ;",
        f"  SIZE {total_w:.3f} BY {total_h:.3f} ;",
        "  SYMMETRY X Y ;",
    ]

    def _format_signal_pin(p: kf.DPort) -> list[str]:
        x0, y0, x1, y1 = p.info["rect"]
        direction = str(p.info["direction"]).upper()
        out = [
            f"  PIN {p.name}",
            f"    DIRECTION {direction} ;",
            "    USE SIGNAL ;",
        ]
        # Declare explicit antenna gate/diff areas (0 for STI poly resistors, foundry LEF areas
        # for active stdcell gates/drains) to clear Odb.CheckMacroAntennaProperties.
        if direction in ("INPUT", "INOUT"):
            gate_area = float(p.info.get("antenna_gate_area", 0.0))
            out.append(f"    ANTENNAGATEAREA {_format_antenna_area(gate_area)} ;")
        if direction in ("OUTPUT", "INOUT"):
            diff_area = float(p.info.get("antenna_diff_area", 0.0))
            out.append(f"    ANTENNADIFFAREA {_format_antenna_area(diff_area)} ;")
        out += [
            "    PORT",
            f"      LAYER {p.info.get('layer', 'Metal2')} ;",
            f"        RECT {x0:.3f} {y0:.3f} {x1:.3f} {y1:.3f} ;",
            "    END",
            f"  END {p.name}",
        ]
        return out

    def _format_pg_pin(pg: dict) -> list[str]:
        pg_name = pg["name"]
        pg_use = str(pg["use"]).upper()
        pg_lyr = pg.get("layer", "Metal3")
        pg_shape = pg.get("shape")
        if pg_shape is not None:
            pg_shape = str(pg_shape).upper()
            if pg_shape not in {"ABUTMENT", "RING", "FEEDTHRU"}:
                raise ValueError(f"Unsupported LEF 5.8 PIN SHAPE {pg_shape!r} on {pg_name}")
        return [
            f"  PIN {pg_name}",
            "    DIRECTION INOUT ;",
            f"    USE {pg_use} ;",
            *([f"    SHAPE {pg_shape} ;"] if pg_shape is not None else []),
            "    PORT",
            f"      LAYER {pg_lyr} ;",
            *[
                f"        RECT {x0:.3f} {y0:.3f} {x1:.3f} {y1:.3f} ;"
                for x0, y0, x1, y1 in pg["rects"]
            ],
            "    END",
            f"  END {pg_name}",
        ]

    # Emit PIN blocks in canonical SPICE subcircuit pin order when provided (so Magic ext2spice
    # blackbox subcircuit calls match macros/*/*.spice 1:1 without positional port scrambling).
    resolved_order = (
        list(pin_order) if pin_order is not None else list(c.info.get("lef_pin_order") or [])
    )
    if resolved_order:
        sig_by_name = {p.name: p for p in c.ports}
        pg_by_name = {pg["name"]: pg for pg in pg_pins}
        emitted: set[str] = set()
        for name in resolved_order:
            if name in pg_by_name and name not in emitted:
                lines += _format_pg_pin(pg_by_name[name])
                emitted.add(name)
            elif name in sig_by_name and name not in emitted:
                lines += _format_signal_pin(sig_by_name[name])
                emitted.add(name)
        for p in c.ports:
            if p.name not in emitted:
                lines += _format_signal_pin(p)
                emitted.add(p.name)
        for pg in pg_pins:
            if pg["name"] not in emitted:
                lines += _format_pg_pin(pg)
                emitted.add(pg["name"])
    else:
        for p in c.ports:
            lines += _format_signal_pin(p)
        for pg in pg_pins:
            lines += _format_pg_pin(pg)
    lines.append("  OBS")
    obs_layers: list[tuple[str, kdb.Region]] = [
        ("Metal1", _layer_reg(layer.metal1)),
        ("Via1", _layer_reg(layer.via1)),
        ("Metal2", obs_m2),
    ]
    if hasattr(layer, "via2"):
        obs_layers.append(("Via2", _layer_reg(layer.via2)))
    if hasattr(layer, "metal3"):
        obs_layers.append(("Metal3", obs_m3))
    for lyr_label, reg in obs_layers:
        if not reg.is_empty():
            lines.append(f"      LAYER {lyr_label} ;")
            for poly in reg.each():
                for trap in poly.decompose_trapezoids(kdb.Polygon.TD_htrapezoids):
                    b = trap.bbox().to_dtype(dbu)
                    lines.append(
                        f"        RECT {b.left:.3f} {b.bottom:.3f} {b.right:.3f} {b.top:.3f} ;"
                    )
    lines += ["  END", f"END {cell_name}", "END LIBRARY", ""]
    return "\n".join(lines)


def export_lib(c: kf.DKCell) -> str:
    """Return an OpenSTA/Yosys Liberty view derived automatically from `c.ports`."""
    cell_name = c.name
    area = float(c.info["area"])
    entries: list[tuple[str, str, dict]] = []  # (kind, name, meta)
    buses: dict[str, dict] = {}
    for p in c.ports:
        m = re.fullmatch(r"(.+)\[(\d+)\]", p.name)
        direction = str(p.info["direction"]).lower()
        is_analog = bool(p.info.get("analog", False))
        default_cap = 0.0 if direction == "output" else 0.003
        cap = float(p.info.get("cap_pf", default_cap))
        max_cap = p.info.get("max_cap_pf")
        max_tran = p.info.get("max_tran_ns")
        timing_arcs = list(p.info.get("timing_arcs") or [])
        if m:
            bname, idx = m.group(1), int(m.group(2))
            if bname not in buses:
                buses[bname] = {
                    "indices": [],
                    "direction": direction,
                    "analog": is_analog,
                    "cap": cap,
                    "max_cap": max_cap,
                    "max_tran": max_tran,
                    "timing_arcs": timing_arcs,
                }
                entries.append(("bus", bname, buses[bname]))
            buses[bname]["indices"].append(idx)
        else:
            entries.append(
                (
                    "pin",
                    p.name,
                    {
                        "direction": direction,
                        "analog": is_analog,
                        "cap": cap,
                        "max_cap": max_cap,
                        "max_tran": max_tran,
                        "timing_arcs": timing_arcs,
                    },
                )
            )

    lines = [
        f"library({cell_name}_lib) {{",
        "  delay_model : table_lookup;",
        '  time_unit : "1ns";',
        '  voltage_unit : "1V";',
        '  current_unit : "1mA";',
        "  capacitive_load_unit(1, pf);",
        '  pulling_resistance_unit : "1ohm";',
        '  leakage_power_unit : "1uW";',
        "  input_threshold_pct_fall : 50;",
        "  input_threshold_pct_rise : 50;",
        "  output_threshold_pct_fall : 50;",
        "  output_threshold_pct_rise : 50;",
        "  slew_derate_from_library : 0.5;",
        "  slew_lower_threshold_pct_fall : 30;",
        "  slew_lower_threshold_pct_rise : 30;",
        "  slew_upper_threshold_pct_fall : 70;",
        "  slew_upper_threshold_pct_rise : 70;",
        "  default_fanout_load : 1.0;",
        "",
    ]
    for bname, meta in buses.items():
        hi, lo = max(meta["indices"]), min(meta["indices"])
        lines += [
            f"  type(bus_{bname}) {{",
            "    base_type : array;",
            "    data_type : bit;",
            f"    bit_width : {hi - lo + 1};",
            f"    bit_from : {hi};",
            f"    bit_to : {lo};",
            "    downto : true;",
            "  }",
            "",
        ]
    lines += [
        f"  cell({cell_name}) {{",
        f"    area : {area:.2f};",
        "    dont_touch : true;",
        "    dont_use : true;",
    ]
    for kind, name, meta in entries:
        if kind == "bus":
            lines.append(f"    bus({name}) {{")
            lines.append(f"      bus_type : bus_{name};")
        else:
            lines.append(f"    pin({name}) {{")
        lines.append(f"      direction : {meta['direction']};")
        if meta["analog"]:
            lines.append("      is_analog : true;")
        lines.append(f"      capacitance : {meta['cap']};")
        if meta["max_cap"] is not None:
            lines.append(f"      max_capacitance : {float(meta['max_cap'])};")
        if meta["max_tran"] is not None:
            lines.append(f"      max_transition : {float(meta['max_tran'])};")
        for arc in meta["timing_arcs"]:
            lines += [
                "      timing() {",
                f'        related_pin : "{arc["related_pin"]}";',
                f"        timing_sense : {arc.get('timing_sense', 'non_unate')};",
                f"        timing_type : {arc.get('timing_type', 'combinational')};",
                "        cell_rise(scalar) {",
                f'          values("{float(arc["cell_rise"]):.3f}");',
                "        }",
                "        cell_fall(scalar) {",
                f'          values("{float(arc["cell_fall"]):.3f}");',
                "        }",
                "        rise_transition(scalar) {",
                f'          values("{float(arc["rise_transition"]):.3f}");',
                "        }",
                "        fall_transition(scalar) {",
                f'          values("{float(arc["fall_transition"]):.3f}");',
                "        }",
                "      }",
            ]
        lines.append("    }")
    lines += ["  }", "}", ""]
    return "\n".join(lines)


def export_spice(nl, cell_name: str, pins: list[str], tech=gf180) -> str:
    """Compile a kfactory `DSchematic.netlist()` of primitive resistor fingers into a `.SUBCKT`."""
    uf: UnionFind[str] = UnionFind()

    def _key(ep) -> str:
        if isinstance(ep, NetlistPort):
            return f"PIN:{ep.name}"
        if isinstance(ep, PortRef):
            return f"{ep.instance}:{ep.port}"
        raise TypeError(f"Unsupported net endpoint: {ep!r}")

    for net in nl.nets:
        keys = [_key(ep) for ep in net.root]
        for k in keys[1:]:
            uf.union(keys[0], k)

    root_to_name = {uf[f"PIN:{port.name}"]: port.name for port in nl.ports}
    next_id = 0

    def _net(node: str) -> str:
        nonlocal next_id
        r = uf[node]
        if r not in root_to_name:
            next_id += 1
            root_to_name[r] = f"n_{next_id}"
        return root_to_name[r]

    lines = [
        f"* Component-graph netlist for {cell_name}",
        f".SUBCKT {cell_name} {' '.join(pins)}",
    ]
    for iname, inst in nl.instances.items():
        if inst.component == tech.RES_CELL:
            w = float(inst.settings["w"])
            length = float(inst.settings["length"])
            lines.append(
                f"RR_{iname} {_net(f'{iname}:r0')} {_net(f'{iname}:r1')} VSS "
                f"{tech.RES_MODEL} W={w}e-6 L={length}e-6"
            )
    lines += [f".ENDS {cell_name}", ""]
    return "\n".join(lines)


def export_substrate_global_lvs_spice(
    spice_text: str, cell_name: str, *, bulk_pin: str = "VSS"
) -> str:
    """Emit a chip_top-linkable LVS SPICE view with implicit p-substrate `.GLOBAL <bulk_pin>`.

    Removes `bulk_pin` from the `.SUBCKT <cell_name>` port list so hierarchical/blackbox
    callers matching the physical LEF pin list link 1:1 without port-count mismatch while
    preserving all internal substrate bulk connections to `<bulk_pin>`.
    """
    out_lines: list[str] = [
        f"* Chip-top linkable LVS netlist for {cell_name} (implicit p-substrate {bulk_pin})",
        f".GLOBAL {bulk_pin}",
    ]
    replaced = False
    for line in spice_text.splitlines():
        m = re.match(rf"^(\.SUBCKT\s+{re.escape(cell_name)}\s+)(.+)$", line, flags=re.IGNORECASE)
        if m and not replaced:
            pins = [tok for tok in m.group(2).split() if tok.upper() != bulk_pin.upper()]
            out_lines.append(f".SUBCKT {cell_name} {' '.join(pins)}")
            replaced = True
        else:
            out_lines.append(line)
    if not replaced:
        raise ValueError(f"Could not locate .SUBCKT {cell_name} header in SPICE netlist")
    return "\n".join(out_lines) + "\n"


def emit_macro(
    s: kf.DSchematic | None,
    cell: kf.DKCell,
    pins: list[str],
    out_dir: Path,
    tech=gf180,
    *,
    spice_text: str | None = None,
) -> tuple[Path, Path, Path, Path]:
    """Write GDS, LEF, Liberty, and LVS/ngspice SPICE netlist for a custom analog macro."""
    out_dir.mkdir(parents=True, exist_ok=True)
    gds = out_dir / f"{cell.name}.gds"
    lef = out_dir / f"{cell.name}.lef"
    lib = out_dir / f"{cell.name}.lib"
    spice = out_dir / f"{cell.name}.spice"
    cell.write(gds, set_meta_data=False)
    lef.write_text(export_lef(cell, tech=tech, pin_order=pins))
    lib.write_text(export_lib(cell))
    if spice_text is not None:
        spice.write_text(spice_text)
    else:
        assert s is not None, "emit_macro requires either `s` (DSchematic) or `spice_text`"
        spice.write_text(export_spice(s.netlist(), cell.name, pins=pins, tech=tech))
    return gds, lef, lib, spice


def run_klayout_drc(
    gds_path: Path, run_dir: Path, tech=gf180, extra_args: tuple[str, ...] = ()
) -> DrcResult:
    """Run PDK KLayout DRC script on `gds_path` and return a structured `DrcResult`."""
    res = subprocess.run(
        [
            sys.executable,
            str(tech.DRC_SCRIPT),
            f"--path={gds_path}",
            f"--run_dir={run_dir}",
            *tech.DRC_ARGS,
            *extra_args,
        ],
        capture_output=True,
        text=True,
    )
    log = res.stdout + res.stderr
    return DrcResult(
        clean=res.returncode == 0 and "GDS has no DRC violations" in log,
        gds_path=gds_path,
        log=log,
    )


def run_klayout_lvs(
    gds_path: Path,
    spice_path: Path,
    run_dir: Path,
    topcell: str,
    pins: list[str],
    tech=gf180,
    *,
    pdk_root: Path | None = None,
) -> LvsResult:
    """Run PDK KLayout LVS script and return structured `LvsResult` with extracted pin names.

    If `spice_path` instantiates GF180MCU standard cells (`<SC_LIB>__*`), automatically prepends
    their CDL subcircuit definitions into `run_dir/<topcell>_lvs.cdl` so KLayout LVS flattens and
    verifies every transistor alongside the poly resistors.
    """
    netlist_for_lvs = spice_path
    spice_text = spice_path.read_text(encoding="utf-8")
    sc_refs = sorted(set(re.findall(rf"\b({re.escape(tech.SC_LIB)}__\w+)\b", spice_text)))
    if sc_refs:
        sc_cdl = tech.sc_pdk_files(pdk_root)[2]
        if not sc_cdl.is_file():
            raise FileNotFoundError(f"Missing GF180MCU stdcell CDL for LVS: {sc_cdl}")
        run_dir.mkdir(parents=True, exist_ok=True)
        netlist_for_lvs = run_dir / f"{topcell}_lvs.cdl"
        cdl_defs = tech.extract_sc_subckts(sc_cdl.read_text(encoding="utf-8"), sc_refs)
        netlist_for_lvs.write_text(cdl_defs + "\n" + spice_text, encoding="utf-8")

    res = subprocess.run(
        [
            sys.executable,
            str(tech.LVS_SCRIPT),
            f"--layout={gds_path}",
            f"--netlist={netlist_for_lvs}",
            f"--topcell={topcell}",
            f"--run_dir={run_dir}",
            *tech.LVS_ARGS,
        ],
        capture_output=True,
        text=True,
    )
    log = res.stdout + res.stderr
    matched = res.returncode == 0 and "Congratulations! Netlists match." in log
    ext_pins: tuple[str, ...] = ()
    cir = run_dir / f"{gds_path.stem}.cir"
    if cir.is_file():
        raw = re.sub(r"\n\+\s*", " ", cir.read_text())
        if m := re.search(r"^\.SUBCKT\s+\S+\s+(.*)$", raw, re.M):
            ext_pins = tuple(m.group(1).split())
    return LvsResult(
        matched=matched,
        topcell=topcell,
        ext_pins=ext_pins,
        expected_pins=tuple(pins),
        log=log,
        cir_path=cir if cir.is_file() else None,
    )


_FOLDABLE_FET_RE = re.compile(
    r"^(\s*)([MX])(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+"
    r"(nfet_06v0|pfet_06v0|nfet_05v0|pfet_05v0|nmos_6p0|pmos_6p0)\b(.*)$",
    re.I,
)
_SPICE_KV_RE = re.compile(r"([a-zA-Z_][a-zA-Z0-9_]*)=([^\s]+)")
_FOLDABLE_FET_KEYS = frozenset({"w", "l", "ad", "as", "pd", "ps", "m"})


@dataclass
class _FetGroup:
    """Accumulated parallel MOSFET finger group folded into a single `m=N` device."""

    indent: str
    kind: str
    name: str
    d: str
    g: str
    s: str
    b: str
    model: str
    w_str: str
    l_str: str
    mtot: float = 0.0
    ad_sum: float = 0.0
    as_sum: float = 0.0
    pd_sum: float = 0.0
    ps_sum: float = 0.0
    has_diff: bool = False

    def add(
        self,
        m_val: float,
        ad: float,
        as_: float,
        pd: float,
        ps: float,
        *,
        has_diff: bool,
    ) -> None:
        self.mtot += m_val
        self.ad_sum += ad * m_val
        self.as_sum += as_ * m_val
        self.pd_sum += pd * m_val
        self.ps_sum += ps * m_val
        if has_diff:
            self.has_diff = True

    def format(self) -> str:
        parts = [
            f"{self.indent}{self.kind}{self.name} {self.d} {self.g} {self.s} {self.b} {self.model}"
        ]
        if self.has_diff:
            parts.append(
                f"ad={self.ad_sum / self.mtot:.6g} pd={self.pd_sum / self.mtot:.6g} "
                f"as={self.as_sum / self.mtot:.6g} ps={self.ps_sum / self.mtot:.6g}"
            )
        parts.append(f"w={self.w_str} l={self.l_str}")
        if self.mtot != 1.0:
            parts.append(f"m={self.mtot:g}")
        return " ".join(parts)


_FetGroupKey = tuple[str, str, str, str, str, str, int, int]


def fold_parallel_fets(spice_text: str) -> str:
    """Losslessly fold identical parallel BSIM3v3 MOSFET fingers inside `.subckt` blocks into `m=N`.

    Preserves exact total `m` and exact total drain/source diffusion area and perimeter
    (`ad*m`, `as*m`, `pd*m`, `ps*m`), accounting for canonical drain/source node ordering.
    Devices carrying non-foldable parameters (e.g. `par`, `nf`, `delvto`, `sa`, `sb`) are left
    untouched. Used by `spice_to_ngspice` so Magic PEX flat stdcell extracts (e.g. 20-finger
    `clkbuf_20` drivers) simulate identically at 5-10x lower matrix size.
    """
    lines = _unfold_spice_lines(spice_text)
    out: list[str] = []
    in_subckt = False
    buf: list[str] = []

    def _flush(block: list[str]) -> list[str]:
        groups: dict[_FetGroupKey, _FetGroup] = {}
        order: list[str | _FetGroup] = []
        for line in block:
            m = _FOLDABLE_FET_RE.match(line)
            if not m:
                order.append(line)
                continue
            indent, kind, name, d, g, s, b, model, tail = m.groups()
            kvs = {k.lower(): v for k, v in _SPICE_KV_RE.findall(tail)}
            if not ({"w", "l"} <= set(kvs)) or not (set(kvs) <= _FOLDABLE_FET_KEYS):
                order.append(line)
                continue
            swapped = d.lower() > s.lower()
            d_can, s_can = (s, d) if swapped else (d, s)
            w_m = parse_spice_length_m(kvs["w"])
            l_m = parse_spice_length_m(kvs["l"])
            m_val = float(kvs.get("m", "1"))
            ad = parse_spice_length_m(kvs["ad"]) if "ad" in kvs else 0.0
            as_ = parse_spice_length_m(kvs["as"]) if "as" in kvs else 0.0
            pd = parse_spice_length_m(kvs["pd"]) if "pd" in kvs else 0.0
            ps = parse_spice_length_m(kvs["ps"]) if "ps" in kvs else 0.0
            if swapped:
                ad, as_ = as_, ad
                pd, ps = ps, pd
            key: _FetGroupKey = (
                kind.upper(),
                model.lower(),
                d_can.lower(),
                g.lower(),
                s_can.lower(),
                b.lower(),
                round(w_m * 1e9),
                round(l_m * 1e9),
            )
            grp = groups.get(key)
            if grp is None:
                grp = _FetGroup(
                    indent=indent,
                    kind=kind,
                    name=name,
                    d=d_can,
                    g=g,
                    s=s_can,
                    b=b,
                    model=model,
                    w_str=kvs["w"],
                    l_str=kvs["l"],
                )
                groups[key] = grp
                order.append(grp)
            grp.add(
                m_val,
                ad,
                as_,
                pd,
                ps,
                has_diff=any(k in kvs for k in ("ad", "as", "pd", "ps")),
            )

        return [item if isinstance(item, str) else item.format() for item in order]

    for line in lines:
        if re.match(r"^\s*\.subckt\b", line, re.I):
            in_subckt = True
            out.append(line)
            buf = []
        elif re.match(r"^\s*\.ends\b", line, re.I) and in_subckt:
            out.extend(_flush(buf))
            out.append(line)
            in_subckt = False
            buf = []
        elif in_subckt:
            buf.append(line)
        else:
            out.append(line)
    if buf:
        out.extend(buf)
    suffix = "\n" if spice_text.endswith("\n") else ""
    return "\n".join(out) + suffix


def spice_to_ngspice(spice_path: Path, tech=gf180, *, fold_fets: bool = True) -> str:
    """Translate poly resistors in an LVS-verified `.spice` subckt to ngspice X-calls."""
    res_pat = re.escape(tech.RES_MODEL)
    text = re.sub(
        rf"^RR_(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+({res_pat})\s+W=(\S+)\s+L=(\S+)",
        r"XRR_\1 \2 \3 \4 \5 r_width=\6 r_length=\7",
        spice_path.read_text(),
        flags=re.M,
    )
    return fold_parallel_fets(text) if fold_fets else text


_SPICE_VAL_SCALES: dict[str, float] = {
    "": 1.0,
    "a": 1e-18,
    "af": 1e-18,
    "f": 1e-15,
    "ff": 1e-15,
    "p": 1e-12,
    "pf": 1e-12,
    "n": 1e-9,
    "nf": 1e-9,
    "u": 1e-6,
    "uf": 1e-6,
    "m": 1e-3,
    "mf": 1e-3,
    "k": 1e3,
    "kohm": 1e3,
    "meg": 1e6,
    "g": 1e9,
    "t": 1e12,
    "ohm": 1.0,
}
_PEX_SUBNODE_RE = re.compile(r"\.[tn]\d+$", re.I)


def _parse_spice_value(token: str) -> float | None:
    """Parse a numeric SPICE element value (e.g. `15.6395`, `0.32f`, `-0.48f`, `1T`) or return None."""
    m = re.fullmatch(r"([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)([a-zA-Z]*)", token.strip())
    if not m:
        return None
    scale = _SPICE_VAL_SCALES.get(m.group(2).lower())
    if scale is None:
        return None
    val = float(m.group(1)) * scale
    return val if math.isfinite(val) else None


def _base_pex_net(node: str) -> str:
    """Strip Magic `extresist` `.tN`/`.nN` terminal/internal suffix from a SPICE node name."""
    return _PEX_SUBNODE_RE.sub("", node)


def _solve_thevenin_resistance(
    edges: list[tuple[str, str, float]],
    source_nodes: set[str],
    sink_node: str,
) -> tuple[float, dict[str, float]] | None:
    """Solve exact DC Thevenin resistance between shorted `source_nodes` (V=1) and `sink_node` (V=0).

    Uses pure-Python nodal conductance KCL with partial-pivoting Gaussian elimination (zero external
    dependencies). Returns `(r_eff_ohm, internal_node_voltages)` or `None` if disconnected/singular.
    """
    if sink_node in source_nodes:
        return 0.0, {}

    adj: dict[str, list[str]] = defaultdict(list)
    for u, v, r in edges:
        if u != v and r > 0.0:
            adj[u].append(v)
            adj[v].append(u)

    comp: set[str] = {sink_node}
    q: deque[str] = deque([sink_node])
    while q:
        cur = q.popleft()
        for nxt in adj.get(cur, ()):
            if nxt not in comp:
                comp.add(nxt)
                q.append(nxt)

    if not (comp & source_nodes):
        return None

    internal = sorted(n for n in comp if n != sink_node and n not in source_nodes)
    idx = {n: i for i, n in enumerate(internal)}
    n = len(internal)
    g_mat = [[0.0] * n for _ in range(n)]
    rhs = [0.0] * n
    direct_g = 0.0

    for u, v, r in edges:
        if u not in comp or v not in comp or u == v or r <= 0.0:
            continue
        g = 1.0 / r
        u_s = u in source_nodes
        v_s = v in source_nodes
        u_t = u == sink_node
        v_t = v == sink_node
        if (u_s and v_t) or (v_s and u_t):
            direct_g += g
        elif u_s and v in idx:
            iv = idx[v]
            g_mat[iv][iv] += g
            rhs[iv] += g
        elif v_s and u in idx:
            iu = idx[u]
            g_mat[iu][iu] += g
            rhs[iu] += g
        elif u_t and v in idx:
            iv = idx[v]
            g_mat[iv][iv] += g
        elif v_t and u in idx:
            iu = idx[u]
            g_mat[iu][iu] += g
        elif u in idx and v in idx:
            iu, iv = idx[u], idx[v]
            g_mat[iu][iu] += g
            g_mat[iv][iv] += g
            g_mat[iu][iv] -= g
            g_mat[iv][iu] -= g

    voltages: dict[str, float] = {}
    if n > 0:
        for k in range(n):
            piv = max(range(k, n), key=lambda row: abs(g_mat[row][k]))
            if abs(g_mat[piv][k]) < 1e-30:
                return None
            if piv != k:
                g_mat[k], g_mat[piv] = g_mat[piv], g_mat[k]
                rhs[k], rhs[piv] = rhs[piv], rhs[k]
            piv_val = g_mat[k][k]
            for row in range(k + 1, n):
                factor = g_mat[row][k] / piv_val
                if factor == 0.0:
                    continue
                g_row = g_mat[row]
                g_k = g_mat[k]
                for col in range(k + 1, n):
                    g_row[col] -= factor * g_k[col]
                rhs[row] -= factor * rhs[k]

        sol = [0.0] * n
        for k in range(n - 1, -1, -1):
            acc = rhs[k]
            g_k = g_mat[k]
            for col in range(k + 1, n):
                acc -= g_k[col] * sol[col]
            sol[k] = acc / g_k[k]
        voltages = {node: sol[i] for i, node in enumerate(internal)}

    i_sink = direct_g
    for u, v, r in edges:
        if u not in comp or v not in comp or u == v or r <= 0.0:
            continue
        if u == sink_node and v in voltages:
            i_sink += voltages[v] / r
        elif v == sink_node and u in voltages:
            i_sink += voltages[u] / r
    if i_sink <= 0.0 or not math.isfinite(i_sink):
        return None
    return 1.0 / i_sink, voltages


def _kron_reduce_network(
    edges: list[tuple[str, str, float]],
    port_groups: list[tuple[str, set[str]]],
    *,
    min_conductance_s: float = 1e-9,
) -> list[tuple[str, str, float]] | None:
    """Compute exact multi-port Kron reduction (Schur complement) of a resistor network.

    Short-circuits each group in `port_groups` to a single surviving port node and eliminates all
    other internal nodes via `Y_red = G_pp - G_pi * G_ii^-1 * G_ip`. Because the nodal Laplacian is
    a symmetric M-matrix, every off-diagonal conductance `g_ij = -Y_red[i, j]` is strictly >= 0.
    Uses `numpy.linalg.solve` when available (fast on 700+ node power grids) with a pure-Python
    Gaussian elimination fallback. Returns `[(port_i, port_j, r_ohm), ...]` or `None` if degenerate.
    """
    node_to_port: dict[str, int] = {}
    pnames: list[str] = []
    for idx_p, (pname, nodes) in enumerate(port_groups):
        pnames.append(pname)
        for nd in nodes:
            node_to_port.setdefault(nd, idx_p)

    adj: dict[str, list[str]] = defaultdict(list)
    for u, v, r in edges:
        if u != v and r > 0.0:
            adj[u].append(v)
            adj[v].append(u)

    # Restrict to nodes reachable from at least one port node so G_ii is strictly SPD.
    reachable: set[str] = set()
    q: deque[str] = deque(nd for nd in node_to_port if nd in adj)
    reachable.update(q)
    while q:
        cur = q.popleft()
        for nxt in adj.get(cur, ()):
            if nxt not in reachable:
                reachable.add(nxt)
                q.append(nxt)

    inodes = sorted(nd for nd in reachable if nd not in node_to_port)
    n_p = len(pnames)
    n_i = len(inodes)
    if n_p < 2:
        return None
    iidx = {nd: i for i, nd in enumerate(inodes)}

    try:
        import numpy as np  # type: ignore[import-not-found]
    except ImportError:
        np = None

    if np is not None:
        g_pp = np.zeros((n_p, n_p), dtype=float)
        g_pi = np.zeros((n_p, n_i), dtype=float)
        g_ii = np.zeros((n_i, n_i), dtype=float)
        for u, v, r in edges:
            if u not in reachable or v not in reachable or u == v or r <= 0.0:
                continue
            g = 1.0 / r
            up = node_to_port.get(u)
            vp = node_to_port.get(v)
            if up is not None and vp is not None:
                if up != vp:
                    g_pp[up, up] += g
                    g_pp[vp, vp] += g
                    g_pp[up, vp] -= g
                    g_pp[vp, up] -= g
            elif up is not None:
                iv = iidx[v]
                g_pp[up, up] += g
                g_ii[iv, iv] += g
                g_pi[up, iv] -= g
            elif vp is not None:
                iu = iidx[u]
                g_pp[vp, vp] += g
                g_ii[iu, iu] += g
                g_pi[vp, iu] -= g
            else:
                iu, iv = iidx[u], iidx[v]
                g_ii[iu, iu] += g
                g_ii[iv, iv] += g
                g_ii[iu, iv] -= g
                g_ii[iv, iu] -= g
        if n_i > 0:
            try:
                x_mat = np.linalg.solve(g_ii, g_pi.T)
            except np.linalg.LinAlgError:
                return None
            y_red = g_pp - g_pi @ x_mat
        else:
            y_red = g_pp
        out_edges: list[tuple[str, str, float]] = []
        for i in range(n_p):
            for j in range(i + 1, n_p):
                g_ij = float(-y_red[i, j])
                if g_ij > min_conductance_s and math.isfinite(g_ij):
                    out_edges.append((pnames[i], pnames[j], 1.0 / g_ij))
        return out_edges

    # Pure-Python fallback (small networks when numpy is unavailable).
    g_pp_py = [[0.0] * n_p for _ in range(n_p)]
    g_pi_py = [[0.0] * n_i for _ in range(n_p)]
    g_ii_py = [[0.0] * n_i for _ in range(n_i)]
    for u, v, r in edges:
        if u not in reachable or v not in reachable or u == v or r <= 0.0:
            continue
        g = 1.0 / r
        up = node_to_port.get(u)
        vp = node_to_port.get(v)
        if up is not None and vp is not None:
            if up != vp:
                g_pp_py[up][up] += g
                g_pp_py[vp][vp] += g
                g_pp_py[up][vp] -= g
                g_pp_py[vp][up] -= g
        elif up is not None:
            iv = iidx[v]
            g_pp_py[up][up] += g
            g_ii_py[iv][iv] += g
            g_pi_py[up][iv] -= g
        elif vp is not None:
            iu = iidx[u]
            g_pp_py[vp][vp] += g
            g_ii_py[iu][iu] += g
            g_pi_py[vp][iu] -= g
        else:
            iu, iv = iidx[u], iidx[v]
            g_ii_py[iu][iu] += g
            g_ii_py[iv][iv] += g
            g_ii_py[iu][iv] -= g
            g_ii_py[iv][iu] -= g

    if n_i > 0:
        # Augmented Gaussian elimination solving G_ii * X = G_pi^T for all n_p RHS columns at once.
        rhs_mat = [[g_pi_py[p][row] for p in range(n_p)] for row in range(n_i)]
        for k in range(n_i):
            piv = max(range(k, n_i), key=lambda row: abs(g_ii_py[row][k]))
            if abs(g_ii_py[piv][k]) < 1e-30:
                return None
            if piv != k:
                g_ii_py[k], g_ii_py[piv] = g_ii_py[piv], g_ii_py[k]
                rhs_mat[k], rhs_mat[piv] = rhs_mat[piv], rhs_mat[k]
            piv_val = g_ii_py[k][k]
            for row in range(k + 1, n_i):
                factor = g_ii_py[row][k] / piv_val
                if factor == 0.0:
                    continue
                for col in range(k + 1, n_i):
                    g_ii_py[row][col] -= factor * g_ii_py[k][col]
                for p in range(n_p):
                    rhs_mat[row][p] -= factor * rhs_mat[k][p]
        x_py = [[0.0] * n_p for _ in range(n_i)]
        for k in range(n_i - 1, -1, -1):
            gk = g_ii_py[k]
            diag = gk[k]
            for p in range(n_p):
                acc = rhs_mat[k][p]
                for col in range(k + 1, n_i):
                    acc -= gk[col] * x_py[col][p]
                x_py[k][p] = acc / diag
        for i in range(n_p):
            for j in range(n_p):
                g_pp_py[i][j] -= sum(g_pi_py[i][k] * x_py[k][j] for k in range(n_i))

    out_edges_py: list[tuple[str, str, float]] = []
    for i in range(n_p):
        for j in range(i + 1, n_p):
            g_ij = -g_pp_py[i][j]
            if g_ij > min_conductance_s and math.isfinite(g_ij):
                out_edges_py.append((pnames[i], pnames[j], 1.0 / g_ij))
    return out_edges_py


def reduce_pex_rc(spice_text: str, tech=gf180) -> str:
    """Apply exact topology-preserving RC reduction + parallel-FET folding to Magic `extresist` PEX.

    Designed for full-chip closed-loop co-simulation where raw `extresist` 2D `VDD`/`VSS` and
    intra-stdcell `.tN` finger meshes defeat `fold_parallel_fets()` and blow up KLU LU fill-in,
    while standalone macro verification (`adc.verify()`, `dac.verify()`) keeps raw `.pex.spice`:
      1. Passive ladder & summing nets (`>= 2` `tech.RES_MODEL` terminals, e.g. `vsum` and ladder
         taps, or passive-only poly-resistor nets like `adc_in` / `r2r_ladder_8bit`): kept **100%
         verbatim** (every parasitic `R` and `C` untouched).
      2. Driver-to-ladder M1 finger bars (`1` `tech.RES_MODEL` terminal + FET terminals on an
         internal net): replaced with their **exact nodal DC Thevenin resistance**
         `R_EQ_<net> <base_net> <poly_node> <R_eff>` and lossless capacitance transfer.
      3. Power/ground rails (`VDD`/`VSS`) feeding active driver rows: replaced by their **exact
         multi-port Kron reduction** (Schur complement) onto one local rail port per driver row
         (plus comparator if present), preserving exact self + mutual DC IR drop across every bit
         while allowing all parallel driver fingers to fold `m=N` cleanly.
      4. Intra-stdcell pure-FET meshes (`0` poly-resistor terminals): `.tN`/`.nN` sub-nodes
         collapse onto their base net, preserving **100%** of total non-self parasitic `C`
         (dropping only zero-length self-caps between merged sub-nodes) and restoring `m=N` folding
         via `fold_parallel_fets()`.
    """
    res_model_l = tech.RES_MODEL.lower()
    res_model_re = re.compile(rf"\b{re.escape(tech.RES_MODEL)}\b", re.I)
    lines = _unfold_spice_lines(spice_text)
    out: list[str] = []
    in_subckt = False
    subckt_header = ""
    buf: list[str] = []

    def _reduce_subckt(header: str, block: list[str]) -> list[str]:
        header_toks = header.strip().split()
        ports = header_toks[2:] if len(header_toks) >= 2 else []
        port_set_l = {p.lower() for p in ports}
        base_canon: dict[str, str] = {p.lower(): p for p in ports}

        def _reg_base(node: str) -> str:
            bn = _base_pex_net(node)
            bn_l = bn.lower()
            base_canon.setdefault(bn_l, bn)
            return bn_l

        poly_terms: dict[str, set[str]] = defaultdict(set)
        fet_terms: dict[str, set[str]] = defaultdict(set)
        other_terms: dict[str, set[str]] = defaultdict(set)
        par_r: dict[str, list[tuple[str, str, float]]] = defaultdict(list)
        parsed: list[tuple[str, object]] = []

        for line in block:
            stripped = line.strip()
            if not stripped or stripped.startswith(("*", ".")):
                parsed.append(("raw", line))
                continue
            toks = stripped.split()
            head = toks[0].upper()

            if head.startswith(("X", "R")) and res_model_re.search(stripped):
                model_idx = next(
                    (i for i, tok in enumerate(toks) if tok.lower() == res_model_l), -1
                )
                if model_idx >= 3:
                    n1, n2 = toks[1], toks[2]
                    poly_terms[_reg_base(n1)].add(n1)
                    poly_terms[_reg_base(n2)].add(n2)
                    if model_idx >= 4:
                        _reg_base(toks[3])
                    parsed.append(("poly", (line, toks, model_idx)))
                    continue

            if head.startswith(("X", "M")) and _FOLDABLE_FET_RE.match(line):
                for nd in toks[1:5]:
                    fet_terms[_reg_base(nd)].add(nd)
                parsed.append(("fet", (line, toks)))
                continue

            if head.startswith("R") and not head.startswith("R_FLT") and len(toks) == 4:
                r_val = _parse_spice_value(toks[3])
                if r_val is not None and r_val > 0.0:
                    b1 = _reg_base(toks[1])
                    b2 = _reg_base(toks[2])
                    if b1 == b2:
                        par_r[b1].append((toks[1], toks[2], r_val))
                        parsed.append(("par_r", (b1, line)))
                    else:
                        parsed.append(("two_term_r", (line, toks)))
                    continue

            if head.startswith("R_FLT") and len(toks) >= 4:
                _reg_base(toks[1])
                _reg_base(toks[2])
                parsed.append(("two_term_r", (line, toks)))
                continue

            if head.startswith("C") and len(toks) == 4:
                c_val = _parse_spice_value(toks[3])
                if c_val is not None:
                    _reg_base(toks[1])
                    _reg_base(toks[2])
                    parsed.append(("cap", (toks[1], toks[2], c_val)))
                    continue

            # Unknown device: conservatively keep all referenced nets verbatim.
            for tok in toks[1:]:
                if "=" in tok:
                    break
                if _parse_spice_value(tok) is None:
                    other_terms[_reg_base(tok)].add(tok)
            parsed.append(("raw", line))

        all_nets = set(poly_terms) | set(fet_terms) | set(other_terms) | set(par_r)
        kept_nets: set[str] = set()
        collapsed_nets: set[str] = set()
        driver_nets: dict[str, tuple[str, str, float, dict[str, float]]] = {}

        for bn_l in sorted(all_nets):
            p_nodes = poly_terms.get(bn_l, set())
            f_nodes = fet_terms.get(bn_l, set())
            o_nodes = other_terms.get(bn_l, set())
            edges = par_r.get(bn_l, [])

            if o_nodes or len(p_nodes) >= 2 or (len(p_nodes) == 1 and not f_nodes):
                kept_nets.add(bn_l)
            elif len(p_nodes) == 1 and f_nodes and bn_l not in port_set_l and edges:
                pnode = next(iter(p_nodes))
                solved = _solve_thevenin_resistance(edges, f_nodes, pnode)
                if solved is None:
                    kept_nets.add(bn_l)
                else:
                    r_eff, node_v = solved
                    if r_eff == 0.0:
                        collapsed_nets.add(bn_l)
                    else:
                        drv_node = base_canon[bn_l]
                        if drv_node.lower() == pnode.lower():
                            drv_node = f"{drv_node}.drv"
                        driver_nets[bn_l] = (drv_node, pnode, r_eff, node_v)
            elif not p_nodes and (edges or any(_PEX_SUBNODE_RE.search(nd) for nd in f_nodes)):
                collapsed_nets.add(bn_l)
            else:
                kept_nets.add(bn_l)

        if not driver_nets and not collapsed_nets:
            return list(block)

        # Multi-port Kron reduction on power/ground rail ports feeding active driver rows
        # and the comparator stages (preserves exact self + mutual DC rail IR drop across
        # bits and comparator crowbar while keeping parallel-FET m=N folding intact).
        power_rail_ports = port_set_l & {"vdd", "vss", "vpwr", "vgnd", "vdd_bb", "vsubs"}
        rail_kron_edges: dict[str, list[tuple[str, str, float]]] = {}
        rail_node_map: dict[str, dict[str, str]] = {}
        rail_fet_port: dict[tuple[str, str], str] = {}
        cmp_fet_group: dict[int, str] = {}
        if driver_nets:
            # Identify the comparator FET subgraph by BFS from any FET gated by a kept net
            # (e.g. summing node `vsum`), traversing internal signal nets (excluding power/ports
            # and excluding driver nets).
            fet_records: list[tuple[int, str, str, str, str, str, str, str]] = []
            net_to_fets: dict[str, list[int]] = defaultdict(list)
            seed_fets: deque[int] = deque()
            cmp_fet_indices: set[int] = set()
            vsum_gated_fets: set[int] = set()
            for idx_p, (tag, payload) in enumerate(parsed):
                if tag != "fet":
                    continue
                _, toks = payload  # type: ignore[misc]
                d_nd, g_nd, s_nd, b_nd = toks[1:5]
                bd = _base_pex_net(d_nd).lower()
                bg = _base_pex_net(g_nd).lower()
                bs = _base_pex_net(s_nd).lower()
                fet_records.append((idx_p, d_nd, g_nd, s_nd, b_nd, bd, bg, bs))
                for b_sig in (bd, bg, bs):
                    if b_sig not in port_set_l and b_sig not in driver_nets:
                        net_to_fets[b_sig].append(idx_p)
                if bg in kept_nets:
                    seed_fets.append(idx_p)
                    cmp_fet_indices.add(idx_p)
                    vsum_gated_fets.add(idx_p)

            fet_by_idx = {rec[0]: rec for rec in fet_records}
            while seed_fets:
                f_idx = seed_fets.popleft()
                _, _, _, _, _, bd, bg, bs = fet_by_idx[f_idx]
                for b_sig in (bd, bg, bs):
                    if b_sig in net_to_fets:
                        for nxt in net_to_fets[b_sig]:
                            if nxt not in cmp_fet_indices:
                                cmp_fet_indices.add(nxt)
                                seed_fets.append(nxt)

            # Separate the input comparator stage (`u_cmp` aoi21_1: FETs gated by `vsum` plus
            # series/parallel siblings sharing its internal/output drain-source nets) from
            # downstream post-buffer stages (`u_inv_cmp`/`u_post`/`u_tiel_cmp`) so post-stage
            # switching/crowbar does not bias the comparator input threshold rail.
            cmp_in_ch_nets: set[str] = set()
            for f_idx in vsum_gated_fets:
                _, _, _, _, _, bd, _bg, bs = fet_by_idx[f_idx]
                for b_ch in (bd, bs):
                    if b_ch not in port_set_l and b_ch not in driver_nets:
                        cmp_in_ch_nets.add(b_ch)
            for f_idx in cmp_fet_indices:
                _, _, _, _, _, bd, _bg, bs = fet_by_idx[f_idx]
                if f_idx in vsum_gated_fets or bd in cmp_in_ch_nets or bs in cmp_in_ch_nets:
                    cmp_fet_group[f_idx] = "__cmp__"
                else:
                    cmp_fet_group[f_idx] = "__cmp_post__"

            rail_groups: dict[str, dict[str, set[str]]] = defaultdict(lambda: defaultdict(set))
            for idx_p, d_nd, _g_nd, s_nd, b_nd, bd, _bg, bs in fet_records:
                bb = _base_pex_net(b_nd).lower()
                if bd in driver_nets and bs in collapsed_nets and bs in power_rail_ports:
                    rail_groups[bs][bd].add(s_nd)
                elif bs in driver_nets and bd in collapsed_nets and bd in power_rail_ports:
                    rail_groups[bd][bs].add(d_nd)
                elif idx_p in cmp_fet_group:
                    cgrp = cmp_fet_group[idx_p]
                    if bs in collapsed_nets and bs in power_rail_ports:
                        rail_groups[bs][cgrp].add(s_nd)
                    if bd in collapsed_nets and bd in power_rail_ports:
                        rail_groups[bd][cgrp].add(d_nd)
                    if cgrp == "__cmp__" and bb in collapsed_nets and bb in power_rail_ports:
                        rail_groups[bb]["__cmp_bulk__"].add(b_nd)

            for rail_l, grp_map in sorted(rail_groups.items()):
                edges = par_r.get(rail_l, [])
                if not edges:
                    continue
                rail_name = base_canon[rail_l]
                port_groups: list[tuple[str, set[str]]] = [(rail_name, {rail_name})]
                local_map: dict[str, str] = {rail_name: rail_name}
                for grp_key in sorted(grp_map):
                    if grp_key == "__cmp__":
                        raw_grp = "cmp"
                    elif grp_key == "__cmp_post__":
                        raw_grp = "cmp_post"
                    elif grp_key == "__cmp_bulk__":
                        raw_grp = "cmp_bulk"
                    else:
                        raw_grp = base_canon.get(grp_key, grp_key)
                    safe_grp = re.sub(r"[^A-Za-z0-9_]", "_", raw_grp)
                    pname = f"{rail_name}__{safe_grp}"
                    port_groups.append((pname, grp_map[grp_key]))
                    rail_fet_port[(rail_l, grp_key)] = pname
                    for nd in grp_map[grp_key]:
                        local_map[nd] = pname
                kron_edges = _kron_reduce_network(edges, port_groups)
                if kron_edges:
                    rail_kron_edges[rail_l] = kron_edges
                    rail_node_map[rail_l] = local_map

        def _remap(node: str) -> str:
            bn = _base_pex_net(node)
            bn_l = bn.lower()
            if bn_l in kept_nets:
                return node
            if bn_l in rail_node_map:
                return rail_node_map[bn_l].get(node, base_canon.get(bn_l, bn))
            if bn_l in collapsed_nets:
                return base_canon.get(bn_l, bn)
            if bn_l in driver_nets:
                drv_node, pnode, _, node_v = driver_nets[bn_l]
                if node.lower() == pnode.lower():
                    return pnode
                if node in node_v and node_v[node] < 0.5:
                    return pnode
                return drv_node
            return node

        res_lines: list[str] = []
        merged_caps: dict[tuple[str, str], tuple[str, str, float]] = {}

        for idx_p, (tag, payload) in enumerate(parsed):
            if tag == "raw":
                res_lines.append(payload)  # type: ignore[arg-type]
            elif tag == "fet":
                line, toks = payload  # type: ignore[misc]
                indent = line[: len(line) - len(line.lstrip())]
                d_new = _remap(toks[1])
                g_new = _remap(toks[2])
                s_new = _remap(toks[3])
                b_new = _remap(toks[4])
                # Tie driver-row & comparator FET bulks to their local Kron rail ports so V_sb
                # matches layout & parallel fingers fold cleanly (u_cmp preserves its own bulk
                # Kron port to retain p-substrate/n-well body-bias resistance).
                bd = _base_pex_net(toks[1]).lower()
                bs = _base_pex_net(toks[3]).lower()
                bb = _base_pex_net(toks[4]).lower()
                if bb in rail_node_map:
                    if bd in driver_nets and (bb, bd) in rail_fet_port:
                        b_new = rail_fet_port[(bb, bd)]
                    elif bs in driver_nets and (bb, bs) in rail_fet_port:
                        b_new = rail_fet_port[(bb, bs)]
                    elif idx_p in cmp_fet_group:
                        cgrp = cmp_fet_group[idx_p]
                        if cgrp == "__cmp__" and (bb, "__cmp_bulk__") in rail_fet_port:
                            b_new = rail_fet_port[(bb, "__cmp_bulk__")]
                        elif (bb, cgrp) in rail_fet_port:
                            b_new = rail_fet_port[(bb, cgrp)]
                new_toks = [toks[0], d_new, g_new, s_new, b_new, *toks[5:]]
                res_lines.append(indent + " ".join(new_toks))
            elif tag == "poly":
                line, toks, model_idx = payload  # type: ignore[misc]
                indent = line[: len(line) - len(line.lstrip())]
                new_toks = list(toks)
                new_toks[1] = _remap(toks[1])
                new_toks[2] = _remap(toks[2])
                if model_idx >= 4:
                    new_toks[3] = _remap(toks[3])
                res_lines.append(indent + " ".join(new_toks))
            elif tag == "par_r":
                b1, line = payload  # type: ignore[misc]
                if b1 in kept_nets:
                    res_lines.append(line)
            elif tag == "two_term_r":
                line, toks = payload  # type: ignore[misc]
                indent = line[: len(line) - len(line.lstrip())]
                new_toks = [toks[0], _remap(toks[1]), _remap(toks[2]), *toks[3:]]
                res_lines.append(indent + " ".join(new_toks))
            elif tag == "cap":
                n1, n2, c_val = payload  # type: ignore[misc]
                m1, m2 = _remap(n1), _remap(n2)
                if m1.lower() == m2.lower():
                    continue
                if m1.lower() > m2.lower():
                    m1, m2 = m2, m1
                key = (m1.lower(), m2.lower())
                if key in merged_caps:
                    prev_m1, prev_m2, prev_c = merged_caps[key]
                    merged_caps[key] = (prev_m1, prev_m2, prev_c + c_val)
                else:
                    merged_caps[key] = (m1, m2, c_val)

        used_req_names: set[str] = set()
        for bn_l, (drv_node, pnode, r_eff, _) in driver_nets.items():
            safe = re.sub(r"[^A-Za-z0-9_]", "_", base_canon[bn_l])
            r_name = f"R_EQ_{safe}"
            if r_name.lower() in used_req_names:
                r_name = f"R_EQ_{safe}_{len(used_req_names)}"
            used_req_names.add(r_name.lower())
            res_lines.append(f"{r_name} {drv_node} {pnode} {r_eff:.6g}")

        for rail_l, k_edges in rail_kron_edges.items():
            safe_rail = re.sub(r"[^A-Za-z0-9_]", "_", base_canon[rail_l])
            for idx_k, (p1, p2, r_val) in enumerate(k_edges):
                res_lines.append(f"R_KRON_{safe_rail}_{idx_k} {p1} {p2} {r_val:.6g}")

        for idx_c, (_, (m1, m2, c_tot)) in enumerate(merged_caps.items()):
            if c_tot == 0.0:
                continue
            res_lines.append(f"C_RED_{idx_c} {m1} {m2} {c_tot:.10g}")

        return res_lines

    for line in lines:
        if re.match(r"^\s*\.subckt\b", line, re.I):
            in_subckt = True
            subckt_header = line
            out.append(line)
            buf = []
        elif re.match(r"^\s*\.ends\b", line, re.I) and in_subckt:
            out.extend(_reduce_subckt(subckt_header, buf))
            out.append(line)
            in_subckt = False
            subckt_header = ""
            buf = []
        elif in_subckt:
            buf.append(line)
        else:
            out.append(line)
    if buf:
        out.extend(buf)
    suffix = "\n" if spice_text.endswith("\n") else ""
    return fold_parallel_fets("\n".join(out) + suffix)


def extract_resistor_bulk_nodes(spice_text: str, tech=gf180) -> tuple[str, ...]:
    """Return terminal-3 bulk node names for every `tech.RES_MODEL` device in `spice_text`.

    Supports Magic (`X... n1 n2 bulk model ...`), KLayout (`R$... n1 n2 bulk rval model ...`),
    normalized KLayout (`XR_... n1 n2 bulk model ...`), and schematic (`RR_...`) resistor lines.
    Missing bulk terminals are recorded as `""` so callers can detect them explicitly.
    """
    model_l = tech.RES_MODEL.lower()
    model_re = re.compile(rf"\b{re.escape(tech.RES_MODEL)}\b", re.I)
    bulks: list[str] = []
    for raw_line in _unfold_spice_lines(spice_text):
        line = raw_line.strip()
        if not line or line.startswith(("*", ".", "+")):
            continue
        if not model_re.search(line):
            continue
        parts = line.split()
        head = parts[0].upper()
        if not head.startswith(("X", "R")):
            continue
        model_idx = next((i for i, tok in enumerate(parts) if tok.lower() == model_l), -1)
        if model_idx < 0:
            continue
        if head.startswith("X"):
            bulks.append(parts[3] if model_idx >= 4 else "")
        else:
            # KLayout emits `R$id n1 n2 bulk <rval> <model> ...` (model_idx == 5);
            # schematic SPICE emits `RR_id n1 n2 bulk <model> ...` (model_idx == 4).
            bulks.append(parts[3] if model_idx in (4, 5) else "")
    return tuple(bulks)


_NFET_BULK_MODELS = frozenset({"nfet_06v0", "nfet_05v0", "nmos_6p0"})
_PFET_BULK_MODELS = frozenset({"pfet_06v0", "pfet_05v0", "pmos_6p0"})
_ALL_FET_BULK_MODELS = _NFET_BULK_MODELS | _PFET_BULK_MODELS


def extract_fet_bulk_nodes(spice_text: str) -> tuple[tuple[str, ...], tuple[str, ...]]:
    """Return `(nfet_bulks, pfet_bulks)` terminal-4 body nodes for every MOSFET in `spice_text`.

    Supports Magic (`X... d g s b nfet_06v0 ...`), KLayout (`M$... d g s b nfet_05v0 ...`),
    and normalized KLayout (`XM_... d g s b nfet_06v0 ...`) lines. Missing body terminals are
    recorded as `""` so callers can detect them explicitly.
    """
    nfet_bulks: list[str] = []
    pfet_bulks: list[str] = []
    for raw_line in _unfold_spice_lines(spice_text):
        line = raw_line.strip()
        if not line or line.startswith(("*", ".", "+")):
            continue
        parts = line.split()
        if not parts or not parts[0].upper().startswith(("X", "M")):
            continue
        model_idx = next(
            (i for i, tok in enumerate(parts[1:], start=1) if tok.lower() in _ALL_FET_BULK_MODELS),
            -1,
        )
        if model_idx < 0:
            continue
        bulk = parts[4] if model_idx >= 5 else ""
        if parts[model_idx].lower() in _NFET_BULK_MODELS:
            nfet_bulks.append(bulk)
        else:
            pfet_bulks.append(bulk)
    return tuple(nfet_bulks), tuple(pfet_bulks)


def normalize_klayout_lvs_spice(raw_cir: str, cell_name: str, pins: list[str], tech=gf180) -> str:
    """Normalize KLayout LVS `.cir` into ngspice/netgen `.SUBCKT` with canonical `pins` order.

    Rewrites both GF180MCU poly resistors (`R$id ... ppolyf_u_1k_6p0 -> XR_id ...`) and active
    5V/6V MOSFETs (`M$id d g s b (nfet|pfet)_05v0 -> XM_id d g s b \\1_06v0`) so the netlist
    matches Magic LVS subcircuit calls for Netgen and GF180MCU `sm141064.ngspice` models.
    """
    unfolded = "\n".join(_unfold_spice_lines(raw_cir))
    txt = re.sub(r"\\\$(\d+)", r"k_\1", unfolded)

    hdr_re = re.compile(rf"^\.SUBCKT\s+{re.escape(cell_name)}\b(.*)$", re.M | re.I)
    m_hdr = hdr_re.search(txt)
    if m_hdr is None:
        raise ValueError(f"KLayout LVS output missing `.SUBCKT {cell_name}` header")
    ext_pins = m_hdr.group(1).split()
    if set(ext_pins) != set(pins):
        raise ValueError(
            f"KLayout LVS pin set mismatch on {cell_name}: "
            f"extracted={sorted(ext_pins)} vs expected={sorted(pins)}"
        )
    txt = hdr_re.sub(f".SUBCKT {cell_name} {' '.join(pins)}", txt, count=1)

    res_pat = re.escape(tech.RES_MODEL)
    kl_res_re = re.compile(
        rf"^R\$?(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+\S+\s+({res_pat})\b(.*)$",
        re.I,
    )
    kl_fet_re = re.compile(
        r"^M\$?(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(nfet|pfet)_05v0\b(.*)$",
        re.I,
    )
    w_re = re.compile(r"\b(?:r_width|w)=([^\s]+)", re.I)
    l_re = re.compile(r"\b(?:r_length|l)=([^\s]+)", re.I)

    out_lines: list[str] = []
    for line in txt.splitlines():
        stripped = line.strip()
        m_res = kl_res_re.match(stripped)
        if m_res:
            inst_id, n1, n2, bulk, model, tail = m_res.groups()
            wm = w_re.search(tail)
            lm = l_re.search(tail)
            if wm and lm:
                out_lines.append(
                    f"XR_{inst_id} {n1} {n2} {bulk} {model} "
                    f"r_width={wm.group(1)} r_length={lm.group(1)}"
                )
                continue
        m_fet = kl_fet_re.match(stripped)
        if m_fet:
            inst_id, d, g, s, b, fet_kind, tail = m_fet.groups()
            out_lines.append(f"XM_{inst_id} {d} {g} {s} {b} {fet_kind.lower()}_06v0{tail}")
            continue
        out_lines.append(line)
    return "\n".join(out_lines) + "\n"


def strip_duplicate_m1_labels(gds_path: Path, out_gds: Path, tech=gf180) -> Path:
    """Copy `gds_path` to `out_gds`, removing M1 pin labels duplicated on M2 or M3 for `extresist`.

    `add_m2_pin()` and M3 PG rail builders place identical labels on upper metal (M2/M3) and M1
    (because GF180MCU KLayout LVS binds `metal2_label` to disconnected `metal2_ncap` and needs M1
    followpin anchors). Leaving stacked ports on the same net triggers an infinite loop or shorts
    M1 directly to ideal power during Magic `extresist`; removing only M1 `(34,10)` labels whose
    exact pin name already exists on M2 `(36,10)` or M3 `(42,10)` lets Magic extract full
    `M3 -> Via2 -> M2 -> Via1 -> M1 -> Contact` resistance without modifying the tapeout GDS.
    """
    if kdb is None:
        raise ImportError("klayout.db is required to deduplicate M1/M2/M3 pin labels")
    ly = kdb.Layout()
    ly.read(str(gds_path))
    m1_lbl = ly.find_layer(34, 10)
    m2_lbl = ly.find_layer(36, 10)
    m3_lbl = ly.find_layer(42, 10)
    if m1_lbl is not None and (m2_lbl is not None or m3_lbl is not None):
        for cell in ly.each_cell():
            upper_names: set[str] = set()
            if m2_lbl is not None:
                upper_names.update(s.text.string for s in cell.shapes(m2_lbl).each() if s.is_text())
            if m3_lbl is not None:
                upper_names.update(s.text.string for s in cell.shapes(m3_lbl).each() if s.is_text())
            if not upper_names:
                continue
            to_erase = [
                s
                for s in cell.shapes(m1_lbl).each()
                if s.is_text() and s.text.string in upper_names
            ]
            for shape in to_erase:
                cell.shapes(m1_lbl).erase(shape)
    out_gds.parent.mkdir(parents=True, exist_ok=True)
    ly.write(str(out_gds))
    return out_gds


def normalize_magic_pex_spice(
    raw_spice: str, cell_name: str, pins: list[str]
) -> tuple[str, int, int, int]:
    """Normalize Magic `-f ngspice` PEX subcircuit to canonical `pins` order with DC-safe caps."""
    txt = re.sub(r"\bVSUBS\b", "VSS", raw_spice)
    hdr_re = re.compile(
        rf"^\.subckt\s+{re.escape(cell_name)}\b([^\n]*(?:\n\+[^\n]*)*)",
        flags=re.M | re.I,
    )
    m_hdr = hdr_re.search(txt)
    if m_hdr is None:
        raise ValueError(f"Magic PEX output missing `.subckt {cell_name}` header")
    raw_pins = re.sub(r"\r?\n\+\s*", " ", m_hdr.group(1)).split()
    raw_pin_set = set(raw_pins)
    expected_pin_set = set(pins)
    extra_pins = raw_pin_set - expected_pin_set
    missing_pins = expected_pin_set - raw_pin_set
    if extra_pins or (missing_pins and missing_pins != {"VSS"}):
        raise ValueError(
            f"Magic PEX pin mismatch on {cell_name}: "
            f"extracted={sorted(raw_pins)} vs expected={sorted(pins)}"
        )
    subckt_hdr = f".subckt {cell_name} {' '.join(pins)}"
    txt = txt[: m_hdr.start()] + subckt_hdr + txt[m_hdr.end() :]

    dc_nodes = set(pins)
    cap_nodes: set[str] = set()
    n_res = 0
    n_cap = 0
    n_float_bleed = 0
    lines: list[str] = []
    for raw in txt.splitlines():
        s = raw.strip()
        if re.match(r"^C\S+\s+\S+\s+\S+\s+0(?:\.0+)?\s*$", s, flags=re.I):
            continue
        clean = re.sub(r"\s*\$\s*\*\*FLOATING.*$", "", raw)
        parts = clean.split()
        if parts:
            head = parts[0].upper()
            if head.startswith("M") and len(parts) >= 6:
                dc_nodes.update(parts[1:5])
                n_res += 1
            elif head.startswith("X") and len(parts) >= 4:
                # Collect all positional terminal tokens before model name / key=val params.
                non_kv = [tok for tok in parts[1:] if "=" not in tok]
                if len(non_kv) >= 2:
                    dc_nodes.update(non_kv[:-1])
                n_res += 1
            elif head.startswith("R") and len(parts) >= 3:
                dc_nodes.update(parts[1:3])
                n_res += 1
            elif head.startswith("C") and len(parts) >= 4:
                cap_nodes.update(parts[1:3])
                n_cap += 1
        if s.lower().startswith(".ends"):
            # Floating dummy-poly endcaps have only parasitic caps; add 1 T-Ohm bleed for clean DC op.
            for idx, node in enumerate(sorted(cap_nodes - dc_nodes)):
                lines.append(f"R_FLT{idx} {node} VSS 1T")
                n_float_bleed += 1
        lines.append(clean)

    return "\n".join(lines) + "\n", n_res, n_cap, n_float_bleed


def run_magic_pex(
    gds_path: Path,
    cell_name: str,
    pins: list[str],
    out_spice: Path,
    run_dir: Path,
    cthresh_ff: float = 0.001,
    pdk_root: Path | None = None,
    *,
    extresist: bool = True,
    lvs_spice_out: Path | None = None,
    tech=gf180,
) -> PexResult:
    """Extract Magic LVS SPICE and polygon-level RC (`extresist`) PEX netlist from `gds_path`."""
    gds_abs = gds_path.resolve()
    out_abs = out_spice.resolve()
    run_abs = run_dir.resolve()
    run_abs.mkdir(parents=True, exist_ok=True)
    out_abs.parent.mkdir(parents=True, exist_ok=True)

    root = Path(pdk_root) if pdk_root is not None else tech.PDK_ROOT
    magicrc = root / "gf180mcuD/libs.tech/magic/gf180mcuD.magicrc"
    if not magicrc.is_file():
        raise FileNotFoundError(f"Missing GF180MCU Magic rcfile: {magicrc}")

    magic_bin = shutil.which("magic")
    if magic_bin is None:
        raise FileNotFoundError("magic binary not found on PATH")

    magic_gds = (
        strip_duplicate_m1_labels(gds_abs, run_abs / f"{cell_name}.magic_in.gds", tech=tech)
        if (extresist and kdb is not None)
        else gds_abs
    )

    raw_lvs_path = run_abs / f"{cell_name}.raw.lvs.spice"
    raw_pex_path = run_abs / f"{cell_name}.raw.pex.spice"
    lvs_out_abs = (lvs_spice_out or (run_abs / f"{cell_name}.lvs.spice")).resolve()
    lvs_out_abs.parent.mkdir(parents=True, exist_ok=True)

    tcl_lines = [
        "drc off",
        "crashbackups disable",
        "locking disable",
        f"gds read {magic_gds}",
        f"load {cell_name}",
        "select top cell",
        "extract style ngspice()",
        "extract do local",
        "extract do capacitance",
        "extract do coupling",
        "extract do adjust",
        "extract do unique",
        "extract all",
        "ext2spice lvs",
        f"ext2spice -f ngspice -o {raw_lvs_path} {cell_name}.ext",
    ]
    if extresist:
        tcl_lines += [
            "ext2sim labels on",
            "ext2sim",
            "extresist simplify off",
            "extresist threshold 0",
            "catch {extresist minresist 0}",
            "catch {extresist mindelay 0}",
            "extresist all",
            "ext2spice lvs",
            f"ext2spice cthresh {cthresh_ff}",
            "ext2spice rthresh 0",
            "ext2spice extresist on",
            f"ext2spice -f ngspice -o {raw_pex_path} {cell_name}.ext",
        ]
    else:
        tcl_lines += [
            f"ext2spice cthresh {cthresh_ff}",
            f"ext2spice -f ngspice -o {raw_pex_path} {cell_name}.ext",
        ]
    tcl_lines += ["quit -noprompt", ""]

    tcl_path = run_abs / "extract_pex.tcl"
    tcl_path.write_text("\n".join(tcl_lines))

    cmd = [magic_bin, "-dnull", "-noconsole", "-rcfile", str(magicrc), str(tcl_path)]
    env = {**os.environ, "PDK_ROOT": str(root), "PDK": "gf180mcuD"}
    res = subprocess.run(cmd, cwd=run_abs, env=env, capture_output=True, text=True)
    if res.returncode != 0 or not raw_pex_path.is_file() or not raw_lvs_path.is_file():
        raise RuntimeError(f"Magic PEX failed on {gds_abs}:\n{res.stdout}\n{res.stderr}")

    norm_lvs, _, _, _ = normalize_magic_pex_spice(raw_lvs_path.read_text(), cell_name, pins)
    lvs_out_abs.write_text(norm_lvs)

    norm_spice, n_res, n_cap, n_float_bleed = normalize_magic_pex_spice(
        raw_pex_path.read_text(), cell_name, pins
    )
    out_abs.write_text(norm_spice)
    n_par_res = sum(
        1
        for line in norm_spice.splitlines()
        if re.match(r"^R(?!_FLT\d+\b)\S+\s+\S+\s+\S+\s+", line.strip(), re.I)
    )
    return PexResult(
        spice_path=out_abs,
        cell_name=cell_name,
        n_res=n_res,
        n_cap=n_cap,
        n_float_bleed=n_float_bleed,
        lvs_spice_path=lvs_out_abs,
        n_par_res=n_par_res,
    )


def run_netgen_lvs(
    magic_lvs_spice: Path,
    klayout_lvs_spice: Path,
    cell_name: str,
    run_dir: Path,
    *,
    pdk_root: Path | None = None,
    tech=gf180,
) -> NetgenLvsResult:
    """Cross-check Magic-extracted SPICE against KLayout-extracted SPICE via `netgen`."""
    netgen_bin = shutil.which("netgen") or shutil.which("netgen-lvs")
    if netgen_bin is None:
        raise FileNotFoundError("netgen / netgen-lvs binary not found on PATH")

    setup_tcl = (
        Path(pdk_root) / "gf180mcuD/libs.tech/netgen/gf180mcuD_setup.tcl"
        if pdk_root is not None
        else tech.NETGEN_SETUP
    )
    if not setup_tcl.is_file():
        raise FileNotFoundError(f"Missing GF180MCU Netgen setup file: {setup_tcl}")

    magic_abs = magic_lvs_spice.resolve()
    klayout_abs = klayout_lvs_spice.resolve()
    run_abs = run_dir.resolve()
    run_abs.mkdir(parents=True, exist_ok=True)
    report_path = run_abs / f"{cell_name}.netgen.out"

    magic_text = magic_abs.read_text(encoding="utf-8")
    klayout_text = klayout_abs.read_text(encoding="utf-8")
    magic_bulks = extract_resistor_bulk_nodes(magic_text, tech=tech)
    klayout_bulks = extract_resistor_bulk_nodes(klayout_text, tech=tech)
    magic_nfet_bulks, magic_pfet_bulks = extract_fet_bulk_nodes(magic_text)
    klayout_nfet_bulks, klayout_pfet_bulks = extract_fet_bulk_nodes(klayout_text)

    res = subprocess.run(
        [
            netgen_bin,
            "-batch",
            "lvs",
            f"{magic_abs} {cell_name}",
            f"{klayout_abs} {cell_name}",
            str(setup_tcl),
            str(report_path),
        ],
        cwd=run_abs,
        capture_output=True,
        text=True,
    )
    report = report_path.read_text(encoding="utf-8") if report_path.is_file() else ""
    log = res.stdout + res.stderr
    has_property_errors = (
        "Property errors were found." in report
        or "There were property errors." in report
        or "Property errors were found." in log
    )
    has_pin_mismatch = (
        "**Mismatch**" in report
        or "Pin matching failed" in report
        or "Netlists match with pin mismatches" in report
        or "Pin matching failed" in log
        or "Netlists match with pin mismatches" in log
    )
    matched_uniquely = (
        res.returncode == 0
        and "Circuits match uniquely." in report
        and not has_property_errors
        and not has_pin_mismatch
    )
    return NetgenLvsResult(
        matched_uniquely=matched_uniquely,
        cell_name=cell_name,
        report_path=report_path,
        report=report,
        log=log,
        magic_bulk_nodes=magic_bulks,
        klayout_bulk_nodes=klayout_bulks,
        magic_nfet_bulks=magic_nfet_bulks,
        klayout_nfet_bulks=klayout_nfet_bulks,
        magic_pfet_bulks=magic_pfet_bulks,
        klayout_pfet_bulks=klayout_pfet_bulks,
    )


def has_libngspice() -> bool:
    """Return True if the `libngspice` shared library can be loaded in-process."""
    if ctypes.util.find_library("ngspice"):
        return True
    for candidate in ("libngspice.so.0", "libngspice.so"):
        try:
            ctypes.CDLL(candidate)
            return True
        except OSError:
            continue
    return False


def ngspice_pdk_lines(
    corner: str,
    rcorner: str,
    includes: tuple[Path, ...] | list[Path] = (),
    extra_libs: tuple[str, ...] | list[str] = (),
    pdk_root: Path | None = None,
    temp: float | None = None,
    sc_spice_override: Path | None = None,
    extra_lines: tuple[str, ...] | list[str] = (),
    tech=gf180,
) -> list[str]:
    """Return PDK corner + subcircuit `.include`/`.lib` directives for ngspice."""
    ng_design, ng_lib, sc_spice = tech.ngspice_pdk_files(pdk_root)
    resolved_sc = sc_spice_override if sc_spice_override is not None else sc_spice
    lines: list[str] = []
    if temp is not None:
        lines.append(f".temp {temp}")
    lines += [
        f".include {ng_design}",
        f".lib {ng_lib} {corner}",
        f".lib {ng_lib} {rcorner}",
        *[f".lib {ng_lib} {lib}" for lib in extra_libs],
        *extra_lines,
        f".include {resolved_sc}",
        *[f".include {p.resolve()}" for p in includes],
    ]
    return lines


def ngspice_env(
    corner: str,
    rcorner: str,
    includes: list[Path],
    extra_libs: tuple[str, ...] | list[str] = (),
    vdd: float | None = None,
    temp: float | None = None,
    pdk_root: Path | None = None,
    sc_spice_override: Path | None = None,
    extra_lines: tuple[str, ...] | list[str] = (),
    tech=gf180,
) -> str:
    """Return PDK corner + subcircuit `.include` header for static `.spice` testbenches."""
    lines = []
    if vdd is not None:
        lines.append(f".param vdd = {vdd}")
    lines += ngspice_pdk_lines(
        corner,
        rcorner,
        includes=includes,
        extra_libs=extra_libs,
        pdk_root=pdk_root,
        temp=temp,
        sc_spice_override=sc_spice_override,
        extra_lines=extra_lines,
        tech=tech,
    )
    return "\n".join(lines) + "\n"


def _unescape_spef_name(name: str) -> str:
    return re.sub(r"\\(.)", r"\1", name.lstrip("\\"))


def parse_spef_net_rc(
    spef_path: Path,
    net_names: Iterable[str] | None = None,
    predicate=None,
) -> dict[str, tuple[float, float]]:
    """Extract total `(r_ohm, c_pf)` for matching nets from an IEEE 1481 SPEF file."""
    wanted = {_unescape_spef_name(n) for n in net_names} if net_names is not None else None
    if wanted is None and predicate is None:
        raise ValueError("Specify net_names or predicate")
    c_scale_pf = 1.0  # default 1 PF
    r_scale_ohm = 1.0  # default 1 OHM
    c_units = {"F": 1e12, "UF": 1e6, "NF": 1e3, "PF": 1.0, "FF": 1e-3}
    r_units = {"OHM": 1.0, "KOHM": 1e3, "MOHM": 1e6}
    name_map: dict[str, str] = {}
    results: dict[str, tuple[float, float]] = {}

    section: str | None = None
    cur_net: str | None = None
    cur_cap_pf = 0.0
    cur_res_ohm = 0.0

    with spef_path.open(encoding="utf-8", errors="replace") as fh:
        for raw_line in fh:
            line = raw_line.strip()
            if not line or line.startswith("//"):
                continue
            if line.startswith("*C_UNIT"):
                parts = line.split()
                c_scale_pf = float(parts[1]) * c_units[parts[2].upper()]
                continue
            if line.startswith("*R_UNIT"):
                parts = line.split()
                r_scale_ohm = float(parts[1]) * r_units[parts[2].upper()]
                continue
            if line == "*NAME_MAP":
                section = "NAME_MAP"
                continue
            if line.startswith("*D_NET "):
                parts = line.split()
                raw_net = name_map.get(parts[1], parts[1])
                norm_net = _unescape_spef_name(raw_net)
                matched = (wanted is not None and norm_net in wanted) or (
                    predicate is not None and predicate(norm_net)
                )
                if matched:
                    cur_net = norm_net
                    cur_cap_pf = float(parts[2]) * c_scale_pf
                    cur_res_ohm = 0.0
                    section = "D_NET"
                else:
                    cur_net = None
                    section = None
                continue
            if line == "*END":
                if cur_net is not None:
                    results[cur_net] = (cur_res_ohm, cur_cap_pf)
                    cur_net = None
                section = None
                continue
            if section == "NAME_MAP":
                if line.startswith("*PORTS") or line.startswith("*D_NET"):
                    section = None
                else:
                    parts = line.split(None, 1)
                    if len(parts) == 2 and parts[0].startswith("*"):
                        name_map[parts[0]] = parts[1].strip()
                continue
            if cur_net is not None:
                if line in ("*CONN", "*CAP", "*RES"):
                    section = line
                elif section == "*RES":
                    parts = line.split()
                    if len(parts) >= 4:
                        cur_res_ohm += float(parts[3]) * r_scale_ohm

    return results


def measure_linearity(samples: list[float]) -> LinearityResult:
    """Measure monotonicity, LSB step, max |DNL|, max |INL|, and signed min DNL on a transfer curve."""
    n = len(samples)
    if n < 2:
        raise ValueError(f"Expected >= 2 samples for linearity measurement, got {n}")
    lsb = (samples[-1] - samples[0]) / (n - 1)
    monotonic = all(samples[k + 1] > samples[k] for k in range(n - 1))
    if lsb <= 0.0:
        return LinearityResult(
            lsb=lsb,
            monotonic=False,
            max_dnl=float("inf"),
            max_inl=float("inf"),
            min_dnl=float("-inf"),
        )
    dnls = [(samples[k + 1] - samples[k]) / lsb - 1.0 for k in range(n - 1)]
    inls = [(samples[k] - (samples[0] + k * lsb)) / lsb for k in range(n)]
    return LinearityResult(
        lsb=lsb,
        monotonic=monotonic,
        max_dnl=max(map(abs, dnls)),
        max_inl=max(map(abs, inls)),
        min_dnl=min(dnls),
    )


def compare_inl(
    pex_samples: list[float] | tuple[float, ...],
    ref_samples: list[float] | tuple[float, ...],
    *,
    max_delta_inl_lsb: float = MAX_DUAL_EXTRACTOR_DELTA_INL_LSB,
) -> DualExtractorInlDelta:
    """Compute max per-code `|INL_pex[k] - INL_ref[k]|` across two transfer curves."""
    n = len(pex_samples)
    if n != len(ref_samples):
        raise ValueError(
            f"Transfer curve length mismatch for ΔINL comparison: pex={n} vs ref={len(ref_samples)}"
        )
    if n < 2:
        raise ValueError(f"Expected >= 2 samples for ΔINL comparison, got {n}")
    lsb_pex = (pex_samples[-1] - pex_samples[0]) / (n - 1)
    lsb_ref = (ref_samples[-1] - ref_samples[0]) / (n - 1)
    if lsb_pex <= 0.0 or lsb_ref <= 0.0:
        return DualExtractorInlDelta(
            n_points=n,
            pex_max_inl=float("inf"),
            ref_max_inl=float("inf"),
            max_delta_inl=float("inf"),
            worst_code=0,
            limit_lsb=max_delta_inl_lsb,
        )
    inl_pex = [(pex_samples[k] - (pex_samples[0] + k * lsb_pex)) / lsb_pex for k in range(n)]
    inl_ref = [(ref_samples[k] - (ref_samples[0] + k * lsb_ref)) / lsb_ref for k in range(n)]
    deltas = [abs(a - b) for a, b in zip(inl_pex, inl_ref, strict=True)]
    worst_code = max(range(n), key=deltas.__getitem__)
    return DualExtractorInlDelta(
        n_points=n,
        pex_max_inl=max(map(abs, inl_pex)),
        ref_max_inl=max(map(abs, inl_ref)),
        max_delta_inl=deltas[worst_code],
        worst_code=worst_code,
        limit_lsb=max_delta_inl_lsb,
    )


# GF180MCU Pelgrom local-mismatch constants from `sm141064.ngspice`:
#   - `ppolyf_u_1k_6p0` has `Local Statistical = N` in GF180MCU PDK (`06_Resistors.csv`), so we
#     apply `ppolyf_u`'s foundry Pelgrom constant `par_r = 2.1% * um` (`0.021` in `sm141064.ngspice`)
#     per resistor finger: sigma(dR/R) = (A_R / 100) / sqrt(2 * W_um * L_um).
#   - 6V MOSFETs (`fets_mm` in `sm141064.ngspice`): sigma(dVth) = 0.7071 * par_vth * 1e-6 / sqrt(Leff * Weff).
DEFAULT_RES_AR_PCT_UM = 2.1
_FET_MM_PARAMS: dict[str, tuple[float, float, float]] = {
    # (par_vth_V_um, par_l_m, par_w_m)
    "n": (0.01155, 4.0e-7, -5.0e-7),  # nmos_6p0
    "p": (0.01051, 3.0e-7, -4.0e-7),  # pmos_6p0
}

_SI_SCALES: dict[str, float] = {
    "": 1.0,
    "f": 1e-15,
    "p": 1e-12,
    "n": 1e-9,
    "nm": 1e-9,
    "u": 1e-6,
    "um": 1e-6,
    "m": 1e-3,
    "mm": 1e-3,
}


@dataclass(frozen=True)
class MonteCarloSummary:
    """Aggregated Monte Carlo local-mismatch statistics across `n_trials` ngspice runs."""

    n_trials: int
    vdd: float
    temp: float
    ar_pct_um: float
    include_global: bool
    monotonic_count: int
    dnl_mean: float
    dnl_std: float
    dnl_max: float
    inl_mean: float
    inl_std: float
    inl_max: float
    offset_mv_std: float | None = None
    min_dnl_min: float = 0.0
    min_dnl_mean: float = 0.0
    min_dnl_std: float = 0.0

    @property
    def monotonic_yield(self) -> float:
        return self.monotonic_count / self.n_trials if self.n_trials else 0.0

    @property
    def dnl_p3sigma(self) -> float:
        return self.dnl_mean + 3.0 * self.dnl_std

    @property
    def inl_p3sigma(self) -> float:
        return self.inl_mean + 3.0 * self.inl_std

    @property
    def min_dnl_m3sigma(self) -> float:
        return self.min_dnl_mean - 3.0 * self.min_dnl_std


def _safe_stdev(vals: list[float]) -> float:
    """Compute sample standard deviation without crashing on non-finite floats in Python 3.12."""
    if len(vals) < 2:
        return 0.0
    if any(math.isnan(v) for v in vals):
        return float("nan")
    if not all(math.isfinite(v) for v in vals):
        return float("inf")
    return statistics.stdev(vals)


def summarize_mc(
    linearities: list[LinearityResult],
    *,
    vdd: float,
    temp: float,
    ar_pct_um: float,
    include_global: bool,
    mid_voltages: list[float] | None = None,
) -> MonteCarloSummary:
    """Summarize per-trial `LinearityResult`s (and optional midpoint trip voltages) into stats."""
    if not linearities:
        raise ValueError("Expected at least 1 Monte Carlo trial")
    dnls = [r.max_dnl for r in linearities]
    inls = [r.max_inl for r in linearities]
    min_dnls = [r.min_dnl for r in linearities]
    n = len(linearities)
    offset_mv_std = _safe_stdev(mid_voltages) * 1e3 if mid_voltages is not None else None
    return MonteCarloSummary(
        n_trials=n,
        vdd=vdd,
        temp=temp,
        ar_pct_um=ar_pct_um,
        include_global=include_global,
        monotonic_count=sum(1 for r in linearities if r.monotonic),
        dnl_mean=statistics.mean(dnls),
        dnl_std=_safe_stdev(dnls),
        dnl_max=max(dnls),
        inl_mean=statistics.mean(inls),
        inl_std=_safe_stdev(inls),
        inl_max=max(inls),
        offset_mv_std=offset_mv_std,
        min_dnl_min=min(min_dnls),
        min_dnl_mean=statistics.mean(min_dnls),
        min_dnl_std=_safe_stdev(min_dnls),
    )


def parse_spice_length_m(token: str) -> float:
    """Parse a SPICE dimension token (e.g. `1.00u`, `20u`, `5e-7`, `1.22e-06`) into meters."""
    m = re.fullmatch(r"([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)([a-zA-Z]*)", token.strip())
    if not m:
        raise ValueError(f"Unsupported SPICE dimension token: {token!r}")
    val = float(m.group(1))
    suf = m.group(2).lower()
    if suf not in _SI_SCALES:
        raise ValueError(f"Unsupported SPICE SI suffix {suf!r} in {token!r}")
    return val * _SI_SCALES[suf]


def _unfold_spice_lines(text: str) -> list[str]:
    return re.sub(r"\r?\n\+\s*", " ", text).splitlines()


def inject_resistor_mismatch(
    netlist: str,
    rng: random.Random,
    *,
    ar_pct_um: float = DEFAULT_RES_AR_PCT_UM,
    tech=gf180,
) -> tuple[str, int]:
    """Perturb each `tech.RES_MODEL` finger's length by Pelgrom local mismatch `N(0, A_R/sqrt(2*W*L))`."""
    res_pat = re.escape(tech.RES_MODEL)
    w_re = re.compile(r"\b(r_width|w)=([^\s]+)", re.I)
    l_re = re.compile(r"\b(r_length|l)=([^\s]+)", re.I)
    count = 0
    out_lines: list[str] = []
    for line in _unfold_spice_lines(netlist):
        if re.match(r"^\s*X\S+", line, re.I) and re.search(rf"\b{res_pat}\b", line, re.I):
            wm = w_re.search(line)
            lm = l_re.search(line)
            if wm and lm:
                w_um = parse_spice_length_m(wm.group(2)) * 1e6
                l_m = parse_spice_length_m(lm.group(2))
                l_um = l_m * 1e6
                sigma_r = (ar_pct_um / 100.0) / math.sqrt(2.0 * max(w_um * l_um, 1e-6))
                scale = max(0.5, 1.0 + rng.gauss(0.0, sigma_r))
                new_l = f"{lm.group(1)}={l_m * scale:.9g}"
                line = line[: lm.start()] + new_l + line[lm.end() :]
                count += 1
        out_lines.append(line)
    suffix = "\n" if netlist.endswith("\n") else ""
    return "\n".join(out_lines) + suffix, count


_FET_SUBCKT_TO_MODEL = {
    "nfet_05v0": "nfet_06v0",
    "nfet_06v0": "nfet_06v0",
    "nmos_6p0": "nmos_6p0",
    "pfet_05v0": "pfet_06v0",
    "pfet_06v0": "pfet_06v0",
    "pmos_6p0": "pmos_6p0",
}


def _parse_spice_mult(match: re.Match[str] | None) -> float:
    """Parse an optional SPICE multiplicity parameter (`m`, `par`, `nf`), defaulting to 1.0."""
    if match is None:
        return 1.0
    try:
        return float(match.group(1))
    except ValueError:
        return 1.0


def inject_fet_mismatch(
    sc_spice_text: str,
    target_cells: Iterable[str],
    rng: random.Random,
) -> tuple[str, int]:
    """Inject GF180MCU `fets_mm` Pelgrom `delvto` onto FET devices inside `target_cells`.

    Handles both `M... <model>` primitives and Magic-extracted `X... nfet_05v0`/`pfet_05v0`
    wrapper calls (rewritten to direct `M... nfet_06v0`/`pfet_06v0 ... delvto=...` instances so
    a single trial's mismatch draw is shared deterministically across all parallel copies of a
    channel subcircuit, e.g., `XADC_0..14` in `adc_ramp.spice`).

    Pelgrom area scales by the effective parallel device multiplicity `mult = max(m * par * nf, 1)`
    (`area = max(l - par_l, 1e-7) * max(w - par_w, 1e-7) * mult`, with `w` as per-finger width in
    GF180MCU BSIM3v3 `nfet_06v0`/`pfet_06v0`). When rewriting `X` wrapper calls to `M` primitives,
    any `par != 1` multiplier is translated into BSIM3v3 `m=` (merged with any existing `m=`) to
    preserve electrical drive strength.
    """
    targets = {c.lower() for c in target_cells}
    subckt_re = re.compile(r"^\s*\.subckt\s+(\S+)", re.I)
    ends_re = re.compile(r"^\s*\.ends\b", re.I)
    mos_re = re.compile(
        r"^(\s*)([MX])(\S+)(\s+\S+\s+\S+\s+\S+\s+\S+\s+)"
        r"(nmos_6p0|nfet_06v0|nfet_05v0|pmos_6p0|pfet_06v0|pfet_05v0)\b(.*)$",
        re.I,
    )
    w_re = re.compile(r"\bw=([^\s]+)", re.I)
    l_re = re.compile(r"\bl=([^\s]+)", re.I)
    m_re = re.compile(r"\bm=([^\s]+)", re.I)
    par_re = re.compile(r"\bpar=([^\s]+)", re.I)
    nf_re = re.compile(r"\bnf=([^\s]+)", re.I)

    in_target = False
    count = 0
    out_lines: list[str] = []
    for line in _unfold_spice_lines(sc_spice_text):
        if sm := subckt_re.match(line):
            in_target = sm.group(1).lower() in targets
        elif ends_re.match(line):
            in_target = False
        elif in_target and (mm := mos_re.match(line)):
            indent, kind, inst_id, nodes, model, tail = mm.groups()
            wm = w_re.search(tail)
            lm = l_re.search(tail)
            if wm and lm:
                model_l = model.lower()
                pol = "n" if model_l.startswith("n") else "p"
                par_vth, par_l, par_w = _FET_MM_PARAMS[pol]
                w_m = parse_spice_length_m(wm.group(1))
                l_m = parse_spice_length_m(lm.group(1))
                m_val = _parse_spice_mult(m_re.search(tail))
                par_val = _parse_spice_mult(par_re.search(tail))
                nf_val = _parse_spice_mult(nf_re.search(tail))
                mult = max(m_val * par_val * nf_val, 1.0)
                area = max(l_m - par_l, 1e-7) * max(w_m - par_w, 1e-7) * mult
                sigma_vth = (0.7071 * par_vth * 1e-6) / math.sqrt(area)
                delvto = rng.gauss(0.0, sigma_vth)
                if kind.upper() == "X":
                    bsim_model = _FET_SUBCKT_TO_MODEL[model_l]
                    clean_tail = re.sub(r"\s+par=\S+", "", tail, flags=re.I)
                    if par_val != 1.0:
                        merged_m = m_val * par_val
                        if m_re.search(clean_tail):
                            clean_tail = m_re.sub(f"m={merged_m:g}", clean_tail, count=1)
                        else:
                            clean_tail = f"{clean_tail} m={merged_m:g}"
                    line = f"{indent}M{inst_id}{nodes}{bsim_model}{clean_tail} delvto={delvto:.6g}"
                else:
                    line = f"{line} delvto={delvto:.6g}"
                count += 1
        out_lines.append(line)
    suffix = "\n" if sc_spice_text.endswith("\n") else ""
    return "\n".join(out_lines) + suffix, count


def run_ngspice(
    tb_spice: Path,
    spice_path: Path,
    corner: str,
    rcorner: str,
    vdd: float = 5.0,
    temp: float = 27.0,
    *,
    spice_text_override: str | None = None,
    sc_spice_override: Path | None = None,
    extra_env_lines: tuple[str, ...] = (),
    tech=gf180,
) -> tuple[list[float], ...]:
    """Run `tb_spice` against `spice_path` in a temp dir and return numeric columns from `out.dat`."""
    with tempfile.TemporaryDirectory() as tmp:
        sim_dir = Path(tmp)
        subckt = sim_dir / f"{spice_path.stem}_ngspice.cir"
        subckt.write_text(
            spice_text_override
            if spice_text_override is not None
            else spice_to_ngspice(spice_path, tech=tech)
        )
        (sim_dir / "env.spice").write_text(
            ngspice_env(
                corner,
                rcorner,
                includes=[subckt],
                vdd=vdd,
                temp=temp,
                sc_spice_override=sc_spice_override,
                extra_lines=extra_env_lines,
                tech=tech,
            )
        )
        res = subprocess.run(
            ["ngspice", "-b", str(tb_spice.resolve())],
            cwd=sim_dir,
            capture_output=True,
            text=True,
        )
        if res.returncode != 0:
            raise RuntimeError(f"ngspice failed on {tb_spice}:\n{res.stdout}\n{res.stderr}")
        rows = [
            [float(x) for x in line.split()]
            for line in (sim_dir / "out.dat").read_text().splitlines()
            if line.split()
        ]
        return tuple(list(col) for col in zip(*rows))


# Ordered bottom-to-top GF180MCU silicon die-shot palette:
# (layer, datatype, fill_hex, frame_hex, dither_pattern, line_width, transparent, name)
# Omits blanket wells, implants, dualgate, labels, and PR boundaries so the
# analog resistor ladders (SAB/Poly2), active stdcell routing (M1-M3), and
# semi-translucent copper/gold M4/M5 PDN ring & stripes pop cleanly.
SILICON_LAYER_STACK: tuple[tuple[int, int, int, int, int, int, bool, str], ...] = (
    (22, 0, 0x182536, 0x203147, 0, 0, False, "COMP"),
    (30, 0, 0xB83B5E, 0xD44D73, 0, 0, False, "Poly2"),
    (49, 0, 0xFF7B54, 0xFFA372, 0, 1, False, "SAB"),
    (34, 0, 0x2B5C8F, 0x3B78B8, 0, 0, False, "Metal1"),
    (36, 0, 0x2EC4B6, 0x45DFD0, 0, 0, False, "Metal2"),
    (42, 0, 0x9B5DE5, 0xB57EF5, 0, 0, False, "Metal3"),
    (46, 0, 0xD98A4E, 0xF4A261, 5, 1, True, "Metal4"),
    (81, 0, 0xD4AF55, 0xE9C46A, 5, 1, True, "Metal5"),
    (35, 0, 0x72EFDD, 0x72EFDD, 0, 0, False, "Via1"),
    (38, 0, 0xD0A9F5, 0xD0A9F5, 0, 0, False, "Via2"),
    (40, 0, 0xFFCFA3, 0xFFCFA3, 0, 0, False, "Via3"),
    (41, 0, 0xFFF1C1, 0xFFF1C1, 0, 0, False, "Via4"),
)


def render_gds(
    gds_path: Path,
    png_path: Path,
    width: int = 1600,
    height: int = 1200,
    margin_um: float = 2.0,
    lyp_path: Path = gf180.LYP_PATH,
    *,
    style: str = "pdk",
    background_color: str = "#0c111d",
) -> Path:
    """Render a GDSII layout to PNG using KLayout LayoutView (`style='pdk'` or `'silicon'`)."""
    import klayout.db as klayout_db
    import klayout.lay as lay

    if style not in {"pdk", "silicon"}:
        raise ValueError(f"Unsupported render_gds style {style!r}; expected 'pdk' or 'silicon'")

    ly = klayout_db.Layout()
    ly.read(str(gds_path))
    top = max(ly.top_cells(), key=lambda c: c.dbbox().area())

    lv = lay.LayoutView()
    if style == "silicon":
        lv.set_config("background-color", background_color)
        lv.set_config("grid-visible", "false")
        lv.set_config("grid-show-ruler", "false")
        lv.set_config("text-visible", "false")
        lv.set_config("oversampling", "2")
    lv.load_layout(str(gds_path), False)
    lv.active_cellview().cell_name = top.name
    if style == "silicon":
        lv.clear_layers()
        for (
            layer,
            datatype,
            fill,
            frame,
            dither,
            line_width,
            transparent,
            name,
        ) in SILICON_LAYER_STACK:
            lp = lay.LayerPropertiesNode()
            lp.source_layer = layer
            lp.source_datatype = datatype
            lp.fill_color = fill
            lp.frame_color = frame
            lp.dither_pattern = dither
            lp.width = line_width
            lp.visible = True
            lp.transparent = transparent
            lp.name = name
            lv.insert_layer(lv.end_layers(), lp)
    elif lyp_path.exists():
        lv.load_layer_props(str(lyp_path))
    lv.max_hier()
    bb = top.dbbox()
    lv.zoom_box(
        klayout_db.DBox(
            bb.left - margin_um,
            bb.bottom - margin_um,
            bb.right + margin_um,
            bb.top + margin_um,
        )
    )
    png_path.parent.mkdir(parents=True, exist_ok=True)
    lv.save_image(str(png_path), width, height)
    if not png_path.exists() or png_path.stat().st_size == 0:
        raise RuntimeError(f"GDS render failed to produce non-empty PNG: {png_path}")
    return png_path
