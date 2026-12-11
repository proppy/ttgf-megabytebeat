# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Reusable analog layout, LEF/Liberty/SPICE export, KLayout DRC/LVS, ngspice, and rendering helpers."""

from __future__ import annotations

from collections.abc import Iterable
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

    @property
    def bulk_ok(self) -> bool:
        return (
            bool(self.magic_bulk_nodes)
            and bool(self.klayout_bulk_nodes)
            and set(self.magic_bulk_nodes) == {"VSS"}
            and set(self.klayout_bulk_nodes) == {"VSS"}
        )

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
) -> None:
    """Drop a Via1 + 0.56 x 0.80 um Metal2 pin pad on `port` and attach LEF/Liberty/LVS metadata."""
    cx, cy = round(port.dx, 3), round(port.dy, 3)
    box(c, cx - 0.13, cy - 0.13, cx + 0.13, cy + 0.13, tech.LAYER.via1)
    box(c, cx - 0.20, cy - 0.20, cx + 0.20, cy + 0.20, tech.LAYER.metal1)
    rect = (round(cx - 0.28, 3), round(cy - 0.40, 3), round(cx + 0.28, 3), round(cy + 0.40, 3))
    box(c, *rect, tech.LAYER.metal2)
    port.info["rect"] = rect
    port.info["direction"] = direction
    port.info["analog"] = analog
    port.info["layer"] = "Metal2"
    add_label(c, port.name, cx, cy, tech.LAYER.metal2_label)
    # GF180MCU KLayout LVS binds metal2_label to disconnected metal2_ncap; also label M1 under Via1.
    add_label(c, port.name, cx, cy, tech.LAYER.metal1_label)


def export_lef(c: kf.DKCell, tech=gf180) -> str:
    """Return OpenROAD CLASS BLOCK LEF abstract with Metal2 signal pins and M1-M2 obstructions."""
    layer = tech.LAYER
    cell_name = c.name
    total_w = float(c.info["width"])
    total_h = float(c.info["height"])
    dbu = c.kcl.layout.dbu
    kcell = c.kdb_cell

    def _layer_reg(lyr: int) -> kdb.Region:
        return kdb.Region(kcell.begin_shapes_rec(lyr)).merged()

    pin_m2 = kdb.Region()
    for p in c.ports:
        pin_m2.insert(kdb.DBox(*p.info["rect"]).to_itype(dbu))
    obs_m2 = _layer_reg(layer.metal2).not_interacting(pin_m2)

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
    for p in c.ports:
        x0, y0, x1, y1 = p.info["rect"]
        direction = str(p.info["direction"]).upper()
        lines += [
            f"  PIN {p.name}",
            f"    DIRECTION {direction} ;",
            "    USE SIGNAL ;",
        ]
        # Poly resistors (ppolyf_u_1k_6p0) sit on STI field oxide with zero gate oxide and
        # zero active diffusion; declare explicit 0 areas to clear Odb.CheckMacroAntennaProperties.
        if direction in ("INPUT", "INOUT"):
            lines.append("    ANTENNAGATEAREA 0 ;")
        if direction in ("OUTPUT", "INOUT"):
            lines.append("    ANTENNADIFFAREA 0 ;")
        lines += [
            "    PORT",
            f"      LAYER {p.info.get('layer', 'Metal2')} ;",
            f"        RECT {x0:.3f} {y0:.3f} {x1:.3f} {y1:.3f} ;",
            "    END",
            f"  END {p.name}",
        ]
    lines.append("  OBS")
    for lyr_label, reg in (
        ("Metal1", _layer_reg(layer.metal1)),
        ("Via1", _layer_reg(layer.via1)),
        ("Metal2", obs_m2),
    ):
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
    """Return a minimal OpenSTA/Yosys Liberty stub derived automatically from `c.ports`."""
    cell_name = c.name
    area = float(c.info["area"])
    entries: list[tuple[str, str, dict]] = []  # (kind, name, meta)
    buses: dict[str, dict] = {}
    for p in c.ports:
        m = re.fullmatch(r"(.+)\[(\d+)\]", p.name)
        direction = str(p.info["direction"]).lower()
        is_analog = bool(p.info.get("analog", False))
        cap = 0.0 if direction == "output" else 0.003
        if m:
            bname, idx = m.group(1), int(m.group(2))
            if bname not in buses:
                buses[bname] = {
                    "indices": [],
                    "direction": direction,
                    "analog": is_analog,
                    "cap": cap,
                }
                entries.append(("bus", bname, buses[bname]))
            buses[bname]["indices"].append(idx)
        else:
            entries.append(
                ("pin", p.name, {"direction": direction, "analog": is_analog, "cap": cap})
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


def emit_macro(
    s: kf.DSchematic, cell: kf.DKCell, pins: list[str], out_dir: Path, tech=gf180
) -> tuple[Path, Path, Path, Path]:
    """Write GDS, LEF, Liberty, and LVS/ngspice SPICE netlist for a passive analog macro."""
    out_dir.mkdir(parents=True, exist_ok=True)
    gds = out_dir / f"{cell.name}.gds"
    lef = out_dir / f"{cell.name}.lef"
    lib = out_dir / f"{cell.name}.lib"
    spice = out_dir / f"{cell.name}.spice"
    cell.write(gds, set_meta_data=False)
    lef.write_text(export_lef(cell, tech=tech))
    lib.write_text(export_lib(cell))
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
    gds_path: Path, spice_path: Path, run_dir: Path, topcell: str, pins: list[str], tech=gf180
) -> LvsResult:
    """Run PDK KLayout LVS script and return structured `LvsResult` with extracted pin names."""
    res = subprocess.run(
        [
            sys.executable,
            str(tech.LVS_SCRIPT),
            f"--layout={gds_path}",
            f"--netlist={spice_path}",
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


def spice_to_ngspice(spice_path: Path, tech=gf180) -> str:
    """Translate poly resistors in an LVS-verified passive `.spice` subckt to ngspice X-calls."""
    res_pat = re.escape(tech.RES_MODEL)
    return re.sub(
        rf"^RR_(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+({res_pat})\s+W=(\S+)\s+L=(\S+)",
        r"XRR_\1 \2 \3 \4 \5 r_width=\6 r_length=\7",
        spice_path.read_text(),
        flags=re.M,
    )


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


def normalize_klayout_lvs_spice(raw_cir: str, cell_name: str, pins: list[str], tech=gf180) -> str:
    """Normalize KLayout LVS `.cir` into ngspice/netgen `.SUBCKT` with canonical `pins` order."""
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
    w_re = re.compile(r"\b(?:r_width|w)=([^\s]+)", re.I)
    l_re = re.compile(r"\b(?:r_length|l)=([^\s]+)", re.I)

    out_lines: list[str] = []
    for line in txt.splitlines():
        m_res = kl_res_re.match(line.strip())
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
        out_lines.append(line)
    return "\n".join(out_lines) + "\n"


def strip_duplicate_m1_labels(gds_path: Path, out_gds: Path, tech=gf180) -> Path:
    """Copy `gds_path` to `out_gds`, removing M1 pin labels duplicated on M2 for Magic `extresist`.

    `add_m2_pin()` places identical labels on both Metal2 and Metal1 (because GF180MCU KLayout LVS
    binds `metal2_label` to disconnected `metal2_ncap`). Leaving both stacked ports on the same net
    triggers an infinite loop in Magic `extresist`; removing only M1 labels whose exact pin name
    already exists on M2 lets Magic extract full `Metal2 -> Via1 -> Metal1 -> Contact` resistance
    without modifying the tapeout GDS.
    """
    if kdb is None:
        raise ImportError("klayout.db is required to deduplicate M1/M2 pin labels")
    ly = kdb.Layout()
    ly.read(str(gds_path))
    m1_lbl = ly.find_layer(34, 10)
    m2_lbl = ly.find_layer(36, 10)
    if m1_lbl is not None and m2_lbl is not None:
        for cell in ly.each_cell():
            m2_names = {s.text.string for s in cell.shapes(m2_lbl).each() if s.is_text()}
            if not m2_names:
                continue
            to_erase = [
                s for s in cell.shapes(m1_lbl).each() if s.is_text() and s.text.string in m2_names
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
    subckt_hdr = f".subckt {cell_name} {' '.join(pins)}"
    txt, n_hdr = re.subn(
        rf"^\.subckt\s+{re.escape(cell_name)}\b[^\n]*(?:\n\+[^\n]*)*",
        subckt_hdr,
        txt,
        count=1,
        flags=re.M | re.I,
    )
    if n_hdr != 1:
        raise ValueError(f"Magic PEX output missing `.subckt {cell_name}` header")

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
            if head.startswith(("X", "R")) and len(parts) >= 3:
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

    magic_bulks = extract_resistor_bulk_nodes(magic_abs.read_text(encoding="utf-8"), tech=tech)
    klayout_bulks = extract_resistor_bulk_nodes(klayout_abs.read_text(encoding="utf-8"), tech=tech)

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
    matched_uniquely = (
        res.returncode == 0 and "Circuits match uniquely." in report and not has_property_errors
    )
    return NetgenLvsResult(
        matched_uniquely=matched_uniquely,
        cell_name=cell_name,
        report_path=report_path,
        report=report,
        log=log,
        magic_bulk_nodes=magic_bulks,
        klayout_bulk_nodes=klayout_bulks,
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


def render_gds(
    gds_path: Path,
    png_path: Path,
    width: int = 1600,
    height: int = 1200,
    margin_um: float = 2.0,
    lyp_path: Path = gf180.LYP_PATH,
) -> Path:
    """Render a GDSII layout to PNG using KLayout LayoutView and PDK layer properties."""
    import klayout.lay as lay

    ly = kdb.Layout()
    ly.read(str(gds_path))
    top = max(ly.top_cells(), key=lambda c: c.dbbox().area())

    lv = lay.LayoutView()
    lv.load_layout(str(gds_path), False)
    lv.active_cellview().cell_name = top.name
    if lyp_path.exists():
        lv.load_layer_props(str(lyp_path))
    lv.max_hier()
    bb = top.dbbox()
    lv.zoom_box(
        kdb.DBox(
            bb.left - margin_um,
            bb.bottom - margin_um,
            bb.right + margin_um,
            bb.top + margin_um,
        )
    )
    png_path.parent.mkdir(parents=True, exist_ok=True)
    lv.save_image(str(png_path), width, height)
    return png_path
