# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Structural & Boolean audit of 250-cycle multicycle SDC register constraints.

Verifies post-PnR GF180MCU gate-level netlists (`.nl.v` / `.pnl.v`) directly against
the source `.sdc` multicycle selection rules (and optional OpenROAD expanded signoff
`.sdc`) using bit-parallel dual-rail 3-valued (Kleene) simulation:

  1. Parses the source `.sdc` directly (anti-drift) to extract Tcl `string match`
     glob patterns and `set_multicycle_path -setup <N> / -hold <N-1>` targets.
  2. Proves `u_clk_div` counts deterministically modulo `N` (`cnt_next == (c + 1) % N`
     for every `c in 0..N-1` with all other inputs and FFs set to `X`).
  3. In `--mode enable` (Tiny Tapeout):
     - Proves every SDC-matched FF has `CLK -> clk` port, inactive async `RN`/`SETN`,
       holds `D == Q` identically across all `N - 1` non-tick states `c in 0..N-2`
       with `rst_n = 1` and all other inputs & FFs set to `X`, and is live (not stuck
       held) at `c == N - 1`.
     - Proves zero unmatched non-`clk_div` FFs are held `D == Q` across all `0..N-2`
       (catching any resizer-renamed `u_megabytebeat` FF missed by the SDC glob).
  4. In `--mode icg` (ISHI-KAI):
     - Proves a single `icgtp*` clock gate (`u_icg`) has `CLK -> clk` port, `TE == 0`,
       `E == 0` for all `c in 0..N-2`, `E == 1` for `c == N - 1` under `rst_n = 1, ena = 1`,
       and `E == 0` in standby (`rst_n = 1, ena = 0`, `ena_q = 0` if present).
     - Proves strict CLK-tree bijection: 100% of SDC-matched FFs trace `CLK -> u_icg.Q`
       and 100% of unmatched FFs trace `CLK -> clk` port.
  5. With `--signoff-sdc`, cross-checks exact instance-set equality between the netlist
     SDC matches and OpenROAD's expanded `-from`/`-to` `[get_cells ...]` lists for both
     `-setup N` and `-hold (N - 1)`.

Pure Python 3.12 standard library (zero third-party dependencies).
"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass, field
import fnmatch
from pathlib import Path
import re
import sys

PG_PINS: frozenset[str] = frozenset({"VDD", "VNW", "VPW", "VSS", "VPWR", "VGND"})

CLK_TREE_CELLS: frozenset[str] = frozenset({"clkbuf", "clkinv", "buf", "inv"})
CLK_INV_CELLS: frozenset[str] = frozenset({"clkinv", "inv"})

IGNORED_CELL_PREFIXES: tuple[str, ...] = (
    "fill",
    "endcap",
    "antenna",
    "r2r_ladder_",
)

# Output pins of every supported GF180MCU combinational cell family.
COMB_OUTPUT_PINS: dict[str, tuple[str, ...]] = {
    "tieh": ("Z",),
    "tiel": ("ZN",),
    "buf": ("Z",),
    "clkbuf": ("Z",),
    "dlya": ("Z",),
    "dlyb": ("Z",),
    "dlyc": ("Z",),
    "dlyd": ("Z",),
    "inv": ("ZN",),
    "clkinv": ("ZN",),
    "and2": ("Z",),
    "and3": ("Z",),
    "and4": ("Z",),
    "nand2": ("ZN",),
    "nand3": ("ZN",),
    "nand4": ("ZN",),
    "or2": ("Z",),
    "or3": ("Z",),
    "or4": ("Z",),
    "nor2": ("ZN",),
    "nor3": ("ZN",),
    "nor4": ("ZN",),
    "xor2": ("Z",),
    "xor3": ("Z",),
    "xnor2": ("ZN",),
    "xnor3": ("ZN",),
    "mux2": ("Z",),
    "mux4": ("Z",),
    "aoi21": ("ZN",),
    "aoi211": ("ZN",),
    "aoi22": ("ZN",),
    "aoi221": ("ZN",),
    "aoi222": ("ZN",),
    "aoi31": ("ZN",),
    "aoi32": ("ZN",),
    "aoi33": ("ZN",),
    "oai21": ("ZN",),
    "oai211": ("ZN",),
    "oai22": ("ZN",),
    "oai221": ("ZN",),
    "oai222": ("ZN",),
    "oai31": ("ZN",),
    "oai32": ("ZN",),
    "oai33": ("ZN",),
    "addf": ("CO", "S"),
    "addh": ("CO", "S"),
}

UNKNOWN_CANDIDATE_OUT_PINS: frozenset[str] = frozenset(
    {"Z", "ZN", "Y", "O", "OUT", "Q", "QN", "CO", "S"}
)


class AuditError(RuntimeError):
    """Raised when an SDC multicycle audit invariant is violated."""


@dataclass(frozen=True)
class CellInst:
    """Single standard-cell or macro instantiation from a gate-level netlist."""

    cell_type: str
    base_type: str
    inst_name: str
    pins: dict[str, str]


@dataclass(frozen=True)
class DffInst:
    """Sequential register instance extracted from a gate-level netlist."""

    cell: CellInst
    clk_pin: str
    clk_net: str
    d_net: str
    q_net: str | None
    qn_net: str | None
    rn_net: str | None
    setn_net: str | None

    @property
    def inst_name(self) -> str:
        return self.cell.inst_name

    @property
    def output_nets(self) -> tuple[str, ...]:
        nets: list[str] = []
        if self.q_net is not None:
            nets.append(self.q_net)
        if self.qn_net is not None:
            nets.append(self.qn_net)
        return tuple(nets)

    @property
    def primary_net(self) -> str:
        if self.q_net is not None:
            return self.q_net
        if self.qn_net is not None:
            return self.qn_net
        return self.inst_name


@dataclass(frozen=True)
class IcgInst:
    """Integrated clock gate (`icgtp*` / `icgtn*`) instance."""

    cell: CellInst
    clk_net: str
    e_net: str
    te_net: str
    q_net: str

    @property
    def inst_name(self) -> str:
        return self.cell.inst_name


@dataclass
class Netlist:
    """Parsed gate-level Verilog netlist."""

    top_module: str
    ports: set[str]
    input_ports: set[str]
    output_ports: set[str]
    assigns: dict[str, str]
    cells: list[CellInst]
    dffs: list[DffInst]
    icgs: list[IcgInst]
    comb_drivers: dict[str, tuple[CellInst, str]] = field(default_factory=dict)
    unknown_drivers: dict[str, CellInst] = field(default_factory=dict)
    dff_by_out_net: dict[str, tuple[DffInst, str]] = field(default_factory=dict)
    icg_by_out_net: dict[str, IcgInst] = field(default_factory=dict)


@dataclass(frozen=True)
class SourceSdcRules:
    """Multicycle selection and multiplier rules parsed from a source `.sdc`."""

    patterns: tuple[str, ...]
    setup: int
    hold: int
    reg_var: str


@dataclass(frozen=True)
class SignoffSdcMulticycle:
    """Expanded `set_multicycle_path` cell sets parsed from an OpenROAD signoff `.sdc`."""

    setup: int
    hold: int
    setup_from: frozenset[str]
    setup_to: frozenset[str]
    hold_from: frozenset[str]
    hold_to: frozenset[str]


@dataclass(frozen=True)
class AuditReport:
    """Structured result of a successful SDC multicycle audit."""

    mode: str
    top_module: str
    sdc_patterns: tuple[str, ...]
    clk_div_modulus: int
    clk_div_bits: int
    total_dffs: int
    matched_count: int
    unmatched_count: int
    icg_count: int
    matched_groups: dict[str, int]
    unmatched_groups: dict[str, int]
    signoff_checked: bool


def normalize_ident(raw: str) -> str:
    """Normalize a Verilog identifier to OpenSTA `get_full_name` form."""
    s = raw.strip()
    if s.startswith("\\"):
        s = s[1:]
    return s.strip()


def cell_base_type(cell_type: str) -> str:
    """Extract PDK-independent base cell family (e.g. `gf180mcu_...__aoi211_1` -> `aoi211`)."""
    short = cell_type.split("__", 1)[1] if "__" in cell_type else cell_type
    return re.sub(r"_\d+$", "", short)


def is_ignored_cell(base_type: str) -> bool:
    """Return True for physical/filler/antenna/analog blackbox cells."""
    return any(base_type.startswith(prefix) for prefix in IGNORED_CELL_PREFIXES)


def _strip_verilog_comments_and_attrs(text: str) -> str:
    """Strip `/* ... */`, `// ...`, and string-aware `(* ... *)` Verilog attributes in one pass."""
    return re.sub(
        r'//[^\n]*|/\*.*?\*/|\(\*(?:"(?:\\.|[^"\\])*"|[^*"]|\*(?!\)))*\*\)',
        " ",
        text,
        flags=re.DOTALL,
    )


def _split_verilog_statements(body: str) -> list[str]:
    """Split a Verilog module body into semicolon-delimited statements."""
    stmts: list[str] = []
    cur: list[str] = []
    in_escaped = False
    for ch in body:
        if in_escaped:
            cur.append(ch)
            if ch.isspace():
                in_escaped = False
            continue
        if ch == "\\":
            in_escaped = True
            cur.append(ch)
            continue
        if ch == ";":
            stmt = "".join(cur).strip()
            if stmt:
                stmts.append(stmt)
            cur = []
        else:
            cur.append(ch)
    tail = "".join(cur).strip()
    if tail:
        stmts.append(tail)
    return stmts


def _parse_port_decl(stmt: str, ports: set[str]) -> None:
    """Parse an `input`/`output`/`inout` declaration into scalar port names."""
    # Strip leading direction keyword and optional net type (`wire`, `reg`, `signed`).
    rest = re.sub(r"^(?:input|output|inout)\s+", "", stmt)
    rest = re.sub(r"^(?:wire|reg|tri|logic)\s+", "", rest)
    rest = re.sub(r"^signed\s+", "", rest)
    range_m = re.match(r"^\[\s*(\d+)\s*:\s*(\d+)\s*\]\s*(.*)$", rest, flags=re.DOTALL)
    msb: int | None = None
    lsb: int | None = None
    if range_m:
        msb = int(range_m.group(1))
        lsb = int(range_m.group(2))
        rest = range_m.group(3)
    for part in rest.split(","):
        name = normalize_ident(part)
        if not name:
            continue
        if msb is not None and lsb is not None:
            lo, hi = (lsb, msb) if lsb <= msb else (msb, lsb)
            for idx in range(lo, hi + 1):
                ports.add(f"{name}[{idx}]")
            ports.add(name)
        else:
            ports.add(name)


def _parse_pin_connections(pin_blob: str) -> dict[str, str]:
    """Parse `.PIN(expr), ...` connections with balanced parentheses/braces."""
    pins: dict[str, str] = {}
    i = 0
    n = len(pin_blob)
    while i < n:
        while i < n and pin_blob[i] in " \t\r\n,":
            i += 1
        if i >= n:
            break
        if pin_blob[i] != ".":
            raise AuditError(f"Expected '.' starting pin connection near: {pin_blob[i : i + 40]!r}")
        i += 1
        # Pin name
        p_start = i
        while i < n and not pin_blob[i].isspace() and pin_blob[i] != "(":
            i += 1
        pin_name = normalize_ident(pin_blob[p_start:i])
        while i < n and pin_blob[i].isspace():
            i += 1
        if i >= n or pin_blob[i] != "(":
            raise AuditError(f"Expected '(' after pin '.{pin_name}' near: {pin_blob[i : i + 40]!r}")
        i += 1
        # Scan until matching ')'
        depth = 1
        in_escaped = False
        e_start = i
        while i < n and depth > 0:
            ch = pin_blob[i]
            if in_escaped:
                if ch.isspace():
                    in_escaped = False
            elif ch == "\\":
                in_escaped = True
            elif ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    break
            i += 1
        if depth != 0:
            raise AuditError(f"Unclosed '(' in pin '.{pin_name}' connection")
        expr = pin_blob[e_start:i].strip()
        i += 1  # consume ')'
        if expr and pin_name not in PG_PINS:
            pins[pin_name] = normalize_ident(expr)
    return pins


def _parse_instantiation(stmt: str) -> CellInst:
    """Parse `<cell_type> <inst_name> ( .PIN(net), ... )`."""
    # Extract cell_type (non-escaped identifier)
    m_type = re.match(r"^([A-Za-z_][A-Za-z0-9_$]*)\s+(.*)$", stmt, flags=re.DOTALL)
    if not m_type:
        raise AuditError(f"Unrecognized Verilog statement: {stmt[:80]!r}")
    cell_type = m_type.group(1)
    rest = m_type.group(2).lstrip()
    # Extract inst_name (either escaped `\... ` or regular identifier)
    if rest.startswith("\\"):
        ws_idx = -1
        for idx, ch in enumerate(rest):
            if ch.isspace():
                ws_idx = idx
                break
        if ws_idx < 0:
            raise AuditError(f"Malformed escaped instance name in: {stmt[:80]!r}")
        inst_name = normalize_ident(rest[:ws_idx])
        rest = rest[ws_idx:].lstrip()
    else:
        m_inst = re.match(r"^([A-Za-z_][A-Za-z0-9_$]*)\s*(.*)$", rest, flags=re.DOTALL)
        if not m_inst:
            raise AuditError(f"Malformed instance name in: {stmt[:80]!r}")
        inst_name = m_inst.group(1)
        rest = m_inst.group(2).lstrip()

    if not rest.startswith("(") or not rest.endswith(")"):
        raise AuditError(f"Malformed pin list for instance '{inst_name}': {rest[:80]!r}")
    pins = _parse_pin_connections(rest[1:-1])
    return CellInst(
        cell_type=cell_type,
        base_type=cell_base_type(cell_type),
        inst_name=inst_name,
        pins=pins,
    )


def parse_verilog_netlist(path: Path, top_module: str | None = None) -> Netlist:
    """Parse a GF180MCU post-PnR Verilog netlist (`.nl.v` or `.pnl.v`)."""
    raw = path.read_text(encoding="utf-8")
    cleaned = _strip_verilog_comments_and_attrs(raw)

    modules = list(
        re.finditer(
            r"\bmodule\s+(\\[^\s]+|[A-Za-z_][A-Za-z0-9_$]*)\s*\(.*?\)\s*;(.*?)\bendmodule\b",
            cleaned,
            flags=re.DOTALL,
        )
    )
    if not modules:
        raise AuditError(f"No Verilog module found in {path}")

    selected: re.Match[str] | None = None
    if top_module is not None:
        for mod in modules:
            if normalize_ident(mod.group(1)) == top_module:
                selected = mod
                break
        if selected is None:
            found = [normalize_ident(m.group(1)) for m in modules]
            raise AuditError(f"Module '{top_module}' not found in {path} (found: {found})")
    else:
        selected = modules[-1]

    mod_name = normalize_ident(selected.group(1))
    body = selected.group(2)

    input_only_ports: set[str] = set()
    inout_ports: set[str] = set()
    output_ports: set[str] = set()
    assigns: dict[str, str] = {}
    cells: list[CellInst] = []
    dffs: list[DffInst] = []
    icgs: list[IcgInst] = []
    comb_drivers: dict[str, tuple[CellInst, str]] = {}
    unknown_cells: list[CellInst] = []
    dff_by_out_net: dict[str, tuple[DffInst, str]] = {}
    icg_by_out_net: dict[str, IcgInst] = {}
    drivers: dict[str, str] = {}

    def _register_driver(net: str, desc: str) -> None:
        if net in {"1'b0", "1'b1"}:
            raise AuditError(f"Driver {desc} cannot drive constant '{net}'")
        if net in input_only_ports:
            raise AuditError(f"Internal driver {desc} drives input-only port '{net}'")
        if net in inout_ports:
            raise AuditError(f"Internal driver {desc} drives inout port '{net}'")
        prev = drivers.get(net)
        if prev is not None:
            raise AuditError(f"Multiple drivers on net '{net}': {prev} and {desc}")
        drivers[net] = desc

    for stmt in _split_verilog_statements(body):
        first = stmt.split(None, 1)[0]
        if first == "input":
            _parse_port_decl(stmt, input_only_ports)
            continue
        if first == "inout":
            _parse_port_decl(stmt, inout_ports)
            continue
        if first == "output":
            _parse_port_decl(stmt, output_ports)
            continue
        if first in {"wire", "reg", "tri", "localparam", "parameter", "integer"}:
            continue
        if first == "supply0":
            for net in stmt[len("supply0") :].split(","):
                n = normalize_ident(net)
                if n:
                    _register_driver(n, "supply0")
                    assigns[n] = "1'b0"
            continue
        if first == "supply1":
            for net in stmt[len("supply1") :].split(","):
                n = normalize_ident(net)
                if n:
                    _register_driver(n, "supply1")
                    assigns[n] = "1'b1"
            continue
        if first == "assign":
            m_asgn = re.match(r"^assign\s+(.*?)\s*=\s*(.*)$", stmt, flags=re.DOTALL)
            if not m_asgn:
                raise AuditError(f"Malformed assign statement: {stmt!r}")
            lhs = normalize_ident(m_asgn.group(1))
            rhs = normalize_ident(m_asgn.group(2))
            _register_driver(lhs, f"assign {lhs} = {rhs}")
            assigns[lhs] = rhs
            continue

        cell = _parse_instantiation(stmt)
        cells.append(cell)
        base = cell.base_type

        if is_ignored_cell(base):
            continue

        if base.startswith("dff"):
            clk_pin = "CLK" if "CLK" in cell.pins else ("CLKN" if "CLKN" in cell.pins else "")
            if not clk_pin or "D" not in cell.pins:
                raise AuditError(
                    f"DFF '{cell.inst_name}' ({cell.cell_type}) missing CLK or D pin: {cell.pins}"
                )
            dff = DffInst(
                cell=cell,
                clk_pin=clk_pin,
                clk_net=cell.pins[clk_pin],
                d_net=cell.pins["D"],
                q_net=cell.pins.get("Q"),
                qn_net=cell.pins.get("QN"),
                rn_net=cell.pins.get("RN"),
                setn_net=cell.pins.get("SETN"),
            )
            dffs.append(dff)
            if dff.q_net is not None:
                _register_driver(dff.q_net, f"{cell.cell_type} {cell.inst_name}.Q")
                dff_by_out_net[dff.q_net] = (dff, "Q")
            if dff.qn_net is not None:
                _register_driver(dff.qn_net, f"{cell.cell_type} {cell.inst_name}.QN")
                dff_by_out_net[dff.qn_net] = (dff, "QN")
            continue

        if base.startswith("icgtp") or base.startswith("icgtn"):
            for req in ("CLK", "E", "TE", "Q"):
                if req not in cell.pins:
                    raise AuditError(
                        f"ICG '{cell.inst_name}' ({cell.cell_type}) missing pin '{req}': {cell.pins}"
                    )
            icg = IcgInst(
                cell=cell,
                clk_net=cell.pins["CLK"],
                e_net=cell.pins["E"],
                te_net=cell.pins["TE"],
                q_net=cell.pins["Q"],
            )
            icgs.append(icg)
            _register_driver(icg.q_net, f"{cell.cell_type} {cell.inst_name}.Q")
            icg_by_out_net[icg.q_net] = icg
            continue

        if base in COMB_OUTPUT_PINS:
            for out_pin in COMB_OUTPUT_PINS[base]:
                out_net = cell.pins.get(out_pin)
                if out_net is not None:
                    _register_driver(out_net, f"{cell.cell_type} {cell.inst_name}.{out_pin}")
                    comb_drivers[out_net] = (cell, out_pin)
            continue

        # Unknown logic cell: defer registering its output nets until all known drivers are
        # indexed, so any evaluated net touched by it raises an explicit AuditError.
        unknown_cells.append(cell)

    for net, desc in drivers.items():
        if net in input_only_ports:
            raise AuditError(f"Internal driver {desc} drives input-only port '{net}'")
        if net in inout_ports:
            raise AuditError(f"Internal driver {desc} drives inout port '{net}'")

    input_ports = input_only_ports | inout_ports
    ports = input_ports | output_ports

    known_driven = set(drivers) | input_ports | {"1'b0", "1'b1"}
    unknown_drivers: dict[str, CellInst] = {}
    for cell in unknown_cells:
        cand_nets = [
            net
            for pin, net in cell.pins.items()
            if pin in UNKNOWN_CANDIDATE_OUT_PINS and net not in known_driven
        ]
        if not cand_nets:
            cand_nets = [net for net in cell.pins.values() if net not in known_driven]
        for net in cand_nets:
            unknown_drivers[net] = cell

    return Netlist(
        top_module=mod_name,
        ports=ports,
        input_ports=input_ports,
        output_ports=output_ports,
        assigns=assigns,
        cells=cells,
        dffs=dffs,
        icgs=icgs,
        comb_drivers=comb_drivers,
        unknown_drivers=unknown_drivers,
        dff_by_out_net=dff_by_out_net,
        icg_by_out_net=icg_by_out_net,
    )


def _preprocess_tcl(text: str) -> str:
    """Join backslash-newline continuations and strip Tcl comment lines."""
    joined = re.sub(r"\\\r?\n", " ", text)
    lines: list[str] = []
    for line in joined.splitlines():
        if line.lstrip().startswith("#"):
            continue
        lines.append(line)
    return "\n".join(lines)


def parse_source_sdc(path: Path) -> SourceSdcRules:
    """Parse multicycle register glob patterns and setup/hold multipliers from source `.sdc`."""
    cleaned = _preprocess_tcl(path.read_text(encoding="utf-8"))

    # Extract all `string match "<pattern>" $net_name` (or braced `{<pattern>}`).
    patterns: list[str] = []
    for m in re.finditer(
        r'\bstring\s+match\s+(?:"([^"]+)"|\{([^}]+)\}|(\S+))\s+\$net_name\b',
        cleaned,
    ):
        pat = m.group(1) or m.group(2) or m.group(3)
        if pat and pat not in patterns:
            patterns.append(pat)

    if not patterns:
        raise AuditError(f"No `string match <pattern> $net_name` rules found in {path}")

    setup_val: int | None = None
    hold_val: int | None = None
    reg_var: str | None = None

    for line in cleaned.splitlines():
        s = line.strip()
        if not s.startswith("set_multicycle_path"):
            continue
        tokens = s.split()
        is_setup = "-setup" in tokens
        is_hold = "-hold" in tokens
        if not (is_setup ^ is_hold):
            raise AuditError(f"Ambiguous set_multicycle_path in {path}: {s!r}")

        if "-from" not in tokens or "-to" not in tokens:
            raise AuditError(
                f"set_multicycle_path in {path} must specify both -from and -to: {s!r}"
            )
        from_arg = tokens[tokens.index("-from") + 1]
        to_arg = tokens[tokens.index("-to") + 1]
        if not from_arg.startswith("$") or from_arg != to_arg:
            raise AuditError(
                f"set_multicycle_path in {path} must target the same register variable "
                f"for -from and -to (got -from {from_arg} -to {to_arg})"
            )
        if reg_var is None:
            reg_var = from_arg
        elif reg_var != from_arg:
            raise AuditError(f"Inconsistent register variable in {path}: {reg_var} vs {from_arg}")

        # Multiplier can appear immediately after -setup/-hold or as trailing integer.
        flag = "-setup" if is_setup else "-hold"
        flag_idx = tokens.index(flag)
        mult: int | None = None
        if flag_idx + 1 < len(tokens) and re.fullmatch(r"\d+", tokens[flag_idx + 1]):
            mult = int(tokens[flag_idx + 1])
        elif re.fullmatch(r"\d+", tokens[-1]):
            mult = int(tokens[-1])
        if mult is None:
            raise AuditError(f"Missing integer multiplier in {path}: {s!r}")

        if is_setup:
            if setup_val is not None:
                raise AuditError(f"Duplicate set_multicycle_path -setup in {path}")
            setup_val = mult
        else:
            if hold_val is not None:
                raise AuditError(f"Duplicate set_multicycle_path -hold in {path}")
            hold_val = mult

    if setup_val is None or hold_val is None or reg_var is None:
        raise AuditError(
            f"Missing set_multicycle_path -setup and/or -hold in {path} "
            f"(setup={setup_val}, hold={hold_val})"
        )
    if setup_val <= 1:
        raise AuditError(f"Expected multicycle -setup > 1 in {path}, got {setup_val}")
    if hold_val != setup_val - 1:
        raise AuditError(
            f"Expected multicycle -hold == setup - 1 ({setup_val - 1}) in {path}, got {hold_val}"
        )

    return SourceSdcRules(
        patterns=tuple(patterns),
        setup=setup_val,
        hold=hold_val,
        reg_var=reg_var,
    )


def _extract_tcl_bracket_block(text: str, start_idx: int) -> tuple[str, int]:
    """Return `(content_inside_brackets, index_after_closing_bracket)` starting at `[`."""
    if start_idx >= len(text) or text[start_idx] != "[":
        raise AuditError(
            f"Expected '[' at offset {start_idx}: {text[start_idx : start_idx + 40]!r}"
        )
    depth = 0
    i = start_idx
    while i < len(text):
        ch = text[i]
        if ch == "\\":
            i += 2
            continue
        if ch == "[":
            depth += 1
        elif ch == "]":
            depth -= 1
            if depth == 0:
                return text[start_idx + 1 : i], i + 1
        i += 1
    raise AuditError("Unclosed '[' in signoff SDC statement")


def _extract_get_cells_from_block(block: str) -> frozenset[str]:
    """Extract normalized cell instance names from a `[list [get_cells {...}] ...]` block."""
    cells: set[str] = set()
    for m in re.finditer(r"\bget_cells\s+(?:\{([^}]+)\}|\"([^\"]+)\"|([^\s\]]+))", block):
        raw = m.group(1) or m.group(2) or m.group(3)
        if raw is not None:
            # OpenROAD escapes Tcl metacharacters like `\[` / `\]` inside `{...}` or bare tokens.
            unescaped = raw.replace("\\[", "[").replace("\\]", "]")
            cells.add(normalize_ident(unescaped))
    return frozenset(cells)


def parse_signoff_sdc(path: Path) -> SignoffSdcMulticycle:
    """Parse OpenROAD's expanded `set_multicycle_path` statements from a signoff `.sdc`."""
    cleaned = _preprocess_tcl(path.read_text(encoding="utf-8"))

    setup_val: int | None = None
    hold_val: int | None = None
    setup_from: frozenset[str] | None = None
    setup_to: frozenset[str] | None = None
    hold_from: frozenset[str] | None = None
    hold_to: frozenset[str] | None = None

    for line in cleaned.splitlines():
        s = line.strip()
        if not s.startswith("set_multicycle_path"):
            continue
        is_setup = bool(re.search(r"(?:^|\s)-setup(?:\s|$)", s))
        is_hold = bool(re.search(r"(?:^|\s)-hold(?:\s|$)", s))
        if not (is_setup ^ is_hold):
            raise AuditError(f"Ambiguous set_multicycle_path in signoff SDC {path}: {s[:120]!r}")

        from_m = re.search(r"(?:^|\s)-from\s+\[", s)
        to_m = re.search(r"(?:^|\s)-to\s+\[", s)
        if not from_m or not to_m:
            raise AuditError(
                f"Expected expanded `-from [...]` and `-to [...]` in signoff SDC {path}: {s[:120]!r}"
            )

        from_block, _ = _extract_tcl_bracket_block(s, from_m.end() - 1)
        to_block, after_to = _extract_tcl_bracket_block(s, to_m.end() - 1)
        from_cells = _extract_get_cells_from_block(from_block)
        to_cells = _extract_get_cells_from_block(to_block)

        # Multiplier may appear after -setup/-hold OR after `-to [...]`.
        flag = "-setup" if is_setup else "-hold"
        m_flag = re.search(rf"{flag}\s+(\d+)\b", s)
        m_tail = re.search(r"\b(\d+)\s*$", s[after_to:])
        mult_str = m_flag.group(1) if m_flag else (m_tail.group(1) if m_tail else None)
        if mult_str is None:
            raise AuditError(f"Missing multiplier in signoff SDC {path}: {s[:120]!r}")
        mult = int(mult_str)

        if is_setup:
            if setup_val is not None:
                raise AuditError(f"Duplicate set_multicycle_path -setup in signoff SDC {path}")
            setup_val = mult
            setup_from = from_cells
            setup_to = to_cells
        else:
            if hold_val is not None:
                raise AuditError(f"Duplicate set_multicycle_path -hold in signoff SDC {path}")
            hold_val = mult
            hold_from = from_cells
            hold_to = to_cells

    if (
        setup_val is None
        or hold_val is None
        or setup_from is None
        or setup_to is None
        or hold_from is None
        or hold_to is None
    ):
        raise AuditError(
            f"Signoff SDC {path} missing expanded -setup and/or -hold set_multicycle_path"
        )

    return SignoffSdcMulticycle(
        setup=setup_val,
        hold=hold_val,
        setup_from=setup_from,
        setup_to=setup_to,
        hold_from=hold_from,
        hold_to=hold_to,
    )


# ---------------------------------------------------------------------------
# Bit-parallel dual-rail 3-valued (Kleene) logic evaluator
# ---------------------------------------------------------------------------
# Each vector of width `W` (mask `M = (1 << W) - 1`) is a tuple `(v0, v1)`:
#   bit i of v0 == 1  <=>  lane i can be 0
#   bit i of v1 == 1  <=>  lane i can be 1
# Encodings per lane:
#   0 -> (1, 0)    1 -> (0, 1)    X -> (1, 1)

KleeneVec = tuple[int, int]


def _k_not(a: KleeneVec) -> KleeneVec:
    return (a[1], a[0])


def _k_and(a: KleeneVec, b: KleeneVec) -> KleeneVec:
    return (a[0] | b[0], a[1] & b[1])


def _k_or(a: KleeneVec, b: KleeneVec) -> KleeneVec:
    return (a[0] & b[0], a[1] | b[1])


def _k_xor(a: KleeneVec, b: KleeneVec) -> KleeneVec:
    return ((a[0] & b[0]) | (a[1] & b[1]), (a[0] & b[1]) | (a[1] & b[0]))


def _k_and_all(*vals: KleeneVec) -> KleeneVec:
    acc = vals[0]
    for v in vals[1:]:
        acc = (acc[0] | v[0], acc[1] & v[1])
    return acc


def _k_or_all(*vals: KleeneVec) -> KleeneVec:
    acc = vals[0]
    for v in vals[1:]:
        acc = (acc[0] & v[0], acc[1] | v[1])
    return acc


def _k_mux2(i0: KleeneVec, i1: KleeneVec, s: KleeneVec) -> KleeneVec:
    # Consensus-exact Kleene 2:1 mux: if S=X and I0==I1==c, output is c (not X).
    return ((s[0] & i0[0]) | (s[1] & i1[0]), (s[0] & i0[1]) | (s[1] & i1[1]))


def _k_maj3(a: KleeneVec, b: KleeneVec, c: KleeneVec) -> KleeneVec:
    return (
        (a[0] & b[0]) | (a[0] & c[0]) | (b[0] & c[0]),
        (a[1] & b[1]) | (a[1] & c[1]) | (b[1] & c[1]),
    )


class KleeneEvaluator:
    """Memoized bit-parallel 3-valued evaluator over a parsed GF180MCU `Netlist`."""

    def __init__(
        self,
        netlist: Netlist,
        width: int,
        net_overrides: dict[str, KleeneVec],
        base_memo: dict[str, KleeneVec] | None = None,
    ) -> None:
        self.netlist = netlist
        self.width = width
        self.mask = (1 << width) - 1
        self.val_0: KleeneVec = (self.mask, 0)
        self.val_1: KleeneVec = (0, self.mask)
        self.val_x: KleeneVec = (self.mask, self.mask)
        self.overrides = net_overrides
        self.base_memo = base_memo
        self.memo: dict[str, KleeneVec] = {}
        self._visiting: set[str] = set()

    def eval_net(self, net: str) -> KleeneVec:
        if net in self.overrides:
            return self.overrides[net]
        if net in self.memo:
            return self.memo[net]
        if self.base_memo is not None and net in self.base_memo:
            # Sound reuse: a net already proven deterministic across all lanes under
            # strictly weaker (more-X) assumptions cannot change when an X is refined.
            bv0, bv1 = self.base_memo[net]
            if (bv0 & bv1) == 0:
                return (bv0, bv1)

        if net == "1'b0":
            return self.val_0
        if net == "1'b1":
            return self.val_1
        if net in self.netlist.dff_by_out_net or net in self.netlist.icg_by_out_net:
            return self.val_x

        if net in self._visiting:
            raise AuditError(f"Combinational cycle detected involving net '{net}'")
        self._visiting.add(net)
        try:
            if net in self.netlist.assigns:
                res = self.eval_net(self.netlist.assigns[net])
            elif net in self.netlist.comb_drivers:
                cell, out_pin = self.netlist.comb_drivers[net]
                res = self._eval_cell(cell, out_pin)
            elif net in self.netlist.unknown_drivers:
                bad = self.netlist.unknown_drivers[net]
                raise AuditError(
                    f"Unknown logic cell '{bad.cell_type}' (instance '{bad.inst_name}') "
                    f"encountered while evaluating net '{net}'"
                )
            elif net in self.netlist.input_ports:
                res = self.val_x
            else:
                res = self.val_x
        finally:
            self._visiting.remove(net)

        self.memo[net] = res
        return res

    def _pin(self, cell: CellInst, pin_name: str) -> KleeneVec:
        net = cell.pins.get(pin_name)
        if net is None:
            raise AuditError(
                f"Cell '{cell.inst_name}' ({cell.cell_type}) missing expected pin '{pin_name}'"
            )
        return self.eval_net(net)

    def _eval_cell(self, cell: CellInst, out_pin: str) -> KleeneVec:
        b = cell.base_type
        if b == "tieh":
            return self.val_1
        if b == "tiel":
            return self.val_0
        if b in {"buf", "clkbuf", "dlya", "dlyb", "dlyc", "dlyd"}:
            return self._pin(cell, "I")
        if b in {"inv", "clkinv"}:
            return _k_not(self._pin(cell, "I"))
        if b == "and2":
            return _k_and(self._pin(cell, "A1"), self._pin(cell, "A2"))
        if b == "and3":
            return _k_and_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
        if b == "and4":
            return _k_and_all(
                self._pin(cell, "A1"),
                self._pin(cell, "A2"),
                self._pin(cell, "A3"),
                self._pin(cell, "A4"),
            )
        if b == "nand2":
            return _k_not(_k_and(self._pin(cell, "A1"), self._pin(cell, "A2")))
        if b == "nand3":
            return _k_not(
                _k_and_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
            )
        if b == "nand4":
            return _k_not(
                _k_and_all(
                    self._pin(cell, "A1"),
                    self._pin(cell, "A2"),
                    self._pin(cell, "A3"),
                    self._pin(cell, "A4"),
                )
            )
        if b == "or2":
            return _k_or(self._pin(cell, "A1"), self._pin(cell, "A2"))
        if b == "or3":
            return _k_or_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
        if b == "or4":
            return _k_or_all(
                self._pin(cell, "A1"),
                self._pin(cell, "A2"),
                self._pin(cell, "A3"),
                self._pin(cell, "A4"),
            )
        if b == "nor2":
            return _k_not(_k_or(self._pin(cell, "A1"), self._pin(cell, "A2")))
        if b == "nor3":
            return _k_not(
                _k_or_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
            )
        if b == "nor4":
            return _k_not(
                _k_or_all(
                    self._pin(cell, "A1"),
                    self._pin(cell, "A2"),
                    self._pin(cell, "A3"),
                    self._pin(cell, "A4"),
                )
            )
        if b == "xor2":
            return _k_xor(self._pin(cell, "A1"), self._pin(cell, "A2"))
        if b == "xor3":
            return _k_xor(
                _k_xor(self._pin(cell, "A1"), self._pin(cell, "A2")), self._pin(cell, "A3")
            )
        if b == "xnor2":
            return _k_not(_k_xor(self._pin(cell, "A1"), self._pin(cell, "A2")))
        if b == "xnor3":
            return _k_not(
                _k_xor(_k_xor(self._pin(cell, "A1"), self._pin(cell, "A2")), self._pin(cell, "A3"))
            )
        if b == "mux2":
            return _k_mux2(self._pin(cell, "I0"), self._pin(cell, "I1"), self._pin(cell, "S"))
        if b == "mux4":
            s0 = self._pin(cell, "S0")
            s1 = self._pin(cell, "S1")
            lo = _k_mux2(self._pin(cell, "I0"), self._pin(cell, "I1"), s0)
            hi = _k_mux2(self._pin(cell, "I2"), self._pin(cell, "I3"), s0)
            return _k_mux2(lo, hi, s1)
        if b == "aoi21":
            a = _k_and(self._pin(cell, "A1"), self._pin(cell, "A2"))
            return _k_not(_k_or(a, self._pin(cell, "B")))
        if b == "aoi211":
            a = _k_and(self._pin(cell, "A1"), self._pin(cell, "A2"))
            return _k_not(_k_or_all(a, self._pin(cell, "B"), self._pin(cell, "C")))
        if b == "aoi22":
            a = _k_and(self._pin(cell, "A1"), self._pin(cell, "A2"))
            bb = _k_and(self._pin(cell, "B1"), self._pin(cell, "B2"))
            return _k_not(_k_or(a, bb))
        if b == "aoi221":
            a = _k_and(self._pin(cell, "A1"), self._pin(cell, "A2"))
            bb = _k_and(self._pin(cell, "B1"), self._pin(cell, "B2"))
            return _k_not(_k_or_all(a, bb, self._pin(cell, "C")))
        if b == "aoi222":
            a = _k_and(self._pin(cell, "A1"), self._pin(cell, "A2"))
            bb = _k_and(self._pin(cell, "B1"), self._pin(cell, "B2"))
            cc = _k_and(self._pin(cell, "C1"), self._pin(cell, "C2"))
            return _k_not(_k_or_all(a, bb, cc))
        if b == "aoi31":
            a = _k_and_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
            return _k_not(_k_or(a, self._pin(cell, "B")))
        if b == "aoi32":
            a = _k_and_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
            bb = _k_and(self._pin(cell, "B1"), self._pin(cell, "B2"))
            return _k_not(_k_or(a, bb))
        if b == "aoi33":
            a = _k_and_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
            bb = _k_and_all(self._pin(cell, "B1"), self._pin(cell, "B2"), self._pin(cell, "B3"))
            return _k_not(_k_or(a, bb))
        if b == "oai21":
            a = _k_or(self._pin(cell, "A1"), self._pin(cell, "A2"))
            return _k_not(_k_and(a, self._pin(cell, "B")))
        if b == "oai211":
            a = _k_or(self._pin(cell, "A1"), self._pin(cell, "A2"))
            return _k_not(_k_and_all(a, self._pin(cell, "B"), self._pin(cell, "C")))
        if b == "oai22":
            a = _k_or(self._pin(cell, "A1"), self._pin(cell, "A2"))
            bb = _k_or(self._pin(cell, "B1"), self._pin(cell, "B2"))
            return _k_not(_k_and(a, bb))
        if b == "oai221":
            a = _k_or(self._pin(cell, "A1"), self._pin(cell, "A2"))
            bb = _k_or(self._pin(cell, "B1"), self._pin(cell, "B2"))
            return _k_not(_k_and_all(a, bb, self._pin(cell, "C")))
        if b == "oai222":
            a = _k_or(self._pin(cell, "A1"), self._pin(cell, "A2"))
            bb = _k_or(self._pin(cell, "B1"), self._pin(cell, "B2"))
            cc = _k_or(self._pin(cell, "C1"), self._pin(cell, "C2"))
            return _k_not(_k_and_all(a, bb, cc))
        if b == "oai31":
            a = _k_or_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
            return _k_not(_k_and(a, self._pin(cell, "B")))
        if b == "oai32":
            a = _k_or_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
            bb = _k_or(self._pin(cell, "B1"), self._pin(cell, "B2"))
            return _k_not(_k_and(a, bb))
        if b == "oai33":
            a = _k_or_all(self._pin(cell, "A1"), self._pin(cell, "A2"), self._pin(cell, "A3"))
            bb = _k_or_all(self._pin(cell, "B1"), self._pin(cell, "B2"), self._pin(cell, "B3"))
            return _k_not(_k_and(a, bb))
        if b == "addf":
            a = self._pin(cell, "A")
            bb = self._pin(cell, "B")
            ci = self._pin(cell, "CI")
            if out_pin == "S":
                return _k_xor(_k_xor(a, bb), ci)
            if out_pin == "CO":
                return _k_maj3(a, bb, ci)
        if b == "addh":
            a = self._pin(cell, "A")
            bb = self._pin(cell, "B")
            if out_pin == "S":
                return _k_xor(a, bb)
            if out_pin == "CO":
                return _k_and(a, bb)
        raise AuditError(
            f"Unsupported combinational cell '{cell.cell_type}' pin '{out_pin}' "
            f"(instance '{cell.inst_name}')"
        )


# ---------------------------------------------------------------------------
# Structural audit passes
# ---------------------------------------------------------------------------


def _trace_clock_root(netlist: Netlist, start_net: str) -> tuple[str, str, bool]:
    """Trace a clock net backward through pure clock buffers/inverters & assigns.

    Returns `(kind, name, inverted)` where `inverted` is True iff an odd number of
    inverters (`clkinv`/`inv`) lie between the root and `start_net`.
    """
    cur = start_net
    inverted = False
    seen: set[str] = set()
    while True:
        if cur in seen:
            raise AuditError(f"Clock tree cycle detected at net '{cur}'")
        seen.add(cur)

        if cur in netlist.icg_by_out_net:
            return ("icg", netlist.icg_by_out_net[cur].inst_name, inverted)
        if cur in netlist.assigns:
            cur = netlist.assigns[cur]
            continue
        if cur in netlist.comb_drivers:
            cell, _ = netlist.comb_drivers[cur]
            if cell.base_type in CLK_TREE_CELLS and "I" in cell.pins:
                if cell.base_type in CLK_INV_CELLS:
                    inverted = not inverted
                cur = cell.pins["I"]
                continue
            return ("cell", f"{cell.cell_type}:{cell.inst_name}", inverted)
        if cur in netlist.dff_by_out_net:
            dff, pin = netlist.dff_by_out_net[cur]
            return ("dff", f"{dff.inst_name}.{pin}", inverted)
        if cur in netlist.unknown_drivers:
            bad = netlist.unknown_drivers[cur]
            raise AuditError(
                f"Unknown cell '{bad.cell_type}' (instance '{bad.inst_name}') in clock tree of '{start_net}'"
            )
        if cur in netlist.input_ports:
            return ("port", cur, inverted)
        return ("unknown", cur, inverted)


def _match_sdc_dffs(
    netlist: Netlist, patterns: tuple[str, ...]
) -> tuple[list[DffInst], list[DffInst]]:
    """Classify all DFFs into `(matched, unmatched)` using OpenSTA output-pin glob semantics."""
    matched: list[DffInst] = []
    unmatched: list[DffInst] = []
    for dff in netlist.dffs:
        is_match = any(fnmatch.fnmatchcase(net, pat) for net in dff.output_nets for pat in patterns)
        if is_match:
            matched.append(dff)
        else:
            unmatched.append(dff)
    return matched, unmatched


def _find_clk_div_counter(netlist: Netlist) -> list[tuple[DffInst, str]]:
    """Locate `u_clk_div` counter FFs indexed by bit `0..k-1`, returning `(dff, out_pin)`."""
    by_bit: dict[int, tuple[DffInst, str]] = {}
    pat = re.compile(r"u_clk_div.*cnt\[(\d+)\]$")
    for dff in netlist.dffs:
        for pin_name, net in (("Q", dff.q_net), ("QN", dff.qn_net)):
            if net is None:
                continue
            m = pat.search(net)
            if m:
                bit = int(m.group(1))
                if bit in by_bit and by_bit[bit][0].inst_name != dff.inst_name:
                    raise AuditError(
                        f"Duplicate u_clk_div counter FF for bit {bit}: "
                        f"{by_bit[bit][0].inst_name} and {dff.inst_name}"
                    )
                by_bit[bit] = (dff, pin_name)
                break
    if not by_bit:
        raise AuditError("Could not locate any u_clk_div counter FFs (*u_clk_div*cnt[i])")
    k = max(by_bit) + 1
    missing = [b for b in range(k) if b not in by_bit]
    if missing:
        raise AuditError(
            f"Non-contiguous u_clk_div counter bits: missing {missing} (found {sorted(by_bit)})"
        )
    return [by_bit[b] for b in range(k)]


def _counter_bit_overrides(
    cnt_ffs: list[tuple[DffInst, str]], states: range
) -> dict[str, KleeneVec]:
    """Build dual-rail Kleene vectors encoding `cnt == c` on lane `idx` for `c in states`."""
    overrides: dict[str, KleeneVec] = {}
    for bit, (dff, active_pin) in enumerate(cnt_ffs):
        v0 = 0
        v1 = 0
        for lane, c in enumerate(states):
            if (c >> bit) & 1:
                v1 |= 1 << lane
            else:
                v0 |= 1 << lane
        if active_pin == "Q":
            if dff.q_net is not None:
                overrides[dff.q_net] = (v0, v1)
            if dff.qn_net is not None:
                overrides[dff.qn_net] = (v1, v0)
        else:
            if dff.qn_net is not None:
                overrides[dff.qn_net] = (v0, v1)
            if dff.q_net is not None:
                overrides[dff.q_net] = (v1, v0)
    return overrides


def _set_dff_override(
    base: dict[str, KleeneVec], dff: DffInst, val: int, mask: int
) -> dict[str, KleeneVec]:
    """Return a shallow copy of `base` overriding only `dff`'s output pin(s) to `val` (0 or 1)."""
    out = dict(base)
    q_vec = (mask, 0) if val == 0 else (0, mask)
    qn_vec = (0, mask) if val == 0 else (mask, 0)
    if dff.q_net is not None:
        out[dff.q_net] = q_vec
    if dff.qn_net is not None:
        out[dff.qn_net] = qn_vec
    return out


def _prove_clk_div_modulo_n(
    netlist: Netlist,
    cnt_ffs: list[tuple[DffInst, str]],
    modulus: int,
    mode: str,
    clk_port: str,
    rst_n_port: str,
    ena_port: str,
) -> None:
    """Prove `u_clk_div` counts deterministically `c -> (c + 1) % modulus` for all `c in 0..modulus-1`."""
    k = len(cnt_ffs)
    if modulus > (1 << k):
        raise AuditError(
            f"SDC setup multiplier ({modulus}) exceeds {k}-bit u_clk_div range (max {1 << k})"
        )

    for bit, (dff, _) in enumerate(cnt_ffs):
        root = _trace_clock_root(netlist, dff.clk_net)
        if dff.clk_pin != "CLK" or root != ("port", clk_port, False):
            raise AuditError(
                f"u_clk_div counter FF bit {bit} ('{dff.inst_name}') clock polarity/root invalid: "
                f"pin={dff.clk_pin}, root={root}, expected pin='CLK', root=('port', '{clk_port}', False)"
            )

    all_n = (1 << modulus) - 1
    overrides = _counter_bit_overrides(cnt_ffs, range(modulus))
    if rst_n_port not in netlist.input_ports:
        raise AuditError(f"Reset port '{rst_n_port}' not found in module '{netlist.top_module}'")
    overrides[rst_n_port] = (0, all_n)
    if mode == "icg":
        if ena_port not in netlist.input_ports:
            raise AuditError(f"Enable port '{ena_port}' not found in module '{netlist.top_module}'")
        overrides[ena_port] = (0, all_n)

    ev = KleeneEvaluator(netlist, modulus, overrides)

    for bit, (dff, _) in enumerate(cnt_ffs):
        if dff.rn_net is not None and ev.eval_net(dff.rn_net) != (0, all_n):
            raise AuditError(
                f"u_clk_div counter FF bit {bit} ('{dff.inst_name}') async RN is not inactive (1) "
                f"when {rst_n_port}=1"
            )
        if dff.setn_net is not None and ev.eval_net(dff.setn_net) != (0, all_n):
            raise AuditError(
                f"u_clk_div counter FF bit {bit} ('{dff.inst_name}') async SETN is not inactive (1) "
                f"when {rst_n_port}=1"
            )

    d_vecs = [ev.eval_net(dff.d_net) for dff, _ in cnt_ffs]
    for c in range(modulus):
        expected = (c + 1) % modulus
        actual = 0
        x_bits: list[int] = []
        for bit, ((dff, active_pin), (v0, v1)) in enumerate(zip(cnt_ffs, d_vecs, strict=True)):
            b0 = (v0 >> c) & 1
            b1 = (v1 >> c) & 1
            if b0 and b1:
                x_bits.append(bit)
            else:
                bit_val = 1 if b1 else 0
                if active_pin == "QN":
                    bit_val ^= 1
                actual |= bit_val << bit
        if x_bits:
            raise AuditError(
                f"u_clk_div next-state is non-deterministic (X on bits {x_bits}) at cnt={c} "
                f"(expected next={expected})"
            )
        if actual != expected:
            raise AuditError(
                f"u_clk_div modulus mismatch at cnt={c}: got cnt_next={actual}, "
                f"expected {(c + 1) % modulus} (SDC setup={modulus})"
            )


def _failing_lanes(mask_bits: int, limit: int = 8) -> list[int]:
    lanes: list[int] = []
    m = mask_bits
    while m and len(lanes) < limit:
        lsb = m & -m
        lanes.append(lsb.bit_length() - 1)
        m ^= lsb
    return lanes


def _audit_enable_mode(
    netlist: Netlist,
    matched: list[DffInst],
    unmatched: list[DffInst],
    cnt_ffs: list[tuple[DffInst, str]],
    modulus: int,
    clk_port: str,
    rst_n_port: str,
) -> None:
    """Prove every matched FF holds `D == Q` across all `c in 0..modulus-2` and is live at `modulus-1`."""
    non_tick = modulus - 1
    all_m = (1 << non_tick) - 1

    base_overrides = _counter_bit_overrides(cnt_ffs, range(non_tick))
    base_overrides[rst_n_port] = (0, all_m)
    base_ev = KleeneEvaluator(netlist, non_tick, base_overrides)

    # Pre-evaluate every matched FF's D/RN/SETN once under Pass 1 to populate deterministic memo.
    for dff in matched:
        root = _trace_clock_root(netlist, dff.clk_net)
        if dff.clk_pin != "CLK" or root != ("port", clk_port, False):
            raise AuditError(
                f"Matched FF '{dff.inst_name}' ({dff.primary_net}) clock polarity/root invalid: "
                f"pin={dff.clk_pin}, root={root}, expected pin='CLK', root=('port', '{clk_port}', False)"
            )
        if dff.rn_net is not None:
            rn_val = base_ev.eval_net(dff.rn_net)
            if rn_val != (0, all_m):
                bad = _failing_lanes(rn_val[0])
                raise AuditError(
                    f"Matched FF '{dff.inst_name}' ({dff.primary_net}) async RN can assert on "
                    f"non-tick counter states {bad}"
                )
        if dff.setn_net is not None:
            setn_val = base_ev.eval_net(dff.setn_net)
            if setn_val != (0, all_m):
                bad = _failing_lanes(setn_val[0])
                raise AuditError(
                    f"Matched FF '{dff.inst_name}' ({dff.primary_net}) async SETN can assert on "
                    f"non-tick counter states {bad}"
                )
        base_ev.eval_net(dff.d_net)

    # Pass 2: verify D == Q for Q=0 and Q=1 across all c in 0..modulus-2.
    for dff in matched:
        ev0 = KleeneEvaluator(
            netlist, non_tick, _set_dff_override(base_overrides, dff, 0, all_m), base_ev.memo
        )
        d0 = ev0.eval_net(dff.d_net)
        if d0 != (all_m, 0):
            bad = _failing_lanes(d0[1])
            raise AuditError(
                f"Matched FF '{dff.inst_name}' ({dff.primary_net}) fails D==Q hold proof when Q=0 "
                f"on non-tick counter states {bad} (possible accidental 1-cycle FF or enable leak)"
            )
        ev1 = KleeneEvaluator(
            netlist, non_tick, _set_dff_override(base_overrides, dff, 1, all_m), base_ev.memo
        )
        d1 = ev1.eval_net(dff.d_net)
        if d1 != (0, all_m):
            bad = _failing_lanes(d1[0])
            raise AuditError(
                f"Matched FF '{dff.inst_name}' ({dff.primary_net}) fails D==Q hold proof when Q=1 "
                f"on non-tick counter states {bad} (possible accidental 1-cycle FF or enable leak)"
            )

    # Liveness sanity check at c == modulus - 1: matched FFs must NOT be permanently stuck-held.
    tick_overrides = _counter_bit_overrides(cnt_ffs, range(modulus - 1, modulus))
    tick_overrides[rst_n_port] = (0, 1)
    tick_base_ev = KleeneEvaluator(netlist, 1, tick_overrides)
    for dff in matched:
        tick_base_ev.eval_net(dff.d_net)
    stuck: list[str] = []
    for dff in matched:
        ev0 = KleeneEvaluator(
            netlist, 1, _set_dff_override(tick_overrides, dff, 0, 1), tick_base_ev.memo
        )
        ev1 = KleeneEvaluator(
            netlist, 1, _set_dff_override(tick_overrides, dff, 1, 1), tick_base_ev.memo
        )
        if ev0.eval_net(dff.d_net) == (1, 0) and ev1.eval_net(dff.d_net) == (0, 1):
            stuck.append(f"{dff.inst_name} ({dff.primary_net})")
    if stuck:
        raise AuditError(
            f"{len(stuck)} matched FF(s) remain stuck-held (D==Q) even at tick state "
            f"cnt={modulus - 1}: {stuck[:8]}"
        )

    # Unmatched non-clk_div FFs must NOT be tick-gated (catches renamed u_megabytebeat FFs
    # silently missed by the SDC glob patterns).
    cnt_inst_names = {dff.inst_name for dff, _ in cnt_ffs}
    missed_tick_gated: list[str] = []
    for dff in unmatched:
        root = _trace_clock_root(netlist, dff.clk_net)
        if dff.clk_pin != "CLK" or root != ("port", clk_port, False):
            raise AuditError(
                f"Unmatched FF '{dff.inst_name}' ({dff.primary_net}) clock polarity/root invalid: "
                f"pin={dff.clk_pin}, root={root}, expected pin='CLK', root=('port', '{clk_port}', False)"
            )
        if dff.inst_name in cnt_inst_names:
            continue
        ev0 = KleeneEvaluator(
            netlist, non_tick, _set_dff_override(base_overrides, dff, 0, all_m), base_ev.memo
        )
        if ev0.eval_net(dff.d_net) != (all_m, 0):
            continue
        ev1 = KleeneEvaluator(
            netlist, non_tick, _set_dff_override(base_overrides, dff, 1, all_m), base_ev.memo
        )
        if ev1.eval_net(dff.d_net) == (0, all_m):
            missed_tick_gated.append(f"{dff.inst_name} ({dff.primary_net})")

    if missed_tick_gated:
        raise AuditError(
            f"{len(missed_tick_gated)} unmatched non-clk_div FF(s) are strictly tick-gated "
            f"(D==Q for all cnt in 0..{modulus - 2}) but missed by SDC patterns: "
            f"{missed_tick_gated[:8]}"
        )


def _audit_icg_mode(
    netlist: Netlist,
    matched: list[DffInst],
    unmatched: list[DffInst],
    cnt_ffs: list[tuple[DffInst, str]],
    modulus: int,
    clk_port: str,
    rst_n_port: str,
    ena_port: str,
) -> None:
    """Prove single `icgtp*` gating (`E == (cnt == N-1)`) and strict CLK-tree bijection."""
    if len(netlist.icgs) != 1:
        raise AuditError(
            f"ICG mode requires exactly 1 ICG cell, found {len(netlist.icgs)}: "
            f"{[i.inst_name for i in netlist.icgs]}"
        )
    icg = netlist.icgs[0]
    if not icg.cell.base_type.startswith("icgtp"):
        raise AuditError(
            f"Expected rising-edge ICG (icgtp*), found '{icg.cell.cell_type}' ({icg.inst_name})"
        )

    icg_clk_root = _trace_clock_root(netlist, icg.clk_net)
    if icg_clk_root != ("port", clk_port, False):
        raise AuditError(
            f"ICG '{icg.inst_name}' CLK pin traces to {icg_clk_root}, "
            f"expected ('port', '{clk_port}', False)"
        )

    # Verify TE == 0 unconditionally (all inputs & FFs = X).
    te_ev = KleeneEvaluator(netlist, 1, {})
    te_val = te_ev.eval_net(icg.te_net)
    if te_val != (1, 0):
        raise AuditError(
            f"ICG '{icg.inst_name}' TE pin is not deterministically 0 (got dual-rail {te_val})"
        )

    # Verify E == 0 for c in 0..N-2 and E == 1 for c == N-1 under rst_n=1, ena=1.
    all_n = (1 << modulus) - 1
    overrides = _counter_bit_overrides(cnt_ffs, range(modulus))
    overrides[rst_n_port] = (0, all_n)
    overrides[ena_port] = (0, all_n)
    e_ev = KleeneEvaluator(netlist, modulus, overrides)
    e_val = e_ev.eval_net(icg.e_net)
    exp_v0 = (1 << (modulus - 1)) - 1
    exp_v1 = 1 << (modulus - 1)
    if e_val != (exp_v0, exp_v1):
        bad_non_tick = _failing_lanes(e_val[1] & exp_v0)
        tick_ok = ((e_val[0] >> (modulus - 1)) & 1 == 0) and ((e_val[1] >> (modulus - 1)) & 1 == 1)
        raise AuditError(
            f"ICG '{icg.inst_name}' E pin violates tick-gating under {rst_n_port}=1, {ena_port}=1: "
            f"non-tick leak states={bad_non_tick}, tick_state(c={modulus - 1})_is_1={tick_ok}"
        )

    # Verify standby gating: under rst_n=1, ena=0 (and ena_q=0 if present), E == 0.
    standby_overrides: dict[str, KleeneVec] = {
        rst_n_port: (0, 1),
        ena_port: (1, 0),
    }
    for dff in netlist.dffs:
        if any(net == "ena_q" or net.endswith(".ena_q") for net in dff.output_nets):
            standby_overrides = _set_dff_override(standby_overrides, dff, 0, 1)
    standby_ev = KleeneEvaluator(netlist, 1, standby_overrides)
    standby_e = standby_ev.eval_net(icg.e_net)
    if standby_e != (1, 0):
        raise AuditError(
            f"ICG '{icg.inst_name}' E pin leaks in standby ({rst_n_port}=1, {ena_port}=0, ena_q=0): "
            f"got dual-rail {standby_e}, expected (1, 0)"
        )

    # Strict CLK-tree bijection:
    #   100% of matched FFs trace CLK -> ('icg', icg.inst_name)
    #   100% of unmatched FFs trace CLK -> ('port', clk_port)
    bad_matched: list[str] = []
    for dff in matched:
        root = _trace_clock_root(netlist, dff.clk_net)
        if dff.clk_pin != "CLK" or root != ("icg", icg.inst_name, False):
            bad_matched.append(
                f"{dff.inst_name} ({dff.primary_net}) -> pin={dff.clk_pin}, root={root}"
            )
    if bad_matched:
        raise AuditError(
            f"{len(bad_matched)} SDC-matched FF(s) are NOT clocked by ICG '{icg.inst_name}' "
            f"(rising-edge): {bad_matched[:8]}"
        )

    # Async RN/SETN bypass gclk: verify both remain deterministically inactive (1) across
    # all counter states cnt=0..modulus-1 under rst_n=1, ena=1.
    for dff in matched:
        if dff.rn_net is not None:
            rn_val = e_ev.eval_net(dff.rn_net)
            if rn_val != (0, all_n):
                bad = _failing_lanes(rn_val[0])
                raise AuditError(
                    f"Matched FF '{dff.inst_name}' ({dff.primary_net}) async RN can assert "
                    f"under {rst_n_port}=1, {ena_port}=1 on counter states {bad}"
                )
        if dff.setn_net is not None:
            setn_val = e_ev.eval_net(dff.setn_net)
            if setn_val != (0, all_n):
                bad = _failing_lanes(setn_val[0])
                raise AuditError(
                    f"Matched FF '{dff.inst_name}' ({dff.primary_net}) async SETN can assert "
                    f"under {rst_n_port}=1, {ena_port}=1 on counter states {bad}"
                )

    bad_unmatched: list[str] = []
    for dff in unmatched:
        root = _trace_clock_root(netlist, dff.clk_net)
        if dff.clk_pin != "CLK" or root != ("port", clk_port, False):
            bad_unmatched.append(
                f"{dff.inst_name} ({dff.primary_net}) -> pin={dff.clk_pin}, root={root}"
            )
    if bad_unmatched:
        raise AuditError(
            f"{len(bad_unmatched)} unmatched FF(s) are NOT clocked by primary port '{clk_port}' "
            f"(rising-edge; possible gclk FF missed by SDC regex or clock inversion): "
            f"{bad_unmatched[:8]}"
        )


def _group_label(net: str) -> str:
    """Summarize a register output net into a readable hierarchy prefix for reporting."""
    base = re.sub(r"\[\d+\]$", "", net)
    if "." in base:
        return base.split(".", 1)[0]
    return base


def audit_sdc_multicycle(
    netlist_path: Path,
    sdc_path: Path,
    mode: str = "auto",
    signoff_sdc_path: Path | None = None,
    clk_port: str = "clk",
    rst_n_port: str = "rst_n",
    ena_port: str = "ena",
    top_module: str | None = None,
) -> AuditReport:
    """Run the complete structural & Boolean 250-cycle multicycle SDC audit."""
    sys.setrecursionlimit(max(sys.getrecursionlimit(), 4096))

    sdc = parse_source_sdc(sdc_path)
    netlist = parse_verilog_netlist(netlist_path, top_module=top_module)

    if not netlist.dffs:
        raise AuditError(f"No DFF sequential cells found in {netlist_path}")

    resolved_mode = mode
    if resolved_mode == "auto":
        resolved_mode = "icg" if netlist.icgs else "enable"
    if resolved_mode not in {"enable", "icg"}:
        raise AuditError(f"Invalid mode '{mode}': expected 'auto', 'enable', or 'icg'")

    matched, unmatched = _match_sdc_dffs(netlist, sdc.patterns)
    if not matched:
        raise AuditError(
            f"SDC patterns {list(sdc.patterns)} matched 0 of {len(netlist.dffs)} DFFs in {netlist_path}"
        )

    cnt_ffs = _find_clk_div_counter(netlist)
    matched_insts = {dff.inst_name for dff in matched}
    leaked_cnt = [dff.inst_name for dff, _ in cnt_ffs if dff.inst_name in matched_insts]
    if leaked_cnt:
        raise AuditError(
            f"u_clk_div counter FF(s) accidentally matched by SDC multicycle patterns: {leaked_cnt}"
        )

    _prove_clk_div_modulo_n(
        netlist=netlist,
        cnt_ffs=cnt_ffs,
        modulus=sdc.setup,
        mode=resolved_mode,
        clk_port=clk_port,
        rst_n_port=rst_n_port,
        ena_port=ena_port,
    )

    if resolved_mode == "enable":
        _audit_enable_mode(
            netlist=netlist,
            matched=matched,
            unmatched=unmatched,
            cnt_ffs=cnt_ffs,
            modulus=sdc.setup,
            clk_port=clk_port,
            rst_n_port=rst_n_port,
        )
    else:
        _audit_icg_mode(
            netlist=netlist,
            matched=matched,
            unmatched=unmatched,
            cnt_ffs=cnt_ffs,
            modulus=sdc.setup,
            clk_port=clk_port,
            rst_n_port=rst_n_port,
            ena_port=ena_port,
        )

    if signoff_sdc_path is not None:
        signoff = parse_signoff_sdc(signoff_sdc_path)
        if signoff.setup != sdc.setup or signoff.hold != sdc.hold:
            raise AuditError(
                f"Signoff SDC multiplier mismatch: signoff has setup={signoff.setup}, "
                f"hold={signoff.hold}; source SDC has setup={sdc.setup}, hold={sdc.hold}"
            )
        expected_set = frozenset(matched_insts)
        for label, cell_set in (
            ("setup -from", signoff.setup_from),
            ("setup -to", signoff.setup_to),
            ("hold -from", signoff.hold_from),
            ("hold -to", signoff.hold_to),
        ):
            if cell_set != expected_set:
                missing = sorted(expected_set - cell_set)[:8]
                extra = sorted(cell_set - expected_set)[:8]
                raise AuditError(
                    f"Signoff SDC ({label}) cell set drift vs netlist: "
                    f"expected {len(expected_set)}, got {len(cell_set)} "
                    f"(missing={missing}, extra={extra})"
                )

    matched_groups = dict(sorted(Counter(_group_label(d.primary_net) for d in matched).items()))
    unmatched_groups = dict(sorted(Counter(_group_label(d.primary_net) for d in unmatched).items()))

    return AuditReport(
        mode=resolved_mode,
        top_module=netlist.top_module,
        sdc_patterns=sdc.patterns,
        clk_div_modulus=sdc.setup,
        clk_div_bits=len(cnt_ffs),
        total_dffs=len(netlist.dffs),
        matched_count=len(matched),
        unmatched_count=len(unmatched),
        icg_count=len(netlist.icgs),
        matched_groups=matched_groups,
        unmatched_groups=unmatched_groups,
        signoff_checked=signoff_sdc_path is not None,
    )


def format_report(report: AuditReport) -> str:
    """Format a concise, human-readable audit summary."""
    lines = [
        f"SDC Multicycle Audit PASS ({report.top_module}, mode={report.mode})",
        f"  SDC patterns   : {', '.join(report.sdc_patterns)}",
        f"  Divider proof  : u_clk_div ({report.clk_div_bits}-bit) verified modulo {report.clk_div_modulus} "
        f"(setup={report.clk_div_modulus}, hold={report.clk_div_modulus - 1})",
        f"  Registers      : {report.matched_count} matched / {report.unmatched_count} unmatched "
        f"({report.total_dffs} total DFFs, {report.icg_count} ICG)",
        f"  Matched groups : {report.matched_groups}",
        f"  Unmatched grps : {report.unmatched_groups}",
        f"  Signoff SDC    : {'EXACT MATCH' if report.signoff_checked else 'not provided'}",
    ]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Structural & Boolean audit of multicycle SDC register constraints."
    )
    parser.add_argument("--netlist", type=Path, required=True, help="Gate-level .nl.v or .pnl.v")
    parser.add_argument("--sdc", type=Path, required=True, help="Source .sdc file")
    parser.add_argument(
        "--mode",
        choices=("auto", "enable", "icg"),
        default="auto",
        help="Clock-gating verification mode (default: auto)",
    )
    parser.add_argument(
        "--signoff-sdc",
        type=Path,
        default=None,
        help="Optional OpenROAD expanded signoff .sdc for exact cell-set cross-check",
    )
    parser.add_argument("--clk-port", default="clk", help="Primary clock port name (default: clk)")
    parser.add_argument(
        "--rst-n-port", default="rst_n", help="Active-low reset port name (default: rst_n)"
    )
    parser.add_argument("--ena-port", default="ena", help="Enable port name (default: ena)")
    parser.add_argument("--top", default=None, help="Optional top module name override")
    args = parser.parse_args(argv)

    try:
        report = audit_sdc_multicycle(
            netlist_path=args.netlist,
            sdc_path=args.sdc,
            mode=args.mode,
            signoff_sdc_path=args.signoff_sdc,
            clk_port=args.clk_port,
            rst_n_port=args.rst_n_port,
            ena_port=args.ena_port,
            top_module=args.top,
        )
    except (AuditError, OSError) as exc:
        print(f"SDC Multicycle Audit FAIL: {exc}", file=sys.stderr)
        return 1

    print(format_report(report))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
