# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Mock ISHI-KAI `chip_top` drop-in bundle integration smoke test.

Verifies all four external `chip_top` consumer flows on a staged `ishikai-megabytebeat-macro`
bundle:
  1. Liberty `.lib` strict syntax, balanced braces, `clk`/`ena`/`rst_n` timing arcs, and
     real Liberty parser ingestion (`pyosys` `read_liberty` + OpenSTA `sta` when installed).
  2. Hierarchical SPICE port-order & port-count parity (`final/spice/megabytebeat_macro.spice`
     vs `macros/*/*.spice`) and clean `ngspice -b` link/parse after replacing empty analog
     macro blackbox stubs with the real macro subcircuits.
  3. KLayout GDS merge into a mock `chip_top` cell (`960 x 960 um`, 0 empty/unresolved child
     cells) and LEF pin-edge contract (`0` North pins, exact South/West/East signal pins
     including `grain_up`/`grain_down`, and `VDD_BB`/`VSS` on both `Metal4` and `Metal5`).
  4. Verilog `.vh` / `.nl.v` / `.pnl.v` compilation inside `ishikai/tb_chip_top_smoke.v`
     (with and without `-DUSE_POWER_PINS`) via `verilator --lint-only` and `iverilog -Wall`.

Runs both fast synthetic-fixture positive + negative unit tests (always executed under normal
`pytest`) and real-bundle end-to-end tests whenever `ISHIKAI_BUNDLE_DIR` is set.
"""

from __future__ import annotations

import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

import pytest

ISHIKAI_DIR = Path(__file__).resolve().parent
REPO_ROOT = ISHIKAI_DIR.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from ishikai import stage_bundle  # noqa: E402
from stuff import analog, gf180  # noqa: E402

CHIP_TOP_WRAPPER_V = ISHIKAI_DIR / "tb_chip_top_smoke.v"

EXPECTED_SOUTH_PINS: frozenset[str] = frozenset(
    {
        "clk",
        "rst_n",
        "ena",
        "vdd_bb_hi_s",
        "vss_lo_s",
        "step_in",
        "step_mode",
        "t_reset",
        "grain_up",
        "grain_down",
    }
)
EXPECTED_WEST_PINS: frozenset[str] = frozenset(
    {
        *(f"ua[{i}]" for i in range(4)),
        *(f"ua[{i}]" for i in range(12, 16)),
        "adc_mode[0]",
        "adc_mode[1]",
    }
)
EXPECTED_EAST_PINS: frozenset[str] = frozenset(
    {
        *(f"ua[{i}]" for i in range(4, 12)),
        "side[0]",
        "side[1]",
    }
)

ANALOG_MACRO_EXPECTED_INSTANCES: dict[str, int] = {
    "sc_adc_ramp_1ch_4b": 4,
    "sc_adc_ramp_1ch_8b": 4,
    "r2r_ladder_8bit": 8,
}


# ---------------------------------------------------------------------------
# 1. Liberty `.lib` parse & STA smoke
# ---------------------------------------------------------------------------


def check_liberty_bundle(
    bundle_dir: Path, tmp_path: Path, *, run_parsers: bool = True, strict: bool = False
) -> None:
    """Validate all 9 staged corner `.lib` files (syntax, arcs, pyosys & OpenSTA if present)."""
    tmp_path.mkdir(parents=True, exist_ok=True)
    final_lib_dir = bundle_dir / "final" / "lib"
    lib_paths: list[Path] = []
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        lib_path = final_lib_dir / corner / f"megabytebeat_macro__{corner}.lib"
        errors = stage_bundle.validate_liberty_file(lib_path)
        assert not errors, f"Liberty validation failed for {corner}: {errors}"

        # Strict attribute semicolon check across every simple `key : value` line.
        text = lib_path.read_text(encoding="utf-8")
        for lineno, raw in enumerate(text.splitlines(), start=1):
            stripped = raw.strip()
            if not stripped or stripped.startswith(("//", "/*", "*", "}")):
                continue
            if "{" in stripped or stripped.endswith(("\\", ";", ")")):
                continue
            if re.match(r"^[A-Za-z_][A-Za-z0-9_]*\s*:", stripped):
                raise AssertionError(
                    f"{lib_path.name}:{lineno}: attribute missing trailing ';': {stripped!r}"
                )
        lib_paths.append(lib_path)

    if not run_parsers:
        return

    # Real Liberty parser check via pyosys `read_liberty -lib` (available in project venv).
    try:
        from pyosys import libyosys as ys  # type: ignore[import-untyped]
    except ImportError:
        ys = None
    if strict:
        assert ys is not None, "pyosys missing for strict Liberty parse smoke"
    if ys is not None:
        for lib_path in lib_paths:
            design = ys.Design()
            ys.run_pass(f"read_liberty -lib {lib_path.resolve()}", design)

    # Real OpenSTA `read_liberty` + dummy `chip_top` `link_design` when `sta` is available
    # (kept optional even under strict=True because CI runs LibreLane `--dockerized`).
    sta_bin = shutil.which("sta")
    if sta_bin is not None:
        vh_path = (bundle_dir / "final" / "vh" / "megabytebeat_macro.vh").resolve()
        tcl = tmp_path / "chip_top_sta.tcl"
        tcl.write_text(
            "\n".join(
                [
                    f"read_liberty {lib_paths[0].resolve()}",
                    f"read_verilog {vh_path}",
                    f"read_verilog {CHIP_TOP_WRAPPER_V.resolve()}",
                    "link_design chip_top_smoke",
                    "exit",
                    "",
                ]
            ),
            encoding="utf-8",
        )
        res = subprocess.run([sta_bin, "-exit", str(tcl)], capture_output=True, text=True)
        assert res.returncode == 0, f"OpenSTA link_design failed:\n{res.stdout}\n{res.stderr}"


# ---------------------------------------------------------------------------
# 2. Hierarchical SPICE & port-parity smoke
# ---------------------------------------------------------------------------


def _join_spice_lines(spice_text: str) -> list[str]:
    logical: list[str] = []
    for raw in spice_text.splitlines():
        s = raw.strip()
        if not s or s.startswith("*"):
            continue
        if s.startswith("+") and logical:
            logical[-1] = logical[-1] + " " + s[1:].strip()
        else:
            logical.append(s)
    return logical


def _strip_empty_subckts(spice_text: str, names_to_strip: set[str]) -> str:
    """Remove `.subckt <name> ... .ends` blocks for `names_to_strip` from `spice_text`."""
    out: list[str] = []
    skipping = False
    lower_strip = {n.lower() for n in names_to_strip}
    for line in spice_text.splitlines():
        m_start = re.match(r"^\s*\.subckt\s+(\S+)\b", line, flags=re.IGNORECASE)
        if m_start and m_start.group(1).lower() in lower_strip:
            skipping = True
            continue
        if skipping:
            if re.match(r"^\s*\.ends\b", line, flags=re.IGNORECASE):
                skipping = False
            continue
        out.append(line)
    return "\n".join(out) + "\n"


def check_hierarchical_spice_bundle(
    bundle_dir: Path, tmp_path: Path, *, run_ngspice: bool = True, strict: bool = False
) -> None:
    """Verify 1:1 SPICE port parity + instance counts and clean `ngspice -b` hierarchical parse."""
    tmp_path.mkdir(parents=True, exist_ok=True)
    parity_errors = stage_bundle.validate_spice_macro_port_parity(bundle_dir)
    assert not parity_errors, f"SPICE macro port parity failed: {parity_errors}"

    top_spice_path = bundle_dir / "final" / "spice" / "megabytebeat_macro.spice"
    top_text = top_spice_path.read_text(encoding="utf-8", errors="replace")
    top_subckts = stage_bundle.parse_spice_subckts(top_text)

    macro_paths = {
        "sc_adc_ramp_1ch_4b": bundle_dir / "macros/adc/sc_adc_ramp_1ch_4b.spice",
        "sc_adc_ramp_1ch_8b": bundle_dir / "macros/adc/sc_adc_ramp_1ch_8b.spice",
        "r2r_ladder_8bit": bundle_dir / "macros/dac/r2r_ladder_8bit.lvs.spice",
    }
    macro_ports: dict[str, list[str]] = {}
    for cell_name, mpath in macro_paths.items():
        assert mpath.is_file(), f"Missing staged macro LVS SPICE: {mpath}"
        m_subckts = stage_bundle.parse_spice_subckts(mpath.read_text(encoding="utf-8"))
        assert cell_name in m_subckts, f"{mpath} missing .subckt {cell_name}"
        macro_ports[cell_name] = m_subckts[cell_name]
        assert top_subckts.get(cell_name) == macro_ports[cell_name], (
            f"{cell_name} port-order mismatch: "
            f"top={top_subckts.get(cell_name)} vs macro={macro_ports[cell_name]}"
        )

    # Verify every X-call inside `.subckt megabytebeat_macro` matches exact port count & instance count.
    logical = _join_spice_lines(top_text)
    in_top = False
    inst_counts = {k: 0 for k in ANALOG_MACRO_EXPECTED_INSTANCES}
    for line in logical:
        m_sub = re.match(r"^\.subckt\s+(\S+)\b", line, flags=re.IGNORECASE)
        if m_sub:
            in_top = m_sub.group(1) == "megabytebeat_macro"
            continue
        if re.match(r"^\.ends\b", line, flags=re.IGNORECASE):
            in_top = False
            continue
        if not in_top or not line.upper().startswith("X"):
            continue
        toks = [t for t in line.split() if "=" not in t]
        if len(toks) < 2:
            continue
        callee = toks[-1]
        if callee in macro_ports:
            inst_counts[callee] += 1
            call_pins = toks[1:-1]
            assert len(call_pins) == len(macro_ports[callee]), (
                f"{toks[0]} ({callee}): called with {len(call_pins)} pins, "
                f"expected {len(macro_ports[callee])} ({macro_ports[callee]})"
            )

    assert inst_counts == ANALOG_MACRO_EXPECTED_INSTANCES, (
        f"Unexpected analog macro instance counts in final/spice: {inst_counts} "
        f"(expected {ANALOG_MACRO_EXPECTED_INSTANCES})"
    )

    if not run_ngspice:
        return
    ngspice = shutil.which("ngspice")
    if ngspice is None:
        if strict:
            raise AssertionError("ngspice not found on PATH for strict hierarchical SPICE smoke")
        return

    # Strip the 3 empty analog macro blackbox stubs, include the real macro SPICE files, and
    # provide lightweight syntax-stub models for any GF180 stdcells/resistors referenced inside
    # the macros that are not already stubbed in `final/spice` so ngspice parses and links the
    # full hierarchy in < 3 s without redefinition or port-count errors.
    stripped_top = _strip_empty_subckts(top_text, set(macro_paths))
    defined_subckts = {k.lower() for k in stage_bundle.parse_spice_subckts(stripped_top)}
    extra_stubs: list[str] = [".model ppolyf_u_1k_6p0 r rsh=1000"]
    for cell_name, mpath in macro_paths.items():
        mtext = mpath.read_text(encoding="utf-8")
        defined_subckts.add(cell_name.lower())
        for mline in _join_spice_lines(mtext):
            if mline.upper().startswith("X"):
                toks = [t for t in mline.split() if "=" not in t]
                if len(toks) >= 3:
                    callee = toks[-1]
                    if callee.lower() not in defined_subckts:
                        defined_subckts.add(callee.lower())
                        n_pins = len(toks) - 2
                        pnames = " ".join(f"p{i}" for i in range(n_pins))
                        extra_stubs.append(f".subckt {callee} {pnames}\n.ends")

    stripped_path = tmp_path / "megabytebeat_macro_stripped.spice"
    stripped_path.write_text(stripped_top, encoding="utf-8")

    # Replace `RR_* a b bulk ppolyf_u_1k_6p0 W=... L=...` with ngspice-parseable R elements in a
    # local copy so the link check works identically whether PDK BSIM models are mounted or not.
    inc_lines: list[str] = []
    for cell_name, mpath in macro_paths.items():
        mcopy = tmp_path / mpath.name
        raw_m = mpath.read_text(encoding="utf-8")
        # Convert 3-terminal `RR_* n1 n2 bulk ppolyf_u_1k_6p0 ...` -> 2-terminal `RR_* n1 n2 1k`
        # ONLY for ngspice syntax/port-link verification (header `.SUBCKT` & `.GLOBAL` unchanged!).
        rewritten_m = re.sub(
            r"^(R\S+\s+\S+\s+\S+)\s+\S+\s+ppolyf_u_1k_6p0\b.*$",
            r"\1 1k",
            raw_m,
            flags=re.MULTILINE | re.IGNORECASE,
        )
        mcopy.write_text(rewritten_m, encoding="utf-8")
        inc_lines.append(f'.include "{mcopy}"')

    top_ports = top_subckts["megabytebeat_macro"]
    tie_nodes = " ".join("0" for _ in top_ports)
    deck = tmp_path / "chip_top_spice_smoke.cir"
    deck.write_text(
        "\n".join(
            [
                "* Mock chip_top hierarchical SPICE link smoke test",
                *extra_stubs,
                *inc_lines,
                f'.include "{stripped_path}"',
                f"XTOP {tie_nodes} megabytebeat_macro",
                ".control",
                "quit",
                ".endc",
                ".end",
                "",
            ]
        ),
        encoding="utf-8",
    )
    res = subprocess.run([ngspice, "-b", str(deck)], cwd=tmp_path, capture_output=True, text=True)
    combined = res.stdout + "\n" + res.stderr
    assert res.returncode == 0, (
        f"ngspice hierarchical parse failed (rc={res.returncode}):\n{combined}"
    )
    for bad_pat in (
        "redefinition of .subckt",
        "unknown subckt",
        "number of terminals",
        "syntax error",
    ):
        assert bad_pat not in combined.lower(), (
            f"ngspice emitted {bad_pat!r} during hierarchical link:\n{combined}"
        )


# ---------------------------------------------------------------------------
# 3. LEF + GDS physical merge smoke (KLayout)
# ---------------------------------------------------------------------------


def _parse_lef_macro(lef_text: str) -> tuple[tuple[float, float], dict[str, dict]]:
    """Parse `SIZE W BY H` and all `PIN <name> ... END <name>` blocks (layers + rects)."""
    m_size = re.search(r"^\s*SIZE\s+([\d.]+)\s+BY\s+([\d.]+)\s*;", lef_text, flags=re.MULTILINE)
    assert m_size, "LEF missing SIZE W BY H ;"
    size = (float(m_size.group(1)), float(m_size.group(2)))

    pins: dict[str, dict] = {}
    lines = lef_text.splitlines()
    i = 0
    while i < len(lines):
        m_pin = re.match(r"^\s*PIN\s+(\S+)\s*$", lines[i])
        if not m_pin:
            i += 1
            continue
        pname = m_pin.group(1)
        end_re = re.compile(rf"^\s*END\s+{re.escape(pname)}\s*$")
        j = i + 1
        while j < len(lines) and not end_re.match(lines[j]):
            j += 1
        assert j < len(lines), f"Unterminated LEF PIN {pname}"
        body = lines[i + 1 : j]
        i = j + 1

        use = ""
        cur_layer = ""
        layers: set[str] = set()
        rects: list[tuple[float, float, float, float]] = []
        for bl in body:
            m_use = re.match(r"^\s*USE\s+(\S+)\s*;", bl)
            if m_use:
                use = m_use.group(1).upper()
            m_lyr = re.match(r"^\s*LAYER\s+(\S+)\s*;", bl)
            if m_lyr:
                cur_layer = m_lyr.group(1)
                layers.add(cur_layer)
            m_rect = re.match(
                r"^\s*RECT\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s*;",
                bl,
            )
            if m_rect:
                rects.append(
                    (
                        float(m_rect.group(1)),
                        float(m_rect.group(2)),
                        float(m_rect.group(3)),
                        float(m_rect.group(4)),
                    )
                )
        pins[pname] = {"use": use, "layers": layers, "rects": rects}
    return size, pins


def check_lef_gds_merge_bundle(bundle_dir: Path, tmp_path: Path) -> None:
    """Verify KLayout GDS merge into mock `chip_top` (960x960, 0 empty cells) & LEF pin edges."""
    import klayout.db as kdb

    tmp_path.mkdir(parents=True, exist_ok=True)
    gds_path = bundle_dir / "final" / "gds" / "megabytebeat_macro.gds"
    lef_path = bundle_dir / "final" / "lef" / "megabytebeat_macro.lef"
    vh_path = bundle_dir / "final" / "vh" / "megabytebeat_macro.vh"

    # 3a. KLayout GDS merge into mock `chip_top` cell.
    layout = kdb.Layout()
    layout.read(str(gds_path))
    macro_cell = layout.cell("megabytebeat_macro")
    assert macro_cell is not None, "GDS missing top cell 'megabytebeat_macro'"

    chip_top = layout.create_cell("chip_top")
    chip_top.insert(kdb.CellInstArray(macro_cell.cell_index(), kdb.Trans(0, 0)))

    bbox = chip_top.dbbox()
    assert abs(bbox.width() - 960.0) <= 0.1 and abs(bbox.height() - 960.0) <= 0.1, (
        f"Expected 960x960 um merged chip_top bbox, got {bbox.width():.3f} x {bbox.height():.3f} um"
    )

    empty_cells = [
        layout.cell(ci).name for ci in macro_cell.called_cells() if layout.cell(ci).is_empty()
    ]
    assert not empty_cells, f"Unresolved/empty child GDS cells in macro hierarchy: {empty_cells}"

    # Verify merged chip_top GDS streams out cleanly.
    merged_gds = tmp_path / "chip_top_merged.gds"
    layout.write(str(merged_gds))
    assert merged_gds.is_file() and merged_gds.stat().st_size > 0

    # 3b. LEF pin-edge & power-layer contract cross-checked against `.vh` ports.
    (w, h), lef_pins = _parse_lef_macro(lef_path.read_text(encoding="utf-8"))
    assert abs(w - 960.0) <= 1e-3 and abs(h - 960.0) <= 1e-3, f"LEF SIZE {w}x{h} != 960x960"

    vh_ports = stage_bundle._parse_vh_module_ports(
        vh_path.read_text(encoding="utf-8"), "megabytebeat_macro"
    )
    for port in stage_bundle.EXPECTED_VH_PORTS:
        assert port in vh_ports, f"megabytebeat_macro.vh missing expected port {port}"

    all_expected_sig = EXPECTED_SOUTH_PINS | EXPECTED_WEST_PINS | EXPECTED_EAST_PINS
    missing_lef = sorted(all_expected_sig - set(lef_pins))
    assert not missing_lef, f"LEF missing expected signal pins: {missing_lef}"

    for pname in all_expected_sig:
        pinfo = lef_pins[pname]
        assert pinfo["rects"], f"LEF PIN {pname} has no RECTs"
        for x0, y0, x1, y1 in pinfo["rects"]:
            assert y1 < h - 1.0, (
                f"Forbidden North-edge pin detected: {pname} rect={(x0, y0, x1, y1)}"
            )
            if pname in EXPECTED_SOUTH_PINS:
                assert y0 <= 1.0, f"South pin {pname} not on South edge: {(x0, y0, x1, y1)}"
                assert "Metal2" in pinfo["layers"], f"South pin {pname} expected on Metal2"
            elif pname in EXPECTED_WEST_PINS:
                assert x0 <= 1.0, f"West pin {pname} not on West edge: {(x0, y0, x1, y1)}"
                assert "Metal3" in pinfo["layers"], f"West pin {pname} expected on Metal3"
            elif pname in EXPECTED_EAST_PINS:
                assert x1 >= w - 1.0, f"East pin {pname} not on East edge: {(x0, y0, x1, y1)}"
                assert "Metal3" in pinfo["layers"], f"East pin {pname} expected on Metal3"

    # Reject any unexpected stray North signal pin.
    for pname, pinfo in lef_pins.items():
        if pinfo["use"] in ("POWER", "GROUND"):
            continue
        for x0, y0, x1, y1 in pinfo["rects"]:
            assert y1 < h - 1.0, f"Unexpected North signal pin {pname}: {(x0, y0, x1, y1)}"

    for pg_name, pg_use in (("VDD_BB", "POWER"), ("VSS", "GROUND")):
        assert pg_name in lef_pins, f"LEF missing power/ground PIN {pg_name}"
        pg = lef_pins[pg_name]
        assert pg["use"] == pg_use, f"LEF PIN {pg_name} USE={pg['use']} != {pg_use}"
        assert {"Metal4", "Metal5"} <= pg["layers"], (
            f"LEF PIN {pg_name} missing Metal4/Metal5 shapes: {pg['layers']}"
        )


# ---------------------------------------------------------------------------
# 4. Verilog `.vh` / `.nl.v` / `.pnl.v` compile smoke
# ---------------------------------------------------------------------------


def _find_pdk_verilog_models() -> list[Path]:
    """Return GF180MCU stdcell behavioral Verilog files if mounted under `PDK_ROOT`."""
    pdk_root = Path(os.environ.get("PDK_ROOT", str(gf180.PDK_ROOT)))
    candidates = [
        pdk_root / "gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/verilog/primitives.v",
        pdk_root / "gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/verilog/gf180mcu_fd_sc_mcu7t5v0.v",
    ]
    if all(p.is_file() for p in candidates):
        return candidates
    return []


def check_verilog_compile_bundle(
    bundle_dir: Path, tmp_path: Path, *, check_gate_netlists: bool = True, strict: bool = False
) -> None:
    """Compile `tb_chip_top_smoke.v` against `.vh` (and `.nl.v`/`.pnl.v` when PDK is present)."""
    tmp_path.mkdir(parents=True, exist_ok=True)
    vh = bundle_dir / "final" / "vh" / "megabytebeat_macro.vh"
    assert vh.is_file(), f"Missing {vh}"
    assert CHIP_TOP_WRAPPER_V.is_file(), f"Missing {CHIP_TOP_WRAPPER_V}"

    verilator = shutil.which("verilator")
    iverilog = shutil.which("iverilog")
    if strict:
        assert verilator is not None, "verilator not found on PATH for strict Verilog compile smoke"
        assert iverilog is not None, "iverilog not found on PATH for strict Verilog compile smoke"
    else:
        assert verilator or iverilog, "Expected at least one of verilator or iverilog on PATH"

    for use_pg in (False, True):
        pg_flag = ["-DUSE_POWER_PINS"] if use_pg else []
        if verilator:
            cmd = [
                verilator,
                "--lint-only",
                "-Wall",
                "-Wno-DECLFILENAME",
                "-Wno-UNUSEDSIGNAL",
                "-Wno-PINCONNECTEMPTY",
                "-Wno-UNDRIVEN",
                "--top-module",
                "chip_top_smoke",
                *pg_flag,
                str(vh),
                str(CHIP_TOP_WRAPPER_V),
            ]
            res = subprocess.run(cmd, capture_output=True, text=True)
            assert res.returncode == 0, (
                f"verilator --lint-only failed on .vh (USE_POWER_PINS={use_pg}):\n"
                f"{res.stdout}\n{res.stderr}"
            )
        if iverilog:
            out_vvp = tmp_path / f"vh_pg{int(use_pg)}.vvp"
            cmd = [
                iverilog,
                "-g2012",
                "-Wall",
                "-s",
                "chip_top_smoke",
                *pg_flag,
                "-o",
                str(out_vvp),
                str(vh),
                str(CHIP_TOP_WRAPPER_V),
            ]
            res = subprocess.run(cmd, capture_output=True, text=True)
            assert res.returncode == 0, (
                f"iverilog -Wall failed on .vh (USE_POWER_PINS={use_pg}):\n"
                f"{res.stdout}\n{res.stderr}"
            )

    if not check_gate_netlists:
        return
    if not iverilog:
        if strict:
            raise AssertionError("iverilog not found on PATH for strict gate-netlist smoke")
        return
    pdk_v = _find_pdk_verilog_models()
    if not pdk_v:
        if strict:
            raise AssertionError(
                "GF180MCU PDK Verilog models missing under PDK_ROOT for strict gate-netlist smoke"
            )
        return

    macro_stubs = [
        bundle_dir / "src" / "sc_adc_ramp_1ch_4b.v",
        bundle_dir / "src" / "sc_adc_ramp_1ch_8b.v",
        bundle_dir / "src" / "r2r_ladder_8bit.v",
    ]
    missing_stubs = [str(p) for p in macro_stubs if not p.is_file()]
    if missing_stubs:
        if strict:
            raise AssertionError(
                f"Missing staged analog macro stubs for strict gate-netlist smoke: {missing_stubs}"
            )
        return

    nl = bundle_dir / "final" / "nl" / "megabytebeat_macro.nl.v"
    pnl = bundle_dir / "final" / "pnl" / "megabytebeat_macro.pnl.v"
    for label, netlist, extra_flags in (
        ("nl", nl, ["-DFUNCTIONAL"]),
        ("pnl", pnl, ["-DFUNCTIONAL", "-DUSE_POWER_PINS"]),
    ):
        if not netlist.is_file():
            if strict:
                raise AssertionError(f"Missing staged gate netlist for strict smoke: {netlist}")
            continue
        out_vvp = tmp_path / f"chip_top_{label}.vvp"
        cmd = [
            iverilog,
            "-g2012",
            "-Wall",
            "-s",
            "chip_top_smoke",
            *extra_flags,
            "-o",
            str(out_vvp),
            *(str(p) for p in pdk_v),
            *(str(p) for p in macro_stubs),
            str(netlist),
            str(CHIP_TOP_WRAPPER_V),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        assert res.returncode == 0, (
            f"iverilog -Wall failed on {netlist.name}:\n{res.stdout}\n{res.stderr}"
        )


# ---------------------------------------------------------------------------
# Synthetic Fixture Helpers (Always Run Under Normal `pytest`)
# ---------------------------------------------------------------------------


def _write_synthetic_chip_top_bundle(bundle_dir: Path) -> Path:
    """Build a minimal, structurally authentic `megabytebeat_macro` bundle for unit tests."""
    import klayout.db as kdb

    final_dir = bundle_dir / "final"
    for sub in ("def", "gds", "lef", "nl", "pnl", "sdc", "spice", "vh"):
        (final_dir / sub).mkdir(parents=True, exist_ok=True)
    (bundle_dir / "macros" / "adc").mkdir(parents=True, exist_ok=True)
    (bundle_dir / "macros" / "dac").mkdir(parents=True, exist_ok=True)
    (bundle_dir / "src").mkdir(parents=True, exist_ok=True)

    # 1. Valid 9-corner Liberty files (with `;`-terminated `area` and clk/ena/rst_n arcs).
    lib_template = """\
library (megabytebeat_macro) {
  delay_model : table_lookup;
  capacitive_load_unit (1, pF);
  time_unit : "1ns";
  voltage_unit : "1V";
  current_unit : "1mA";
  pulling_resistance_unit : "1ohm";
  leakage_power_unit : "1pW";
  cell ("megabytebeat_macro") {
    area : 783336.938;
    is_macro_cell : true;
    pin("clk") {
      direction : input;
      clock : true;
      capacitance : 0.045;
      timing() {
        timing_sense : positive_unate;
        timing_type : min_clock_tree_path;
        cell_rise(scalar) { values("0.80"); }
        cell_fall(scalar) { values("0.75"); }
      }
    }
    pin("ena") {
      direction : input;
      capacitance : 0.006;
      timing() {
        related_pin : "clk";
        timing_type : setup_rising;
        rise_constraint(scalar) { values("1.50"); }
        fall_constraint(scalar) { values("1.40"); }
      }
    }
    pin("rst_n") {
      direction : input;
      capacitance : 0.006;
      timing() {
        related_pin : "clk";
        timing_type : setup_rising;
        rise_constraint(scalar) { values("1.50"); }
        fall_constraint(scalar) { values("1.40"); }
      }
    }
  }
}
"""
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        cdir = final_dir / "lib" / corner
        cdir.mkdir(parents=True, exist_ok=True)
        (cdir / f"megabytebeat_macro__{corner}.lib").write_text(lib_template, encoding="utf-8")

    # 2. Matching macro SPICE + top-level `final/spice/megabytebeat_macro.spice`.
    p4 = "VDD VSS step[3] step[2] step[1] step[0] adc_in cmp"
    p8 = "VDD VSS step[7] step[6] step[5] step[4] step[3] step[2] step[1] step[0] adc_in cmp"
    pdac = "term in[7] in[6] in[5] in[4] in[3] in[2] in[1] in[0] out"
    (bundle_dir / "macros/adc/sc_adc_ramp_1ch_4b.spice").write_text(
        f".SUBCKT sc_adc_ramp_1ch_4b {p4}\nR0 adc_in cmp 1k\n.ENDS sc_adc_ramp_1ch_4b\n",
        encoding="utf-8",
    )
    (bundle_dir / "macros/adc/sc_adc_ramp_1ch_8b.spice").write_text(
        f".SUBCKT sc_adc_ramp_1ch_8b {p8}\nR0 adc_in cmp 1k\n.ENDS sc_adc_ramp_1ch_8b\n",
        encoding="utf-8",
    )
    (bundle_dir / "macros/dac/r2r_ladder_8bit.spice").write_text(
        f".SUBCKT r2r_ladder_8bit VSS {pdac}\nRR_0 term out VSS ppolyf_u_1k_6p0 W=1e-6 L=20e-6\n.ENDS r2r_ladder_8bit\n",
        encoding="utf-8",
    )
    (bundle_dir / "macros/dac/r2r_ladder_8bit.lvs.spice").write_text(
        analog.export_substrate_global_lvs_spice(
            (bundle_dir / "macros/dac/r2r_ladder_8bit.spice").read_text(encoding="utf-8"),
            "r2r_ladder_8bit",
        ),
        encoding="utf-8",
    )

    x_calls = [
        *(f"XADC4_{i} VDD_BB VSS s3 s2 s1 s0 ua[{i}] c4_{i} sc_adc_ramp_1ch_4b" for i in range(4)),
        *(
            f"XADC8_{i} VDD_BB VSS s7 s6 s5 s4 s3 s2 s1 s0 ua[{12 + i}] c8_{i} sc_adc_ramp_1ch_8b"
            for i in range(4)
        ),
        *(f"XDAC_{i} VSS d7 d6 d5 d4 d3 d2 d1 d0 ua[{4 + i}] r2r_ladder_8bit" for i in range(8)),
    ]
    (final_dir / "spice/megabytebeat_macro.spice").write_text(
        "\n".join(
            [
                f".subckt sc_adc_ramp_1ch_4b {p4}",
                ".ends",
                f".subckt sc_adc_ramp_1ch_8b {p8}",
                ".ends",
                f".subckt r2r_ladder_8bit {pdac}",
                ".ends",
                ".subckt megabytebeat_macro VDD_BB VSS clk rst_n ena",
                *x_calls,
                ".ends",
                "",
            ]
        ),
        encoding="utf-8",
    )

    # 3. Valid 960x960 um GDS + matching LEF with 0 North pins & Metal4/Metal5 PG pins.
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("megabytebeat_macro")
    sub = layout.create_cell("sc_adc_ramp_1ch_4b")
    lyr_m1 = layout.layer(34, 0)
    sub.shapes(lyr_m1).insert(kdb.DBox(0.0, 0.0, 10.0, 10.0))
    top.shapes(lyr_m1).insert(kdb.DBox(0.0, 0.0, 960.0, 960.0))
    top.insert(kdb.CellInstArray(sub.cell_index(), kdb.Trans(100000, 100000)))
    layout.write(str(final_dir / "gds/megabytebeat_macro.gds"))

    lef_lines = [
        "VERSION 5.8 ;",
        "MACRO megabytebeat_macro",
        "  CLASS BLOCK ;",
        "  SIZE 960.000 BY 960.000 ;",
    ]
    for idx, pname in enumerate(sorted(EXPECTED_SOUTH_PINS)):
        x = 50.0 + idx * 90.0
        lef_lines += [
            f"  PIN {pname}",
            "    DIRECTION INPUT ;",
            "    USE SIGNAL ;",
            "    PORT",
            "      LAYER Metal2 ;",
            f"        RECT {x:.3f} 0.000 {x + 0.56:.3f} 0.560 ;",
            "    END",
            f"  END {pname}",
        ]
    for idx, pname in enumerate(sorted(EXPECTED_WEST_PINS)):
        y = 50.0 + idx * 90.0
        lef_lines += [
            f"  PIN {pname}",
            "    DIRECTION INOUT ;",
            "    USE SIGNAL ;",
            "    PORT",
            "      LAYER Metal3 ;",
            f"        RECT 0.000 {y:.3f} 0.560 {y + 0.56:.3f} ;",
            "    END",
            f"  END {pname}",
        ]
    for idx, pname in enumerate(sorted(EXPECTED_EAST_PINS)):
        y = 50.0 + idx * 90.0
        lef_lines += [
            f"  PIN {pname}",
            "    DIRECTION INOUT ;",
            "    USE SIGNAL ;",
            "    PORT",
            "      LAYER Metal3 ;",
            f"        RECT 959.440 {y:.3f} 960.000 {y + 0.56:.3f} ;",
            "    END",
            f"  END {pname}",
        ]
    for pg_name, pg_use in (("VDD_BB", "POWER"), ("VSS", "GROUND")):
        lef_lines += [
            f"  PIN {pg_name}",
            "    DIRECTION INOUT ;",
            f"    USE {pg_use} ;",
            "    PORT",
            "      LAYER Metal4 ;",
            "        RECT 20.000 20.000 28.000 940.000 ;",
            "      LAYER Metal5 ;",
            "        RECT 20.000 46.010 940.000 50.010 ;",
            "    END",
            f"  END {pg_name}",
        ]
    lef_lines += ["END megabytebeat_macro", "END LIBRARY", ""]
    (final_dir / "lef/megabytebeat_macro.lef").write_text("\n".join(lef_lines), encoding="utf-8")

    # 4. Valid `.vh` header supporting optional `USE_POWER_PINS`.
    (final_dir / "vh/megabytebeat_macro.vh").write_text(
        """\
module megabytebeat_macro (
`ifdef USE_POWER_PINS
    inout  VDD_BB,
    inout  VSS,
`endif
    input  clk,
    input  rst_n,
    input  ena,
    input  step_in,
    input  step_mode,
    input  t_reset,
    input  grain_up,
    input  grain_down,
    input  [1:0] side,
    input  [1:0] adc_mode,
    inout  [15:0] ua,
    output vdd_bb_hi_s,
    output vss_lo_s
);
endmodule
""",
        encoding="utf-8",
    )
    # 5. Valid bundled `final/spef/` (`nom`/`min`/`max`) and `final/sdf/` (`max_ss`/`min_ff`).
    for corner in stage_bundle.REQUIRED_SPEF_CORNERS:
        sp = final_dir / f"spef/{corner}/megabytebeat_macro.{corner}.spef"
        sp.parent.mkdir(parents=True, exist_ok=True)
        sp.write_text(
            '*SPEF "ieee 1481-1999"\n*DESIGN "megabytebeat_macro"\n*T_UNIT 1 NS\n',
            encoding="utf-8",
        )
    for corner in stage_bundle.REQUIRED_SDF_CORNERS:
        df = final_dir / f"sdf/{corner}/megabytebeat_macro__{corner}.sdf"
        df.parent.mkdir(parents=True, exist_ok=True)
        df.write_text(
            '(DELAYFILE\n (SDFVERSION "3.0")\n (DESIGN "megabytebeat_macro")\n)\n',
            encoding="utf-8",
        )
    return bundle_dir


def check_spef_sdf_bundle(bundle_dir: Path) -> None:
    """Verify bundled `final/spef/` and `final/sdf/` views exist, are non-empty, and parse headers (M-09)."""
    errors = stage_bundle.validate_spef_and_sdf_views(bundle_dir)
    assert not errors, f"Bundled SPEF/SDF validation failed: {errors}"


# ---------------------------------------------------------------------------
# Always-Run Synthetic Unit Tests (Positive + Negative Mutations)
# ---------------------------------------------------------------------------


def test_chip_top_smoke_synthetic_positive(tmp_path: Path) -> None:
    """Verify all 5 mock `chip_top` drop-in flows pass cleanly on a valid synthetic bundle."""
    bundle = _write_synthetic_chip_top_bundle(tmp_path / "good_bundle")
    check_liberty_bundle(bundle, tmp_path / "sta")
    check_hierarchical_spice_bundle(bundle, tmp_path / "spice")
    check_lef_gds_merge_bundle(bundle, tmp_path / "gds")
    check_verilog_compile_bundle(bundle, tmp_path / "vlog", check_gate_netlists=False)
    check_spef_sdf_bundle(bundle)


def test_chip_top_smoke_catches_liberty_missing_semicolon(tmp_path: Path) -> None:
    """Negative test: missing trailing `;` on `area` in any corner `.lib` must fail loudly."""
    bundle = _write_synthetic_chip_top_bundle(tmp_path / "bad_lib_bundle")
    target = bundle / "final/lib/max_ss_125C_4v50/megabytebeat_macro__max_ss_125C_4v50.lib"
    target.write_text(
        target.read_text(encoding="utf-8").replace("area : 783336.938;", "area : 783336.938 "),
        encoding="utf-8",
    )
    with pytest.raises(AssertionError, match="missing trailing ';'"):
        check_liberty_bundle(bundle, tmp_path / "sta", run_parsers=False)


def test_chip_top_smoke_catches_spice_port_order_and_count_mismatch(tmp_path: Path) -> None:
    """Negative test: scrambled ADC port order or missing DAC VSS-stripped view must fail loudly."""
    bundle = _write_synthetic_chip_top_bundle(tmp_path / "bad_spice_bundle")
    top_spice = bundle / "final/spice/megabytebeat_macro.spice"
    top_spice.write_text(
        top_spice.read_text(encoding="utf-8").replace(
            ".subckt sc_adc_ramp_1ch_4b VDD VSS step[3] step[2] step[1] step[0] adc_in cmp",
            ".subckt sc_adc_ramp_1ch_4b step[0] step[1] step[2] step[3] cmp adc_in VDD VSS",
        ),
        encoding="utf-8",
    )
    with pytest.raises(AssertionError, match="sc_adc_ramp_1ch_4b"):
        check_hierarchical_spice_bundle(bundle, tmp_path / "spice", run_ngspice=False)


def test_chip_top_smoke_catches_north_pin_and_missing_metal5_pg(tmp_path: Path) -> None:
    """Negative test: stray North signal pin or missing Metal5 on `VDD_BB` must fail loudly."""
    bundle = _write_synthetic_chip_top_bundle(tmp_path / "bad_lef_bundle")
    lef_path = bundle / "final/lef/megabytebeat_macro.lef"
    orig_lef = lef_path.read_text(encoding="utf-8")

    # Stray North pin
    lef_path.write_text(
        orig_lef.replace(
            "END megabytebeat_macro",
            "  PIN stray_north\n    DIRECTION INPUT ;\n    USE SIGNAL ;\n    PORT\n"
            "      LAYER Metal2 ;\n        RECT 100.000 959.440 100.560 960.000 ;\n"
            "    END\n  END stray_north\nEND megabytebeat_macro",
        ),
        encoding="utf-8",
    )
    with pytest.raises(AssertionError, match="North"):
        check_lef_gds_merge_bundle(bundle, tmp_path / "gds_north")

    # Missing Metal5 on VDD_BB
    lef_path.write_text(
        orig_lef.replace("      LAYER Metal5 ;\n        RECT 20.000 46.010 940.000 50.010 ;\n", ""),
        encoding="utf-8",
    )
    with pytest.raises(AssertionError, match="Metal4/Metal5"):
        check_lef_gds_merge_bundle(bundle, tmp_path / "gds_m5")


def test_chip_top_smoke_catches_vh_missing_port(tmp_path: Path) -> None:
    """Negative test: missing port in `megabytebeat_macro.vh` must fail Verilog compile."""
    bundle = _write_synthetic_chip_top_bundle(tmp_path / "bad_vh_bundle")
    vh = bundle / "final/vh/megabytebeat_macro.vh"
    vh.write_text(
        vh.read_text(encoding="utf-8").replace("    input  grain_down,\n", ""),
        encoding="utf-8",
    )
    with pytest.raises(AssertionError, match="grain_down"):
        check_verilog_compile_bundle(bundle, tmp_path / "vlog", check_gate_netlists=False)


def test_chip_top_smoke_catches_missing_or_corrupt_spef_sdf(tmp_path: Path) -> None:
    """Negative test: missing required SPEF/SDF corner or corrupt header must fail loudly (M-09)."""
    bundle = _write_synthetic_chip_top_bundle(tmp_path / "bad_spef_sdf_bundle")
    (bundle / "final/spef/nom/megabytebeat_macro.nom.spef").unlink()
    with pytest.raises(AssertionError, match="megabytebeat_macro.nom.spef"):
        check_spef_sdf_bundle(bundle)

    bundle2 = _write_synthetic_chip_top_bundle(tmp_path / "bad_sdf_hdr_bundle")
    (bundle2 / "final/sdf/max_ss_125C_4v50/megabytebeat_macro__max_ss_125C_4v50.sdf").write_text(
        "corrupt\n", encoding="utf-8"
    )
    with pytest.raises(AssertionError, match="DELAYFILE"):
        check_spef_sdf_bundle(bundle2)


def test_chip_top_smoke_strict_fails_closed_on_missing_artifacts(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Negative test: `strict=True` must fail closed on missing stubs, netlists, or PDK models."""
    bundle = _write_synthetic_chip_top_bundle(tmp_path / "strict_bundle")
    # Missing staged analog macro stubs (`src/*.v`) must fail when strict=True.
    with pytest.raises(AssertionError, match="Missing staged analog macro stubs"):
        check_verilog_compile_bundle(bundle, tmp_path / "v_stubs", strict=True)

    # Create dummy stubs, leaving `.nl.v` / `.pnl.v` missing -> must fail on missing netlist.
    for stub in ("sc_adc_ramp_1ch_4b.v", "sc_adc_ramp_1ch_8b.v", "r2r_ladder_8bit.v"):
        (bundle / "src" / stub).write_text("module _dummy; endmodule\n", encoding="utf-8")
    with pytest.raises(AssertionError, match="Missing staged gate netlist"):
        check_verilog_compile_bundle(bundle, tmp_path / "v_nl", strict=True)

    # Missing PDK Verilog models under PDK_ROOT must fail closed when strict=True.
    monkeypatch.setenv("PDK_ROOT", str(tmp_path / "no_pdk"))
    with pytest.raises(AssertionError, match="GF180MCU PDK Verilog models missing"):
        check_verilog_compile_bundle(bundle, tmp_path / "v_pdk", strict=True)


# ---------------------------------------------------------------------------
# Real Staged Bundle Smoke Tests (Active Whenever `ISHIKAI_BUNDLE_DIR` Is Set)
# ---------------------------------------------------------------------------


def _require_real_bundle() -> Path:
    raw = os.environ.get("ISHIKAI_BUNDLE_DIR", "").strip()
    if not raw:
        pytest.skip("ISHIKAI_BUNDLE_DIR not set (real drop-in bundle smoke skipped)")
    path = Path(raw).resolve()
    assert path.is_dir(), f"ISHIKAI_BUNDLE_DIR does not exist: {path}"
    return path


def test_real_bundle_liberty_and_sta_smoke(tmp_path: Path) -> None:
    """Verify all 9 staged corner `.lib` files parse cleanly with strict syntax & arcs."""
    bundle = _require_real_bundle()
    check_liberty_bundle(bundle, tmp_path, strict=True)


def test_real_bundle_hierarchical_spice_smoke(tmp_path: Path) -> None:
    """Verify `final/spice` ↔ `macros/*` 1:1 port parity & clean `ngspice -b` link."""
    bundle = _require_real_bundle()
    check_hierarchical_spice_bundle(bundle, tmp_path, strict=True)


def test_real_bundle_lef_gds_merge_smoke(tmp_path: Path) -> None:
    """Verify `megabytebeat_macro.gds` merges cleanly into mock `chip_top` & LEF pin edges match."""
    bundle = _require_real_bundle()
    check_lef_gds_merge_bundle(bundle, tmp_path)


def test_real_bundle_verilog_compile_smoke(tmp_path: Path) -> None:
    """Verify `.vh`, `.nl.v`, and `.pnl.v` instantiate & compile cleanly inside `chip_top_smoke`."""
    bundle = _require_real_bundle()
    check_verilog_compile_bundle(bundle, tmp_path, strict=True)


def test_real_bundle_spef_sdf_smoke() -> None:
    """Verify bundled `final/spef/` (`nom`/`min`/`max`) and `final/sdf/` corners pass header checks (M-09)."""
    bundle = _require_real_bundle()
    check_spef_sdf_bundle(bundle)
