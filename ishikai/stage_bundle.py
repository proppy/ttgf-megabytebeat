#!/usr/bin/env python3
"""Stage and validate a drop-in megabytebeat_macro bundle for ishi-kai/wafer_space_RUN3_sample."""

from __future__ import annotations

import argparse
import json
import re
import shutil
import sys
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from ishikai import floorplan as ishikai_floorplan  # noqa: E402
from stuff import chip  # noqa: E402

REQUIRED_SRC_FILES: tuple[tuple[str, str], ...] = (
    ("adc/adc_ramp.x", "adc_ramp.x"),
    ("gen/ishikai/adc_ramp_8b.v", "adc_ramp_8b.v"),
    ("bytebeat/bytebeat.x", "bytebeat.x"),
    ("ishikai/clk_div.x", "clk_div.x"),
    ("gen/ishikai/clk_div.v", "clk_div.v"),
    ("dac/dac.x", "dac.x"),
    ("stuff/input_sync.v", "input_sync.v"),
    ("stuff/xls_fifo_wrapper.v", "xls_fifo_wrapper.v"),
    ("ishikai/ishikai_megabytebeat.x", "ishikai_megabytebeat.x"),
    ("bytebeat/megabytebeat.x", "megabytebeat.x"),
    ("gen/ishikai/megabytebeat.ir", "megabytebeat.ir"),
    ("gen/ishikai/megabytebeat.opt.ir", "megabytebeat.opt.ir"),
    ("gen/ishikai/megabytebeat.v", "megabytebeat.v"),
    ("dac/r2r_ladder_8bit.v", "r2r_ladder_8bit.v"),
    ("adc/sc_adc_ramp_1ch_4b.v", "sc_adc_ramp_1ch_4b.v"),
    ("adc/sc_adc_ramp_1ch_8b.v", "sc_adc_ramp_1ch_8b.v"),
    ("dac/sc_r2r_dac_8bit.v", "sc_r2r_dac_8bit.v"),
)

REQUIRED_MACRO_FILES = (
    "adc/sc_adc_ramp_1ch_4b.gds",
    "adc/sc_adc_ramp_1ch_4b.lef",
    "adc/sc_adc_ramp_1ch_4b.lib",
    "adc/sc_adc_ramp_1ch_4b.spice",
    "adc/sc_adc_ramp_1ch_4b.pex.spice",
    "adc/sc_adc_ramp_1ch_8b.gds",
    "adc/sc_adc_ramp_1ch_8b.lef",
    "adc/sc_adc_ramp_1ch_8b.lib",
    "adc/sc_adc_ramp_1ch_8b.spice",
    "adc/sc_adc_ramp_1ch_8b.pex.spice",
    "dac/r2r_ladder_8bit.gds",
    "dac/r2r_ladder_8bit.lef",
    "dac/r2r_ladder_8bit.lib",
    "dac/r2r_ladder_8bit.spice",
    "dac/r2r_ladder_8bit.lvs.spice",
    "dac/r2r_ladder_8bit.pex.spice",
)

FINAL_VIEW_ENTRIES = (
    "def",
    "gds",
    "lef",
    "lib",
    "nl",
    "pnl",
    "sdc",
    "sdf",
    "spef",
    "spice",
    "vh",
    "metrics.csv",
    "metrics.json",
)

REQUIRED_LIB_CORNERS = (
    "nom_tt_025C_5v00",
    "nom_ss_125C_4v50",
    "nom_ff_n40C_5v50",
    "min_tt_025C_5v00",
    "min_ss_125C_4v50",
    "min_ff_n40C_5v50",
    "max_tt_025C_5v00",
    "max_ss_125C_4v50",
    "max_ff_n40C_5v50",
)

REQUIRED_SPEF_CORNERS = (
    "nom",
    "min",
    "max",
)

REQUIRED_SDF_CORNERS = (
    "max_ss_125C_4v50",
    "min_ff_n40C_5v50",
)

ZERO_METRIC_GATES = (
    "flow__errors__count",
    "route__drc_errors",
    "design__xor_difference__count",
    "magic__drc_error__count",
    "klayout__drc_error__count",
    "design__lvs_error__count",
    "design__lvs_device_difference__count",
    "design__lvs_net_difference__count",
    "design__lvs_property_fail__count",
    "design__lvs_unmatched_device__count",
    "design__lvs_unmatched_net__count",
    "design__lvs_unmatched_pin__count",
    "design__disconnected_pin__count",
    "design__critical_disconnected_pin__count",
    "design__power_grid_violation__count",
    "timing__setup_vio__count",
    "timing__hold_vio__count",
)

ANTENNA_METRIC_KEYS = (
    "route__antenna_violation__count",
    "route__antenna_violation_count",
)

EXPECTED_VH_PORTS = (
    "clk",
    "rst_n",
    "ena",
    "step_in",
    "step_mode",
    "t_reset",
    "grain_up",
    "grain_down",
    "side",
    "adc_mode",
    "ua",
    "vdd_bb_hi_s",
    "vss_lo_s",
)

GDSII_HEADER_MAGIC = b"\x00\x06\x00\x02"

# Calibrated static IR-drop signoff threshold: 5% of slow-corner VDD_BB (4.50 V -> 225 mV) per rail
MAX_STATIC_IR_DROP_V = 0.225
IR_DROP_NETS = ("VDD_BB", "VSS")


def _is_strict_zero(val: object) -> bool:
    return chip.is_finite_number(val) and float(val) == 0.0  # type: ignore[arg-type]


def _is_finite_nonneg(val: object) -> bool:
    return chip.is_finite_number(val) and float(val) >= 0.0  # type: ignore[arg-type]


def _get_antenna_violations(metrics: dict) -> object:
    for key in ANTENNA_METRIC_KEYS:
        if key in metrics and metrics[key] is not None:
            return metrics[key]
    return None


def validate_ir_drop_metrics(
    metrics: dict,
    *,
    nets: tuple[str, ...] = IR_DROP_NETS,
    max_drop_v: float = MAX_STATIC_IR_DROP_V,
) -> list[str]:
    """Validate calibrated static IR-drop metrics for ISHI-KAI `VDD_BB`/`VSS`."""
    return chip.validate_ir_drop_metrics(metrics, nets=nets, max_drop_v=max_drop_v)


def normalize_liberty_semicolons(lib_text: str) -> str:
    """Fix OpenSTA `write_timing_model` missing trailing `;` on `area : <num>` lines."""
    return re.sub(
        r"^(\s*area\s*:\s*[+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)\s*$",
        r"\1;",
        lib_text,
        flags=re.MULTILINE,
    )


def _extract_liberty_pin_block(lib_text: str, pin_name: str) -> str | None:
    """Return the body of `pin("<pin_name>") { ... }` or `pin(<pin_name>) { ... }`, if present."""
    m = re.search(rf'\bpin\s*\(\s*"?{re.escape(pin_name)}"?\s*\)\s*\{{', lib_text)
    if not m:
        return None
    depth = 1
    pos = m.end()
    n = len(lib_text)
    while pos < n and depth > 0:
        ch = lib_text[pos]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
        pos += 1
    return lib_text[m.end() : pos - 1] if depth == 0 else None


def validate_liberty_file(lib_path: Path) -> list[str]:
    """Validate Liberty syntax, `;`-terminated `area`, balanced braces, and clk/ena/rst_n arcs."""
    errors: list[str] = []
    if not lib_path.is_file() or lib_path.stat().st_size == 0:
        return [f"{lib_path.name}: missing or 0-byte Liberty file"]
    text = lib_path.read_text(encoding="utf-8", errors="replace")
    if not re.search(r"\blibrary\s*\(", text):
        errors.append(f"{lib_path.name}: missing library(...) header")
    opens, closes = text.count("{"), text.count("}")
    if opens == 0 or opens != closes:
        errors.append(f"{lib_path.name}: unbalanced braces ({{={opens}, }}={closes})")
    for lineno, line in enumerate(text.splitlines(), start=1):
        stripped = line.strip()
        if re.match(r"^area\s*:", stripped) and not stripped.endswith(";"):
            errors.append(f"{lib_path.name}:{lineno}: missing trailing ';' on {stripped!r}")
    for pin_name in ("clk", "ena", "rst_n"):
        blk = _extract_liberty_pin_block(text, pin_name)
        if blk is None:
            errors.append(f"{lib_path.name}: missing pin({pin_name}) block")
        elif "timing()" not in blk:
            errors.append(f"{lib_path.name}: pin({pin_name}) missing timing() arc")
    return errors


def parse_spice_subckts(spice_text: str) -> dict[str, list[str]]:
    """Parse `.subckt <name> <ports...>` headers (joining `+` continuations) into name -> ports."""
    logical_lines: list[str] = []
    for raw in spice_text.splitlines():
        s = raw.strip()
        if not s or s.startswith("*"):
            continue
        if s.startswith("+") and logical_lines:
            logical_lines[-1] = logical_lines[-1] + " " + s[1:].strip()
        else:
            logical_lines.append(s)
    subckts: dict[str, list[str]] = {}
    for line in logical_lines:
        m = re.match(r"^\.subckt\s+(\S+)\s*(.*)$", line, flags=re.IGNORECASE)
        if m:
            name = m.group(1)
            ports = [tok for tok in m.group(2).split() if "=" not in tok]
            subckts[name] = ports
    return subckts


def validate_spice_macro_port_parity(bundle_dir: Path) -> list[str]:
    """Assert exact `.subckt` port-name & port-order parity between final/spice and macros/*."""
    final_spice = bundle_dir / "final" / "spice" / "megabytebeat_macro.spice"
    if not final_spice.is_file() or final_spice.stat().st_size == 0:
        return ["final/spice/megabytebeat_macro.spice: missing or empty"]
    top_subckts = parse_spice_subckts(final_spice.read_text(encoding="utf-8", errors="replace"))
    errors: list[str] = []
    macro_specs = (
        ("sc_adc_ramp_1ch_4b", (bundle_dir / "macros/adc/sc_adc_ramp_1ch_4b.spice",)),
        ("sc_adc_ramp_1ch_8b", (bundle_dir / "macros/adc/sc_adc_ramp_1ch_8b.spice",)),
        (
            "r2r_ladder_8bit",
            (
                bundle_dir / "macros/dac/r2r_ladder_8bit.lvs.spice",
                bundle_dir / "macros/dac/r2r_ladder_8bit.spice",
            ),
        ),
    )
    for cell_name, candidates in macro_specs:
        macro_path = next((p for p in candidates if p.is_file()), None)
        if macro_path is None:
            errors.append(f"missing staged SPICE for {cell_name}")
            continue
        macro_subckts = parse_spice_subckts(
            macro_path.read_text(encoding="utf-8", errors="replace")
        )
        if cell_name not in macro_subckts:
            errors.append(f"{macro_path.name}: missing .subckt {cell_name}")
            continue
        if cell_name not in top_subckts:
            errors.append(f"final/spice/megabytebeat_macro.spice: missing .subckt {cell_name}")
            continue
        got = top_subckts[cell_name]
        exp = macro_subckts[cell_name]
        if got != exp:
            errors.append(
                f"{cell_name} SPICE port parity mismatch: "
                f"final/spice={got} vs {macro_path.name}={exp}"
            )
    return errors


def _parse_vh_module_ports(vh_text: str, module_name: str = "megabytebeat_macro") -> set[str]:
    """Extract declared port identifiers from `module <module_name> (...)` after stripping comments."""
    clean = chip.strip_verilog_comments(vh_text)
    m = re.search(rf"\bmodule\s+{re.escape(module_name)}\s*\(([^;]*?)\)\s*;", clean, re.DOTALL)
    if not m:
        return set()
    body = re.sub(r"\[[^\]]*\]", " ", m.group(1))
    keywords = {
        "input",
        "output",
        "inout",
        "wire",
        "reg",
        "logic",
        "signed",
        "unsigned",
        "ifdef",
        "ifndef",
        "endif",
        "else",
        "USE_POWER_PINS",
    }
    ports: set[str] = set()
    for line in body.splitlines():
        if line.lstrip().startswith("`"):
            continue
        for tok in re.findall(r"\b[A-Za-z_][A-Za-z0-9_]*\b", line):
            if tok not in keywords:
                ports.add(tok)
    return ports


def rewrite_config_for_ishikai(config_text: str) -> str:
    """Rewrite dir:: paths (from either ishikai/ or gen/) for chip/macros/megabytebeat/."""
    rewritten = config_text
    for prefix in (
        "dir::../adc/",
        "dir::../dac/",
        "dir::../stuff/",
        "dir::../gen/ishikai/",
        "dir::ishikai/",
    ):
        rewritten = rewritten.replace(prefix, "dir::src/")
    rewritten = rewritten.replace(
        "dir::../ishikai/megabytebeat_macro.sv", "dir::src/megabytebeat_macro.sv"
    )
    rewritten = rewritten.replace("dir::../ishikai/", "dir::")
    rewritten = rewritten.replace("dir::../gen/", "dir::macros/")
    rewritten = rewritten.replace("dir::adc/", "dir::macros/adc/")
    rewritten = rewritten.replace("dir::dac/", "dir::macros/dac/")
    rewritten = rewritten.replace("dir::megabytebeat_macro.sv", "dir::src/megabytebeat_macro.sv")
    return rewritten


def stage_bundle(
    repo_root: Path,
    final_dir: Path,
    out_dir: Path,
    config_path: Path | None = None,
) -> dict:
    """Copy sources, analog sub-macros, self-contained config, pin order, SDC, and final views."""
    gen_dir = repo_root / "gen"
    ishikai_dir = repo_root / "ishikai"

    if out_dir.exists():
        shutil.rmtree(out_dir)
    bundle_src = out_dir / "src"
    bundle_macros = out_dir / "macros"
    bundle_final = out_dir / "final"
    bundle_src.mkdir(parents=True)
    bundle_macros.mkdir(parents=True)
    bundle_final.mkdir(parents=True)

    for rel_src, dst_name in REQUIRED_SRC_FILES:
        path = repo_root / rel_src
        if not path.is_file():
            raise FileNotFoundError(f"Missing required source file: {path}")
        shutil.copy2(path, bundle_src / dst_name)

    for rel in REQUIRED_MACRO_FILES:
        path = gen_dir / rel
        if not path.is_file():
            raise FileNotFoundError(f"Missing required analog macro file: {path}")
        dst = bundle_macros / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, dst)

    shutil.copy2(ishikai_dir / "megabytebeat_macro.sv", bundle_src / "megabytebeat_macro.sv")
    shutil.copy2(ishikai_dir / "megabytebeat_macro.sdc", out_dir / "megabytebeat_macro.sdc")
    shutil.copy2(ishikai_dir / "pin_order.cfg", out_dir / "pin_order.cfg")

    resolved_cfg = config_path if config_path is not None else (ishikai_dir / "config.yaml")
    if not resolved_cfg.is_file():
        raise FileNotFoundError(f"Missing LibreLane config file: {resolved_cfg}")
    generated_pdn = resolved_cfg.parent / "pdn_cfg.tcl"
    pdn_src = generated_pdn if generated_pdn.is_file() else (ishikai_dir / "pdn_cfg.tcl")
    shutil.copy2(pdn_src, out_dir / "pdn_cfg.tcl")
    config_text = resolved_cfg.read_text(encoding="utf-8")
    # Stage any VSRC_LOC_FILES `.loc` files referenced alongside resolved_cfg
    for rel in re.findall(r"dir::([^\s,'\"\]]+\.loc)", config_text):
        src_loc = (resolved_cfg.parent / rel).resolve()
        if not src_loc.is_file():
            raise FileNotFoundError(f"Missing VSRC_LOC_FILES entry: {src_loc}")
        dst_loc = out_dir / Path(rel).name
        shutil.copy2(src_loc, dst_loc)
    (out_dir / "config.yaml").write_text(
        rewrite_config_for_ishikai(config_text),
        encoding="utf-8",
    )

    for entry in FINAL_VIEW_ENTRIES:
        src_entry = final_dir / entry
        if not src_entry.exists():
            raise FileNotFoundError(f"Missing required LibreLane final view: {src_entry}")
        dst_entry = bundle_final / entry
        if src_entry.is_dir():
            shutil.copytree(src_entry, dst_entry)
        else:
            shutil.copy2(src_entry, dst_entry)

    # Normalize OpenSTA `write_timing_model` missing trailing ';' on `area : <num>` across all 9 corners.
    for corner in REQUIRED_LIB_CORNERS:
        lib_path = bundle_final / "lib" / corner / f"megabytebeat_macro__{corner}.lib"
        if lib_path.is_file():
            orig = lib_path.read_text(encoding="utf-8")
            patched = normalize_liberty_semicolons(orig)
            if patched != orig:
                lib_path.write_text(patched, encoding="utf-8")

    return validate_bundle(out_dir)


def validate_spef_and_sdf_views(bundle_dir: Path) -> list[str]:
    """Validate bundled `final/spef/` and `final/sdf/` corners, non-emptiness, and headers (M-09)."""
    errors: list[str] = []
    final_dir = bundle_dir / "final"
    spef_dir = final_dir / "spef"
    sdf_dir = final_dir / "sdf"

    if not spef_dir.is_dir():
        errors.append("final/spef: missing directory")
    else:
        for corner in REQUIRED_SPEF_CORNERS:
            p = spef_dir / corner / f"megabytebeat_macro.{corner}.spef"
            if not p.is_file():
                errors.append(f"final/spef/{corner}/{p.name}: missing required SPEF corner")
        spef_files = sorted(spef_dir.rglob("*.spef"))
        if not spef_files:
            errors.append("final/spef: contains no .spef files")
        for sf in spef_files:
            rel = str(sf.relative_to(bundle_dir))
            if sf.stat().st_size == 0:
                errors.append(f"{rel}: empty (0-byte) SPEF file")
                continue
            head = sf.read_text(encoding="utf-8", errors="replace")[:512]
            if "*SPEF" not in head or '*DESIGN "megabytebeat_macro"' not in head:
                errors.append(f"{rel}: missing '*SPEF' or '*DESIGN \"megabytebeat_macro\"' header")

    if not sdf_dir.is_dir():
        errors.append("final/sdf: missing directory")
    else:
        for corner in REQUIRED_SDF_CORNERS:
            p = sdf_dir / corner / f"megabytebeat_macro__{corner}.sdf"
            if not p.is_file():
                errors.append(f"final/sdf/{corner}/{p.name}: missing required SDF corner")
        sdf_files = sorted(sdf_dir.rglob("*.sdf"))
        if not sdf_files:
            errors.append("final/sdf: contains no .sdf files")
        for df in sdf_files:
            rel = str(df.relative_to(bundle_dir))
            if df.stat().st_size == 0:
                errors.append(f"{rel}: empty (0-byte) SDF file")
                continue
            head = df.read_text(encoding="utf-8", errors="replace")[:512]
            if "(DELAYFILE" not in head or '(DESIGN "megabytebeat_macro")' not in head:
                errors.append(
                    f"{rel}: missing '(DELAYFILE' or '(DESIGN \"megabytebeat_macro\")' header"
                )

    return errors


def validate_bundle(bundle_dir: Path) -> dict:
    """Verify all views consumed by ISHI-KAI macros_gnss.yaml and check signoff metrics."""
    final_dir = bundle_dir / "final"
    required_files = [
        bundle_dir / "config.yaml",
        final_dir / "def" / "megabytebeat_macro.def",
        final_dir / "gds" / "megabytebeat_macro.gds",
        final_dir / "lef" / "megabytebeat_macro.lef",
        final_dir / "nl" / "megabytebeat_macro.nl.v",
        final_dir / "pnl" / "megabytebeat_macro.pnl.v",
        final_dir / "sdc" / "megabytebeat_macro.sdc",
        final_dir / "spice" / "megabytebeat_macro.spice",
        final_dir / "vh" / "megabytebeat_macro.vh",
        final_dir / "metrics.json",
        bundle_dir / "src" / "megabytebeat_macro.sv",
        *(bundle_dir / "src" / dst_name for _, dst_name in REQUIRED_SRC_FILES),
        *(bundle_dir / "macros" / rel for rel in REQUIRED_MACRO_FILES),
    ]
    for corner in REQUIRED_LIB_CORNERS:
        required_files.append(final_dir / "lib" / corner / f"megabytebeat_macro__{corner}.lib")
    for corner in REQUIRED_SPEF_CORNERS:
        required_files.append(final_dir / "spef" / corner / f"megabytebeat_macro.{corner}.spef")
    for corner in REQUIRED_SDF_CORNERS:
        required_files.append(final_dir / "sdf" / corner / f"megabytebeat_macro__{corner}.sdf")

    missing = [str(p.relative_to(bundle_dir)) for p in required_files if not p.is_file()]
    if missing:
        raise RuntimeError(f"Bundle is missing required views: {', '.join(missing)}")

    empty = [str(p.relative_to(bundle_dir)) for p in required_files if p.stat().st_size == 0]
    if empty:
        raise RuntimeError(f"Bundle has empty (0-byte) required views: {', '.join(empty)}")

    # Structural header checks on binary/physical views.
    gds_path = final_dir / "gds" / "megabytebeat_macro.gds"
    with gds_path.open("rb") as fh:
        gds_magic = fh.read(4)
    if gds_magic != GDSII_HEADER_MAGIC:
        raise RuntimeError(
            f"Staged megabytebeat_macro.gds has invalid GDSII header magic: {gds_magic!r}"
        )

    lef_text = (final_dir / "lef" / "megabytebeat_macro.lef").read_text(
        encoding="utf-8", errors="replace"
    )
    if not re.search(r"^\s*MACRO\s+megabytebeat_macro\b", lef_text, flags=re.MULTILINE):
        raise RuntimeError("Staged megabytebeat_macro.lef is missing 'MACRO megabytebeat_macro'")

    lib_errors: list[str] = []
    for corner in REQUIRED_LIB_CORNERS:
        lib_path = final_dir / "lib" / corner / f"megabytebeat_macro__{corner}.lib"
        lib_errors.extend(validate_liberty_file(lib_path))
    if lib_errors:
        raise RuntimeError("Staged Liberty validation failed: " + "; ".join(lib_errors))

    spice_errors = validate_spice_macro_port_parity(bundle_dir)
    if spice_errors:
        raise RuntimeError("Staged SPICE port parity failed: " + "; ".join(spice_errors))

    spef_sdf_errors = validate_spef_and_sdf_views(bundle_dir)
    if spef_sdf_errors:
        raise RuntimeError("Staged SPEF/SDF validation failed: " + "; ".join(spef_sdf_errors))

    # Verify staged config.yaml is self-contained (every dir:: ref exists inside bundle_dir
    # and programmatic macro + FIRM stdcell placements + VSRC_LOC_FILES are baked in).
    cfg_text = (bundle_dir / "config.yaml").read_text(encoding="utf-8")
    if "instances:" not in cfg_text:
        raise RuntimeError("Staged bundle config.yaml is missing 'instances:'")
    if "VSRC_LOC_FILES:" not in cfg_text:
        raise RuntimeError("Staged bundle config.yaml is missing 'VSRC_LOC_FILES:'")
    pdn_text = (
        (bundle_dir / "pdn_cfg.tcl").read_text(encoding="utf-8")
        if (bundle_dir / "pdn_cfg.tcl").is_file()
        else ""
    )
    if "MANUAL_GLOBAL_PLACEMENTS:" not in cfg_text and 'setPlacementStatus "FIRM"' not in pdn_text:
        raise RuntimeError(
            "Staged bundle is missing pinned analog stdcells "
            "(neither MANUAL_GLOBAL_PLACEMENTS in config.yaml nor FIRM pins in pdn_cfg.tcl)"
        )
    broken_refs = [
        rel
        for rel in re.findall(r"dir::([^\s,'\"\]]+)", cfg_text)
        if not (bundle_dir / rel).is_file() or (bundle_dir / rel).stat().st_size == 0
    ]
    if broken_refs:
        raise RuntimeError(f"Staged config.yaml has broken dir:: refs: {', '.join(broken_refs)}")

    vh_text = (final_dir / "vh" / "megabytebeat_macro.vh").read_text(encoding="utf-8")
    declared_ports = _parse_vh_module_ports(vh_text, "megabytebeat_macro")
    missing_ports = [port for port in EXPECTED_VH_PORTS if port not in declared_ports]
    if missing_ports:
        raise RuntimeError(
            f"Staged megabytebeat_macro.vh missing expected ports: {', '.join(missing_ports)}"
        )

    metrics = json.loads((final_dir / "metrics.json").read_text(encoding="utf-8"))
    failures = []
    for key in ZERO_METRIC_GATES:
        val = metrics.get(key)
        if not _is_strict_zero(val):
            failures.append(f"{key}={val} (expected 0)")

    for key, val in metrics.items():
        if key.startswith("design__power_grid_violation__count__net:"):
            if not _is_strict_zero(val):
                failures.append(f"{key}={val} (expected 0)")

    antenna_val = _get_antenna_violations(metrics)
    if not _is_strict_zero(antenna_val):
        failures.append(f"antenna_violations={antenna_val} (expected 0)")

    for key in ("timing__setup__wns", "timing__hold__wns"):
        val = metrics.get(key)
        if not _is_finite_nonneg(val):
            failures.append(f"{key}={val} (expected finite >= 0)")

    for prefix in ("design__max_slew_violation__count", "design__max_cap_violation__count"):
        agg = metrics.get(prefix)
        if not _is_strict_zero(agg):
            failures.append(f"{prefix}={agg} (expected 0)")

    # Require every one of the 9 expected PVT STA corners to be present and violation-free.
    for corner in REQUIRED_LIB_CORNERS:
        for wns_key in (
            f"timing__setup__wns__corner:{corner}",
            f"timing__hold__wns__corner:{corner}",
        ):
            val = metrics.get(wns_key)
            if not _is_finite_nonneg(val):
                failures.append(f"{wns_key}={val} (expected finite >= 0)")
        for zero_key in (
            f"timing__setup_vio__count__corner:{corner}",
            f"timing__hold_vio__count__corner:{corner}",
            f"design__max_slew_violation__count__corner:{corner}",
            f"design__max_cap_violation__count__corner:{corner}",
        ):
            val = metrics.get(zero_key)
            if not _is_strict_zero(val):
                failures.append(f"{zero_key}={val} (expected 0)")

    failures.extend(validate_ir_drop_metrics(metrics))

    min_decap_pf = ishikai_floorplan.calibrated_pdn_profile()["min_decap_pf"]
    _, decap_pf = chip.parse_netlist_fillcap_decap_pf(
        final_dir / "pnl" / "megabytebeat_macro.pnl.v"
    )
    metrics["ishikai__onchip_decap_pf"] = round(decap_pf, 2)
    if not chip.is_finite_number(decap_pf) or decap_pf < min_decap_pf:
        failures.append(
            f"onchip_decap_pf={decap_pf:.2f} pF (expected >= {min_decap_pf:.1f} pF from fillcap_*)"
        )

    if failures:
        raise RuntimeError("Signoff metric gate failed: " + "; ".join(failures))

    return metrics


def _format_corner_violation(metrics: dict, metric_prefix: str) -> str:
    """Format worst-corner violation count alongside nom_tt and violating corner(s)."""
    worst = metrics.get(metric_prefix)
    corner_prefix = f"{metric_prefix}__corner:"
    corner_vals = {
        key[len(corner_prefix) :]: val
        for key, val in metrics.items()
        if key.startswith(corner_prefix) and val is not None
    }
    if worst is None and corner_vals:
        worst = max(corner_vals.values())
    if worst is None:
        return "`?`"
    nom_tt = corner_vals.get("nom_tt_025C_5v00")
    worst_corners = sorted(c for c, v in corner_vals.items() if v == worst and v > 0)
    if worst == 0:
        return "`0` (all corners clean)"
    details = []
    if worst_corners:
        if len(worst_corners) == len(corner_vals) and len(worst_corners) > 1:
            details.append(f"all {len(worst_corners)} corners")
        else:
            details.append(f"worst: {', '.join(worst_corners)}")
    if nom_tt is not None:
        details.append(f"nom_tt: {nom_tt}")
    if details:
        return f"`{worst}` ({'; '.join(details)})"
    return f"`{worst}`"


def _format_ir_drop_summary(metrics: dict) -> str:
    """Format calibrated static IR drop for VDD_BB and VSS in mV."""
    parts = []
    for net in IR_DROP_NETS:
        worst_v = chip.get_net_ir_drop_worst(metrics, net)
        avg_v = chip.get_net_ir_drop_avg(metrics, net)
        if worst_v is not None and avg_v is not None:
            parts.append(f"{net}: `{worst_v * 1e3:.2f}` mV worst / `{avg_v * 1e3:.2f}` mV avg")
        elif worst_v is not None:
            parts.append(f"{net}: `{worst_v * 1e3:.2f}` mV worst")
    if parts:
        return "; ".join(parts)
    worst = metrics.get("ir__drop__worst")
    avg = metrics.get("ir__drop__avg")
    if worst is not None and avg is not None:
        return f"`{float(worst) * 1e3:.2f}` mV worst / `{float(avg) * 1e3:.2f}` mV avg"
    return "`?`"


def format_summary(metrics: dict) -> str:
    """Render a compact Markdown summary of macro signoff metrics."""
    util_pct = float(metrics.get("design__instance__utilization", 0.0)) * 100.0
    stdcells = metrics.get("design__instance__count__stdcell", "?")
    setup_ws = metrics.get("timing__setup__ws", "?")
    hold_ws = metrics.get("timing__hold__ws", "?")
    antenna_val = _get_antenna_violations(metrics)
    slew_str = _format_corner_violation(metrics, "design__max_slew_violation__count")
    cap_str = _format_corner_violation(metrics, "design__max_cap_violation__count")
    ir_str = _format_ir_drop_summary(metrics)
    decap_pf = metrics.get("ishikai__onchip_decap_pf")
    decap_str = f"`{float(decap_pf):.1f}` pF (`fillcap_*`)" if decap_pf is not None else "`?`"
    lines = [
        "### ISHI会 `megabytebeat_macro` Signoff Summary",
        "",
        "| Metric | Value |",
        "| --- | --- |",
        f"| Die BBox | `{metrics.get('design__die__bbox', '?')}` |",
        f"| Stdcells / Utilization | `{stdcells}` (`{util_pct:.1f}%`) |",
        f"| Magic DRC / KLayout DRC | `{metrics.get('magic__drc_error__count')}` / `{metrics.get('klayout__drc_error__count')}` |",
        f"| KLayout XOR / Netgen LVS | `{metrics.get('design__xor_difference__count')}` / `{metrics.get('design__lvs_error__count')}` |",
        f"| Antenna / Route DRC | `{antenna_val}` / `{metrics.get('route__drc_errors')}` |",
        f"| STA Setup WS / Hold WS | `{setup_ws}` ns / `{hold_ws}` ns |",
        f"| Max Slew Violations (worst corner) | {slew_str} |",
        f"| Max Cap Violations (worst corner) | {cap_str} |",
        f"| Static IR Drop (calibrated VSRC) | {ir_str} |",
        f"| On-Chip Decap (`fillcap_*`) | {decap_str} |",
        "",
    ]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, required=True)
    parser.add_argument("--final-dir", type=Path, required=True)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=None)
    parser.add_argument("--summary-file", type=Path, default=None)
    args = parser.parse_args()

    metrics = stage_bundle(
        args.repo_root,
        args.final_dir,
        args.out_dir,
        config_path=args.config,
    )
    summary = format_summary(metrics)
    print(summary)
    if args.summary_file is not None:
        with args.summary_file.open("a", encoding="utf-8") as fh:
            fh.write(summary + "\n")


if __name__ == "__main__":
    main()
