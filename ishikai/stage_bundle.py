#!/usr/bin/env python3
"""Stage and validate a drop-in megabytebeat_macro bundle for ishi-kai/wafer_space_RUN3_sample."""

from __future__ import annotations

import argparse
import json
import math
import re
import shutil
from pathlib import Path

REQUIRED_SRC_FILES: tuple[tuple[str, str], ...] = (
    ("adc/adc_ramp.x", "adc_ramp.x"),
    ("gen/ishikai/adc_ramp_8b.v", "adc_ramp_8b.v"),
    ("bytebeat/bytebeat.x", "bytebeat.x"),
    ("ishikai/clk_div.x", "clk_div.x"),
    ("gen/ishikai/clk_div.v", "clk_div.v"),
    ("dac/dac.x", "dac.x"),
    ("stuff/input_sync.v", "input_sync.v"),
    ("bytebeat/megabytebeat.x", "megabytebeat.x"),
    ("gen/ishikai/megabytebeat.ir", "megabytebeat.ir"),
    ("gen/ishikai/megabytebeat.opt.ir", "megabytebeat.opt.ir"),
    ("gen/ishikai/megabytebeat.v", "megabytebeat.v"),
    ("adc/r2r_ladder_4bit_sum.v", "r2r_ladder_4bit_sum.v"),
    ("dac/r2r_ladder_8bit.v", "r2r_ladder_8bit.v"),
    ("adc/r2r_ladder_8bit_sum.v", "r2r_ladder_8bit_sum.v"),
    ("adc/sc_adc_ramp_1ch_4b.v", "sc_adc_ramp_1ch_4b.v"),
    ("adc/sc_adc_ramp_1ch_8b.v", "sc_adc_ramp_1ch_8b.v"),
    ("dac/sc_r2r_dac_8bit.v", "sc_r2r_dac_8bit.v"),
)

REQUIRED_MACRO_FILES = (
    "adc/r2r_ladder_4bit_sum.gds",
    "adc/r2r_ladder_4bit_sum.lef",
    "adc/r2r_ladder_4bit_sum.lib",
    "adc/r2r_ladder_4bit_sum.spice",
    "adc/r2r_ladder_4bit_sum.pex.spice",
    "adc/r2r_ladder_8bit_sum.gds",
    "adc/r2r_ladder_8bit_sum.lef",
    "adc/r2r_ladder_8bit_sum.lib",
    "adc/r2r_ladder_8bit_sum.spice",
    "adc/r2r_ladder_8bit_sum.pex.spice",
    "dac/r2r_ladder_8bit.gds",
    "dac/r2r_ladder_8bit.lef",
    "dac/r2r_ladder_8bit.lib",
    "dac/r2r_ladder_8bit.spice",
    "dac/r2r_ladder_8bit.pex.spice",
)

PASSIVE_ANALOG_MACRO_SPICE: tuple[tuple[str, str], ...] = (
    ("adc/r2r_ladder_4bit_sum.spice", "r2r_ladder_4bit_sum"),
    ("adc/r2r_ladder_8bit_sum.spice", "r2r_ladder_8bit_sum"),
    ("dac/r2r_ladder_8bit.spice", "r2r_ladder_8bit"),
)

FINAL_VIEW_ENTRIES = (
    "def",
    "gds",
    "lef",
    "lib",
    "nl",
    "pnl",
    "sdc",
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

ZERO_METRIC_GATES = (
    "flow__errors__count",
    "route__drc_errors",
    "design__xor_difference__count",
    "magic__drc_error__count",
    "klayout__drc_error__count",
    "design__lvs_error__count",
)

ANTENNA_METRIC_KEYS = (
    "route__antenna_violation__count",
    "route__antenna_violation_count",
)


def _is_real_number(val: object) -> bool:
    """True for finite int/float values, explicitly rejecting booleans and NaN/Inf."""
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False
    return math.isfinite(val)


def _is_zero_int(val: object) -> bool:
    return _is_real_number(val) and val == 0


def _get_antenna_violations(metrics: dict) -> int | float | None:
    for key in ANTENNA_METRIC_KEYS:
        if key in metrics and metrics[key] is not None:
            return metrics[key]
    return None


def _unwrap_spice_lines(spice_text: str) -> list[str]:
    """Join SPICE `+` continuation lines into logical statements."""
    out: list[str] = []
    for raw in spice_text.splitlines():
        if raw.startswith("+") and out:
            out[-1] = f"{out[-1]} {raw[1:].strip()}"
        else:
            out.append(raw)
    return out


def normalize_passive_macro_spice_for_bundle(spice_text: str, cell_name: str) -> str:
    """Convert passive R-2R `.SUBCKT <cell> VSS <sig_pins...>` to layout-boundary `.GLOBAL VSS` form.

    Pure-passive poly-resistor R-2R macros have no Metal2 `VSS` pin (resistor bulks sit on the
    shared p-substrate), so LibreLane's `Magic.SpiceExtraction` emits `X` calls with only the
    LEF signal ports (`term in[N-1..0] out [sum_in]`). Using `.GLOBAL VSS` preserves exact
    p-substrate bulk connectivity while guaranteeing 100% positional port parity with
    `final/spice/megabytebeat_macro.spice` for hierarchical `chip_top` LVS/SPICE linking.
    """
    has_global_vss = bool(re.search(r"^\.global\s+.*\bVSS\b", spice_text, flags=re.M | re.I))
    logical_lines = _unwrap_spice_lines(spice_text)
    subckt_re = re.compile(rf"^(\.subckt\s+{re.escape(cell_name)}\s+)(.+)$", re.I)
    out_lines: list[str] = []
    found = False
    for line in logical_lines:
        m = subckt_re.match(line.strip())
        if m:
            found = True
            pins = m.group(2).split()
            filtered = [p for p in pins if p.upper() != "VSS"]
            if len(filtered) != len(pins) and not has_global_vss:
                out_lines.append(".GLOBAL VSS")
                has_global_vss = True
            out_lines.append(f".SUBCKT {cell_name} {' '.join(filtered)}")
        else:
            out_lines.append(line)
    if not found:
        raise ValueError(f"Passive macro SPICE missing '.SUBCKT {cell_name}' header")
    return "\n".join(out_lines) + "\n"


def parse_spice_subckt_headers(spice_text: str) -> dict[str, list[str]]:
    """Return `{subckt_name: [pin0, pin1, ...]}` for all `.subckt` declarations in `spice_text`."""
    headers: dict[str, list[str]] = {}
    for line in _unwrap_spice_lines(spice_text):
        m = re.match(r"^\.subckt\s+(\S+)\s+(.*)$", line.strip(), re.I)
        if m:
            headers[m.group(1)] = m.group(2).split()
    return headers


def parse_spice_subckt_calls(
    spice_text: str, top_subckt: str = "megabytebeat_macro"
) -> list[tuple[str, str, list[str]]]:
    """Return `[(inst_name, subckt_name, [node0, ...]), ...]` for all `X` calls in `top_subckt`."""
    calls: list[tuple[str, str, list[str]]] = []
    in_top = False
    for line in _unwrap_spice_lines(spice_text):
        s = line.strip()
        if not s or s.startswith("*"):
            continue
        m_hdr = re.match(r"^\.subckt\s+(\S+)\b", s, re.I)
        if m_hdr:
            in_top = m_hdr.group(1) == top_subckt
            continue
        if re.match(r"^\.ends\b", s, re.I):
            if in_top:
                break
            continue
        if in_top and s[0] in ("X", "x"):
            toks = s.split()
            if len(toks) >= 3:
                # Strip any `param=val` tokens at the end if present.
                end = len(toks)
                while end > 2 and "=" in toks[end - 1]:
                    end -= 1
                calls.append((toks[0], toks[end - 1], toks[1 : end - 1]))
    return calls


def normalize_liberty_text(lib_text: str) -> str:
    """Fix OpenSTA `write_timing_model` missing trailing `;` on simple attributes (e.g. `area`)."""
    # OpenSTA 3.1 emits `    area : 783336.938 ` without a trailing semicolon in cell headers.
    fixed_lines: list[str] = []
    in_block_comment = False
    for raw in lib_text.splitlines():
        s = raw.strip()
        if in_block_comment:
            if "*/" in s:
                in_block_comment = False
            fixed_lines.append(raw)
            continue
        if s.startswith("/*"):
            if "*/" not in s[2:]:
                in_block_comment = True
            fixed_lines.append(raw)
            continue
        # Match simple `attr : scalar_value` statements missing a trailing semicolon.
        m = re.match(r"^(\s*[A-Za-z_][A-Za-z0-9_]*\s*:\s*[^;{}\n\\]+?)\s*$", raw)
        if m and not s.startswith("//") and not s.endswith((",", "(", ")")):
            fixed_lines.append(f"{m.group(1)};")
        else:
            fixed_lines.append(raw)
    suffix = "\n" if lib_text.endswith("\n") else ""
    return "\n".join(fixed_lines) + suffix


def _strip_liberty_comments(lib_text: str) -> str:
    no_block = re.sub(r"/\*.*?\*/", "", lib_text, flags=re.S)
    return re.sub(r"//[^\n]*", "", no_block)


def validate_liberty_text(
    lib_text: str,
    label: str = "<lib>",
    *,
    cell_name: str = "megabytebeat_macro",
    required_timed_pins: tuple[str, ...] = ("clk", "ena", "rst_n"),
) -> None:
    """Validate Liberty syntax (braces, semicolons) and required cell/pin timing arcs."""
    if not lib_text.strip():
        raise RuntimeError(f"Empty Liberty file: {label}")

    cleaned = _strip_liberty_comments(lib_text)
    depth = 0
    paren_depth = 0
    for lineno, raw in enumerate(cleaned.splitlines(), 1):
        s = raw.strip()
        if not s:
            continue
        for ch in s:
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth < 0:
                    raise RuntimeError(f"{label}:{lineno}: unbalanced closing '}}' in Liberty")
        prev_paren = paren_depth
        paren_depth += s.count("(") - s.count(")")
        if paren_depth < 0:
            raise RuntimeError(f"{label}:{lineno}: unbalanced closing ')' in Liberty")
        # Inside a multi-line parenthesized statement (e.g. values(...)), continuation lines need not end with ';'.
        if prev_paren > 0 or paren_depth > 0:
            continue
        if s.endswith(("{", "}", ";", "\\")):
            continue
        raise RuntimeError(f"{label}:{lineno}: missing trailing ';' on Liberty statement: {s!r}")

    if depth != 0:
        raise RuntimeError(f"{label}: unbalanced braces in Liberty (final depth={depth})")
    if paren_depth != 0:
        raise RuntimeError(
            f"{label}: unbalanced parentheses in Liberty (final depth={paren_depth})"
        )

    cell_re = re.compile(rf'\bcell\s*\(\s*"?{re.escape(cell_name)}"?\s*\)\s*\{{')
    if not cell_re.search(cleaned):
        raise RuntimeError(f"{label}: missing cell({cell_name}) declaration")

    for pin in required_timed_pins:
        m_pin = re.search(rf'\bpin\s*\(\s*"?{re.escape(pin)}"?\s*\)\s*\{{', cleaned)
        if not m_pin:
            raise RuntimeError(f"{label}: missing required pin({pin}) declaration")
        # Extract the pin's brace-delimited body and require at least one timing() arc.
        start = m_pin.end()
        pin_depth = 1
        idx = start
        while idx < len(cleaned) and pin_depth > 0:
            if cleaned[idx] == "{":
                pin_depth += 1
            elif cleaned[idx] == "}":
                pin_depth -= 1
            idx += 1
        pin_body = cleaned[start : idx - 1]
        if "timing()" not in re.sub(r"\s+", "", pin_body):
            raise RuntimeError(f"{label}: pin({pin}) is missing timing() arcs")


def validate_spice_port_parity(bundle_dir: Path) -> None:
    """Verify 100% positional port-count & order parity between macro SPICE and staged `macros/*/*.spice`."""
    top_spice_path = bundle_dir / "final" / "spice" / "megabytebeat_macro.spice"
    top_text = top_spice_path.read_text(encoding="utf-8")
    top_headers = parse_spice_subckt_headers(top_text)
    top_calls = parse_spice_subckt_calls(top_text, top_subckt="megabytebeat_macro")

    if "megabytebeat_macro" not in top_headers:
        raise RuntimeError(f"{top_spice_path}: missing '.subckt megabytebeat_macro' header")

    for rel_path, cell_name in PASSIVE_ANALOG_MACRO_SPICE:
        macro_spice_path = bundle_dir / "macros" / rel_path
        macro_headers = parse_spice_subckt_headers(macro_spice_path.read_text(encoding="utf-8"))
        if cell_name not in macro_headers:
            raise RuntimeError(f"{macro_spice_path}: missing '.SUBCKT {cell_name}' header")
        staged_pins = macro_headers[cell_name]

        if cell_name in top_headers:
            bb_pins = top_headers[cell_name]
            if bb_pins != staged_pins:
                raise RuntimeError(
                    f"SPICE port mismatch for {cell_name}: "
                    f"final/spice blackbox has {bb_pins} vs macros/{rel_path} {staged_pins}"
                )

        cell_calls = [c for c in top_calls if c[1] == cell_name]
        if not cell_calls:
            raise RuntimeError(
                f"{top_spice_path}: expected >=1 instantiation of {cell_name} inside megabytebeat_macro"
            )
        for inst_name, _, call_nodes in cell_calls:
            if len(call_nodes) != len(staged_pins):
                raise RuntimeError(
                    f"SPICE port-count mismatch on {inst_name} ({cell_name}): "
                    f"call has {len(call_nodes)} nodes vs macros/{rel_path} {len(staged_pins)} pins"
                )
            inst_body = inst_name[1:]
            inst_prefix = f"{inst_body}/"
            for idx, (node, pin) in enumerate(zip(call_nodes, staged_pins, strict=True)):
                if node.startswith(inst_prefix):
                    suffix = node[len(inst_prefix) :]
                    if suffix != pin:
                        raise RuntimeError(
                            f"SPICE positional port mismatch on {inst_name} ({cell_name}) arg {idx}: "
                            f"net {node!r} (suffix {suffix!r}) != staged pin {pin!r}"
                        )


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

    passive_spice_map = dict(PASSIVE_ANALOG_MACRO_SPICE)
    for rel in REQUIRED_MACRO_FILES:
        path = gen_dir / rel
        if not path.is_file():
            raise FileNotFoundError(f"Missing required analog macro file: {path}")
        dst = bundle_macros / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        if rel in passive_spice_map:
            dst.write_text(
                normalize_passive_macro_spice_for_bundle(
                    path.read_text(encoding="utf-8"), passive_spice_map[rel]
                ),
                encoding="utf-8",
            )
        else:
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

    # Normalize OpenSTA `write_timing_model` missing trailing `;` (e.g. `area : 783336.938 `).
    for lib_file in sorted((bundle_final / "lib").rglob("*.lib")):
        lib_file.write_text(
            normalize_liberty_text(lib_file.read_text(encoding="utf-8")),
            encoding="utf-8",
        )

    return validate_bundle(out_dir)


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
    ]
    for corner in REQUIRED_LIB_CORNERS:
        required_files.append(final_dir / "lib" / corner / f"megabytebeat_macro__{corner}.lib")
    for rel in REQUIRED_MACRO_FILES:
        required_files.append(bundle_dir / "macros" / rel)

    missing = [str(p.relative_to(bundle_dir)) for p in required_files if not p.is_file()]
    if missing:
        raise RuntimeError(f"Bundle is missing required views: {', '.join(missing)}")

    empty = [str(p.relative_to(bundle_dir)) for p in required_files if p.stat().st_size == 0]
    if empty:
        raise RuntimeError(f"Bundle contains 0-byte views: {', '.join(empty)}")

    # Verify strict Liberty syntax and required timing arcs across all 9 corners.
    for corner in REQUIRED_LIB_CORNERS:
        lib_path = final_dir / "lib" / corner / f"megabytebeat_macro__{corner}.lib"
        validate_liberty_text(
            lib_path.read_text(encoding="utf-8"),
            label=str(lib_path.relative_to(bundle_dir)),
        )

    # Verify hierarchical SPICE port-count and positional-order parity against staged analog macros.
    validate_spice_port_parity(bundle_dir)

    # Verify staged config.yaml is self-contained (every dir:: ref exists inside bundle_dir
    # and programmatic macro + FIRM stdcell placements are baked in).
    cfg_text = (bundle_dir / "config.yaml").read_text(encoding="utf-8")
    if "instances:" not in cfg_text:
        raise RuntimeError("Staged bundle config.yaml is missing 'instances:'")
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
        if not (bundle_dir / rel).is_file()
    ]
    if broken_refs:
        raise RuntimeError(f"Staged config.yaml has broken dir:: refs: {', '.join(broken_refs)}")

    metrics = json.loads((final_dir / "metrics.json").read_text(encoding="utf-8"))
    failures = []
    for key in ZERO_METRIC_GATES:
        val = metrics.get(key)
        if not _is_zero_int(val):
            failures.append(f"{key}={val!r} (expected 0)")

    if "design__disconnected_pin__count" in metrics:
        val = metrics["design__disconnected_pin__count"]
        if not _is_zero_int(val):
            failures.append(f"design__disconnected_pin__count={val!r} (expected 0)")

    antenna_val = _get_antenna_violations(metrics)
    if not _is_zero_int(antenna_val):
        failures.append(f"antenna_violations={antenna_val!r} (expected 0)")

    for key in ("timing__setup__wns", "timing__hold__wns"):
        val = metrics.get(key)
        if not _is_real_number(val) or val < 0:
            failures.append(f"{key}={val!r} (expected finite >= 0)")
        corner_prefix = f"{key}__corner:"
        for ckey, cval in metrics.items():
            if ckey.startswith(corner_prefix) and (not _is_real_number(cval) or cval < 0):
                failures.append(f"{ckey}={cval!r} (expected finite >= 0)")

    for prefix in ("design__max_slew_violation__count", "design__max_cap_violation__count"):
        matching = [
            (key, val)
            for key, val in metrics.items()
            if key == prefix or key.startswith(f"{prefix}__corner:")
        ]
        if not matching:
            failures.append(f"{prefix}=None (expected 0)")
        else:
            bad = [(k, v) for k, v in matching if not _is_zero_int(v)]
            if bad:
                failures.append(f"{prefix} violations: {bad}")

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


def format_summary(metrics: dict) -> str:
    """Render a compact Markdown summary of macro signoff metrics."""
    util_pct = float(metrics.get("design__instance__utilization", 0.0)) * 100.0
    stdcells = metrics.get("design__instance__count__stdcell", "?")
    setup_ws = metrics.get("timing__setup__ws", "?")
    hold_ws = metrics.get("timing__hold__ws", "?")
    antenna_val = _get_antenna_violations(metrics)
    slew_str = _format_corner_violation(metrics, "design__max_slew_violation__count")
    cap_str = _format_corner_violation(metrics, "design__max_cap_violation__count")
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
