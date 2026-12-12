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

# Calibrated static IR-drop signoff threshold: 5% of slow-corner VDD_BB (4.50 V -> 225 mV) per rail
MAX_STATIC_IR_DROP_V = 0.225
IR_DROP_NETS = ("VDD_BB", "VSS")


def _get_antenna_violations(metrics: dict) -> int | None:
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

    missing = [str(p.relative_to(bundle_dir)) for p in required_files if not p.is_file()]
    if missing:
        raise RuntimeError(f"Bundle is missing required views: {', '.join(missing)}")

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
        if not (bundle_dir / rel).is_file()
    ]
    if broken_refs:
        raise RuntimeError(f"Staged config.yaml has broken dir:: refs: {', '.join(broken_refs)}")

    vh_text = (final_dir / "vh" / "megabytebeat_macro.vh").read_text(encoding="utf-8")
    missing_ports = [
        port
        for port in (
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
        if not re.search(rf"\b{port}\b", vh_text)
    ]
    if missing_ports:
        raise RuntimeError(
            f"Staged megabytebeat_macro.vh missing expected ports: {', '.join(missing_ports)}"
        )

    metrics = json.loads((final_dir / "metrics.json").read_text(encoding="utf-8"))
    failures = []
    for key in ZERO_METRIC_GATES:
        val = metrics.get(key)
        if val != 0:
            failures.append(f"{key}={val} (expected 0)")

    antenna_val = _get_antenna_violations(metrics)
    if antenna_val != 0:
        failures.append(f"antenna_violations={antenna_val} (expected 0)")

    for key in ("timing__setup__wns", "timing__hold__wns"):
        val = metrics.get(key)
        if val is None or val < 0:
            failures.append(f"{key}={val} (expected >= 0)")

    for prefix in ("design__max_slew_violation__count", "design__max_cap_violation__count"):
        vals = [
            val
            for key, val in metrics.items()
            if (key == prefix or key.startswith(f"{prefix}__corner:")) and val is not None
        ]
        if not vals or max(vals) != 0:
            failures.append(f"{prefix}={max(vals) if vals else None} (expected 0)")

    failures.extend(validate_ir_drop_metrics(metrics))

    min_decap_pf = chip.calibrated_pdn_profile("ishikai")["min_decap_pf"]
    _, decap_pf = chip.parse_netlist_fillcap_decap_pf(
        final_dir / "pnl" / "megabytebeat_macro.pnl.v"
    )
    metrics["ishikai__onchip_decap_pf"] = round(decap_pf, 2)
    if decap_pf < min_decap_pf:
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
