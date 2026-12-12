# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""CLI entrypoint for `python -m ishikai` (builds passive macros & emits ISHI-KAI LibreLane config)."""

from __future__ import annotations

import argparse
from pathlib import Path

from ishikai import floorplan
from stuff import REPO_ROOT, chip


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--verilog",
        type=Path,
        default=None,
        help="Path to XLS-generated megabytebeat.v",
    )
    ap.add_argument(
        "--adc8-verilog",
        type=Path,
        default=None,
        help="Path to XLS-generated adc_ramp_8b.v (default: gen/ishikai/adc_ramp_8b.v)",
    )
    ap.add_argument("--base-config", type=Path, default=None)
    ap.add_argument("--pin-order", type=Path, default=None)
    ap.add_argument("--core-inst", type=str, default="u_megabytebeat")
    ap.add_argument("--adc8-inst", type=str, default="u_adc_ramp_8b")
    ap.add_argument(
        "--adc-out-dir",
        type=Path,
        default=REPO_ROOT / "gen/adc",
        help="Output directory for passive r2r_ladder_{4,8}bit_sum macro builds (default: gen/adc)",
    )
    ap.add_argument(
        "--dac-out-dir",
        type=Path,
        default=REPO_ROOT / "gen/dac",
        help="Output directory for passive r2r_ladder_8bit macro build (default: gen/dac)",
    )
    ap.add_argument(
        "--skip-macros",
        "--skip-dac",
        dest="skip_macros",
        action="store_true",
        help="Skip building/verifying passive ADC/DAC macros and only emit LibreLane config",
    )
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args(argv)

    gen_ishikai = REPO_ROOT / "gen/ishikai"
    verilog = args.verilog or (gen_ishikai / "megabytebeat.v")
    adc8_verilog = args.adc8_verilog
    if adc8_verilog is None:
        for cand in (
            verilog.with_name("adc_ramp_8b.v"),
            gen_ishikai / "adc_ramp_8b.v",
        ):
            if cand.is_file():
                adc8_verilog = cand
                break
    out = args.out or (REPO_ROOT / "gen/ishikai_config.yaml")

    if not args.skip_macros:
        chip.build_required_macros(
            verilog,
            core_inst=args.core_inst,
            adc_out_dir=args.adc_out_dir,
            dac_out_dir=args.dac_out_dir,
            adc8_verilog_path=adc8_verilog,
            adc8_inst=args.adc8_inst,
        )

    floorplan.generate_config(
        verilog_path=verilog,
        out_path=out,
        base_config_path=args.base_config,
        pin_order_path=args.pin_order,
        core_inst=args.core_inst,
        adc8_verilog_path=adc8_verilog,
        adc8_inst=args.adc8_inst,
    )


if __name__ == "__main__":
    main()
