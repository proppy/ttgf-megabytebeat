# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""CLI entrypoint for `python -m ttgf` (builds passive macros & emits TT LibreLane config)."""

from __future__ import annotations

import argparse
from pathlib import Path

from stuff import REPO_ROOT, chip
from ttgf import floorplan


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--verilog",
        type=Path,
        default=None,
        help="Path to XLS-generated megabytebeat.sv",
    )
    ap.add_argument("--base-config", type=Path, default=None)
    ap.add_argument("--def-template", type=Path, default=None)
    ap.add_argument("--core-inst", type=str, default="u_megabytebeat")
    ap.add_argument(
        "--adc-out-dir",
        type=Path,
        default=REPO_ROOT / "gen/adc",
        help="Output directory for passive r2r_ladder_4bit_sum macro builds (default: gen/adc)",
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

    verilog = args.verilog or (REPO_ROOT / "gen/ttgf/megabytebeat.sv")
    out = args.out or (REPO_ROOT / "gen/tt_config.json")

    if not args.skip_macros:
        chip.build_required_macros(
            verilog,
            core_inst=args.core_inst,
            adc_out_dir=args.adc_out_dir,
            dac_out_dir=args.dac_out_dir,
        )

    floorplan.generate_config(
        verilog_path=verilog,
        out_path=out,
        base_config_path=args.base_config,
        def_template_path=args.def_template,
        core_inst=args.core_inst,
    )


if __name__ == "__main__":
    main()
