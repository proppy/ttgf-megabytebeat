# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Pure-Python contract tests for Tiny Tapeout floorplanning, VSRC, and CLI config generation."""

from __future__ import annotations

import json
from pathlib import Path

from stuff import chip, gf180
from ttgf import __main__ as ttgf_main, floorplan as tt_floorplan


def _write_synthetic_tt_inputs(tmp_path: Path) -> tuple[Path, Path]:
    sv = tmp_path / "megabytebeat.sv"
    sv.write_text(
        "\n".join(
            [
                "module megabytebeat;",
                *(f"  sc_adc_ramp_1ch_4b adc4_{i}_inst ();" for i in range(4)),
                *(f"  sc_r2r_dac_8bit dac8_{i}_inst ();" for i in range(2)),
                "endmodule",
            ]
        ),
        encoding="utf-8",
    )
    def_tmpl = tmp_path / "tt_analog_2x2.def"
    def_tmpl.write_text(
        "\n".join(
            [
                "VERSION 5.8 ;",
                "UNITS DISTANCE MICRONS 2000 ;",
                "DIEAREA ( 0 0 ) ( 1422400 650720 ) ;",
                *(
                    f"ROW ROW_{i} GF018hv5v_green_sc7 6720 {7840 + i * 7840} {'FS' if i % 2 else 'N'} "
                    "DO 1258 BY 1 STEP 1120 0 ;"
                    for i in range(81)
                ),
                "PINS 8 ;",
                *(
                    f"  - ua[{k}] + NET ua[{k}] + DIRECTION INOUT + USE SIGNAL "
                    f"+ PORT + LAYER Metal4 ( -3000 -1000 ) ( 3000 1000 ) "
                    f"+ PLACED ( {654640 - k * 87360} 1000 ) N ;"
                    for k in range(8)
                ),
                "END PINS",
                "END DESIGN",
            ]
        ),
        encoding="utf-8",
    )
    return sv, def_tmpl


def test_tinytapeout_floorplan_and_cli_config_generation(tmp_path: Path) -> None:
    """Verify `ttgf.floorplan` and `python -m ttgf --skip-macros` emit exact placements & VSRC."""
    sv, def_tmpl = _write_synthetic_tt_inputs(tmp_path)

    macros_by_cell, drv_placements = tt_floorplan.plan_tinytapeout_placements(sv, def_tmpl)
    assert len(macros_by_cell[chip.ADC_CELL_NAME]) == 4
    assert len(macros_by_cell[chip.DAC_CELL_NAME]) == 2
    assert len(drv_placements) == 18  # 2x passive DACs * 9 clkbuf_20 drivers

    out_cfg = tmp_path / "gen" / "tt_config.json"
    ttgf_main.main(
        [
            "--skip-macros",
            "--verilog",
            str(sv),
            "--def-template",
            str(def_tmpl),
            "--out",
            str(out_cfg),
        ]
    )
    cfg = json.loads(out_cfg.read_text(encoding="utf-8"))
    assert cfg["MANUAL_GLOBAL_PLACEMENTS"] == drv_placements
    assert cfg["MACROS"][chip.ADC_CELL_NAME]["instances"] == macros_by_cell[chip.ADC_CELL_NAME]
    assert cfg["MACROS"][chip.DAC_CELL_NAME]["instances"] == macros_by_cell[chip.DAC_CELL_NAME]
    assert list(cfg["VSRC_LOC_FILES"].keys()) == ["VPWR", "VGND"]
    assert all(cell in cfg["EXTRA_EXCLUDED_CELLS"] for cell in gf180.DLY_EXCLUDED_CELLS)
    assert (out_cfg.parent / "vsrc_vpwr.loc").is_file()
    assert (out_cfg.parent / "vsrc_vgnd.loc").is_file()
