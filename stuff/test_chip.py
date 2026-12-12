# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for target-agnostic `stuff/chip.py` utilities and `stuff/gf180.py` PDK constants."""

from __future__ import annotations

from pathlib import Path

import pytest

from stuff import chip, gf180


def test_gf180_owns_pdk_constants_and_chip_is_target_agnostic() -> None:
    """Verify GF180MCU 7T 5V0 PDK constants live in `stuff/gf180.py` and `stuff/chip.py` stays target-agnostic."""
    assert gf180.SITE_W == 0.56
    assert gf180.ROW_H == 3.92
    assert gf180.ENDCAP_W == gf180.STDCELL_INFO[gf180.ENDCAP_CELL].width == 1.12
    assert gf180.TAP_W == gf180.STDCELL_INFO[gf180.FILLTIE_CELL].width == 1.12
    assert gf180.TAP_PITCH == 39.20
    assert gf180.CLKBUF20_W == gf180.STDCELL_INFO[gf180.CLKBUF_20_CELL].width == 34.72
    assert gf180.M3_PITCH == 0.56
    assert len(gf180.DLY_EXCLUDED_CELLS) == 12
    assert all(c.startswith(f"{gf180.SC_LIB}__dly") for c in gf180.DLY_EXCLUDED_CELLS)
    assert gf180.FILLCAP_4_CAP_FF == 5.18
    assert gf180.FILLCAP_UNIT_WEIGHTS == {
        "fillcap_4": 1,
        "fillcap_8": 2,
        "fillcap_16": 4,
        "fillcap_32": 8,
        "fillcap_64": 16,
    }

    for removed in (
        "FILLCAP_4_CAP_FF",
        "FILLCAP_UNIT_WEIGHTS",
        "DLY_EXCLUDED_CELLS",
        "ENDCAP_W",
        "TAP_W",
        "TAP_PITCH",
        "CLKBUF20_W",
        "M3_PITCH",
        "TT_PDN_VOFFSET",
        "parse_tt_def_template",
        "parse_ishikai_pin_order",
        "plan_tinytapeout_placements",
        "plan_tinytapeout_vsrc_locations",
        "plan_ishikai_placements",
        "plan_ishikai_vsrc_locations",
        "calibrated_pdn_profile",
    ):
        assert not hasattr(chip, removed), f"stuff.chip should not expose {removed}"


def test_parse_netlist_fillcap_decap_pf_uses_gf180_weights(tmp_path: Path) -> None:
    """Verify `parse_netlist_fillcap_decap_pf` strips Verilog comments and sums weighted units."""
    pnl = tmp_path / "netlist.pnl.v"
    pnl.write_text(
        "\n".join(
            [
                "// gf180mcu_fd_sc_mcu7t5v0__fillcap_64 ignored_line ();",
                "/* gf180mcu_fd_sc_mcu7t5v0__fillcap_32 ignored_block (); */",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_4 u0 ();",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_8 u1 ();",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_16 u2 ();",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_32 u3 ();",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_64 u4 ();",
            ]
        ),
        encoding="utf-8",
    )
    counts, decap_pf = chip.parse_netlist_fillcap_decap_pf(pnl)
    assert counts == {
        "fillcap_4": 1,
        "fillcap_8": 1,
        "fillcap_16": 1,
        "fillcap_32": 1,
        "fillcap_64": 1,
    }
    expected_pf = sum(gf180.FILLCAP_UNIT_WEIGHTS.values()) * gf180.FILLCAP_4_CAP_FF * 1e-3
    assert decap_pf == pytest.approx(expected_pf, rel=1e-9)


def test_corner_voltage_vsrc_and_ir_drop_helpers() -> None:
    """Verify `corner_voltage`, `format_vsrc_loc`, and `validate_ir_drop_metrics`."""
    assert chip.corner_voltage({"DEFAULT_CORNER": "nom_ss_125C_4v50"}) == 4.5
    assert chip.corner_voltage({"DEFAULT_CORNER": "nom_ss_125C_3v00"}) == 3.0
    assert chip.corner_voltage({"VDD_PIN_VOLTAGE": 3.3}) == 3.3
    assert chip.corner_voltage({}, default=5.0) == 5.0

    assert chip.format_vsrc_loc([(1.5, 2.25, 8.0, 4.5)]) == "1.500,2.250,8.000,4.500\n"
    with pytest.raises(ValueError, match="non-empty"):
        chip.format_vsrc_loc([])

    ok_metrics = {
        "ir__drop__worst": 0.02,
        "design_powergrid__drop__worst__net:VDD_BB": 0.02,
        "design_powergrid__drop__worst__net:VSS": 0.015,
    }
    assert chip.validate_ir_drop_metrics(ok_metrics, nets=("VDD_BB", "VSS"), max_drop_v=0.2) == []
    bad = chip.validate_ir_drop_metrics(ok_metrics, nets=("VDD_BB", "VSS"), max_drop_v=0.01)
    assert len(bad) == 3
