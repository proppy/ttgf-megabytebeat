# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests verifying LEF antenna pin properties emitted by `stuff/analog.py:export_lef()`."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import re
import sys

import kfactory as kf

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import adc  # noqa: E402
import dac  # noqa: E402
from stuff import analog, gf180  # noqa: E402


@dataclass(frozen=True)
class LefPin:
    """Parsed LEF `PIN` block with strictly validated statement ordering."""

    name: str
    direction: str
    use: str
    shape: str | None
    gate_areas: tuple[str, ...]
    diff_areas: tuple[str, ...]
    layer: str
    rects: tuple[str, ...]


def _parse_lef_pins(lef_text: str) -> dict[str, LefPin]:
    """Parse all `PIN <name> ... END <name>` blocks, validating exact LEF clause ordering."""
    lines = lef_text.splitlines()
    pins: dict[str, LefPin] = {}
    i = 0
    while i < len(lines):
        m_pin = re.fullmatch(r"  PIN (\S+)", lines[i])
        if not m_pin:
            i += 1
            continue
        pin_name = m_pin.group(1)
        assert pin_name not in pins, f"Duplicate LEF PIN block: {pin_name}"

        end_line = f"  END {pin_name}"
        j = i + 1
        while j < len(lines) and lines[j] != end_line:
            j += 1
        assert j < len(lines), f"Unterminated LEF PIN block: {pin_name}"
        body = lines[i + 1 : j]
        i = j + 1

        # 1. DIRECTION <dir> ;
        assert len(body) >= 5, f"Truncated PIN block for {pin_name}: {body}"
        m_dir = re.fullmatch(r"    DIRECTION (\S+) ;", body[0])
        assert m_dir, f"Expected DIRECTION line first in PIN {pin_name}, got: {body[0]!r}"
        direction = m_dir.group(1)

        # 2. USE <SIGNAL|POWER|GROUND> ;
        m_use = re.fullmatch(r"    USE (SIGNAL|POWER|GROUND) ;", body[1])
        assert m_use, (
            f"Expected USE SIGNAL/POWER/GROUND after DIRECTION in PIN {pin_name}, got: {body[1]!r}"
        )
        use = m_use.group(1)

        # 3. Optional SHAPE / antenna property lines directly after USE and before PORT
        idx = 2
        shape: str | None = None
        gate_areas: list[str] = []
        diff_areas: list[str] = []
        while idx < len(body) and body[idx] != "    PORT":
            m_shape = re.fullmatch(r"    SHAPE (\S+) ;", body[idx])
            m_gate = re.fullmatch(r"    ANTENNAGATEAREA (\S+) ;", body[idx])
            m_diff = re.fullmatch(r"    ANTENNADIFFAREA (\S+) ;", body[idx])
            if m_shape:
                shape = m_shape.group(1)
            elif m_gate:
                gate_areas.append(m_gate.group(1))
            elif m_diff:
                diff_areas.append(m_diff.group(1))
            else:
                raise AssertionError(
                    f"Unexpected statement before PORT in PIN {pin_name}: {body[idx]!r}"
                )
            idx += 1

        # 4. PORT ... END
        assert idx < len(body) and body[idx] == "    PORT", (
            f"Missing PORT block in PIN {pin_name}: {body}"
        )
        port_body = body[idx + 1 :]
        assert len(port_body) >= 3 and port_body[-1] == "    END", (
            f"Malformed PORT block in PIN {pin_name}: {port_body}"
        )
        m_layer = re.fullmatch(r"      LAYER (\S+) ;", port_body[0])
        assert m_layer, f"Expected LAYER in PORT of PIN {pin_name}, got: {port_body[0]!r}"
        layer = m_layer.group(1)
        rects: list[str] = []
        for rect_line in port_body[1:-1]:
            assert re.fullmatch(
                r"        RECT -?\d+\.\d{3} -?\d+\.\d{3} -?\d+\.\d{3} -?\d+\.\d{3} ;",
                rect_line,
            ), f"Unexpected line inside PORT of PIN {pin_name}: {rect_line!r}"
            rects.append(rect_line.strip())
        assert rects, f"PORT block of PIN {pin_name} has no RECTs"

        pins[pin_name] = LefPin(
            name=pin_name,
            direction=direction,
            use=use,
            shape=shape,
            gate_areas=tuple(gate_areas),
            diff_areas=tuple(diff_areas),
            layer=layer,
            rects=tuple(rects),
        )
    return pins


def _assert_macro_envelope(lef_text: str, macro_name: str) -> None:
    lines = lef_text.splitlines()
    assert lines[0] == "VERSION 5.7 ;"
    assert f"MACRO {macro_name}" in lines
    assert "  OBS" in lines
    assert lines[-2] == f"END {macro_name}"
    assert lines[-1] == "END LIBRARY"


def test_dac_lef_antenna_properties() -> None:
    """Verify `r2r_ladder_8bit` LEF emits zero gate/diff antenna areas on all 10 pins."""
    _, cell, _ = dac.build_dac()
    lef_text = analog.export_lef(cell)
    _assert_macro_envelope(lef_text, "r2r_ladder_8bit")

    pins = _parse_lef_pins(lef_text)
    expected_inputs = {"term", *(f"in[{b}]" for b in range(8))}
    expected_outputs = {"out"}
    assert set(pins) == expected_inputs | expected_outputs

    for name in expected_inputs:
        pin = pins[name]
        assert pin.direction == "INPUT"
        assert pin.use == "SIGNAL"
        assert pin.gate_areas == ("0",)
        assert pin.diff_areas == ()
        assert pin.layer == "Metal2"

    for name in expected_outputs:
        pin = pins[name]
        assert pin.direction == "OUTPUT"
        assert pin.use == "SIGNAL"
        assert pin.gate_areas == ()
        assert pin.diff_areas == ("0",)
        assert pin.layer == "Metal2"


def test_adc_lef_antenna_properties() -> None:
    """Verify `sc_adc_ramp_1ch_4b` LEF emits exact signal/PG pins and real foundry antenna areas."""
    _, cell, _ = adc.build_adc()
    assert cell.name == "sc_adc_ramp_1ch_4b"
    assert math.isclose(cell.info["width"], 50.40)
    assert math.isclose(cell.info["height"], 24.64)

    lef_text = analog.export_lef(cell)
    _assert_macro_envelope(lef_text, "sc_adc_ramp_1ch_4b")
    lines = lef_text.splitlines()
    assert "  SIZE 50.400 BY 24.640 ;" in lines
    assert "  SYMMETRY X Y ;" in lines

    pins = _parse_lef_pins(lef_text)
    expected_steps = {f"step[{b}]" for b in range(4)}
    assert set(pins) == expected_steps | {"adc_in", "cmp", "VDD", "VSS"}

    for name in expected_steps:
        pin = pins[name]
        assert pin.direction == "INPUT"
        assert pin.use == "SIGNAL"
        assert len(pin.gate_areas) == 1 and float(pin.gate_areas[0]) > 4.0
        assert pin.diff_areas == ()
        assert pin.layer == "Metal2"

    adc_in = pins["adc_in"]
    assert adc_in.direction == "INPUT"
    assert adc_in.use == "SIGNAL"
    assert adc_in.gate_areas == ("0",)
    assert adc_in.layer == "Metal2"

    cmp_pin = pins["cmp"]
    assert cmp_pin.direction == "OUTPUT"
    assert cmp_pin.use == "SIGNAL"
    assert len(cmp_pin.diff_areas) == 1 and float(cmp_pin.diff_areas[0]) > 0.5
    assert cmp_pin.layer == "Metal2"

    for pg_name, pg_use, n_stripes in (("VDD", "POWER", 3), ("VSS", "GROUND", 4)):
        pg = pins[pg_name]
        assert pg.direction == "INOUT"
        assert pg.use == pg_use
        assert pg.shape is None
        assert pg.layer == "Metal3"
        assert len(pg.rects) == n_stripes


def test_inout_pin_emits_both_antenna_areas() -> None:
    """Verify an `INOUT` pin on a real `kfactory.DKCell` emits both gate and diffusion 0 areas."""
    cell = kf.DKCell(name="dummy_inout_macro")
    analog.box(cell, 0.0, 0.0, 4.48, 4.48, gf180.LAYER.pr_bndry)
    port = cell.create_port(
        name="io",
        center=(2.24, 2.24),
        width=0.56,
        orientation=0,
        layer=gf180.LAYER.metal2,
        port_type="electrical",
    )
    analog.add_m2_pin(cell, port, "INOUT", analog=True)
    cell.info["width"] = 4.48
    cell.info["height"] = 4.48

    lef_text = analog.export_lef(cell)
    _assert_macro_envelope(lef_text, "dummy_inout_macro")

    pins = _parse_lef_pins(lef_text)
    assert set(pins) == {"io"}
    pin = pins["io"]
    assert pin.direction == "INOUT"
    assert pin.use == "SIGNAL"
    assert pin.gate_areas == ("0",)
    assert pin.diff_areas == ("0",)
    assert pin.layer == "Metal2"


def test_adc8_lef_antenna_properties() -> None:
    """Verify `sc_adc_ramp_1ch_8b` LEF emits exact envelope, Metal3 PG stripes, and real antenna areas."""
    _, cell, _ = adc.build_adc(bits=8)
    assert cell.name == "sc_adc_ramp_1ch_8b"
    assert math.isclose(cell.info["width"], 116.48)
    assert math.isclose(cell.info["height"], 40.32)

    lef_text = analog.export_lef(cell)
    _assert_macro_envelope(lef_text, "sc_adc_ramp_1ch_8b")
    lines = lef_text.splitlines()
    assert "  SIZE 116.480 BY 40.320 ;" in lines
    assert "  SYMMETRY X Y ;" in lines

    pins = _parse_lef_pins(lef_text)
    expected_steps = {f"step[{b}]" for b in range(8)}
    assert set(pins) == expected_steps | {"adc_in", "cmp", "VDD", "VSS"}

    for name in expected_steps:
        pin = pins[name]
        assert pin.direction == "INPUT"
        assert pin.use == "SIGNAL"
        assert len(pin.gate_areas) == 1 and float(pin.gate_areas[0]) > 1.0
        assert pin.diff_areas == ()
        assert pin.layer == "Metal2"

    adc_in = pins["adc_in"]
    assert adc_in.direction == "INPUT"
    assert adc_in.gate_areas == ("0",)
    assert adc_in.layer == "Metal2"

    cmp_pin = pins["cmp"]
    assert cmp_pin.direction == "OUTPUT"
    assert len(cmp_pin.diff_areas) == 1 and float(cmp_pin.diff_areas[0]) > 1.0
    assert cmp_pin.layer == "Metal2"

    for pg_name, pg_use, n_stripes in (("VDD", "POWER", 5), ("VSS", "GROUND", 6)):
        pg = pins[pg_name]
        assert pg.direction == "INOUT"
        assert pg.use == pg_use
        assert pg.shape is None
        assert pg.layer == "Metal3"
        assert len(pg.rects) == n_stripes


def test_lef_pin_order_and_liberty_timing_arcs() -> None:
    """Verify M-02 LEF PIN order matches SPICE and M-04 Liberty arcs/caps/max_transition."""
    # 1. 4-bit ADC: LEF PIN order matches CANONICAL_PINS 1:1; Liberty has timing arcs & ff caps.
    _, cell4, pins4 = adc.build_adc(bits=4, name="sc_adc_ramp_1ch_4b_pin_order")
    lef4 = analog.export_lef(cell4)
    assert list(_parse_lef_pins(lef4).keys()) == pins4
    lib4 = analog.export_lib(cell4)
    assert "max_capacitance : 0.226;" in lib4
    assert "max_transition : 2.6;" in lib4
    for b in range(4):
        assert f'related_pin : "step[{b}]";' in lib4
    assert 'values("15.000");' in lib4
    assert 'values("1.500");' in lib4

    # 2. 8-bit ADC: LEF PIN order matches CANONICAL_PINS_8B 1:1; Liberty has timing arcs & 0.005 pF adc_in.
    _, cell8, pins8 = adc.build_adc(bits=8, name="sc_adc_ramp_1ch_8b_pin_order")
    lef8 = analog.export_lef(cell8)
    assert list(_parse_lef_pins(lef8).keys()) == pins8
    lib8 = analog.export_lib(cell8)
    assert "max_capacitance : 0.469;" in lib8
    assert "max_transition : 2.6;" in lib8
    assert "capacitance : 0.005;" in lib8
    for b in range(8):
        assert f'related_pin : "step[{b}]";' in lib8
    assert 'values("4.000");' in lib8
    assert 'values("0.500");' in lib8

    # 3. 8-bit DAC: LEF PIN order matches 10-port lvs.spice (`term`, `in[7]..in[0]`, `out`); in cap=0.004.
    s_dac, cell_dac, pins_dac = dac.build_r2r(name="r2r_ladder_8bit_pin_order")
    lef_dac = analog.export_lef(cell_dac)
    expected_dac_lef_order = [p for p in pins_dac if p != "VSS"]
    assert list(_parse_lef_pins(lef_dac).keys()) == expected_dac_lef_order
    lib_dac = analog.export_lib(cell_dac)
    assert "capacitance : 0.004;" in lib_dac
    lvs_spice = analog.export_substrate_global_lvs_spice(
        analog.export_spice(s_dac.netlist(), cell_dac.name, pins=pins_dac),
        cell_dac.name,
    )
    assert ".GLOBAL VSS" in lvs_spice
    assert f".SUBCKT r2r_ladder_8bit_pin_order {' '.join(expected_dac_lef_order)}" in lvs_spice


def _write_mock_mixed_spef(
    path: Path,
    *,
    omit_top_net: str | None = None,
    adc4_in_r: float = 30.0,
    adc8_in_r: float = 55.0,
) -> Path:
    """Write a minimal IEEE 1481 SPEF with 5x 8b DAC + 4x 4b ADC + 4x 8b ADC top-level nets."""
    nets: list[tuple[str, float, float]] = []

    def _escape(name: str) -> str:
        return name.replace("[", r"\[").replace("]", r"\]")

    def _inst_name(base: str, ch: int) -> str:
        return f"{base}_inst" if ch == 0 else f"{base}__{ch}_inst"

    # Top-level analog pins ua[0..12]
    for ch in range(4):
        nets.append((f"ua[{ch}]", adc4_in_r + ch, 0.012))
    for ch in range(5):
        nets.append((f"ua[{4 + ch}]", 40.0 + ch, 0.015))
    for ch in range(4):
        nets.append((f"ua[{9 + ch}]", adc8_in_r + ch, 0.016))

    # 5x 8-bit passive DACs (in_drv[0..7] + term_drv)
    for ch in range(5):
        pfx = f"u_megabytebeat.{_inst_name('r2r_dac', ch)}"
        nets.append((f"{pfx}.term_drv", 18.0 + ch, 0.010))
        for b in range(8):
            nets.append((f"{pfx}.in_drv[{b}]", 20.0 + ch, 0.011))

    if omit_top_net is not None:
        nets = [item for item in nets if item[0] != omit_top_net]

    lines = [
        '*SPEF "IEEE 1481-1999"',
        "*C_UNIT 1 PF",
        "*R_UNIT 1 OHM",
        "*NAME_MAP",
    ]
    for idx, (net, _, _) in enumerate(nets, start=1):
        lines.append(f"*{idx} {_escape(net)}")
    for idx, (_, r_ohm, c_pf) in enumerate(nets, start=1):
        lines.extend(
            [
                f"*D_NET *{idx} {c_pf:.6f}",
                "*RES",
                f"1 *{idx}:1 *{idx}:2 {r_ohm:.4f}",
                "*END",
            ]
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def test_spef_disambiguation_dac8_adc4_adc8(tmp_path: Path) -> None:
    """Verify DAC8, ADC4, and ADC8 SPEF checkers validate all three analog banks cleanly."""
    spef = _write_mock_mixed_spef(tmp_path / "mixed.spef")

    dac_res = dac.check_dac_parasitics(spef, channels=5, out_nets=[f"ua[{i}]" for i in range(4, 9)])
    assert dac_res.ok, dac_res.violations
    assert len(dac_res.channels) == 5
    for ch in range(5):
        assert dac_res.channels[ch].out_net == f"ua[{4 + ch}]"
        assert math.isclose(dac_res.channels[ch].out_rc[0], 40.0 + ch)
        assert math.isclose(dac_res.channels[ch].bit_rc[0][0], 20.0 + ch)

    adc4_res = adc.check_adc_parasitics(spef, channels=4, bits=4)
    assert adc4_res.ok, adc4_res.violations
    assert len(adc4_res.channels) == 4
    for ch in range(4):
        assert adc4_res.channels[ch].in_net == f"ua[{ch}]"
        assert math.isclose(adc4_res.channels[ch].in_rc[0], 30.0 + ch)

    adc8_res = adc.check_adc_parasitics(
        spef, channels=4, bits=8, in_nets=[f"ua[{i}]" for i in range(9, 13)]
    )
    assert adc8_res.ok, adc8_res.violations
    assert len(adc8_res.channels) == 4
    for ch in range(4):
        assert adc8_res.channels[ch].in_net == f"ua[{9 + ch}]"
        assert math.isclose(adc8_res.channels[ch].in_rc[0], 55.0 + ch)


def test_spef_disambiguation_negative_and_thresholds(tmp_path: Path) -> None:
    """Verify tighter 8-bit `adc_in` budget (200 Ohm vs 500 Ohm) and missing/bad `in_nets` fail."""
    # 250 Ohm ua[*] routing R passes 4-bit ADC (< 500 Ohm) but fails 8-bit ADC (>= 200 Ohm).
    spef_r250 = _write_mock_mixed_spef(tmp_path / "r250.spef", adc4_in_r=250.0, adc8_in_r=250.0)
    assert adc.check_adc_parasitics(spef_r250, channels=4, bits=4).ok
    adc8_r250 = adc.check_adc_parasitics(
        spef_r250, channels=4, bits=8, in_nets=[f"ua[{i}]" for i in range(9, 13)]
    )
    assert not adc8_r250.ok
    assert any(">= 200.0 Ohm" in v for v in adc8_r250.violations)

    # Missing ua[12] fails cleanly; mismatched in_nets count fails cleanly.
    spef_no_ua12 = _write_mock_mixed_spef(tmp_path / "no_ua12.spef", omit_top_net="ua[12]")
    adc8_missing_in = adc.check_adc_parasitics(
        spef_no_ua12, channels=4, bits=8, in_nets=[f"ua[{i}]" for i in range(9, 13)]
    )
    assert not adc8_missing_in.ok
    assert any("ua[12]" in v for v in adc8_missing_in.violations)

    bad_len = adc.check_adc_parasitics(
        spef_r250, channels=4, bits=8, in_nets=["ua[9]", "ua[10]", "ua[11]"]
    )
    assert not bad_len.ok
    assert any("in_nets length" in v for v in bad_len.violations)
