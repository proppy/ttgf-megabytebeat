# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests verifying LEF antenna pin properties emitted by `src/analog.py:export_lef()`."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import re
import sys

import kfactory as kf

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

import adc  # noqa: E402
import analog  # noqa: E402
import dac  # noqa: E402
import gf180  # noqa: E402


@dataclass(frozen=True)
class LefPin:
    """Parsed LEF `PIN` block with strictly validated statement ordering."""

    name: str
    direction: str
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

        # 2. USE SIGNAL ;
        assert body[1] == "    USE SIGNAL ;", (
            f"Expected '    USE SIGNAL ;' after DIRECTION in PIN {pin_name}, got: {body[1]!r}"
        )

        # 3. Antenna property lines directly after USE SIGNAL ; and before PORT
        idx = 2
        gate_areas: list[str] = []
        diff_areas: list[str] = []
        while idx < len(body) and body[idx] != "    PORT":
            m_gate = re.fullmatch(r"    ANTENNAGATEAREA (\S+) ;", body[idx])
            m_diff = re.fullmatch(r"    ANTENNADIFFAREA (\S+) ;", body[idx])
            if m_gate:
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
        assert pin.gate_areas == ("0",)
        assert pin.diff_areas == ()
        assert pin.layer == "Metal2"

    for name in expected_outputs:
        pin = pins[name]
        assert pin.direction == "OUTPUT"
        assert pin.gate_areas == ()
        assert pin.diff_areas == ("0",)
        assert pin.layer == "Metal2"


def test_adc_lef_antenna_properties() -> None:
    """Verify `r2r_ladder_4bit_sum` LEF emits zero gate/diff antenna areas on all 7 pins."""
    _, cell, _ = adc.build_adc()
    lef_text = analog.export_lef(cell)
    _assert_macro_envelope(lef_text, "r2r_ladder_4bit_sum")

    pins = _parse_lef_pins(lef_text)
    expected_inputs = {"term", *(f"in[{b}]" for b in range(4)), "sum_in"}
    expected_outputs = {"out"}
    assert set(pins) == expected_inputs | expected_outputs

    for name in expected_inputs:
        pin = pins[name]
        assert pin.direction == "INPUT"
        assert pin.gate_areas == ("0",)
        assert pin.diff_areas == ()
        assert pin.layer == "Metal2"

    for name in expected_outputs:
        pin = pins[name]
        assert pin.direction == "OUTPUT"
        assert pin.gate_areas == ()
        assert pin.diff_areas == ("0",)
        assert pin.layer == "Metal2"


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
    assert pin.gate_areas == ("0",)
    assert pin.diff_areas == ("0",)
    assert pin.layer == "Metal2"


def test_adc8_lef_antenna_properties() -> None:
    """Verify `r2r_ladder_8bit_sum` LEF emits exact envelope and zero antenna areas on all 11 pins."""
    _, cell, _ = adc.build_adc(bits=8)
    assert cell.name == "r2r_ladder_8bit_sum"
    assert math.isclose(cell.info["width"], 70.0)
    assert math.isclose(cell.info["height"], 26.32)

    lef_text = analog.export_lef(cell)
    _assert_macro_envelope(lef_text, "r2r_ladder_8bit_sum")
    lines = lef_text.splitlines()
    assert "  SIZE 70.000 BY 26.320 ;" in lines
    assert "  SYMMETRY X Y ;" in lines

    pins = _parse_lef_pins(lef_text)
    expected_inputs = {"term", *(f"in[{b}]" for b in range(8)), "sum_in"}
    expected_outputs = {"out"}
    assert set(pins) == expected_inputs | expected_outputs

    for name in expected_inputs:
        pin = pins[name]
        assert pin.direction == "INPUT"
        assert pin.gate_areas == ("0",)
        assert pin.diff_areas == ()
        assert pin.layer == "Metal2"

    for name in expected_outputs:
        pin = pins[name]
        assert pin.direction == "OUTPUT"
        assert pin.gate_areas == ()
        assert pin.diff_areas == ("0",)
        assert pin.layer == "Metal2"


def _write_mock_mixed_spef(
    path: Path,
    *,
    omit_adc8_vsum_ch: int | None = None,
    omit_top_net: str | None = None,
    adc4_drv_r: float = 10.0,
    adc8_drv_r: float = 35.0,
) -> Path:
    """Write a minimal IEEE 1481 SPEF with 5x 8b DAC + 4x 4b ADC + 4x 8b ADC nets."""
    nets: list[tuple[str, float, float]] = []

    def _escape(name: str) -> str:
        return name.replace("[", r"\[").replace("]", r"\]")

    def _inst_name(base: str, ch: int) -> str:
        return f"{base}_inst" if ch == 0 else f"{base}__{ch}_inst"

    # Top-level analog pins ua[0..12]
    for ch in range(4):
        nets.append((f"ua[{ch}]", 30.0 + ch, 0.012))
    for ch in range(5):
        nets.append((f"ua[{4 + ch}]", 40.0 + ch, 0.015))
    for ch in range(4):
        nets.append((f"ua[{9 + ch}]", 55.0 + ch, 0.016))

    # 5x 8-bit DACs (in_drv[0..7] + term_drv, NO vsum)
    for ch in range(5):
        pfx = f"u_megabytebeat.{_inst_name('r2r_dac', ch)}"
        nets.append((f"{pfx}.term_drv", 18.0 + ch, 0.010))
        for b in range(8):
            nets.append((f"{pfx}.in_drv[{b}]", 20.0 + ch, 0.011))

    # 4x 4-bit ADCs (in_drv[0..3] + term_drv + vsum)
    for ch in range(4):
        pfx = f"u_megabytebeat.{_inst_name('adc_ramp', ch)}"
        nets.append((f"{pfx}.term_drv", adc4_drv_r + ch, 0.009))
        for b in range(4):
            nets.append((f"{pfx}.in_drv[{b}]", adc4_drv_r + ch, 0.009))
        nets.append((f"{pfx}.vsum", 15.0 + ch, 0.002))

    # 4x 8-bit ADCs (in_drv[0..7] + term_drv + vsum)
    for ch in range(4):
        pfx = f"u_adc_ramp_8b.{_inst_name('adc_ramp_8b', ch)}"
        nets.append((f"{pfx}.term_drv", adc8_drv_r + ch, 0.010))
        for b in range(8):
            nets.append((f"{pfx}.in_drv[{b}]", adc8_drv_r + ch, 0.010))
        if omit_adc8_vsum_ch != ch:
            nets.append((f"{pfx}.vsum", 18.0 + ch, 0.003))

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
    """Verify DAC8, ADC4, and ADC8 SPEF checkers disambiguate cleanly via `vsum`."""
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
        assert len(adc4_res.channels[ch].bit_rc) == 4
        assert math.isclose(adc4_res.channels[ch].bit_rc[0][0], 10.0 + ch)

    adc8_res = adc.check_adc_parasitics(
        spef, channels=4, bits=8, in_nets=[f"ua[{i}]" for i in range(9, 13)]
    )
    assert adc8_res.ok, adc8_res.violations
    assert len(adc8_res.channels) == 4
    for ch in range(4):
        assert adc8_res.channels[ch].in_net == f"ua[{9 + ch}]"
        assert len(adc8_res.channels[ch].bit_rc) == 8
        assert math.isclose(adc8_res.channels[ch].bit_rc[0][0], 35.0 + ch)


def test_spef_disambiguation_negative_and_thresholds(tmp_path: Path) -> None:
    """Verify missing `vsum`, tighter 8-bit driver R budget (60 Ohm), and missing/bad `in_nets` fail."""
    # Missing vsum on one 8-bit ADC breaks both ADC8 (found 3) and DAC8 (found 6).
    spef_no_vsum = _write_mock_mixed_spef(tmp_path / "no_vsum.spef", omit_adc8_vsum_ch=2)
    adc8_bad = adc.check_adc_parasitics(
        spef_no_vsum, channels=4, bits=8, in_nets=[f"ua[{i}]" for i in range(9, 13)]
    )
    assert not adc8_bad.ok
    assert any("found 3" in v for v in adc8_bad.violations)
    dac_bad = dac.check_dac_parasitics(
        spef_no_vsum, channels=5, out_nets=[f"ua[{i}]" for i in range(4, 9)]
    )
    assert not dac_bad.ok
    assert any("found 6" in v for v in dac_bad.violations)

    # 65 Ohm driver R passes 4-bit ADC (< 200 Ohm) but fails 8-bit ADC (>= 60 Ohm).
    spef_r65 = _write_mock_mixed_spef(tmp_path / "r65.spef", adc4_drv_r=65.0, adc8_drv_r=65.0)
    assert adc.check_adc_parasitics(spef_r65, channels=4, bits=4).ok
    adc8_r65 = adc.check_adc_parasitics(
        spef_r65, channels=4, bits=8, in_nets=[f"ua[{i}]" for i in range(9, 13)]
    )
    assert not adc8_r65.ok
    assert any(">= 60.0 Ohm" in v for v in adc8_r65.violations)

    # Missing ua[12] fails cleanly; mismatched in_nets count fails cleanly.
    spef_no_ua12 = _write_mock_mixed_spef(tmp_path / "no_ua12.spef", omit_top_net="ua[12]")
    adc8_missing_in = adc.check_adc_parasitics(
        spef_no_ua12, channels=4, bits=8, in_nets=[f"ua[{i}]" for i in range(9, 13)]
    )
    assert not adc8_missing_in.ok
    assert any("ua[12]" in v for v in adc8_missing_in.violations)

    bad_len = adc.check_adc_parasitics(
        spef_r65, channels=4, bits=8, in_nets=["ua[9]", "ua[10]", "ua[11]"]
    )
    assert not bad_len.ok
    assert any("in_nets length" in v for v in bad_len.violations)
