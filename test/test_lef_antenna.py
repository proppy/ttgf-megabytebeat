# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Unit tests verifying LEF antenna pin properties emitted by `src/analog.py:export_lef()`."""

from __future__ import annotations

from dataclasses import dataclass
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
