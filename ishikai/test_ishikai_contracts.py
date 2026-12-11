# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Pure-Python contract & regression tests for ISHI-KAI SDC, SPEF, placement, PEX & co-sim."""

from __future__ import annotations

from pathlib import Path
import re
import shutil
import subprocess
import sys

from cocotb.handle import HierarchyObject
import pytest
import yaml

ISHIKAI_DIR = Path(__file__).resolve().parent
REPO_ROOT = ISHIKAI_DIR.parent

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import adc  # noqa: E402
import dac  # noqa: E402
from stuff import analog, analog_model, chip  # noqa: E402


# ---------------------------------------------------------------------------
# Minimal fake cocotb hierarchy & synthetic 3-bank SPEF helpers
# ---------------------------------------------------------------------------


class _FakeLogicValue:
    is_resolvable = True

    def __init__(self, val: int, width: int) -> None:
        self._val = val & ((1 << width) - 1)
        self._width = width

    def __int__(self) -> int:
        return self._val

    def __len__(self) -> int:
        return self._width


class _FakeSignal:
    def __init__(self, name: str, width: int, value: int = 0) -> None:
        self._name = name
        self._width = width
        self.value = _FakeLogicValue(value, width)

    def __setattr__(self, attr: str, val) -> None:
        if attr == "value" and isinstance(val, int):
            super().__setattr__(attr, _FakeLogicValue(val, self._width))
        else:
            super().__setattr__(attr, val)

    def __len__(self) -> int:
        return self._width


class _FakeHier(HierarchyObject):
    def __init__(self, name: str, children: list) -> None:
        self._name = name
        self._children = list(children)

    def __iter__(self):
        return iter(self._children)


def _write_synthetic_3bank_spef(
    path: Path,
    *,
    adc8_ch2_vsum_r: float = 12.5,
    adc4_in_r: tuple[float, ...] = (8.5, 8.5, 8.5, 8.5),
    dac8_out_r: tuple[float, ...] = (11.0, 11.0, 11.0, 11.0, 11.0, 11.0, 11.0, 11.0),
    adc8_in_r: tuple[float, ...] = (10.5, 10.5, 10.5, 10.5),
) -> Path:
    """Write a synthetic IEEE 1481 SPEF containing 4x 4b ADC + 8x 8b DAC + 4x 8b ADC."""
    lines = [
        '*SPEF "IEEE 1481-1998"',
        '*DESIGN "megabytebeat_macro"',
        "*T_UNIT 1 NS",
        "*C_UNIT 1 PF",
        "*R_UNIT 1 OHM",
        "*L_UNIT 1 HENRY",
        "",
    ]

    def _add_net(name: str, r_ohm: float, c_pf: float) -> None:
        lines.extend(
            [
                f"*D_NET {name} {c_pf:.4f}",
                "*CONN",
                f"*P {name} B",
                "*RES",
                f"1 {name}:1 {name}:2 {r_ohm:.4f}",
                "*END",
                "",
            ]
        )

    for ch in range(4):
        _add_net(f"ua[{ch}]", adc4_in_r[ch], 0.12)
        pfx = f"u_megabytebeat.adc4_{ch}_inst"
        _add_net(f"{pfx}.term_drv", 6.0, 0.08)
        _add_net(f"{pfx}.vsum", 14.0, 0.09)
        for b in range(4):
            _add_net(f"{pfx}.in_drv[{b}]", 7.2 + 0.1 * b, 0.05)

    for ch in range(8):
        _add_net(f"ua[{4 + ch}]", dac8_out_r[ch], 0.18)
        pfx = f"u_megabytebeat.dac8_{ch}_inst"
        _add_net(f"{pfx}.term_drv", 5.5, 0.07)
        for b in range(8):
            _add_net(f"{pfx}.in_drv[{b}]", 6.5 + 0.2 * b, 0.06)

    for ch in range(4):
        _add_net(f"ua[{12 + ch}]", adc8_in_r[ch], 0.15)
        pfx = f"u_adc_ramp_8b.adc8_{ch}_inst"
        _add_net(f"{pfx}.term_drv", 6.2, 0.08)
        _add_net(f"{pfx}.vsum", adc8_ch2_vsum_r if ch == 2 else 12.5, 0.11)
        for b in range(8):
            _add_net(f"{pfx}.in_drv[{b}]", 8.0 + 0.2 * b, 0.07)

    path.write_text("\n".join(lines), encoding="utf-8")
    return path


# ---------------------------------------------------------------------------
# 1. SDC <-> clk_div.x Half-Phase Stagger & RSZ_DONT_TOUCH_RX Guards
# ---------------------------------------------------------------------------


def test_sdc_dual_generated_clocks_stagger_parity() -> None:
    """Guard SDC `-edges` parity with `ishikai/clk_div.x` half-phase stagger & reset flush safety."""
    sdc = (ISHIKAI_DIR / "megabytebeat_macro.sdc").read_text(encoding="utf-8")
    clk_div = (ISHIKAI_DIR / "clk_div.x").read_text(encoding="utf-8")
    sv = (ISHIKAI_DIR / "megabytebeat_macro.sv").read_text(encoding="utf-8")

    m_div = re.search(r"ClkDivDual\s*<\s*u32:(\d+)\s*,\s*u32:(\d+)\s*>", clk_div)
    assert m_div, "Missing ClkDivDual<u32:SUB, u32:MAIN> in ishikai/clk_div.x"
    sub_div, main_div = int(m_div.group(1)), int(m_div.group(2))
    assert re.search(r"sub_mid\s*=\s*sub_cnt\s*==\s*\(\(SUB_DIV\s*/\s*u32:2\)", clk_div)
    assert re.search(r"tick_en\s*=\s*en\s*&&\s*sub_mid\s*&&\s*main_last", clk_div)

    def _parse_gen_clk(name: str, pin: str) -> tuple[int, int, int]:
        m = re.search(
            rf"create_generated_clock\s+-name\s+{name}\b[\s\S]*?"
            rf"-edges\s*\{{\s*(\d+)\s+(\d+)\s+(\d+)\s*\}}[\s\S]*?"
            rf"\[get_pins\s+{re.escape(pin)}\]",
            sdc,
        )
        assert m, f"Missing create_generated_clock -name {name} on {pin}"
        return int(m.group(1)), int(m.group(2)), int(m.group(3))

    adc_e1, adc_e2, adc_e3 = _parse_gen_clk("gclk_adc", "u_icg_adc/Q")
    core_e1, core_e2, core_e3 = _parse_gen_clk("gclk", "u_icg/Q")

    assert adc_e1 % 2 == 1 and adc_e2 == adc_e1 + 1
    assert core_e1 % 2 == 1 and core_e2 == core_e1 + 1
    assert adc_e3 - adc_e1 == 2 * sub_div
    assert core_e3 - core_e1 == 2 * sub_div * main_div
    assert ((core_e1 - adc_e1) // 2) % sub_div == (sub_div // 2) + 1

    # Reset/disable flush coincidence safety: coincident ICG pulses only occur while `rst` is HIGH.
    assert re.search(r"wire\s+eff_rst_n\s*=\s*rst_n\s*&\s*ena\s*;", sv)
    assert re.search(r"wire\s+rst\s*=\s*!eff_rst_n\s*;", sv)
    assert re.search(
        r"wire\s+clk_en\s*=\s*tick_en\s*\|\s*\(~rst_n\)\s*\|\s*\(ena_q\s*&\s*~ena\)\s*;", sv
    )
    assert re.search(
        r"wire\s+clk_adc_en\s*=\s*tick_adc\s*\|\s*\(~rst_n\)\s*\|\s*\(ena_q\s*&\s*~ena\)\s*;", sv
    )


def test_config_yaml_dont_touch_regex() -> None:
    """Verify `RSZ_DONT_TOUCH_RX` protects 8-bit ADC analog cells/nets without matching ICGs/pre-buffers."""
    cfg = yaml.safe_load((ISHIKAI_DIR / "config.yaml").read_text(encoding="utf-8"))
    rx = re.compile(cfg["RSZ_DONT_TOUCH_RX"])
    for name in (
        "u_adc_ramp_8b.ch0.u_tiel",
        "u_adc_ramp_8b.ch0.u_tiel_cmp",
        "u_adc_ramp_8b.ch0.u_term",
        "u_adc_ramp_8b.ch0.gen_drv[7].u_buf",
        "u_adc_ramp_8b.ch0.u_cmp",
        "u_adc_ramp_8b.ch0.u_inv_cmp",
        "u_adc_ramp_8b.ch0.u_r2r",
        "u_adc_ramp_8b.ch0.vsum",
        "u_adc_ramp_8b.ch0.in_drv[7]",
        "u_adc_ramp_8b.ch0.term_drv",
        "ua[12]",
    ):
        assert rx.match(name), f"RSZ_DONT_TOUCH_RX failed to protect {name!r}"
    for name in (
        "u_adc_ramp_8b.ch0.gen_drv[7].u_pre",
        "u_adc_ramp_8b.ch0.u_post",
        "u_adc_ramp_8b.ch0.cmp",
        "u_icg",
        "u_icg_adc",
    ):
        assert not rx.match(name), f"RSZ_DONT_TOUCH_RX must NOT match {name!r}"


def test_grain_ctrl_south_pins_sdc_and_sync_contract() -> None:
    """Guard `grain_up`/`grain_down` South pin order, SDC `dig_inputs`, and `PULSE_STRETCH(1)` CDC."""
    sv = (ISHIKAI_DIR / "megabytebeat_macro.sv").read_text(encoding="utf-8")
    sdc = (ISHIKAI_DIR / "megabytebeat_macro.sdc").read_text(encoding="utf-8")
    pins = (ISHIKAI_DIR / "pin_order.cfg").read_text(encoding="utf-8")

    # Both ports declared in megabytebeat_macro.sv and synchronized with PULSE_STRETCH(1) on gclk.
    for sig, inst in (("grain_up", "u_sync_grain_up"), ("grain_down", "u_sync_grain_down")):
        assert re.search(rf"input\s+wire\s+{sig}\b", sv), f"Missing {sig} port in macro SV"
        assert re.search(
            rf"input_sync\s*#\(\.PULSE_STRETCH\(1\)\)\s+{inst}\s*\([\s\S]*?\.clk\s*\(gclk\)"
            rf"[\s\S]*?\.async_in\s*\({sig}\)",
            sv,
        ), f"Missing PULSE_STRETCH(1) gclk input_sync {inst} for {sig}"

    # Both constrained in SDC `dig_inputs`.
    m_dig = re.search(r"set\s+dig_inputs\s+\[get_ports\s+\{([^}]+)\}\]", sdc)
    assert m_dig, "Missing dig_inputs in megabytebeat_macro.sdc"
    dig_ports = set(m_dig.group(1).split())
    assert {"grain_up", "grain_down"} <= dig_ports

    # Both placed under `#S` (South digital edge) in pin_order.cfg.
    south_section = pins.split("#S", 1)[1].split("#W", 1)[0]
    south_pins = {line.strip() for line in south_section.splitlines() if line.strip()}
    assert {"grain_up", "grain_down"} <= south_pins


# ---------------------------------------------------------------------------
# 2. 3-Bank SPEF Disambiguation & 3-Macro Placement Invariants
# ---------------------------------------------------------------------------


def test_spef_3bank_disambiguation_and_fault_isolation(tmp_path: Path) -> None:
    """Verify 4b ADC, 8b ADC, and 8b DAC SPEF checkers disambiguate 3 banks and isolate faults."""
    good = _write_synthetic_3bank_spef(tmp_path / "good.spef")
    assert dac.check_dac_parasitics(
        good, channels=8, out_nets=tuple(f"ua[{4 + i}]" for i in range(8))
    ).ok
    assert adc.check_adc_parasitics(
        good, channels=4, bits=4, in_nets=("ua[0]", "ua[1]", "ua[2]", "ua[3]")
    ).ok
    assert adc.check_adc_parasitics(
        good, channels=4, bits=8, in_nets=("ua[12]", "ua[13]", "ua[14]", "ua[15]")
    ).ok

    bad = _write_synthetic_3bank_spef(tmp_path / "bad_vsum.spef", adc8_ch2_vsum_r=250.0)
    adc8_res = adc.check_adc_parasitics(
        bad, channels=4, bits=8, in_nets=("ua[12]", "ua[13]", "ua[14]", "ua[15]")
    )
    assert not adc8_res.ok and any("vsum" in v for v in adc8_res.violations)
    assert dac.check_dac_parasitics(
        bad, channels=8, out_nets=tuple(f"ua[{4 + i}]" for i in range(8))
    ).ok


def test_chip_ishikai_3macro_placement_invariants(tmp_path: Path) -> None:
    """Verify `chip.plan_ishikai_placements` places all 16 macros inside CORE_AREA with zero overlap."""
    core_stub = tmp_path / "megabytebeat.v"
    core_stub.write_text(
        "\n".join(
            [
                "module megabytebeat;",
                *(f"  sc_adc_ramp_1ch_4b adc4_{i}_inst ();" for i in range(4)),
                *(f"  sc_r2r_dac_8bit dac8_{i}_inst ();" for i in range(8)),
                "endmodule",
            ]
        ),
        encoding="utf-8",
    )
    adc8_stub = tmp_path / "adc_ramp_8b.v"
    adc8_stub.write_text(
        "\n".join(
            [
                "module adc_ramp_8b;",
                *(f"  sc_adc_ramp_1ch_8b adc8_{i}_inst ();" for i in range(4)),
                "endmodule",
            ]
        ),
        encoding="utf-8",
    )

    base_cfg = yaml.safe_load((ISHIKAI_DIR / "config.yaml").read_text(encoding="utf-8"))
    macros_by_cell, drv_placements = chip.plan_ishikai_placements(
        core_stub, base_cfg, ISHIKAI_DIR / "pin_order.cfg", adc8_verilog_path=adc8_stub
    )
    assert len(macros_by_cell["r2r_ladder_4bit_sum"]) == 4
    assert len(macros_by_cell["r2r_ladder_8bit_sum"]) == 4
    assert len(macros_by_cell["r2r_ladder_8bit"]) == 8
    assert len(drv_placements) >= 108

    core_x0, core_y0, core_x1, core_y1 = base_cfg["CORE_AREA"]
    dims = {
        "r2r_ladder_4bit_sum": (28.00, 15.12),
        "r2r_ladder_8bit_sum": (70.00, 26.32),
        "r2r_ladder_8bit": (70.00, 26.32),
    }
    boxes: list[tuple[str, float, float, float, float]] = []
    for cell, inst_map in macros_by_cell.items():
        w, h = dims[cell]
        for path, info in inst_map.items():
            x, y = info["location"]
            assert core_x0 <= x and x + w <= core_x1, f"{path} out of X bounds"
            assert core_y0 <= y and y + h <= core_y1, f"{path} out of Y bounds"
            boxes.append((path, x, y, x + w, y + h))
    for i in range(len(boxes)):
        n1, x1a, y1a, x1b, y1b = boxes[i]
        for j in range(i + 1, len(boxes)):
            n2, x2a, y2a, x2b, y2b = boxes[j]
            assert not (x1a < x2b and x2a < x1b and y1a < y2b and y2a < y1b), (
                f"Overlapping macros: {n1} vs {n2}"
            )

    # Guard against greedy bay starvation pushing `u_term` / drivers past the 60 Ohm SPEF budget.
    for cell in ("r2r_ladder_8bit", "r2r_ladder_8bit_sum"):
        for path, info in macros_by_cell[cell].items():
            mx, my = info["location"]
            ori = info["orientation"]
            pin_x = (
                chip.ADC8_MACRO_W - chip.ADC8_IN_PIN_X
                if ori == "FN"
                else (chip.ADC8_IN_PIN_X if cell == "r2r_ladder_8bit_sum" else chip.DAC_IN_PIN_X)
            )
            px = mx + pin_x
            pref = path.removesuffix(".u_r2r")
            for suf, yoff in [("u_term", 1.96)] + [
                (f"gen_drv[{b}].u_buf", 4.76 + 2.80 * b) for b in range(8)
            ]:
                di = drv_placements[f"{pref}.{suf}"]
                x, y = di["location"]
                flip_x = di["orientation"] in ("S", "FN")
                zx0 = x + (chip.CLKBUF20_W - 33.13) if flip_x else x + 12.74
                zx1 = x + (chip.CLKBUF20_W - 12.74) if flip_x else x + 33.13
                dx = 0.0 if zx0 <= px <= zx1 else min(abs(px - zx0), abs(px - zx1))
                dy = abs((y + 1.96) - (my + yoff))
                dist = dx + dy
                limit = 25.0 if suf == "u_term" else 45.0
                assert dist < limit, f"{pref}.{suf} Z-pin dist {dist:.1f} um >= {limit} um"

    # Verify generate_config emits FIRM stdcell pinning via pdn_cfg.tcl and omits
    # MANUAL_GLOBAL_PLACEMENTS so Odb.ManualGlobalPlacement never downgrades FIRM back to PLACED.
    out_cfg = chip.generate_config(
        target="ishikai",
        verilog_path=core_stub,
        out_path=tmp_path / "gen" / "ishikai_config.yaml",
        adc8_verilog_path=adc8_stub,
    )
    emitted = yaml.safe_load(out_cfg.read_text(encoding="utf-8"))
    assert "MANUAL_GLOBAL_PLACEMENTS" not in emitted
    assert emitted["PDN_CFG"] == "dir::pdn_cfg.tcl"
    pdn_tcl = (out_cfg.parent / "pdn_cfg.tcl").read_text(encoding="utf-8")
    assert 'setPlacementStatus "FIRM"' in pdn_tcl
    assert all(inst in pdn_tcl for inst in drv_placements)


# ---------------------------------------------------------------------------
# 3. Co-sim SPEF/PEX Fail-Closed & Analog Model Disambiguation
# ---------------------------------------------------------------------------


def test_cosim_spef_fail_closed_and_default_out_nets(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify `test_ishikai_ngspice` defaults DAC nets to `ua[4..11]` and handles `SPEF_FILE` fail-closed."""
    from ishikai import test_ishikai_ngspice as _cosim

    stub_dir = tmp_path / "stubs"
    stub_dir.mkdir()
    dummy_v = stub_dir / "dummy.v"
    dummy_v.write_text("// stub\n", encoding="utf-8")
    dummy_sc = stub_dir / "sc.spice"
    dummy_sc.write_text("* stub\n", encoding="utf-8")
    dummy_io = stub_dir / "io.spice"
    dummy_io.write_text("* stub\n", encoding="utf-8")

    monkeypatch.setattr(_cosim, "_resolve_core_rtl", lambda _gen: dummy_v)
    monkeypatch.setattr(_cosim, "_resolve_adc8_rtl", lambda _gen: dummy_v)
    monkeypatch.setattr(
        _cosim, "_build_verilator_cosim_so", lambda work_dir, **_kw: (work_dir / "tb.so", [], [])
    )
    monkeypatch.setattr(_cosim, "_write_folded_sc_spice", lambda _w: dummy_sc)
    monkeypatch.setattr(_cosim, "_write_linear_io_spice", lambda _w: dummy_io)
    monkeypatch.setattr(_cosim.analog, "ngspice_env", lambda **_kw: "* stub env\n")
    monkeypatch.setattr(_cosim, "REPO_ROOT", tmp_path)
    monkeypatch.setattr(dac.macro, "REPO_ROOT", tmp_path)
    monkeypatch.setenv("COSIM_NO_PEX", "1")
    monkeypatch.setenv("COSIM_GEN_DIR", str(tmp_path / "gen"))
    monkeypatch.delenv("COSIM_OUT_NETS", raising=False)
    monkeypatch.delenv("COSIM_ADC8_IN_NETS", raising=False)

    # Case-insensitive disable sentinels must bypass SPEF cleanly.
    for sentinel in ("FALSE", "Off", "None", "0"):
        monkeypatch.setenv("SPEF_FILE", sentinel)
        _, _, _, spef_name = _cosim._prepare_cosim_dir(tmp_path / f"w_{sentinel}", div10=False)
        assert spef_name is None

    # Nonexistent explicit SPEF_FILE must fail closed.
    monkeypatch.setenv("SPEF_FILE", str(tmp_path / "missing.spef"))
    with pytest.raises(FileNotFoundError, match="missing.spef"):
        _cosim._prepare_cosim_dir(tmp_path / "w_missing", div10=False)

    # Bad ua[5] routing R must fail closed with COSIM_OUT_NETS unset.
    bad_spef = _write_synthetic_3bank_spef(
        tmp_path / "bad_dac.spef",
        dac8_out_r=(40.0, 500.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0),
    )
    monkeypatch.setenv("SPEF_FILE", str(bad_spef))
    with pytest.raises(AssertionError, match=r"ua\[5\]"):
        _cosim._prepare_cosim_dir(tmp_path / "w_bad", div10=False)


def test_normalize_magic_pex_multiline_subckt_header(tmp_path: Path) -> None:
    """Verify Magic PEX `+`-wrapped `.subckt` headers normalize cleanly to 12 canonical pins."""
    raw_pex = "\n".join(
        [
            "* NGSPICE file created from r2r_ladder_8bit_sum.ext",
            ".subckt r2r_ladder_8bit_sum in[7] in[6] in[5] in[4] in[3] in[2] in[1] in[0] out",
            "+ term VSUBS sum_in",
            "R0 term out 1k",
            "R1 sum_in out 1k",
            "C0 out VSUBS 1f",
            ".ends",
            "",
        ]
    )
    norm, n_res, n_cap, _ = analog.normalize_magic_pex_spice(
        raw_pex, adc.CELL_NAME_8B, adc.CANONICAL_PINS_8B
    )
    assert n_res == 2 and n_cap == 1
    assert "\n+" not in norm
    assert f".subckt {adc.CELL_NAME_8B} {' '.join(adc.CANONICAL_PINS_8B)}" in norm.splitlines()

    if (ngspice := shutil.which("ngspice")) is not None:
        deck = tmp_path / "nested_check.cir"
        deck.write_text(
            f"{norm}\n"
            f"XR2R 0 0 0 0 0 0 0 0 0 0 vsum 0 {adc.CELL_NAME_8B}\n"
            "R_LOAD vsum 0 1k\n"
            ".control\nop\nquit\n.endc\n.end\n",
            encoding="utf-8",
        )
        res = subprocess.run([ngspice, "-b", str(deck)], capture_output=True, text=True)
        assert res.returncode == 0, res.stderr


def test_analog_model_4b_vs_8b_disambiguation_and_sweep() -> None:
    """Verify `R2RAdcModel` disambiguates 4b vs 8b ladders (incl. escaped `\\in `) across 0..255."""
    adc4_nodes = [
        _FakeHier(
            f"adc4_{ch}",
            [
                _FakeHier(
                    "u_r2r",
                    [
                        _FakeSignal("term", 1),
                        _FakeSignal("in", 4),
                        _FakeSignal("sum_in", 1),
                        _FakeSignal("out", 1),
                    ],
                )
            ],
        )
        for ch in range(4)
    ]
    adc8_ins: list[_FakeSignal] = []
    adc8_nodes = []
    for ch in range(4):
        in_sig = _FakeSignal("\\in " if ch == 1 else "in", 8)
        adc8_ins.append(in_sig)
        adc8_nodes.append(
            _FakeHier(
                f"adc8_{ch}",
                [
                    _FakeHier(
                        "u_r2r",
                        [
                            _FakeSignal("term", 1),
                            in_sig,
                            _FakeSignal("sum_in", 1),
                            _FakeSignal("out", 1),
                        ],
                    )
                ],
            )
        )
    dac8_nodes = [
        _FakeHier(
            f"dac8_{ch}",
            [
                _FakeHier(
                    "u_r2r", [_FakeSignal("term", 1), _FakeSignal("in", 8), _FakeSignal("out", 1)]
                )
            ],
        )
        for ch in range(8)
    ]
    dut = _FakeHier("tb", [_FakeHier("u_dut", [*adc4_nodes, *adc8_nodes, *dac8_nodes])])

    m4 = analog_model.R2RAdcModel(
        dut, drive_handle=_FakeSignal("ua_in", 4), expected_channels=4, bits=4
    )
    m8 = analog_model.R2RAdcModel(
        dut, drive_handle=_FakeSignal("ua_in_8b", 4), expected_channels=4, bits=8
    )
    md = analog_model.R2RDacModel(dut, expected_channels=8)
    assert (m4.channels, m8.channels, md.channels) == (4, 4, 8)

    for target in (0, 1, 127, 128, 254, 255):
        m8.set_codes([target, 255 - target, (target + 37) & 0xFF, 0])
        done, vals = [False] * 4, [255] * 4
        for step in range(256):
            for sig in adc8_ins:
                sig.value = (~step) & 0xFF
            m8._update_comparators()
            mask = int(m8._drive.value)
            for ch in range(4):
                if not done[ch] and (((mask >> ch) & 1) == 0 or step == 255):
                    vals[ch] = step
                    done[ch] = True
        assert vals == [target, 255 - target, (target + 37) & 0xFF, 0]
