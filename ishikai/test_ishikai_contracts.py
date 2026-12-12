# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Pure-Python contract & regression tests for ISHI-KAI SDC, SPEF, placement, PEX & co-sim."""

from __future__ import annotations

import json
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
from ishikai import stage_bundle  # noqa: E402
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

    for ch in range(8):
        _add_net(f"ua[{4 + ch}]", dac8_out_r[ch], 0.18)
        pfx = f"u_megabytebeat.dac8_{ch}_inst"
        _add_net(f"{pfx}.term_drv", 5.5, 0.07)
        for b in range(8):
            _add_net(f"{pfx}.in_drv[{b}]", 6.5 + 0.2 * b, 0.06)

    for ch in range(4):
        _add_net(f"ua[{12 + ch}]", adc8_in_r[ch], 0.15)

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
    """Verify `RSZ_DONT_TOUCH_RX` protects DAC analog cells/nets + `ua[*]` without matching ICGs/ADC digital pins."""
    cfg = yaml.safe_load((ISHIKAI_DIR / "config.yaml").read_text(encoding="utf-8"))
    rx = re.compile(cfg["RSZ_DONT_TOUCH_RX"])
    for name in (
        "u_megabytebeat.dac0.u_tiel",
        "u_megabytebeat.dac0.u_term",
        "u_megabytebeat.dac0.gen_drv[7].u_buf",
        "u_megabytebeat.dac0.u_r2r",
        "u_megabytebeat.dac0.in_drv[7]",
        "u_megabytebeat.dac0.term_drv",
        "u_tieh",
        "u_bufh",
        "u_bufl",
        "ua[12]",
    ):
        assert rx.match(name), f"RSZ_DONT_TOUCH_RX failed to protect {name!r}"
    for name in (
        "u_adc_ramp_8b.ch0.step[7]",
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
    """Verify 4b ADC, 8b ADC, and 8b DAC SPEF checkers validate 3 banks and isolate faults."""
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

    bad = _write_synthetic_3bank_spef(
        tmp_path / "bad_adc8_in.spef", adc8_in_r=(10.5, 10.5, 250.0, 10.5)
    )
    adc8_res = adc.check_adc_parasitics(
        bad, channels=4, bits=8, in_nets=("ua[12]", "ua[13]", "ua[14]", "ua[15]")
    )
    assert not adc8_res.ok and any("ua[14]" in v for v in adc8_res.violations)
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
    assert len(macros_by_cell[chip.ADC_CELL_NAME]) == 4
    assert len(macros_by_cell[chip.ADC8_CELL_NAME]) == 4
    assert len(macros_by_cell[chip.DAC_CELL_NAME]) == 8
    assert len(drv_placements) == 72  # 8x passive East DACs * 9 clkbuf_20 drivers (0 ADC stdcells)

    core_x0, core_y0, core_x1, core_y1 = base_cfg["CORE_AREA"]
    dims = {
        chip.ADC_CELL_NAME: (chip.ADC_MACRO_W, chip.ADC_MACRO_H),
        chip.ADC8_CELL_NAME: (chip.ADC8_MACRO_W, chip.ADC8_MACRO_H),
        chip.DAC_CELL_NAME: (chip.DAC_MACRO_W, chip.DAC_MACRO_H),
    }
    boxes: list[tuple[str, float, float, float, float]] = []
    for cell, inst_map in macros_by_cell.items():
        w, h = dims[cell]
        for path, info in inst_map.items():
            x, y = info["location"]
            assert core_x0 <= x and x + w <= core_x1, f"{path} out of X bounds"
            assert core_y0 <= y and y + h <= core_y1, f"{path} out of Y bounds"
            if cell in (chip.ADC_CELL_NAME, chip.ADC8_CELL_NAME):
                assert info["orientation"] == "FN", f"West ADC {path} must face West (FN)"
                # Must straddle Metal4 PDN stripe pair 0 ([46.32, 56.32]) cleanly
                assert x + 0.84 <= 46.32 and x + w - 0.84 >= 56.32, (
                    f"{path} [{x:.2f}, {x + w:.2f}] misses Metal4 PDN stripe pair 0 [46.32, 56.32]"
                )
            boxes.append((path, x, y, x + w, y + h))
    for i in range(len(boxes)):
        n1, x1a, y1a, x1b, y1b = boxes[i]
        for j in range(i + 1, len(boxes)):
            n2, x2a, y2a, x2b, y2b = boxes[j]
            assert not (x1a < x2b and x2a < x1b and y1a < y2b and y2a < y1b), (
                f"Overlapping macros: {n1} vs {n2}"
            )

    # Guard against greedy bay starvation pushing DAC `u_term` / drivers past the 60 Ohm SPEF budget.
    for path, info in macros_by_cell[chip.DAC_CELL_NAME].items():
        mx, my = info["location"]
        px = mx + chip.DAC_IN_PIN_X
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
    assert "define_pdn_grid" in pdn_tcl and "sc_adc_ramp_1ch_4b sc_adc_ramp_1ch_8b" in pdn_tcl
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


def test_cosim_clk_div_rtl_fail_closed(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify `_resolve_clk_div_rtl` resolves real XLS `clk_div.v` and fails closed when missing."""
    from ishikai import test_ishikai_ngspice as _cosim

    monkeypatch.delenv("COSIM_CLK_DIV_RTL", raising=False)
    monkeypatch.delenv("ISHIKAI_CLK_DIV_RTL", raising=False)
    with pytest.raises(FileNotFoundError, match="clk_div"):
        _cosim._resolve_clk_div_rtl(tmp_path / "empty_gen")

    clk_v = tmp_path / "gen/ishikai/clk_div.v"
    clk_v.parent.mkdir(parents=True)
    clk_v.write_text("module clk_div; endmodule\n", encoding="utf-8")
    assert _cosim._resolve_clk_div_rtl(tmp_path / "gen") == clk_v

    monkeypatch.setenv("COSIM_CLK_DIV_RTL", str(tmp_path / "missing_clk_div.v"))
    with pytest.raises(FileNotFoundError, match="COSIM_CLK_DIV_RTL"):
        _cosim._resolve_clk_div_rtl(tmp_path / "gen")


def test_normalize_magic_pex_multiline_subckt_header(tmp_path: Path) -> None:
    """Verify Magic PEX `+`-wrapped `.subckt` headers normalize cleanly to 12 canonical pins."""
    raw_pex = "\n".join(
        [
            "* NGSPICE file created from sc_adc_ramp_1ch_8b.ext",
            ".subckt sc_adc_ramp_1ch_8b step[7] step[6] step[5] step[4] step[3] step[2] step[1] step[0]",
            "+ adc_in cmp VDD VSUBS",
            "R0 adc_in vsum 1k",
            "R1 vsum cmp 1k",
            "C0 vsum VSUBS 1f",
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
            f"XADC 0 0 0 0 0 0 0 0 0 0 0 cmp {adc.CELL_NAME_8B}\n"
            "R_LOAD cmp 0 1k\n"
            ".control\nop\nquit\n.endc\n.end\n",
            encoding="utf-8",
        )
        res = subprocess.run([ngspice, "-b", str(deck)], capture_output=True, text=True)
        assert res.returncode == 0, res.stderr


def test_analog_model_4b_vs_8b_disambiguation_and_sweep() -> None:
    """Verify `R2RAdcModel` disambiguates 4b vs 8b self-contained ADCs across 0..255."""
    adc4_nodes = [
        _FakeHier(
            f"adc4_{ch}",
            [
                _FakeSignal("step", 4),
                _FakeSignal("adc_in", 1),
                _FakeSignal("cmp", 1),
            ],
        )
        for ch in range(4)
    ]
    adc8_steps: list[_FakeSignal] = []
    adc8_nodes = []
    for ch in range(4):
        step_sig = _FakeSignal("\\step " if ch == 1 else "step", 8)
        adc8_steps.append(step_sig)
        adc8_nodes.append(
            _FakeHier(
                f"adc8_{ch}",
                [
                    step_sig,
                    _FakeSignal("adc_in", 1),
                    _FakeSignal("cmp", 1),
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
            for sig in adc8_steps:
                sig.value = step
            m8._update_comparators()
            mask = int(m8._drive.value)
            for ch in range(4):
                if not done[ch] and (((mask >> ch) & 1) == 0 or step == 255):
                    vals[ch] = step
                    done[ch] = True
        assert vals == [target, 255 - target, (target + 37) & 0xFF, 0]


# ---------------------------------------------------------------------------
# 4. Calibrated Static IR-Drop (`VSRC_LOC_FILES`), Signoff Gates & Decap Fill
# ---------------------------------------------------------------------------


def _parse_vsrc_csv(loc_path: Path) -> list[tuple[float, float, float, float]]:
    """Parse OpenROAD PSM `.loc` strictly (exactly 4 floats per line, zero comments/blank lines)."""
    raw_lines = loc_path.read_text(encoding="utf-8").splitlines()
    assert raw_lines, f"Empty VSRC file: {loc_path}"
    rows: list[tuple[float, float, float, float]] = []
    for line in raw_lines:
        parts = line.split(",")
        assert len(parts) == 4, f"Expected 4 CSV fields in {loc_path.name}, got: {line!r}"
        rows.append((float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])))
    return rows


def test_ishikai_vsrc_loc_files_geometry_and_format(tmp_path: Path) -> None:
    """Verify ISHI-KAI emits perimeter-ring-only `VSRC_LOC_FILES` matching `VDD_BB`/`VSS` geometry."""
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
    out_cfg = chip.generate_config(
        target="ishikai",
        verilog_path=core_stub,
        out_path=tmp_path / "gen" / "ishikai_config.yaml",
        adc8_verilog_path=adc8_stub,
    )
    emitted = yaml.safe_load(out_cfg.read_text(encoding="utf-8"))
    vsrc = emitted["VSRC_LOC_FILES"]
    assert list(vsrc.keys()) == ["VDD_BB", "VSS"], (
        "VDD_BB must precede VSS for LibreLane ir__drop metrics"
    )

    die_x0, die_y0, die_x1, die_y1 = emitted["DIE_AREA"]
    core_x0, core_y0, core_x1, core_y1 = emitted["CORE_AREA"]

    vdd_pts = _parse_vsrc_csv(out_cfg.parent / vsrc["VDD_BB"].removeprefix("dir::"))
    vss_pts = _parse_vsrc_csv(out_cfg.parent / vsrc["VSS"].removeprefix("dir::"))
    assert len(vdd_pts) == 16 and len(vss_pts) == 16

    # Exact slow-corner voltage parity (`DEFAULT_CORNER: nom_ss_125C_4v50`)
    assert {v for _, _, _, v in vdd_pts} == {4.5}
    assert {v for _, _, _, v in vss_pts} == {0.0}

    # Every VSRC box must sit strictly inside DIE_AREA and OUTSIDE CORE_AREA (zero interior sources)
    for label, pts in (("VDD_BB", vdd_pts), ("VSS", vss_pts)):
        for x, y, sz, _ in pts:
            assert sz == 8.0
            assert die_x0 <= x - sz / 2 and x + sz / 2 <= die_x1, f"{label} X OOB: ({x}, {y})"
            assert die_y0 <= y - sz / 2 and y + sz / 2 <= die_y1, f"{label} Y OOB: ({x}, {y})"
            in_core = (core_x0 < x < core_x1) and (core_y0 < y < core_y1)
            assert not in_core, (
                f"{label} VSRC ({x}, {y}) must lie on perimeter ring, not inside CORE_AREA"
            )

    # Guard OpenROAD PSM against PSM-0079 when LibreLane passes -vsrc without set_pdnsim_net_voltage
    for sdc_path, vdd_net, gnd_net in (
        (ISHIKAI_DIR / "megabytebeat_macro.sdc", "VDD_BB", "VSS"),
        (REPO_ROOT / "ttgf/tt_um_proppy_megabytebeat.sdc", "VPWR", "VGND"),
    ):
        sdc_txt = sdc_path.read_text(encoding="utf-8")
        assert "set_voltage $::env(LIB_VOLTAGE)" in sdc_txt, (
            f"Missing LIB_VOLTAGE set_voltage guard in {sdc_path.name}"
        )
        assert f"set_pdnsim_net_voltage -net {vdd_net} -voltage $::env(LIB_VOLTAGE)" in sdc_txt, (
            f"Missing set_pdnsim_net_voltage for {vdd_net} in {sdc_path.name}"
        )
        assert f"set_pdnsim_net_voltage -net {gnd_net} -voltage 0" in sdc_txt, (
            f"Missing set_pdnsim_net_voltage for {gnd_net} in {sdc_path.name}"
        )

    # Zero overlap between VDD_BB inner-ring boxes and VSS outer-ring boxes
    for x1, y1, s1, _ in vdd_pts:
        for x2, y2, s2, _ in vss_pts:
            overlap = (abs(x1 - x2) < 0.5 * (s1 + s2)) and (abs(y1 - y2) < 0.5 * (s1 + s2))
            assert not overlap, f"VDD_BB ({x1},{y1}) overlaps VSS ({x2},{y2})"


def test_tinytapeout_vsrc_loc_files_geometry_and_format(tmp_path: Path) -> None:
    """Verify TTGF26c emits top/bottom-only Metal4 stripe entry points for all 18 VPWR/VGND pairs."""
    # Minimal DEF template reproducing exact tt_analog_2x2.def geometry (81 rows, 711.2 x 325.36 um)
    def_lines = [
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
    def_tmpl = tmp_path / "tt_analog_2x2.def"
    def_tmpl.write_text("\n".join(def_lines), encoding="utf-8")

    tt_cfg = json.loads(
        (REPO_ROOT / "ttgf/config.json").read_text(encoding="utf-8"),
        object_pairs_hook=lambda pairs: {k: v for k, v in pairs if k != "//"},
    )
    vsrc_by_net = chip.plan_tinytapeout_vsrc_locations(tt_cfg, def_tmpl)
    assert list(vsrc_by_net.keys()) == ["VPWR", "VGND"]
    vpwr_pts = vsrc_by_net["VPWR"]
    vgnd_pts = vsrc_by_net["VGND"]
    assert len(vpwr_pts) == 36 and len(vgnd_pts) == 36  # 18 stripe pairs x (bottom + top)

    # Exact slow-corner voltage parity (`DEFAULT_CORNER: nom_ss_125C_3v00`)
    assert {v for _, _, _, v in vpwr_pts} == {3.0}
    assert {v for _, _, _, v in vgnd_pts} == {0.0}

    # Strictly at bottom (3.62 um) and top (321.74 um) Metal4 stripe endpoints, matching TT LEF
    assert {y for _, y, _, _ in vpwr_pts} == {3.62, 321.74}
    assert {y for _, y, _, _ in vgnd_pts} == {3.62, 321.74}
    vpwr_xs = sorted({x for x, _, _, _ in vpwr_pts})
    vgnd_xs = sorted({x for x, _, _, _ in vgnd_pts})
    assert vpwr_xs[0] == 19.68 and vpwr_xs[-1] == 680.47
    assert vgnd_xs[0] == 22.98 and vgnd_xs[-1] == 683.77

    # Zero overlap between VPWR and VGND boxes (2.0 um boxes on 3.30 um pitch)
    for x1, y1, s1, _ in vpwr_pts:
        for x2, y2, s2, _ in vgnd_pts:
            overlap = (abs(x1 - x2) < 0.5 * (s1 + s2)) and (abs(y1 - y2) < 0.5 * (s1 + s2))
            assert not overlap, f"VPWR ({x1},{y1}) overlaps VGND ({x2},{y2})"


def test_stage_bundle_vsrc_and_ir_drop_gates(tmp_path: Path) -> None:
    """Verify `stage_bundle` stages `.loc` files and fails closed on static IR-drop or decap violations."""
    fake_repo = tmp_path / "repo"
    for rel_src, _ in stage_bundle.REQUIRED_SRC_FILES:
        p = fake_repo / rel_src
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("// stub\n", encoding="utf-8")
    for rel_macro in stage_bundle.REQUIRED_MACRO_FILES:
        p = fake_repo / "gen" / rel_macro
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("stub\n", encoding="utf-8")
    for fname in (
        "megabytebeat_macro.sv",
        "megabytebeat_macro.sdc",
        "pin_order.cfg",
        "pdn_cfg.tcl",
    ):
        shutil.copy2(ISHIKAI_DIR / fname, fake_repo / "ishikai" / fname)

    cfg_dir = fake_repo / "gen"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    (cfg_dir / "pdn_cfg.tcl").write_text('setPlacementStatus "FIRM"\n', encoding="utf-8")
    (cfg_dir / "vsrc_vdd_bb.loc").write_text("22.240,23.360,8.000,4.500\n", encoding="utf-8")
    (cfg_dir / "vsrc_vss.loc").write_text("12.240,13.360,8.000,0.000\n", encoding="utf-8")
    cfg_path = cfg_dir / "ishikai_config.yaml"
    cfg_path.write_text(
        "\n".join(
            [
                "DESIGN_NAME: megabytebeat_macro",
                "PDN_CFG: dir::pdn_cfg.tcl",
                "VSRC_LOC_FILES:",
                "  VDD_BB: dir::vsrc_vdd_bb.loc",
                "  VSS: dir::vsrc_vss.loc",
                "MACROS:",
                "  r2r_ladder_8bit:",
                "    instances: {}",
                "",
            ]
        ),
        encoding="utf-8",
    )

    final_dir = tmp_path / "final"
    for rel in (
        "def/megabytebeat_macro.def",
        "gds/megabytebeat_macro.gds",
        "lef/megabytebeat_macro.lef",
        "nl/megabytebeat_macro.nl.v",
        "sdc/megabytebeat_macro.sdc",
        "spice/megabytebeat_macro.spice",
        "metrics.csv",
        *(
            f"lib/{corner}/megabytebeat_macro__{corner}.lib"
            for corner in stage_bundle.REQUIRED_LIB_CORNERS
        ),
    ):
        p = final_dir / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("stub\n", encoding="utf-8")

    # Emit full 13-port header stub (including grain_up/grain_down) required by stage_bundle
    vh_path = final_dir / "vh/megabytebeat_macro.vh"
    vh_path.parent.mkdir(parents=True, exist_ok=True)
    vh_path.write_text(
        "module megabytebeat_macro ("
        "clk, rst_n, ena, step_in, step_mode, t_reset, "
        "grain_up, grain_down, side, adc_mode, ua, vdd_bb_hi_s, vss_lo_s"
        "); endmodule\n",
        encoding="utf-8",
    )

    # 2,000 fillcap_64 = 32,000 fillcap_4 units = 165.8 pF (>= 150 pF minimum gate)
    pnl_path = final_dir / "pnl/megabytebeat_macro.pnl.v"
    pnl_path.parent.mkdir(parents=True, exist_ok=True)
    pnl_path.write_text(
        "\n".join(f"  gf180mcu_fd_sc_mcu7t5v0__fillcap_64 FILL_{i} ();" for i in range(2000)),
        encoding="utf-8",
    )

    good_metrics = {
        "flow__errors__count": 0,
        "route__drc_errors": 0,
        "design__xor_difference__count": 0,
        "magic__drc_error__count": 0,
        "klayout__drc_error__count": 0,
        "design__lvs_error__count": 0,
        "route__antenna_violation__count": 0,
        "timing__setup__wns": 0.0,
        "timing__hold__wns": 0.0,
        "design__max_slew_violation__count": 0,
        "design__max_cap_violation__count": 0,
        "ir__drop__worst": 0.042,
        "ir__drop__avg": 0.011,
        "design_powergrid__drop__worst__net:VDD_BB": 0.042,
        "design_powergrid__drop__average__net:VDD_BB__corner:nom_ss_125C_4v50": 0.011,
        "design_powergrid__drop__worst__net:VSS": 0.038,
        "design_powergrid__drop__average__net:VSS__corner:nom_ss_125C_4v50": 0.010,
    }
    (final_dir / "metrics.json").write_text(json.dumps(good_metrics), encoding="utf-8")

    bundle_out = tmp_path / "bundle"
    staged = stage_bundle.stage_bundle(fake_repo, final_dir, bundle_out, config_path=cfg_path)
    assert (bundle_out / "vsrc_vdd_bb.loc").is_file()
    assert (bundle_out / "vsrc_vss.loc").is_file()
    assert staged["ishikai__onchip_decap_pf"] >= 150.0
    summary = stage_bundle.format_summary(staged)
    assert "Static IR Drop (calibrated VSRC)" in summary
    assert "42.00" in summary and "38.00" in summary
    assert "On-Chip Decap" in summary

    # Fail closed on excessive VDD_BB static IR drop (> 225 mV)
    bad_ir = dict(
        good_metrics, **{"ir__drop__worst": 0.30, "design_powergrid__drop__worst__net:VDD_BB": 0.30}
    )
    (final_dir / "metrics.json").write_text(json.dumps(bad_ir), encoding="utf-8")
    with pytest.raises(RuntimeError, match="ir__drop__worst"):
        stage_bundle.stage_bundle(
            fake_repo, final_dir, tmp_path / "bundle_bad_ir", config_path=cfg_path
        )

    # Fail closed on excessive VSS ground bounce (> 225 mV)
    bad_vss = dict(good_metrics, **{"design_powergrid__drop__worst__net:VSS": 0.25})
    (final_dir / "metrics.json").write_text(json.dumps(bad_vss), encoding="utf-8")
    with pytest.raises(RuntimeError, match="drop__worst__net:VSS"):
        stage_bundle.stage_bundle(
            fake_repo, final_dir, tmp_path / "bundle_bad_vss", config_path=cfg_path
        )

    # Fail closed on missing/degenerate 0 V IR drop
    zero_ir = dict(good_metrics, **{"ir__drop__worst": 0.0})
    (final_dir / "metrics.json").write_text(json.dumps(zero_ir), encoding="utf-8")
    with pytest.raises(RuntimeError, match="ir__drop__worst"):
        stage_bundle.stage_bundle(
            fake_repo, final_dir, tmp_path / "bundle_zero_ir", config_path=cfg_path
        )

    # Fail closed on insufficient on-chip fillcap decap (< 150 pF)
    (final_dir / "metrics.json").write_text(json.dumps(good_metrics), encoding="utf-8")
    pnl_path.write_text("  gf180mcu_fd_sc_mcu7t5v0__fillcap_4 FILL_0 ();\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="onchip_decap_pf"):
        stage_bundle.stage_bundle(
            fake_repo, final_dir, tmp_path / "bundle_low_decap", config_path=cfg_path
        )


def test_fillcap_decap_accounting_and_pdn_impedances(tmp_path: Path) -> None:
    """Verify `fillcap_{4..64}` unit-weight capacitance calculation and calibrated PDN profiles."""
    pnl = tmp_path / "sample.pnl.v"
    pnl.write_text(
        "\n".join(
            [
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_4 f4 ();",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_8 f8 ();",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_16 f16 ();",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_32 f32 ();",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_64 f64 ();",
            ]
        ),
        encoding="utf-8",
    )
    counts, c_pf = chip.parse_netlist_fillcap_decap_pf(pnl)
    assert counts == {
        "fillcap_4": 1,
        "fillcap_8": 1,
        "fillcap_16": 1,
        "fillcap_32": 1,
        "fillcap_64": 1,
    }
    expected_pf = (1 + 2 + 4 + 8 + 16) * chip.FILLCAP_4_CAP_FF * 1e-3
    assert c_pf == pytest.approx(expected_pf, rel=1e-6)

    ish = chip.calibrated_pdn_profile("ishikai")
    tt = chip.calibrated_pdn_profile("tinytapeout")
    assert ish["vdd_v"] == 5.0 and ish["r_per_rail_ohm"] < tt["r_per_rail_ohm"]
    assert tt["vdd_v"] == 3.3 and tt["min_decap_pf"] < ish["min_decap_pf"]
