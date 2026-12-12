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

    # M-01 (CDC-1 + D2-03): external `rst_n` and `ena` MUST be 2-FF synchronized on `clk`,
    # `ena_q` synchronously reset on `!rst_n_s1`, and all internal reset/ICG enables driven
    # strictly from `rst_n_s1`, `ena_s1`, and `ena_q` (never raw `rst_n` or `ena`).
    assert re.search(r"\(\*\s*keep\s*\*\)\s*reg\s+rst_n_s0\s*,\s*rst_n_s1\s*;", sv)
    assert re.search(r"\(\*\s*keep\s*\*\)\s*reg\s+ena_s0\s*,\s*ena_s1\s*;", sv)
    assert re.search(
        r"always\s*@\s*\(\s*posedge\s+clk\s*\)\s*begin\s*if\s*\(\s*!rst_n_s1\s*\)\s*ena_q\s*<=\s*1'b0\s*;",
        sv,
    )
    assert re.search(r"\.reset\s*\(\s*!rst_n_s1\s*\)", sv)
    assert re.search(r"\._en_r\s*\(\s*ena_s1\s*\)", sv)
    assert re.search(r"wire\s+eff_rst_n\s*=\s*rst_n_s1\s*&\s*ena_s1\s*;", sv)
    assert re.search(r"wire\s+rst\s*=\s*!eff_rst_n\s*;", sv)
    assert re.search(
        r"wire\s+clk_en\s*=\s*tick_en\s*\|\s*\(~rst_n_s1\)\s*\|\s*\(ena_q\s*&\s*~ena_s1\)\s*;", sv
    )
    assert re.search(
        r"wire\s+clk_adc_en\s*=\s*tick_adc\s*\|\s*\(~rst_n_s1\)\s*\|\s*\(ena_q\s*&\s*~ena_s1\)\s*;",
        sv,
    )
    # Guard against accidental raw `rst_n`/`ena` fanout into clk_en/clk_adc_en/eff_rst_n.
    assert not re.search(r"wire\s+eff_rst_n\s*=\s*rst_n\s*&", sv)
    assert not re.search(r"wire\s+clk(?:_adc)?_en\s*=.*~rst_n\b", sv)
    assert not re.search(r"wire\s+clk(?:_adc)?_en\s*=.*~ena\b", sv)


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

    # Edge-detected inputs synchronized with PULSE_STRETCH(1), SUPPRESS_RESET_EDGE(1) on gclk (M-14/CDC-3).
    for sig, inst in (
        ("step_in", "u_sync_step"),
        ("grain_up", "u_sync_grain_up"),
        ("grain_down", "u_sync_grain_down"),
    ):
        assert re.search(rf"input\s+wire\s+{sig}\b", sv), f"Missing {sig} port in macro SV"
        assert re.search(
            rf"input_sync\s*#\(\.PULSE_STRETCH\(1\)\s*,\s*\.SUPPRESS_RESET_EDGE\(1\)\)\s+{inst}"
            rf"\s*\([\s\S]*?\.clk\s*\(gclk\)[\s\S]*?\.async_in\s*\({sig}\)",
            sv,
        ), f"Missing PULSE_STRETCH(1), SUPPRESS_RESET_EDGE(1) gclk input_sync {inst} for {sig}"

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

    # M-16 (F-05): West & East perimeter points must snap exactly onto horizontal Metal5 stripes
    # (`48.01 + 60*k` for VDD_BB, `54.01 + 60*k` for VSS, k in {3, 7, 11}).
    vdd_we_ys = sorted({y for x, y, _, _ in vdd_pts if core_y0 < y < core_y1})
    vss_we_ys = sorted({y for x, y, _, _ in vss_pts if core_y0 < y < core_y1})
    assert vdd_we_ys == [228.01, 468.01, 708.01], (
        f"VDD_BB West/East Y not on M5 stripes: {vdd_we_ys}"
    )
    assert vss_we_ys == [234.01, 474.01, 714.01], f"VSS West/East Y not on M5 stripes: {vss_we_ys}"
    for y in vdd_we_ys:
        assert abs((y - 48.01) % 60.0) < 1e-6
    for y in vss_we_ys:
        assert abs((y - 54.01) % 60.0) < 1e-6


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


def _build_synthetic_bundle_inputs(tmp_path: Path) -> tuple[Path, Path, Path, dict]:
    """Create minimal valid synthetic repo + LibreLane `final/` inputs for `stage_bundle` tests."""
    fake_repo = tmp_path / "repo"
    for rel_src, _ in stage_bundle.REQUIRED_SRC_FILES:
        p = fake_repo / rel_src
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("// stub\n", encoding="utf-8")
    p4 = "VDD VSS step[3] step[2] step[1] step[0] adc_in cmp"
    p8 = "VDD VSS step[7] step[6] step[5] step[4] step[3] step[2] step[1] step[0] adc_in cmp"
    pdac = "term in[7] in[6] in[5] in[4] in[3] in[2] in[1] in[0] out"
    for rel_macro in stage_bundle.REQUIRED_MACRO_FILES:
        p = fake_repo / "gen" / rel_macro
        p.parent.mkdir(parents=True, exist_ok=True)
        if rel_macro == "adc/sc_adc_ramp_1ch_4b.spice":
            p.write_text(f".SUBCKT sc_adc_ramp_1ch_4b {p4}\n.ENDS\n", encoding="utf-8")
        elif rel_macro == "adc/sc_adc_ramp_1ch_8b.spice":
            p.write_text(f".SUBCKT sc_adc_ramp_1ch_8b {p8}\n.ENDS\n", encoding="utf-8")
        elif rel_macro == "dac/r2r_ladder_8bit.lvs.spice":
            p.write_text(f".GLOBAL VSS\n.SUBCKT r2r_ladder_8bit {pdac}\n.ENDS\n", encoding="utf-8")
        elif rel_macro == "dac/r2r_ladder_8bit.spice":
            p.write_text(f".SUBCKT r2r_ladder_8bit VSS {pdac}\n.ENDS\n", encoding="utf-8")
        else:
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
        "nl/megabytebeat_macro.nl.v",
        "sdc/megabytebeat_macro.sdc",
        "metrics.csv",
    ):
        p = final_dir / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("stub\n", encoding="utf-8")

    # Valid GDSII HEADER magic bytes (`0x00 0x06 0x00 0x02`).
    gds_p = final_dir / "gds/megabytebeat_macro.gds"
    gds_p.parent.mkdir(parents=True, exist_ok=True)
    gds_p.write_bytes(b"\x00\x06\x00\x02\x02\x58\x00\x04\x04\x00")

    lef_p = final_dir / "lef/megabytebeat_macro.lef"
    lef_p.parent.mkdir(parents=True, exist_ok=True)
    lef_p.write_text(
        "VERSION 5.8 ;\nMACRO megabytebeat_macro\nEND megabytebeat_macro\nEND LIBRARY\n",
        encoding="utf-8",
    )

    spice_p = final_dir / "spice/megabytebeat_macro.spice"
    spice_p.parent.mkdir(parents=True, exist_ok=True)
    spice_p.write_text(
        "\n".join(
            [
                f".subckt sc_adc_ramp_1ch_4b {p4}",
                ".ends",
                f".subckt sc_adc_ramp_1ch_8b {p8}",
                ".ends",
                f".subckt r2r_ladder_8bit {pdac}",
                ".ends",
                ".subckt megabytebeat_macro VDD_BB VSS clk rst_n ena",
                ".ends",
                "",
            ]
        ),
        encoding="utf-8",
    )

    # Deliberately omit trailing `;` on `area` in raw final/lib to prove `stage_bundle` normalizes it (M-03).
    raw_lib = (
        "library (megabytebeat_macro) {\n"
        '  cell ("megabytebeat_macro") {\n'
        "    area : 783336.938 \n"
        '    pin("clk") { direction : input; timing() {} }\n'
        '    pin("ena") { direction : input; timing() {} }\n'
        '    pin("rst_n") { direction : input; timing() {} }\n'
        "  }\n"
        "}\n"
    )
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        lp = final_dir / f"lib/{corner}/megabytebeat_macro__{corner}.lib"
        lp.parent.mkdir(parents=True, exist_ok=True)
        lp.write_text(raw_lib, encoding="utf-8")

    # M-09: Stage nom/min/max SPEF and key SDF corners preserving LibreLane `final/` layout.
    for corner in stage_bundle.REQUIRED_SPEF_CORNERS:
        sp = final_dir / f"spef/{corner}/megabytebeat_macro.{corner}.spef"
        sp.parent.mkdir(parents=True, exist_ok=True)
        sp.write_text(
            '*SPEF "ieee 1481-1999"\n*DESIGN "megabytebeat_macro"\n*T_UNIT 1 NS\n',
            encoding="utf-8",
        )
    for corner in (*stage_bundle.REQUIRED_SDF_CORNERS, "nom_tt_025C_5v00"):
        df = final_dir / f"sdf/{corner}/megabytebeat_macro__{corner}.sdf"
        df.parent.mkdir(parents=True, exist_ok=True)
        df.write_text(
            '(DELAYFILE\n (SDFVERSION "3.0")\n (DESIGN "megabytebeat_macro")\n)\n',
            encoding="utf-8",
        )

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

    good_metrics: dict[str, object] = {
        "flow__errors__count": 0,
        "route__drc_errors": 0,
        "design__xor_difference__count": 0,
        "magic__drc_error__count": 0,
        "klayout__drc_error__count": 0,
        "design__lvs_error__count": 0,
        "design__lvs_device_difference__count": 0,
        "design__lvs_net_difference__count": 0,
        "design__lvs_property_fail__count": 0,
        "design__lvs_unmatched_device__count": 0,
        "design__lvs_unmatched_net__count": 0,
        "design__lvs_unmatched_pin__count": 0,
        "design__disconnected_pin__count": 0,
        "design__critical_disconnected_pin__count": 0,
        "design__power_grid_violation__count": 0,
        "design__power_grid_violation__count__net:VDD_BB": 0,
        "design__power_grid_violation__count__net:VSS": 0,
        "route__antenna_violation__count": 0,
        "timing__setup__wns": 0.0,
        "timing__hold__wns": 0.0,
        "timing__setup_vio__count": 0,
        "timing__hold_vio__count": 0,
        "design__max_slew_violation__count": 0,
        "design__max_cap_violation__count": 0,
        "ir__drop__worst": 0.042,
        "ir__drop__avg": 0.011,
        "design_powergrid__drop__worst__net:VDD_BB": 0.042,
        "design_powergrid__drop__average__net:VDD_BB__corner:nom_ss_125C_4v50": 0.011,
        "design_powergrid__drop__worst__net:VSS": 0.038,
        "design_powergrid__drop__average__net:VSS__corner:nom_ss_125C_4v50": 0.010,
    }
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        good_metrics[f"timing__setup__wns__corner:{corner}"] = 0.0
        good_metrics[f"timing__hold__wns__corner:{corner}"] = 0.0
        good_metrics[f"timing__setup_vio__count__corner:{corner}"] = 0
        good_metrics[f"timing__hold_vio__count__corner:{corner}"] = 0
        good_metrics[f"design__max_slew_violation__count__corner:{corner}"] = 0
        good_metrics[f"design__max_cap_violation__count__corner:{corner}"] = 0
    (final_dir / "metrics.json").write_text(json.dumps(good_metrics), encoding="utf-8")
    return fake_repo, final_dir, cfg_path, good_metrics


def test_stage_bundle_vsrc_and_ir_drop_gates(tmp_path: Path) -> None:
    """Verify `stage_bundle` stages `.loc`/`.lvs.spice`/SPEF/SDF, normalizes `.lib` `;`, and fails closed."""
    fake_repo, final_dir, cfg_path, good_metrics = _build_synthetic_bundle_inputs(tmp_path)

    bundle_out = tmp_path / "bundle"
    staged = stage_bundle.stage_bundle(fake_repo, final_dir, bundle_out, config_path=cfg_path)
    assert (bundle_out / "vsrc_vdd_bb.loc").is_file()
    assert (bundle_out / "vsrc_vss.loc").is_file()
    assert (bundle_out / "macros/dac/r2r_ladder_8bit.lvs.spice").is_file()
    assert staged["ishikai__onchip_decap_pf"] >= 150.0
    # Verify M-03: missing `;` on `area` was normalized in all 9 staged `.lib` files.
    for corner in stage_bundle.REQUIRED_LIB_CORNERS:
        lp = bundle_out / f"final/lib/{corner}/megabytebeat_macro__{corner}.lib"
        assert "area : 783336.938;" in lp.read_text(encoding="utf-8")
    # Verify M-09: final/spef (nom/min/max) & final/sdf (key + extra corners) staged cleanly.
    for corner in stage_bundle.REQUIRED_SPEF_CORNERS:
        assert (bundle_out / f"final/spef/{corner}/megabytebeat_macro.{corner}.spef").is_file()
    for corner in (*stage_bundle.REQUIRED_SDF_CORNERS, "nom_tt_025C_5v00"):
        assert (bundle_out / f"final/sdf/{corner}/megabytebeat_macro__{corner}.sdf").is_file()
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
    (final_dir / "pnl/megabytebeat_macro.pnl.v").write_text(
        "  gf180mcu_fd_sc_mcu7t5v0__fillcap_4 FILL_0 ();\n", encoding="utf-8"
    )
    with pytest.raises(RuntimeError, match="onchip_decap_pf"):
        stage_bundle.stage_bundle(
            fake_repo, final_dir, tmp_path / "bundle_low_decap", config_path=cfg_path
        )


def test_stage_bundle_rejects_all_13_defective_mutations(tmp_path: Path) -> None:
    """Verify M-02/M-03/M-05/M-09: `validate_bundle()` catches all audit bypass mutations + SPEF/SDF."""
    fake_repo, final_dir, cfg_path, good_metrics = _build_synthetic_bundle_inputs(tmp_path / "base")
    base_bundle = tmp_path / "clean_bundle"
    stage_bundle.stage_bundle(fake_repo, final_dir, base_bundle, config_path=cfg_path)

    def _clone(name: str) -> Path:
        dst = tmp_path / name
        shutil.copytree(base_bundle, dst)
        return dst

    # B1: 0-byte .lib
    b1 = _clone("b1")
    (b1 / "final/lib/nom_tt_025C_5v00/megabytebeat_macro__nom_tt_025C_5v00.lib").write_bytes(b"")
    with pytest.raises(RuntimeError, match="empty"):
        stage_bundle.validate_bundle(b1)

    # B2: 0-byte .gds / bad GDS magic and bad .lef header
    b2 = _clone("b2")
    (b2 / "final/gds/megabytebeat_macro.gds").write_bytes(b"not_gds")
    with pytest.raises(RuntimeError, match="GDSII header"):
        stage_bundle.validate_bundle(b2)
    b2b = _clone("b2b")
    (b2b / "final/lef/megabytebeat_macro.lef").write_text("VERSION 5.8 ;\n", encoding="utf-8")
    with pytest.raises(RuntimeError, match="MACRO megabytebeat_macro"):
        stage_bundle.validate_bundle(b2b)

    # B3: Deleted .pex.spice
    b3 = _clone("b3")
    (b3 / "macros/adc/sc_adc_ramp_1ch_8b.pex.spice").unlink()
    with pytest.raises(RuntimeError, match="sc_adc_ramp_1ch_8b.pex.spice"):
        stage_bundle.validate_bundle(b3)

    # B4: NaN / Inf in ir__drop__worst and per-net drops
    b4 = _clone("b4")
    m4 = dict(good_metrics, ir__drop__worst=float("nan"))
    (b4 / "final/metrics.json").write_text(json.dumps(m4, allow_nan=True), encoding="utf-8")
    with pytest.raises(RuntimeError, match="ir__drop__worst"):
        stage_bundle.validate_bundle(b4)

    # B5: NaN in timing__setup__wns / timing__hold__wns
    b5 = _clone("b5")
    m5 = dict(good_metrics, timing__setup__wns=float("nan"))
    (b5 / "final/metrics.json").write_text(json.dumps(m5, allow_nan=True), encoding="utf-8")
    with pytest.raises(RuntimeError, match="timing__setup__wns"):
        stage_bundle.validate_bundle(b5)

    # B6: Negative per-corner WNS and non-zero vio counts
    b6 = _clone("b6")
    m6 = dict(good_metrics)
    m6["timing__setup__wns__corner:max_ss_125C_4v50"] = -5.5
    m6["timing__hold_vio__count"] = 12
    (b6 / "final/metrics.json").write_text(json.dumps(m6), encoding="utf-8")
    with pytest.raises(RuntimeError, match="timing__setup__wns__corner:max_ss_125C_4v50"):
        stage_bundle.validate_bundle(b6)

    # B7: Non-zero LVS sub-counters, disconnected pins, power-grid violations
    b7 = _clone("b7")
    m7 = dict(
        good_metrics,
        design__lvs_property_fail__count=5,
        design__disconnected_pin__count=4,
        design__power_grid_violation__count=3,
    )
    (b7 / "final/metrics.json").write_text(json.dumps(m7), encoding="utf-8")
    with pytest.raises(RuntimeError, match="design__lvs_property_fail__count"):
        stage_bundle.validate_bundle(b7)

    # B8: Port names only in a `//` comment inside `.vh`
    b8 = _clone("b8")
    (b8 / "final/vh/megabytebeat_macro.vh").write_text(
        "// clk rst_n ena step_in step_mode t_reset grain_up grain_down side adc_mode ua vdd_bb_hi_s vss_lo_s\n"
        "module megabytebeat_macro (); endmodule\n",
        encoding="utf-8",
    )
    with pytest.raises(RuntimeError, match="missing expected ports"):
        stage_bundle.validate_bundle(b8)

    # B9: Commented-out `fillcap_*` in `.pnl.v`
    b9 = _clone("b9")
    pnl_orig = (b9 / "final/pnl/megabytebeat_macro.pnl.v").read_text(encoding="utf-8")
    (b9 / "final/pnl/megabytebeat_macro.pnl.v").write_text(
        "\n".join(f"// {ln}" for ln in pnl_orig.splitlines()) + "\n", encoding="utf-8"
    )
    with pytest.raises(RuntimeError, match="onchip_decap_pf=0.00"):
        stage_bundle.validate_bundle(b9)

    # B10: Boolean `False` for `magic__drc_error__count`
    b10 = _clone("b10")
    m10 = dict(good_metrics, magic__drc_error__count=False)
    (b10 / "final/metrics.json").write_text(json.dumps(m10), encoding="utf-8")
    with pytest.raises(RuntimeError, match="magic__drc_error__count=False"):
        stage_bundle.validate_bundle(b10)

    # B11: NaN in corner max_slew
    b11 = _clone("b11")
    m11 = dict(good_metrics)
    m11["design__max_slew_violation__count__corner:max_ss_125C_4v50"] = float("nan")
    (b11 / "final/metrics.json").write_text(json.dumps(m11, allow_nan=True), encoding="utf-8")
    with pytest.raises(RuntimeError, match="max_slew_violation__count__corner:max_ss_125C_4v50"):
        stage_bundle.validate_bundle(b11)

    # B13: Missing 8 of 9 STA corners in metrics.json
    b13 = _clone("b13")
    m13 = {
        k: v
        for k, v in good_metrics.items()
        if "__corner:" not in k or "nom_tt_025C_5v00" in k or "drop__" in k
    }
    (b13 / "final/metrics.json").write_text(json.dumps(m13), encoding="utf-8")
    with pytest.raises(RuntimeError, match="corner:max_ss_125C_4v50"):
        stage_bundle.validate_bundle(b13)

    # B14: Deleted `.x` DSLX sources
    b14 = _clone("b14")
    (b14 / "src/ishikai_megabytebeat.x").unlink()
    with pytest.raises(RuntimeError, match="ishikai_megabytebeat.x"):
        stage_bundle.validate_bundle(b14)

    # M-03: Missing `;` on `area` directly in staged `.lib`
    b_lib = _clone("b_lib_semi")
    lp = b_lib / "final/lib/nom_tt_025C_5v00/megabytebeat_macro__nom_tt_025C_5v00.lib"
    lp.write_text(
        lp.read_text(encoding="utf-8").replace("area : 783336.938;", "area : 783336.938 "),
        encoding="utf-8",
    )
    with pytest.raises(RuntimeError, match="missing trailing ';'"):
        stage_bundle.validate_bundle(b_lib)

    # M-02: Scrambled subckt port order in final/spice
    b_sp = _clone("b_spice_order")
    sp = b_sp / "final/spice/megabytebeat_macro.spice"
    sp.write_text(
        sp.read_text(encoding="utf-8").replace(
            ".subckt sc_adc_ramp_1ch_4b VDD VSS step[3] step[2] step[1] step[0] adc_in cmp",
            ".subckt sc_adc_ramp_1ch_4b step[0] step[1] step[2] step[3] cmp adc_in VDD VSS",
        ),
        encoding="utf-8",
    )
    with pytest.raises(RuntimeError, match="SPICE port parity failed"):
        stage_bundle.validate_bundle(b_sp)

    # M-09: Missing, 0-byte, or corrupt SPEF/SDF views in staged bundle
    b_no_spef = _clone("b_no_spef")
    shutil.rmtree(b_no_spef / "final/spef")
    with pytest.raises(RuntimeError, match=r"final/spef/nom/megabytebeat_macro\.nom\.spef"):
        stage_bundle.validate_bundle(b_no_spef)

    b_no_sdf = _clone("b_no_sdf")
    shutil.rmtree(b_no_sdf / "final/sdf")
    with pytest.raises(
        RuntimeError, match=r"final/sdf/max_ss_125C_4v50/megabytebeat_macro__max_ss_125C_4v50\.sdf"
    ):
        stage_bundle.validate_bundle(b_no_sdf)

    b_empty_spef = _clone("b_empty_spef")
    (b_empty_spef / "final/spef/max/megabytebeat_macro.max.spef").write_bytes(b"")
    with pytest.raises(RuntimeError, match="empty"):
        stage_bundle.validate_bundle(b_empty_spef)

    b_empty_sdf = _clone("b_empty_sdf")
    (
        b_empty_sdf / "final/sdf/nom_tt_025C_5v00/megabytebeat_macro__nom_tt_025C_5v00.sdf"
    ).write_bytes(b"")
    with pytest.raises(RuntimeError, match="SPEF/SDF validation failed"):
        stage_bundle.validate_bundle(b_empty_sdf)

    b_bad_spef = _clone("b_bad_spef")
    (b_bad_spef / "final/spef/min/megabytebeat_macro.min.spef").write_text(
        "not a spef file\n", encoding="utf-8"
    )
    with pytest.raises(RuntimeError, match="SPEF/SDF validation failed"):
        stage_bundle.validate_bundle(b_bad_spef)

    b_bad_sdf = _clone("b_bad_sdf")
    (b_bad_sdf / "final/sdf/min_ff_n40C_5v50/megabytebeat_macro__min_ff_n40C_5v50.sdf").write_text(
        "not an sdf file\n", encoding="utf-8"
    )
    with pytest.raises(RuntimeError, match="SPEF/SDF validation failed"):
        stage_bundle.validate_bundle(b_bad_sdf)


def test_fillcap_decap_accounting_and_pdn_impedances(tmp_path: Path) -> None:
    """Verify `fillcap_{4..64}` comment-stripped decap accounting, updated defaults & Magic DRC gate."""
    pnl = tmp_path / "sample.pnl.v"
    pnl.write_text(
        "\n".join(
            [
                "// gf180mcu_fd_sc_mcu7t5v0__fillcap_64 commented_out ();",
                "/* gf180mcu_fd_sc_mcu7t5v0__fillcap_64 block_comment (); */",
                "// /* not a block comment start",
                "gf180mcu_fd_sc_mcu7t5v0__fillcap_4 f4 ();",
                "// trailing */",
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
    # M-07 (F-04): realistic post-PnR default_decap_pf & ERROR_ON_MAGIC_DRC enabled
    assert ish["default_decap_pf"] == 195.0
    assert tt["default_decap_pf"] == 23.0
    ish_cfg = yaml.safe_load((ISHIKAI_DIR / "config.yaml").read_text(encoding="utf-8"))
    assert ish_cfg["ERROR_ON_MAGIC_DRC"] is True


def test_ishikai_render_wav_and_asset_sort_order(tmp_path: Path) -> None:
    """Verify `track_NN_*.wav` naming sorts cleanly after macro assets and renders 24 WAVs."""
    from ishikai import wav as ishikai_wav

    out_dir = tmp_path / "wav"
    rendered = ishikai_wav.render_wav_previews(out_dir, duration_s=0.01)
    assert len(rendered) == 24
    manifest = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["sample_rate"] == 8000
    assert len(manifest["tracks"]) == 24

    tag = "ishikai-run3-rc1"
    assets = [
        f"megabytebeat_macro-{tag}.tar.gz",
        f"megabytebeat_macro-{tag}_dieshot.png",
        *(ishikai_wav.track_filename(i) for i in range(24)),
    ]
    assert assets == sorted(assets, key=str.casefold)
    for item in rendered:
        wav_path = out_dir / str(item["filename"])
        raw = wav_path.read_bytes()
        assert raw[:4] == b"RIFF" and raw[8:12] == b"WAVE"
        assert len(raw) == 44 + int(item["samples"])


def test_ishikai_render_dieshot_silicon_palette(tmp_path: Path) -> None:
    """Verify `ishikai.dieshot` / `analog.render_gds(..., style='silicon')` renders without PDK `.lyp`."""
    import klayout.db as kdb
    from ishikai import dieshot as ishikai_dieshot
    from stuff import gf180

    gds_path = tmp_path / "mini_macro.gds"
    ly = kdb.Layout()
    ly.dbu = 0.001
    top = ly.create_cell("mini_macro")
    for layer, dt, *_ in gf180.SILICON_LAYER_STACK:
        lidx = ly.layer(layer, dt)
        top.shapes(lidx).insert(kdb.DBox(0, 0, 20.0, 20.0))
    ly.write(str(gds_path))

    png_path = tmp_path / "mini_macro_dieshot.png"
    rc = ishikai_dieshot.main(
        ["--gds", str(gds_path), "--out", str(png_path), "--width", "256", "--height", "256"]
    )
    assert rc == 0
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert png_path.stat().st_size > 100


def test_ishikai_and_release_workflow_render_wiring() -> None:
    """Verify `ishikai.yaml` defines `dieshot` & `wav` jobs consumed by `release.yaml`."""
    ishikai_wf = yaml.safe_load((REPO_ROOT / ".github/workflows/ishikai.yaml").read_text())
    release_wf = yaml.safe_load((REPO_ROOT / ".github/workflows/release.yaml").read_text())
    assert "dieshot" in ishikai_wf["jobs"]
    assert "wav" in ishikai_wf["jobs"]
    assert ishikai_wf["jobs"]["dieshot"]["needs"] == "macro"
    assert "publish" in release_wf["jobs"]
    release_text = (REPO_ROOT / ".github/workflows/release.yaml").read_text(encoding="utf-8")
    for artifact in (
        "ishikai-megabytebeat-macro",
        "ishikai-signoff-reports",
        "ishikai-dieshot",
        "ishikai-wav-previews",
    ):
        assert artifact in release_text
    assert "release/SHA256SUMS.txt" not in release_text
    from ishikai.wav import parse_readme_liner_notes

    banner, liner_meta = parse_readme_liner_notes(REPO_ROOT / "README.md")
    assert "GF180MCU 5.0V AMS EDITION" in banner
    assert "pressed by ISHI会" in banner
    assert len(liner_meta) == 24
    assert liner_meta[0] == ("the 42 melody", "people on irc (2011)")
    assert liner_meta[13] == ("Neurofunk", "SthephanShi (2022)")
    assert liner_meta[23] == ("DMM Staircase (`t[8+:u8]`)", "bring-up")
