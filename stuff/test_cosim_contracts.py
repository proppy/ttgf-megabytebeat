# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Pure-Python contract tests for Tiny Tapeout `ngspice d_cosim` SPEF & RTL fail-closed behavior."""

from __future__ import annotations

from pathlib import Path

import pytest

import dac
from ttgf import test_ttgf_ngspice as tt_cosim


def _write_synthetic_tt_spef(
    path: Path,
    *,
    adc_in_r: tuple[float, ...] = (8.5, 8.5, 8.5, 8.5),
    dac_out_r: tuple[float, ...] = (12.0, 12.0),
) -> Path:
    """Write a synthetic IEEE 1481 SPEF containing TT's 4x 4b ADC (`ua[0..3]`) + 2x 8b DAC (`ua[4..5]`)."""
    lines = [
        '*SPEF "IEEE 1481-1998"',
        '*DESIGN "tt_um_proppy_megabytebeat"',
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
        _add_net(f"ua[{ch}]", adc_in_r[ch], 0.12)

    for ch in range(2):
        _add_net(f"ua[{4 + ch}]", dac_out_r[ch], 0.18)
        pfx = f"u_megabytebeat.dac8_{ch}_inst"
        _add_net(f"{pfx}.term_drv", 5.5, 0.07)
        for b in range(8):
            _add_net(f"{pfx}.in_drv[{b}]", 6.5 + 0.2 * b, 0.06)

    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def test_tt_cosim_spef_fail_closed_and_default_out_nets(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify `ttgf/test_ttgf_ngspice` defaults DAC nets to `ua[4..5]` and handles `SPEF_FILE` fail-closed."""
    stub_dir = tmp_path / "stubs"
    stub_dir.mkdir()
    dummy_sv = stub_dir / "megabytebeat.sv"
    dummy_sv.write_text("// stub\n", encoding="utf-8")
    dummy_sc = stub_dir / "sc.spice"
    dummy_sc.write_text("* stub\n", encoding="utf-8")

    monkeypatch.setattr(tt_cosim, "_resolve_tt_core_rtl", lambda _gen: dummy_sv)
    monkeypatch.setattr(
        tt_cosim, "_build_verilator_cosim_so", lambda work_dir, **_kw: (work_dir / "tb.so", [], [])
    )
    monkeypatch.setattr(tt_cosim, "_write_folded_sc_spice", lambda _w: dummy_sc)
    monkeypatch.setattr(tt_cosim.analog, "ngspice_env", lambda **_kw: "* stub env\n")
    monkeypatch.setattr(tt_cosim, "REPO_ROOT", tmp_path)
    monkeypatch.setattr(dac.macro, "REPO_ROOT", tmp_path)
    monkeypatch.setenv("COSIM_NO_PEX", "1")
    monkeypatch.setenv("COSIM_GEN_DIR", str(tmp_path / "gen"))
    monkeypatch.delenv("COSIM_TT_OUT_NETS", raising=False)

    # Case-insensitive disable sentinels must bypass SPEF cleanly.
    for sentinel in ("FALSE", "Off", "None", "0"):
        monkeypatch.setenv("SPEF_FILE", sentinel)
        _, _, spef_name = tt_cosim._prepare_tt_cosim_dir(tmp_path / f"w_{sentinel}")
        assert spef_name is None

    # Nonexistent explicit SPEF_FILE must fail closed.
    monkeypatch.setenv("SPEF_FILE", str(tmp_path / "missing_tt.spef"))
    with pytest.raises(FileNotFoundError, match="missing_tt.spef"):
        tt_cosim._prepare_tt_cosim_dir(tmp_path / "w_missing")

    # Good TT SPEF passes and records its filename.
    good_spef = _write_synthetic_tt_spef(tmp_path / "good_tt.spef")
    monkeypatch.setenv("SPEF_FILE", str(good_spef))
    _, _, spef_name = tt_cosim._prepare_tt_cosim_dir(tmp_path / "w_good")
    assert spef_name == "good_tt.spef"

    # Bad ua[2] ADC routing R must fail closed.
    bad_adc_spef = _write_synthetic_tt_spef(
        tmp_path / "bad_adc_tt.spef", adc_in_r=(8.5, 8.5, 600.0, 8.5)
    )
    monkeypatch.setenv("SPEF_FILE", str(bad_adc_spef))
    with pytest.raises(AssertionError, match=r"ua\[2\]"):
        tt_cosim._prepare_tt_cosim_dir(tmp_path / "w_bad_adc")

    # Bad ua[5] routing R must fail closed with COSIM_TT_OUT_NETS unset.
    bad_spef = _write_synthetic_tt_spef(tmp_path / "bad_tt.spef", dac_out_r=(12.0, 500.0))
    monkeypatch.setenv("SPEF_FILE", str(bad_spef))
    with pytest.raises(AssertionError, match=r"ua\[5\]"):
        tt_cosim._prepare_tt_cosim_dir(tmp_path / "w_bad")


def test_prepare_cosim_macro_cir_and_ngspice_timeout_guardrail(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify `prepare_cosim_macro_cir` reduces PEX by default, honors `COSIM_RAW_PEX=1`, and `run_ngspice_deck` honors timeout."""
    import subprocess
    from stuff import cosim

    pex_in = tmp_path / "mini.pex.spice"
    pex_in.write_text(
        "\n".join(
            [
                ".subckt mini VDD VSS step[0] out",
                "X0 drv.t1 step[0].t1 VSS.t1 VSS.t2 nfet_06v0 w=0.48u l=0.6u",
                "X1 drv.t2 step[0].t2 VSS.t3 VSS.t4 nfet_06v0 w=0.48u l=0.6u",
                "X2 drv.t0 out VSS.t0 ppolyf_u_1k_6p0 r_width=1u r_length=5.82u",
                "R0 drv.t1 drv.t0 20.0",
                "R1 drv.t2 drv.t0 20.0",
                "R2 step[0] step[0].t1 1.0",
                "R3 VSS VSS.t1 1.0",
                "C0 drv.t1 VSS.t1 1.0f",
                ".ends",
                "",
            ]
        ),
        encoding="utf-8",
    )

    monkeypatch.delenv("COSIM_RAW_PEX", raising=False)
    red_out = cosim.prepare_cosim_macro_cir(pex_in, tmp_path / "mini_red.cir")
    red_txt = red_out.read_text(encoding="utf-8")
    assert "ppolyf_u_1k_6p0_lin" in red_txt
    assert "R_EQ_drv drv drv.t0 10" in red_txt
    assert "m=2" in red_txt

    monkeypatch.setenv("COSIM_RAW_PEX", "1")
    raw_out = cosim.prepare_cosim_macro_cir(pex_in, tmp_path / "mini_raw.cir")
    raw_txt = raw_out.read_text(encoding="utf-8")
    assert "ppolyf_u_1k_6p0_lin" in raw_txt
    assert "R_EQ_drv" not in raw_txt
    assert "R0 drv.t1 drv.t0 20.0" in raw_txt

    def _raise_timeout(*_args, **kwargs):
        assert kwargs.get("timeout") == 12.5
        raise subprocess.TimeoutExpired(cmd=["ngspice"], timeout=12.5)

    monkeypatch.setenv("COSIM_NGSPICE_TIMEOUT_S", "12.5")
    monkeypatch.setattr(cosim.subprocess, "run", _raise_timeout)
    with pytest.raises(TimeoutError, match="timed out after 12.5s"):
        cosim.run_ngspice_deck(tmp_path, tmp_path / "deck.spice", "out.dat")
