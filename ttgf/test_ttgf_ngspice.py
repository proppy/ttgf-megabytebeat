# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Closed-loop Tiny Tapeout (3.3 V) + analog mux `ngspice d_cosim` + Verilator pytest suite.

Compiles the real Tiny Tapeout top (`ttgf/tt_um_proppy_megabytebeat.v`) + `stuff/input_sync.v` +
real XLS `gen/ttgf/megabytebeat.sv` (`MegaBytebeatTT`) via `ngspice vlnggen`, and runs closed-loop
3.3 V ngspice transient simulations with Tiny Tapeout `ua[5:0]` analog mux switch resistance
(`400 Ohm` ADC / `500 Ohm` DAC) + `10 pF` parasitic capacitance, Magic PEX 4-bit ADC & 8-bit DAC
ladders, optional post-PnR SPEF RC (`gen/final/spef`), 0.15 Ohm supply resistance, and 100 kOhm ||
100 pF output loads.
"""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import re
import sys

import pytest

pytestmark = pytest.mark.ngspice

TTGF_DIR = Path(__file__).resolve().parent
REPO_ROOT = TTGF_DIR.parent
ADC_DIR = REPO_ROOT / "adc"
DAC_DIR = REPO_ROOT / "dac"
STUFF_DIR = REPO_ROOT / "stuff"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import adc  # noqa: E402
from bytebeat import formulas  # noqa: E402
import dac  # noqa: E402
from stuff import analog, chip, cosim, gf180  # noqa: E402

VDD_TT = 3.3
N_DACS = 2
TT_MUX_R_ADC_OHM = 400.0
TT_MUX_R_DAC_OHM = float(dac.macro.TT_MUX_R_OHM)  # 500.0 Ohm
TT_MUX_C_PF = float(dac.macro.TT_PAD_C_PF)  # 10.0 pF

# Expected TT DAC divider gain: R_load / (R_dac_out + R_mux + R_load) = 100k / (20.70k + 500 + 100k)
TT_DAC_FS_V = VDD_TT * (255.0 / 256.0)
TT_DAC_GAIN = 100_000.0 / (20_700.0 + TT_MUX_R_DAC_OHM + 100_000.0)
TT_DAC_LSB_V = (TT_DAC_FS_V * TT_DAC_GAIN) / 255.0

_LINEAR_PPOLYF_MODEL = cosim.LINEAR_PPOLYF_MODEL
_SPEF_DISABLED = cosim.SPEF_DISABLED
_write_folded_sc_spice = cosim.write_folded_sc_spice
_write_linear_ppolyf_spice = cosim.write_linear_ppolyf_spice
_resolve_or_build_ladder_spice = cosim.resolve_or_build_ladder_spice
_run_ngspice_deck = cosim.run_ngspice_deck

_A_IN_MAP: dict[str, str] = {
    "clk": "clk_core",
    "rst_n": "rst_n_core",
    "ena": "ena_core",
    "step_in": "step_in_core",
    "step_mode": "step_mode_core",
    "t_reset": "t_reset_core",
    "dac0_sel_0": "dac0_sel_0_core",
    "dac0_sel_1": "dac0_sel_1_core",
    "dac0_sel_2": "dac0_sel_2_core",
    "dac1_sel_0": "dac1_sel_0_core",
    "dac1_sel_1": "dac1_sel_1_core",
    "dac1_sel_2": "dac1_sel_2_core",
    "cmp_0": "cmp_a_0",
    "cmp_1": "cmp_a_1",
    "cmp_2": "cmp_a_2",
    "cmp_3": "cmp_a_3",
}


@dataclass
class TTCosimRun:
    rows: list[list[float]]
    adc_ladder: str
    dac_ladder: str
    spef_file: str | None

    def sig(self, row: list[float], idx: int) -> float:
        return row[2 * idx + 1]

    def row_at(self, t_us: float) -> list[float]:
        return min(self.rows, key=lambda r: abs(r[0] * 1e6 - t_us))

    def decode_abcd(self, row: list[float], base_idx: int = 5) -> list[int]:
        out: list[int] = []
        for ch in range(4):
            base = base_idx + ch * 4
            val = 0
            for bit in range(4):
                val = (val << 1) | (1 if self.sig(row, base + bit) > 1.65 else 0)
            out.append(val)
        return out

    def decode_u8(self, row: list[float], base_idx: int) -> int:
        val = 0
        for bit in range(8):
            val = (val << 1) | (1 if self.sig(row, base_idx + bit) > 1.65 else 0)
        return val

    def sample_tick_times_us(
        self, tick_idx: int = 3, min_t_us: float = 60.0, max_t_us: float | None = None
    ) -> list[float]:
        edges: list[float] = []
        for i in range(1, len(self.rows)):
            t_us = self.rows[i][0] * 1e6
            if t_us <= min_t_us:
                continue
            if max_t_us is not None and t_us > max_t_us:
                break
            if self.sig(self.rows[i - 1], tick_idx) < 1.65 <= self.sig(self.rows[i], tick_idx):
                edges.append(t_us)
        return edges


def _resolve_tt_core_rtl(gen_dir: Path) -> Path:
    for env_name in ("COSIM_TT_CORE_RTL", "TT_CORE_RTL"):
        explicit = os.environ.get(env_name, "").strip()
        if explicit:
            path = Path(explicit).expanduser()
            if not path.is_file() and not path.is_absolute():
                repo_cand = REPO_ROOT / path
                if repo_cand.is_file():
                    return repo_cand.resolve()
            if not path.is_file():
                raise FileNotFoundError(f"Missing {env_name}: {path}")
            return path.resolve()
    for cand in (
        gen_dir / "ttgf/megabytebeat.sv",
        gen_dir / "ttgf/megabytebeat.v",
        gen_dir / "xls/megabytebeat.sv",
    ):
        if cand.is_file():
            return cand
    raise FileNotFoundError(
        "Missing XLS-generated TT megabytebeat RTL; set TT_CORE_RTL or generate gen/ttgf/megabytebeat.sv"
    )


def _resolve_tt_spef(gen_dir: Path) -> Path | None:
    return cosim.resolve_cosim_spef((gen_dir / "final/spef",))


def _build_verilator_cosim_so(
    work_dir: Path,
    core_sv: Path,
) -> tuple[Path, list[tuple[str, int, int]], list[tuple[str, int, int]]]:
    """Assemble `ttgf/test_cosim_tb.v` + `tt_um_proppy_megabytebeat.v` + XLS RTL into a `.so`."""
    adc_insts = chip.find_adc_macro_instances(core_sv, "u_dut.u_megabytebeat")
    if not adc_insts:
        raise RuntimeError(f"No sc_adc_ramp_1ch_4b instances found in {core_sv}")
    adc0_inst = adc_insts[0].removesuffix(".u_r2r")

    dac_insts = chip.find_dac_macro_instances(core_sv, "u_dut.u_megabytebeat")
    if len(dac_insts) < N_DACS:
        raise RuntimeError(f"Expected >= {N_DACS} sc_r2r_dac_8bit instances, found {dac_insts}")

    defines = [
        "`define SIM 1",
        f"`define COSIM_ADC0_INST {adc0_inst}",
        f"`define COSIM_DAC0_INST {dac_insts[0].removesuffix('.u_r2r')}",
        f"`define COSIM_DAC1_INST {dac_insts[1].removesuffix('.u_r2r')}",
    ]
    combined_v = "\n\n".join(
        [
            "\n".join(defines),
            (TTGF_DIR / "test_cosim_tb.v").read_text(encoding="utf-8"),
            (TTGF_DIR / "tt_um_proppy_megabytebeat.v").read_text(encoding="utf-8"),
            (STUFF_DIR / "input_sync.v").read_text(encoding="utf-8"),
            core_sv.read_text(encoding="utf-8"),
            (ADC_DIR / "sc_adc_ramp_1ch_4b.v").read_text(encoding="utf-8"),
            (ADC_DIR / "r2r_ladder_4bit_sum.v").read_text(encoding="utf-8"),
            (DAC_DIR / "sc_r2r_dac_8bit.v").read_text(encoding="utf-8"),
            (DAC_DIR / "r2r_ladder_8bit.v").read_text(encoding="utf-8"),
        ]
    )
    return cosim.compile_verilator_cosim_so(work_dir, "test_ttgf_cosim_tb", combined_v)


def _prepare_tt_cosim_dir(work_dir: Path) -> tuple[str, str, str | None]:
    """Build TT 3.3 V `.so`, `env.spice`, and `d_cosim_inst.spice` in `work_dir`."""
    gen_dir = Path(os.environ.get("COSIM_GEN_DIR", str(REPO_ROOT / "gen")))
    cv_r_src = float(os.environ.get("COSIM_CV_R_SRC", "100.0"))
    prefer_pex = os.environ.get("COSIM_NO_PEX", "").strip().lower() not in ("1", "true", "yes")
    raw_nets = os.environ.get("COSIM_TT_OUT_NETS", "").strip()
    out_nets = (
        [n.strip() for n in raw_nets.split(",") if n.strip()] if raw_nets else ["ua[4]", "ua[5]"]
    )

    work_dir.mkdir(parents=True, exist_ok=True)
    resolved_rtl = _resolve_tt_core_rtl(gen_dir)
    so_path, in_ports, out_ports = _build_verilator_cosim_so(work_dir, core_sv=resolved_rtl)

    adc_spice = _resolve_or_build_ladder_spice(
        gen_dir / "adc",
        adc.CELL_NAME,
        work_dir=work_dir,
        prefer_pex=prefer_pex,
        bits=adc.BITS,
        l_1r=adc.L_1R,
        l_2r=adc.L_2R,
        w=adc.W_RES,
        sum_res=True,
    )
    dac_spice = _resolve_or_build_ladder_spice(
        gen_dir / "dac",
        dac.CELL_NAME,
        work_dir=work_dir,
        prefer_pex=prefer_pex,
        bits=dac.BITS,
        l_1r=dac.L_1R,
        l_2r=dac.L_2R,
        w=dac.W_RES,
        sum_res=False,
    )

    sc_folded = _write_folded_sc_spice(work_dir)
    _write_linear_ppolyf_spice(work_dir)
    res_pat = re.compile(rf"\b{re.escape(gf180.RES_MODEL)}\b")

    adc_cir = work_dir / f"{adc.CELL_NAME}_ngspice.cir"
    adc_cir.write_text(res_pat.sub(_LINEAR_PPOLYF_MODEL, analog.spice_to_ngspice(adc_spice)))
    dac_cir = work_dir / f"{dac.CELL_NAME}_ngspice.cir"
    dac_cir.write_text(res_pat.sub(_LINEAR_PPOLYF_MODEL, analog.spice_to_ngspice(dac_spice)))

    found_spef = _resolve_tt_spef(gen_dir)
    adc_route_rc = None
    dac_route_rc = None
    if found_spef is not None:
        adc_spef_res = adc.check_adc_parasitics(found_spef)
        assert adc_spef_res.ok, "; ".join(adc_spef_res.violations)
        adc_route_rc = adc_spef_res.channels

        dac_spef_res = dac.check_dac_parasitics(
            found_spef, channels=len(out_nets), out_nets=out_nets
        )
        assert dac_spef_res.ok, "; ".join(dac_spef_res.violations)
        dac_route_rc = dac_spef_res.channels
    elif (
        env_spef := os.environ.get("SPEF_FILE", "").strip()
    ) and env_spef.lower() not in _SPEF_DISABLED:
        raise FileNotFoundError(f"SPEF_FILE requested but not found: {os.environ['SPEF_FILE']}")

    adc_wrappers = work_dir / "adc_ch_wrappers.spice"
    adc_wrappers.write_text(adc.export_cosim_spice(channels=4, route_rc=adc_route_rc))
    dac_wrappers = work_dir / "dac_ch_wrappers.spice"
    dac_wrappers.write_text(dac.export_cosim_spice(channels=N_DACS, route_rc=dac_route_rc))

    env_text = analog.ngspice_env(
        corner="typical",
        rcorner="res_typical",
        includes=[adc_cir, dac_cir, adc_wrappers, dac_wrappers],
        vdd=VDD_TT,
        sc_spice_override=sc_folded,
    )
    (work_dir / "env.spice").write_text(
        env_text
        + ".include ppolyf_lin.spice\n"
        + f".param cv_r_src = {cv_r_src}\n"
        + f".param tt_mux_r_adc = {TT_MUX_R_ADC_OHM}\n"
        + f".param tt_mux_r_dac = {TT_MUX_R_DAC_OHM}\n"
        + f".param tt_mux_c_pf = {TT_MUX_C_PF}p\n",
        encoding="utf-8",
    )
    # Compact 4-ADC + 2-DAC TT circuit (~100 FETs): num_threads=1 avoids OpenMP barrier overhead.
    (work_dir / ".spiceinit").write_text("set num_threads=1\n", encoding="utf-8")
    cosim.write_d_cosim_inst(
        work_dir / "d_cosim_inst.spice",
        so_path,
        in_ports,
        out_ports,
        _A_IN_MAP,
        vdd=VDD_TT,
        in_low=1.1,
        in_high=2.2,
    )
    return (
        adc_spice.name,
        dac_spice.name,
        found_spef.name if found_spef is not None else None,
    )


@pytest.fixture(scope="module")
def _tt_cosim_env(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, str, str, str | None]:
    """Compile Tiny Tapeout `d_cosim` shared library & SPICE env ONCE for all TT co-sim fixtures."""
    work_dir = tmp_path_factory.mktemp("ttgf_cosim")
    adc_name, dac_name, spef_name = _prepare_tt_cosim_dir(work_dir)
    return work_dir, adc_name, dac_name, spef_name


@pytest.fixture(scope="module")
def tt_cosim_run(_tt_cosim_env) -> TTCosimRun:
    """Memoized 2.35 ms 3.3 V TT closed-loop ADC -> synth -> 2x DAC + `ena=0` standby co-sim."""
    work_dir, adc_name, dac_name, spef_name = _tt_cosim_env
    rows = _run_ngspice_deck(work_dir, TTGF_DIR / "test_cosim.spice", "test_ttgf_cosim.dat")
    return TTCosimRun(rows=rows, adc_ladder=adc_name, dac_ladder=dac_name, spef_file=spef_name)


@pytest.fixture(scope="module")
def tt_cosim_transport_run(_tt_cosim_env) -> TTCosimRun:
    """Memoized 0.85 ms 3.3 V TT grain-step (`step_mode`/`step_in`) & `t_reset` transport co-sim."""
    work_dir, adc_name, dac_name, spef_name = _tt_cosim_env
    rows = _run_ngspice_deck(
        work_dir, TTGF_DIR / "test_cosim_transport.spice", "test_ttgf_transport.dat"
    )
    return TTCosimRun(rows=rows, adc_ladder=adc_name, dac_ladder=dac_name, spef_file=spef_name)


# =============================================================================
# Tiny Tapeout 3.3 V Closed-Loop Mixed-Signal Co-Sim Tests
# Columns in test_cosim.spice:
#   0: vdd_core, 1: vss_core, 2: i(VSUP), 3: dbg_sample_tick, 4: uio_oe_any,
#   5..20: dbg_{a,b,c,d}[3..0], 21..22: pad_dac_{0,1}, 23..30: uo_out[7..0]
# =============================================================================


def test_tt_reset_standby_power_gating(tt_cosim_run: TTCosimRun):
    """Verify `rst_n=0` clamps both TT DACs, `uo_out`, and `uio_oe` with < 5 uA standby current."""
    r_rst = tt_cosim_run.row_at(45.0)
    reset_v = max(abs(tt_cosim_run.sig(r_rst, 21 + k)) for k in range(N_DACS))
    reset_idd_ua = abs(tt_cosim_run.sig(r_rst, 2)) * 1e6
    assert reset_v < 0.005, f"TT reset standby DAC voltage {reset_v:.4f} V >= 5 mV"
    assert reset_idd_ua < 5.0, f"TT reset standby current {reset_idd_ua:.2f} uA >= 5 uA"
    assert tt_cosim_run.decode_u8(r_rst, 23) == 0, "TT uo_out non-zero during reset"
    assert tt_cosim_run.sig(r_rst, 4) < 1.65, "TT uio_oe active during reset"


def test_tt_ena_zero_combinational_standby_clamp(tt_cosim_run: TTCosimRun):
    """Verify `ena=0` (with `rst_n=3.3 V`) combinationally clamps both DACs, `uo_out`, and `I_DD`."""
    # At t=2200 us, CVs are still live ([1.05, 2.05, 0.85, 3.20] V) while ena=0: DACs & digital clamp immediately.
    r_live = tt_cosim_run.row_at(2200.0)
    live_v = max(abs(tt_cosim_run.sig(r_live, 21 + k)) for k in range(N_DACS))
    assert live_v < 0.005, f"TT ena=0 live-CV DAC voltage {live_v:.4f} V >= 5 mV"
    assert tt_cosim_run.decode_u8(r_live, 23) == 0, "TT uo_out non-zero while ena=0"
    assert tt_cosim_run.sig(r_live, 4) < 1.65, "TT uio_oe active while ena=0"

    # At t=2320 us (CVs returned to 0 V so comparator has zero mid-rail crowbar): quiescent I_DD < 5 uA.
    r_off = tt_cosim_run.row_at(2320.0)
    off_v = max(abs(tt_cosim_run.sig(r_off, 21 + k)) for k in range(N_DACS))
    off_idd_ua = abs(tt_cosim_run.sig(r_off, 2)) * 1e6
    assert off_v < 0.005, f"TT ena=0 quiescent DAC voltage {off_v:.4f} V >= 5 mV"
    assert off_idd_ua < 5.0, f"TT ena=0 quiescent standby current {off_idd_ua:.2f} uA >= 5 uA"


def test_tt_closed_loop_adc_sweep_through_analog_mux(tt_cosim_run: TTCosimRun):
    """Verify Sweep 1 & Sweep 2 settle identically to [5, 1, 2, 3] through TT 400 Ohm / 10 pF mux."""
    sw1 = tt_cosim_run.decode_abcd(tt_cosim_run.row_at(590.0))
    sw2 = tt_cosim_run.decode_abcd(tt_cosim_run.row_at(1095.0))
    assert sw1 == sw2 == [5, 1, 2, 3], f"TT Sweep1={sw1}, Sweep2={sw2} (expected [5, 1, 2, 3])"


def test_tt_dynamic_cv_step_and_zero_crosstalk(tt_cosim_run: TTCosimRun):
    """Verify Ch0 stays pinned at 5 (zero crosstalk) while Ch1..3 track mid-run step to [9..10, 4, 15]."""
    sw1 = tt_cosim_run.decode_abcd(tt_cosim_run.row_at(590.0))
    sw3 = tt_cosim_run.decode_abcd(tt_cosim_run.row_at(2095.0))
    assert sw3[0] == sw1[0] == 5, f"TT Ch0 crosstalk: expected 5, got {sw3[0]}"
    assert sw3[1] in (9, 10) and sw3[2] == 4 and sw3[3] == 15, f"TT dynamic step tracking: {sw3}"


def test_tt_end_to_end_bytebeat_2dac_and_uo_parity(tt_cosim_run: TTCosimRun):
    """Verify both 3.3 V TT DACs match golden (< 1.0 LSB through 500 Ohm mux) and `uo_out == DAC0`."""
    tick_times_us = tt_cosim_run.sample_tick_times_us(tick_idx=3, min_t_us=60.0, max_t_us=2100.0)
    assert len(tick_times_us) >= 12, (
        f"Expected >= 12 TT sample_tick pulses, got {len(tick_times_us)}"
    )

    max_err_lsb = 0.0
    worst_info = ""
    for sample_t, t_tick in enumerate(tick_times_us[:-2]):
        t_measure = t_tick + 85.0
        if t_measure > 2100.0:
            break
        r_m = tt_cosim_run.row_at(t_measure)
        a, b, c, d = tt_cosim_run.decode_abcd(tt_cosim_run.row_at(t_tick + 5.0))
        exp_tracks = formulas.eval_tracks(sample_t, a, b, c, d)
        exp_dacs = (exp_tracks[0], exp_tracks[2])

        got_uo = tt_cosim_run.decode_u8(r_m, 23)
        assert got_uo == exp_dacs[0], (
            f"TT uo_out != DAC0 at sample_t={sample_t}: got 0x{got_uo:02x}, expected 0x{exp_dacs[0]:02x}"
        )
        assert tt_cosim_run.sig(r_m, 4) < 1.65, f"TT uio_oe asserted at sample_t={sample_t}"

        for k in range(N_DACS):
            v_meas = tt_cosim_run.sig(r_m, 21 + k)
            v_exp = (exp_dacs[k] / 255.0) * TT_DAC_FS_V * TT_DAC_GAIN
            err_lsb = abs(v_meas - v_exp) / TT_DAC_LSB_V
            if err_lsb > max_err_lsb:
                max_err_lsb = err_lsb
                worst_info = (
                    f"sample_t={sample_t} t_tick={t_tick:.1f}us k={k} "
                    f"abcd=({a},{b},{c},{d}) exp={exp_dacs[k]} "
                    f"v_meas={v_meas:.4f}V v_exp={v_exp:.4f}V"
                )
    assert max_err_lsb < 1.0, f"TT analog DAC error {max_err_lsb:.3f} LSB >= 1.0 LSB ({worst_info})"


def test_tt_analog_mux_settling_and_supply_droop(tt_cosim_run: TTCosimRun):
    """Verify full-scale TT DAC settling through 500 Ohm mux + 110 pF load (< 25 us), zero overshoot, < 50 mV droop."""
    all_dac_v = [tt_cosim_run.sig(r, 21 + k) for r in tt_cosim_run.rows for k in range(N_DACS)]
    assert -0.05 <= min(all_dac_v) and max(all_dac_v) <= (VDD_TT + 0.05) * TT_DAC_GAIN + 0.05, (
        f"TT DAC overshoot: [{min(all_dac_v):.3f} V, {max(all_dac_v):.3f} V]"
    )
    droops_mv = [
        abs(VDD_TT - (tt_cosim_run.sig(r, 0) - tt_cosim_run.sig(r, 1))) * 1e3
        for r in tt_cosim_run.rows
        if r[0] * 1e6 > 10.0
    ]
    assert max(droops_mv) < 50.0, f"TT shared VDD/VSS droop {max(droops_mv):.2f} mV >= 50 mV"

    # Measure full-scale 0->255 transition on DAC1 (untitled) through 500 Ohm TT analog mux + 110 pF.
    tick_times_us = tt_cosim_run.sample_tick_times_us(tick_idx=3, min_t_us=60.0, max_t_us=2100.0)
    best_step_dv = 0.0
    settle_99_us = 0.0
    for k in range(N_DACS):
        for t_tick in tick_times_us[:-2]:
            v0 = tt_cosim_run.sig(tt_cosim_run.row_at(t_tick - 2.0), 21 + k)
            v1 = tt_cosim_run.sig(tt_cosim_run.row_at(t_tick + 55.0), 21 + k)
            if abs(v1 - v0) > best_step_dv:
                best_step_dv = abs(v1 - v0)
                sub = [
                    r for r in tt_cosim_run.rows if (t_tick - 2.0) <= r[0] * 1e6 <= (t_tick + 55.0)
                ]
                t_start = next(
                    (
                        r[0] * 1e6
                        for r in sub
                        if abs(tt_cosim_run.sig(r, 21 + k) - v0) > 0.02 * best_step_dv
                    ),
                    t_tick,
                )
                t_end = next(
                    (
                        r[0] * 1e6
                        for r in sub
                        if r[0] * 1e6 >= t_start
                        and abs(tt_cosim_run.sig(r, 21 + k) - v1) <= 0.01 * best_step_dv
                    ),
                    t_tick + 55.0,
                )
                settle_99_us = t_end - t_start
    assert best_step_dv > 2.0 and settle_99_us < 25.0, (
        f"TT analog mux settling {settle_99_us:.2f} us >= 25 us (dv={best_step_dv:.2f} V)"
    )


def test_tt_transport_grain_step_and_t_reset(tt_cosim_transport_run: TTCosimRun):
    """Verify `step_mode=1` + `step_in` advances grain +1 once and `t_reset` resets `t=0` on 3.3 V DACs."""
    # Columns in test_cosim_transport.spice: 0: sample_tick, 1: pad_dac_0, 2: pad_dac_1, 3..10: uo_out[7..0]
    # Before step_in (t=200 us, grain 0): fractaltrees code <= 3.
    r_pre = tt_cosim_transport_run.row_at(200.0)
    pre_code = tt_cosim_transport_run.decode_u8(r_pre, 3)
    assert pre_code <= 3, f"Expected grain-0 fractaltrees code <= 3 before step_in, got {pre_code}"

    # After step_in rising edge @ 220 us (held HIGH through 520 us -> single grain advance to grain 1):
    # At t=480 us (past 2-FF sync + 1 audio frame), fractaltrees must be in grain 1 (65..71, never grain 2 >= 128).
    r_grain1 = tt_cosim_transport_run.row_at(480.0)
    grain1_code = tt_cosim_transport_run.decode_u8(r_grain1, 3)
    assert 65 <= grain1_code <= 75, (
        f"Expected single grain-1 step (fractaltrees in 65..75), got {grain1_code}"
    )
    v_dac0 = tt_cosim_transport_run.sig(r_grain1, 1)
    v_exp0 = (grain1_code / 255.0) * TT_DAC_FS_V * TT_DAC_GAIN
    err_lsb = abs(v_dac0 - v_exp0) / TT_DAC_LSB_V
    assert err_lsb < 1.0, (
        f"TT grain-1 DAC0 error {err_lsb:.3f} LSB >= 1.0 LSB "
        f"(code={grain1_code}, v_meas={v_dac0:.4f}V, v_exp={v_exp0:.4f}V)"
    )

    # While t_reset is asserted (550..740 us): at t=725 us (> 50 us past sample_tick reset), uo_out==0 and both DACs < 5 mV.
    r_trst = tt_cosim_transport_run.row_at(725.0)
    assert tt_cosim_transport_run.decode_u8(r_trst, 3) == 0, "t_reset failed to zero uo_out (t=0)"
    for k in range(N_DACS):
        v_rst = abs(tt_cosim_transport_run.sig(r_trst, 1 + k))
        assert v_rst < 0.005, f"t_reset failed to zero DAC{k}: {v_rst:.4f} V >= 5 mV"
