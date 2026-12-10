# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Shared cocotb runner, build-dir cache, SDF/GL validator, WAV I/O, and DUT harness utilities.

Centralizes variant configuration (`tt` 3.3 V / 2 DACs / 32 kHz and `ishikai` 5.0 V / 8 DACs /
8 MHz `/250`), isolated session-cached simulation builds under `test/sim_build/`, strict
`SDF_FILE`/`SDF_TIMING` validation, 0-test XML result guards, and GL/SDF-safe DUT adapters.
"""

from __future__ import annotations

import array
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
import os
from pathlib import Path
import re
import sys
import wave

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer
from cocotb_tools.check_results import get_results
from cocotb_tools.runner import get_runner

TEST_DIR = Path(__file__).resolve().parent
REPO_ROOT = TEST_DIR.parent
SRC_DIR = REPO_ROOT / "src"
ISHIKAI_DIR = REPO_ROOT / "ishikai"

for _p in (TEST_DIR, SRC_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import dac as dac_mod  # noqa: E402
from analog_model import R2RAdcModel, R2RDacModel  # noqa: E402
from formulas import eval_tracks_24  # noqa: E402

SAMPLE_RATE = 8000
SAMPLE_TICKS = 4
CORE_PERIOD_PS = 31_250_000  # 32.000 kHz core tick = 1/4 of 8000 Hz audio sample
INIT_PARAMS = (0xA, 0x2, 0xA, 0x0)  # AdcState reset default 0x0a2a

_SPEF_DISABLE_VALUES = frozenset({"0", "none", "off", "false"})
_BUILD_CACHE: dict[tuple, Path] = {}


@dataclass(frozen=True)
class VariantConfig:
    """Configuration for a top-level chip/macro variant (`tt` or `ishikai`)."""

    name: str
    hdl_toplevel: str
    dut_module: str
    vdd: float
    n_tracks: int
    n_dacs: int
    tick_div: int
    clk_period_ps: int
    adc_in_nets: tuple[str, ...]
    dac_out_nets: tuple[str, ...]
    rtl_env: str
    rtl_default: Path
    gl_netlist_default: Path
    gl_netlist_nl_default: Path | None
    spef_default: Path
    wav_samples_rtl_verilator: int
    wav_samples_gl_verilator: int
    wav_samples_icarus: int
    dac_pvt_corners: tuple[tuple[str, str, float, float, float], ...]
    adc_pvt_corners: tuple[tuple[str, str, float, float, float, float], ...]

    def default_wav_samples(self, *, sim: str, gates: bool) -> int:
        if sim != "verilator":
            return self.wav_samples_icarus
        return self.wav_samples_gl_verilator if gates else self.wav_samples_rtl_verilator


VARIANTS: dict[str, VariantConfig] = {
    "tt": VariantConfig(
        name="tt",
        hdl_toplevel="tb",
        dut_module="tt_um_proppy_megabytebeat",
        vdd=3.3,
        n_tracks=5,
        n_dacs=2,
        tick_div=1,
        clk_period_ps=31_250_000,
        adc_in_nets=("ua[0]", "ua[1]", "ua[2]", "ua[3]"),
        dac_out_nets=("ua[4]", "ua[5]"),
        rtl_env="TT_CORE_RTL",
        rtl_default=SRC_DIR / "megabytebeat.sv",
        gl_netlist_default=TEST_DIR / "gate_level_netlist.v",
        gl_netlist_nl_default=None,
        spef_default=REPO_ROOT / "gen/final/spef",
        wav_samples_rtl_verilator=8 * SAMPLE_RATE,
        wav_samples_gl_verilator=256,
        wav_samples_icarus=128,
        dac_pvt_corners=(
            ("typical", "res_typical", 3.3, 27.0, 0.50),
            ("ss", "res_ff", 3.0, 125.0, 0.95),
            ("ff", "res_ff", 3.6, -40.0, 0.50),
        ),
        adc_pvt_corners=(
            ("typical", "res_typical", 3.3, 27.0, 0.25, 0.50),
            ("ss", "res_ff", 3.0, 125.0, 0.50, 0.50),
        ),
    ),
    "ishikai": VariantConfig(
        name="ishikai",
        hdl_toplevel="ishikai_macro_tb",
        dut_module="megabytebeat_macro",
        vdd=5.0,
        n_tracks=24,
        n_dacs=8,
        tick_div=250,
        clk_period_ps=125_000,
        adc_in_nets=("ua[0]", "ua[1]", "ua[2]", "ua[3]"),
        dac_out_nets=tuple(f"ua[{k}]" for k in range(4, 12)),
        rtl_env="ISHIKAI_CORE_RTL",
        rtl_default=SRC_DIR / "megabytebeat.v",
        gl_netlist_default=ISHIKAI_DIR / "final/pnl/megabytebeat_macro.pnl.v",
        gl_netlist_nl_default=ISHIKAI_DIR / "final/nl/megabytebeat_macro.nl.v",
        spef_default=ISHIKAI_DIR / "final/spef",
        wav_samples_rtl_verilator=256,
        wav_samples_gl_verilator=64,
        wav_samples_icarus=32,
        dac_pvt_corners=(
            ("typical", "res_typical", 5.0, 25.0, 0.50),
            ("ss", "res_ss", 4.5, 125.0, 0.50),
            ("ff", "res_ff", 5.5, -40.0, 0.60),
        ),
        adc_pvt_corners=(
            ("typical", "res_typical", 5.0, 25.0, 0.25, 0.50),
            ("ss", "res_ss", 4.5, 125.0, 0.25, 0.50),
            ("ff", "res_ff", 5.5, -40.0, 0.25, 0.50),
        ),
    ),
}

VARIANT_NAMES: tuple[str, ...] = ("tt", "ishikai")


def pack_tt_ui(
    dac0_sel: int = 0,
    dac1_sel: int = 0,
    *,
    step_mode: bool = False,
    step_in: bool = False,
) -> int:
    """Pack TT `ui_in[7:0]`: [0]=step_in, [1]=step_mode, [4:2]=dac0_sel/mode, [7:5]=dac1_sel."""
    return (
        ((dac1_sel & 0x7) << 5)
        | ((dac0_sel & 0x7) << 2)
        | (0x02 if step_mode else 0)
        | (1 if step_in else 0)
    )


def side_dacs(pcm_24: list[int], side: int) -> list[int]:
    """Select the 8 DAC codes for ISHI-KAI `Side` bank (`0=A, 1=B, 2=BONUS, 3=DMM`)."""
    if side == 0:
        return pcm_24[0:8]
    if side == 1:
        return pcm_24[8:16]
    if side == 2:
        return pcm_24[16:24]
    return [pcm_24[23]] * 8


def unpack_pcm_bus(pcm_bus: int, n_tracks: int = 24) -> list[int]:
    """Unpack packed 8-bit-per-track `pcm_bus` integer into a list of bytes."""
    return [(pcm_bus >> (8 * i)) & 0xFF for i in range(n_tracks)]


def write_wav(path: Path, samples: bytes) -> None:
    """Write an 8 kHz 8-bit unsigned mono WAV file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(1)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(samples)


def write_wav_16bit(path: Path, voltages: list[float], vdd: float) -> None:
    """Write an 8 kHz 16-bit signed mono WAV file scaled from `[0, vdd]` voltages."""
    path.parent.mkdir(parents=True, exist_ok=True)
    pcm = array.array(
        "h", (max(-32768, min(32767, round((v / vdd - 0.5) * 65536.0))) for v in voltages)
    )
    if array.array("h", [1]).tobytes() != b"\x01\x00":
        pcm.byteswap()
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(pcm.tobytes())


_CHILD_PATH_ENV_VARS: tuple[tuple[str, bool], ...] = (
    ("SPEF_FILE", True),
    ("R2R_SPICE", False),
    ("ADC_R2R_SPICE", False),
    ("PDK_ROOT", False),
)


def _resolve_env_path(raw: str, *, allow_disable: bool = False) -> str:
    """Resolve a relative or `~`-prefixed path env var before cocotb changes CWD.

    Checks caller CWD first, then `REPO_ROOT`. Nonexistent relative paths and
    SPEF disable sentinels (`allow_disable=True`) are returned untouched so
    downstream validators still fail loudly or honor explicit disable values.
    """
    stripped = raw.strip()
    if not stripped:
        return raw
    if allow_disable and stripped.lower() in _SPEF_DISABLE_VALUES:
        return stripped
    p = Path(stripped).expanduser()
    if p.is_absolute():
        return str(p.resolve()) if p.exists() else str(p)
    cwd_cand = Path.cwd() / p
    if cwd_cand.exists():
        return str(cwd_cand.resolve())
    repo_cand = REPO_ROOT / p
    if repo_cand.exists():
        return str(repo_cand.resolve())
    return raw


def resolve_variant_spef(variant: VariantConfig) -> Path | None:
    """Resolve optional post-PnR SPEF for `variant`, never cross-contaminating TT/ISHI-KAI."""
    env_spef = os.environ.get("SPEF_FILE", "").strip()
    if env_spef:
        if env_spef.lower() in _SPEF_DISABLE_VALUES:
            return None
        cand = Path(env_spef).expanduser()
        found = dac_mod.find_spef(cand)
        if found is None and not cand.is_absolute():
            found = dac_mod.find_spef(REPO_ROOT / cand)
        if found is None:
            raise FileNotFoundError(f"SPEF_FILE requested but not found: {env_spef}")
        return found.resolve()
    if os.environ.get("GATES") == "yes" and variant.spef_default.exists():
        return dac_mod.find_spef(variant.spef_default)
    return None


def _sdf_has_delayfile_header(path: Path) -> bool:
    """Return True iff `path` begins with `(DELAYFILE` after optional whitespace/comments."""
    text = path.read_text(errors="replace")
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        if ch in " \t\r\n":
            i += 1
        elif ch == "/" and i + 1 < n and text[i + 1] == "/":
            nl = text.find("\n", i + 2)
            i = n if nl < 0 else nl + 1
        elif ch == "/" and i + 1 < n and text[i + 1] == "*":
            end = text.find("*/", i + 2)
            if end < 0:
                return False
            i = end + 2
        else:
            break
    if not text.startswith("(DELAYFILE", i):
        return False
    after = i + len("(DELAYFILE")
    return after < n and text[after] in " \t\r\n(/)"


def validate_sdf_config(
    *,
    sim: str,
    gates: bool,
    sdf_file: str,
    sdf_timing: str,
) -> tuple[Path | None, str | None]:
    """Validate `SDF_FILE` and `SDF_TIMING` before invoking the simulator."""
    if not sdf_file:
        return None, None
    if not gates:
        raise ValueError("SDF_FILE requires GATES=yes")
    if sim != "icarus":
        raise ValueError(f"SDF_FILE is only supported with SIM=icarus, not SIM={sim}")
    if any(ch.isspace() for ch in sdf_file):
        raise ValueError(f"SDF_FILE path must not contain whitespace: {sdf_file!r}")
    path = Path(sdf_file)
    if not path.is_file() or not os.access(path, os.R_OK):
        raise FileNotFoundError(
            f"SDF_FILE {sdf_file!r} does not exist or is not a readable regular file"
        )
    resolved = path.resolve()
    if any(ch.isspace() for ch in str(resolved)):
        raise ValueError(f"Resolved SDF_FILE path must not contain whitespace: {str(resolved)!r}")
    if resolved.stat().st_size == 0 or not _sdf_has_delayfile_header(resolved):
        raise ValueError(f"SDF_FILE {sdf_file!r} is empty or missing (DELAYFILE header")
    if sdf_timing not in ("min", "typ", "max"):
        raise ValueError(f"SDF_TIMING must be one of: min, typ, max (got {sdf_timing!r})")
    return resolved, sdf_timing


def _resolve_file(env_var: str, default_path: Path, hint: str) -> Path:
    path = Path(os.environ.get(env_var, str(default_path)))
    if not path.is_file():
        raise FileNotFoundError(f"Missing {path} ({hint}; set {env_var})")
    return path


def _netlist_has_power_pins(netlist: Path, dut_module: str) -> bool:
    """Return True iff `dut_module` in `netlist` declares power/ground ports (`VDD_BB`/`VPWR`/etc.)."""
    with netlist.open("r", errors="replace") as fh:
        head = fh.read(16384)
    match = re.search(rf"\bmodule\s+{re.escape(dut_module)}\s*\(([^;]*?)\)\s*;", head, re.DOTALL)
    if not match:
        return True
    return bool(re.search(r"\b(?:VDD_BB|VPWR|VGND|VSS)\b", match.group(1)))


def resolve_variant_sources(
    variant: VariantConfig,
    *,
    sim: str,
    gates: bool,
    gl_netlist: Path | None = None,
) -> tuple[list[Path], tuple[Path, ...]]:
    """Resolve Verilog/SV sources and key RTL/netlist paths for `variant` in RTL or GL mode."""
    sources: list[Path] = []
    if sim == "verilator":
        sources.append(TEST_DIR / "verilator.vlt")

    if gates:
        pdk_env = os.environ.get("PDK_ROOT", "").strip()
        if not pdk_env:
            raise RuntimeError("GATES=yes requires PDK_ROOT to be set for GF180MCU stdcell Verilog")
        stdcell_dir = (
            Path(_resolve_env_path(pdk_env)) / "gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/verilog"
        )
        primitives_v = stdcell_dir / "primitives.v"
        stdcells_v = stdcell_dir / "gf180mcu_fd_sc_mcu7t5v0.v"
        for p in (primitives_v, stdcells_v):
            if not p.is_file():
                raise FileNotFoundError(f"Missing GF180MCU stdcell Verilog: {p}")

        if gl_netlist is None:
            env_nl = os.environ.get("GL_NETLIST", "").strip()
            if env_nl:
                gl_netlist = Path(env_nl)
            elif (
                sim == "verilator"
                and variant.gl_netlist_nl_default is not None
                and variant.gl_netlist_nl_default.is_file()
            ):
                gl_netlist = variant.gl_netlist_nl_default
            else:
                gl_netlist = variant.gl_netlist_default
        if not gl_netlist.is_file():
            raise FileNotFoundError(
                f"Missing gate-level netlist for {variant.name}: {gl_netlist} (set GL_NETLIST)"
            )

        tb_v = TEST_DIR / ("tb.v" if variant.name == "tt" else "tb_ishikai_macro.v")
        sources.extend(
            [
                primitives_v,
                stdcells_v,
                SRC_DIR / "r2r_ladder_4bit_sum.v",
                SRC_DIR / "r2r_ladder_8bit.v",
                gl_netlist,
                tb_v,
            ]
        )
        return sources, (gl_netlist.resolve(),)

    common = [
        SRC_DIR / "sc_adc_ramp_1ch_4b.v",
        SRC_DIR / "r2r_ladder_4bit_sum.v",
        SRC_DIR / "sc_r2r_dac_8bit.v",
        SRC_DIR / "r2r_ladder_8bit.v",
    ]
    core_rtl = _resolve_file(variant.rtl_env, variant.rtl_default, "generate XLS RTL first")
    if variant.name == "tt":
        sources.extend(
            [
                TEST_DIR / "tb.v",
                SRC_DIR / "tt_um_proppy_megabytebeat.v",
                SRC_DIR / "input_sync.v",
                core_rtl,
                *common,
            ]
        )
        return sources, (core_rtl.resolve(),)

    if variant.name == "ishikai":
        clk_div_v = _resolve_file(
            "ISHIKAI_CLK_DIV_RTL", SRC_DIR / "clk_div.v", "generate XLS clk_div RTL first"
        )
        sources.extend(
            [
                TEST_DIR / "tb_ishikai_macro.v",
                ISHIKAI_DIR / "megabytebeat_macro.sv",
                SRC_DIR / "input_sync.v",
                clk_div_v,
                core_rtl,
                *common,
            ]
        )
        return sources, (core_rtl.resolve(), clk_div_v.resolve())

    raise ValueError(f"Unknown variant: {variant.name}")


def _parse_bool_env(name: str, default: bool = False) -> bool:
    raw = os.environ.get(name)
    if raw is None or not raw.strip():
        return default
    return raw.strip().lower() in ("1", "true", "yes", "on")


def ensure_sim_build(
    variant: VariantConfig,
    *,
    sim: str,
    gates: bool,
    sdf_path: Path | None,
    sdf_timing: str | None,
    gl_netlist: Path | None,
    waves: bool,
) -> Path:
    """Compile (once per pytest session & unique config) into an isolated `test/sim_build/` dir."""
    sources, key_rtl = resolve_variant_sources(variant, sim=sim, gates=gates, gl_netlist=gl_netlist)
    use_power_pins = gates and _netlist_has_power_pins(key_rtl[0], variant.dut_module)
    cache_key = (
        variant.name,
        sim,
        gates,
        use_power_pins,
        sdf_timing or "",
        str(sdf_path) if sdf_path is not None else "",
        str(gl_netlist.resolve()) if gl_netlist is not None else "",
        waves,
        key_rtl,
    )
    if cache_key in _BUILD_CACHE and _BUILD_CACHE[cache_key].is_dir():
        return _BUILD_CACHE[cache_key]

    if sdf_path is not None:
        mode = f"gl_sdf_{sdf_timing}"
    elif gates:
        mode = "gl" if use_power_pins else "gl_nl"
    else:
        mode = "rtl"
    if waves:
        mode = f"{mode}_waves"
    build_dir = TEST_DIR / "sim_build" / f"{variant.name}_{sim}_{mode}"

    defines: dict[str, object] = {"SIM": 1}
    build_args: list[str] = []

    if gates:
        defines["GL_TEST"] = 1
        if use_power_pins:
            defines["USE_POWER_PINS"] = 1
        if sdf_path is not None:
            defines["SDF_ANNOTATE"] = 1
            build_args.extend(["-gspecify", f"-T{sdf_timing}"])
        else:
            defines["FUNCTIONAL"] = 1
            if sim != "verilator":
                defines["UNIT_DELAY"] = "#1"

    if sim == "verilator":
        build_args.extend(["--no-public-flat-rw", "--no-timing", "--comp-limit-syms", "256"])
        if gates:
            build_args.extend(["-CFLAGS", "-O1"])
        if waves:
            if Path("/usr/include/lz4.h").is_file():
                build_args.extend(["--trace-fst", "--trace-structs"])
            else:
                build_args.append("--trace-structs")

    runner = get_runner(sim)
    runner.build(
        sources=sources,
        defines=defines,
        includes=[SRC_DIR],
        build_args=build_args,
        hdl_toplevel=variant.hdl_toplevel,
        timescale=("1ns", "1ps"),
        build_dir=build_dir,
        waves=waves,
        always=True,
    )
    _BUILD_CACHE[cache_key] = build_dir
    return build_dir


@contextmanager
def patched_environ(
    overrides: dict[str, str],
    unset: tuple[str, ...] = ("COCOTB_TEST_FILTER",),
) -> Iterator[None]:
    """Temporarily apply `overrides` and remove `unset` keys in `os.environ`, restoring on exit.

    Cocotb 2.1.0's `Runner._set_env_common()` executes `self.env.update(os.environ)` *after*
    applying `extra_env` and `test_filter`, so inherited variables (`COCOTB_TEST_FILTER`,
    `AMS_NGSPICE`, `TOP_VARIANT`, `WAV_NUM_SAMPLES`, etc.) would otherwise clobber per-call args.
    """
    keys = set(overrides) | set(unset)
    saved: dict[str, str | None] = {k: os.environ.get(k) for k in keys}
    try:
        for k in unset:
            os.environ.pop(k, None)
        for k, v in overrides.items():
            os.environ[k] = v
        yield
    finally:
        for k, prev in saved.items():
            if prev is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = prev


def run_cocotb_test(
    variant_name: str,
    *,
    test_module: str,
    test_filter: str | None = None,
    min_tests: int = 1,
    extra_env: dict[str, str] | None = None,
) -> Path:
    """Build (cached) and run cocotb tests in `test_module`, asserting `num_tests >= min_tests`."""
    variant = VARIANTS[variant_name]
    sim = os.environ.get("SIM", "verilator").strip() or "verilator"
    gates = os.environ.get("GATES", "").strip() == "yes"
    sdf_file = os.environ.get("SDF_FILE", "").strip()
    sdf_timing = os.environ.get("SDF_TIMING", "max").strip() or "max"
    waves = _parse_bool_env("WAVES", default=False)
    env_nl = os.environ.get("GL_NETLIST", "").strip()
    gl_netlist = Path(env_nl) if env_nl else None

    sdf_path, validated_timing = validate_sdf_config(
        sim=sim, gates=gates, sdf_file=sdf_file, sdf_timing=sdf_timing
    )
    build_dir = ensure_sim_build(
        variant,
        sim=sim,
        gates=gates,
        sdf_path=sdf_path,
        sdf_timing=validated_timing,
        gl_netlist=gl_netlist,
        waves=waves,
    )

    # Fresh runner per test call avoids Icarus `plusargs` in-place mutation across invocations.
    test_runner = get_runner(sim)
    plusargs: list[str] = [f"+sdf_file={sdf_path}"] if sdf_path is not None else []
    test_args: list[str] = []
    if sim == "verilator" and waves:
        ext = "fst" if Path("/usr/include/lz4.h").is_file() else "vcd"
        trace_name = f"tb.{ext}" if variant.name == "tt" else f"tb_{variant.name}.{ext}"
        test_args.extend(["--trace-file", str(TEST_DIR / trace_name)])

    env: dict[str, str] = {
        "PYTHONPATH": (
            f"{TEST_DIR}{os.pathsep}{os.environ['PYTHONPATH']}"
            if os.environ.get("PYTHONPATH")
            else str(TEST_DIR)
        ),
        "TOP_VARIANT": variant.name,
        "SIM": sim,
    }
    if gates:
        env["GATES"] = "yes"
    if sdf_path is not None:
        env["SDF_FILE"] = str(sdf_path)
        env["SDF_TIMING"] = validated_timing or "max"
    if extra_env:
        env.update(extra_env)

    # Resolve path env vars consumed inside the cocotb child process (which runs with
    # CWD = `test/sim_build/<variant>_<sim>_<mode>/`) against caller CWD / `REPO_ROOT`.
    for key, allow_disable in _CHILD_PATH_ENV_VARS:
        raw = env.get(key)
        if raw is None:
            raw = os.environ.get(key)
        if raw is not None and raw.strip():
            env[key] = _resolve_env_path(raw, allow_disable=allow_disable)

    env_overrides = dict(env)
    if test_filter is not None:
        env_overrides["COCOTB_TEST_FILTER"] = test_filter

    with patched_environ(env_overrides, unset=("COCOTB_TEST_FILTER",)):
        results_xml = test_runner.test(
            hdl_toplevel=variant.hdl_toplevel,
            hdl_toplevel_lang="verilog",
            test_module=test_module,
            test_filter=test_filter,
            build_dir=build_dir,
            test_args=test_args,
            plusargs=plusargs,
            waves=waves,
            extra_env=env,
        )
    num_tests, num_failed = get_results(results_xml)
    assert num_tests >= min_tests, (
        f"Expected at least {min_tests} cocotb test(s) in {test_module} "
        f"(variant={variant.name}, filter={test_filter!r}), but ran {num_tests}"
    )
    assert num_failed == 0, f"{num_failed}/{num_tests} cocotb tests failed in {test_module}"
    return results_xml


# ---------------------------------------------------------------------------
# Cocotb-side GL/SDF-safe DUT adapters shared across top-level test modules
# ---------------------------------------------------------------------------


def current_variant() -> VariantConfig:
    """Return the active `VariantConfig` inside a cocotb test (from `TOP_VARIANT`)."""
    return VARIANTS[os.environ.get("TOP_VARIANT", "tt")]


def is_gates_mode() -> bool:
    return os.environ.get("GATES") == "yes"


def is_sdf_mode() -> bool:
    return bool(os.environ.get("SDF_FILE", "").strip())


def sim_suffix() -> str:
    return "glsim" if is_gates_mode() else "sim"


def core_clock_signal(dut, variant: VariantConfig):
    """Return the 32.000 kHz core clock signal (`dut.clk` for TT, `dut.u_dut.gclk` for ISHI-KAI)."""
    if variant.name == "tt":
        return dut.clk
    return dut.u_dut.gclk


class TopDutAdapter:
    """Unified, GL/SDF-safe async adapter for both `tt` and `ishikai` DUTs inside cocotb."""

    def __init__(self, dut, variant: VariantConfig, *, vdd: float | None = None) -> None:
        self.dut = dut
        self.variant = variant
        self.vdd = variant.vdd if vdd is None else vdd
        self.adc = R2RAdcModel(dut, drive_handle=dut.ua_in, expected_channels=4, vdd=self.vdd)
        self.dac = R2RDacModel(dut, expected_channels=variant.n_dacs, vdd=self.vdd)
        self.core_clk = core_clock_signal(dut, variant)
        self.is_gates = is_gates_mode()
        self.is_sdf = is_sdf_mode()

    async def init_in_reset(
        self,
        *,
        dac0_sel: int = 0,
        dac1_sel: int = 1,
        side: int = 0,
        ena_during_reset: bool | None = None,
    ) -> None:
        """Start the DUT clock and hold `rst_n = 0` for 4 input-clock cycles."""
        clock = Clock(self.dut.clk, self.variant.clk_period_ps, unit="ps", impl="gpi")
        cocotb.start_soon(clock.start())
        self.dut.rst_n.value = 0
        self.dut.ua_in.value = 0
        if self.variant.name == "tt":
            self.dut.ena.value = 1 if ena_during_reset is None else int(ena_during_reset)
            self.dut.ui_in.value = pack_tt_ui(dac0_sel, dac1_sel)
            self.dut.uio_in.value = 0
        else:
            self.dut.ena.value = 0 if ena_during_reset is None else int(ena_during_reset)
            self.dut.step_in.value = 0
            self.dut.step_mode.value = 0
            self.dut.t_reset.value = 0
            self.dut.side.value = side & 0x3
        await ClockCycles(self.dut.clk, 4)

    async def release_reset(self, *, enable: bool = True) -> None:
        """Release `rst_n` on `FallingEdge(dut.clk)` (SDF-safe) and optionally assert `ena`."""
        await FallingEdge(self.dut.clk)
        self.dut.rst_n.value = 1
        if self.variant.name == "ishikai":
            await FallingEdge(self.dut.clk)
            self.dut.ena.value = 1 if enable else 0
        elif not enable:
            self.dut.ena.value = 0

    async def set_ena(self, value: int) -> None:
        """Drive `ena` cleanly on `FallingEdge(dut.clk)`."""
        await FallingEdge(self.dut.clk)
        self.dut.ena.value = value

    async def wait_core_ticks(self, count: int) -> None:
        """Advance `count` 32.000 kHz core clock rising edges."""
        for _ in range(count):
            await RisingEdge(self.core_clk)

    async def wait_frames(self, num_frames: int) -> None:
        """Advance `num_frames` 8 kHz audio frames (`4 * num_frames` core ticks)."""
        await self.wait_core_ticks(num_frames * SAMPLE_TICKS)

    def read_ua_msbs(self) -> list[int]:
        """Read DAC MSB bits directly from `dut.ua[4..]` (TT only; ISHI-KAI exposes `u_r2r`)."""
        if self.variant.name == "tt":
            return [int(self.dut.ua.value[4]), int(self.dut.ua.value[5])]
        return [(c >> 7) & 1 for c in self.dac.codes()]

    def has_pcm_bus(self) -> bool:
        """True on ISHI-KAI RTL (fails loudly if `pcm_bus` is missing); False in GL or TT."""
        if self.variant.name != "ishikai" or self.is_gates:
            return False
        assert hasattr(self.dut.u_dut, "pcm_bus"), (
            "[ishikai] Expected dut.u_dut.pcm_bus to be exposed in RTL "
            "(check test/verilator.vlt public_flat_rd)"
        )
        return True


class TransportHarness:
    """Unified golden-checked transport harness for both `tt` and `ishikai` (RTL & GL/SDF-safe)."""

    def __init__(
        self,
        dut,
        variant: VariantConfig,
        *,
        dac0_sel: int = 0,
        dac1_sel: int = 1,
        enable: bool = True,
    ) -> None:
        self.dut = dut
        self.variant = variant
        self.dac0_sel = dac0_sel
        self.dac1_sel = dac1_sel
        self._enable = enable
        self.adapter = TopDutAdapter(dut, variant)
        self.adc = self.adapter.adc
        self.dac = self.adapter.dac
        self.tick = 0
        self.t = 0
        self._active_params = INIT_PARAMS
        self._in_flight_params = INIT_PARAMS
        self._sweep_params = INIT_PARAMS
        self._held_pcm = [0] * 24
        self._step_ff0 = False
        self._step_ff1 = False
        self._step_prev = False
        self._mode_ff0 = False
        self._mode_ff1 = False
        self._trst_ff0 = False
        self._trst_ff1 = False
        self._side_ff0 = 0
        self._side_ff1 = 0
        self.seen_grains: set[int] = set()

    def reset_golden_state(self) -> None:
        self.tick = 0
        self.t = 0
        self._active_params = INIT_PARAMS
        self._in_flight_params = INIT_PARAMS
        self._sweep_params = INIT_PARAMS
        self._held_pcm = [0] * 24
        self._step_ff0 = self._step_ff1 = self._step_prev = False
        self._mode_ff0 = self._mode_ff1 = False
        self._trst_ff0 = self._trst_ff1 = False
        self._side_ff0 = self._side_ff1 = 0
        self.seen_grains.clear()

    async def __aenter__(self) -> TransportHarness:
        await self.adapter.init_in_reset(dac0_sel=self.dac0_sel, dac1_sel=self.dac1_sel)
        self.adc.set_codes(list(INIT_PARAMS))
        if self._enable:
            self.adc.start()
        await self.adapter.release_reset(enable=self._enable)
        return self

    async def __aexit__(self, exc_type, exc, tb) -> None:
        self.adc.stop()

    def set_knobs(self, params: tuple[int, int, int, int]) -> None:
        self._sweep_params = params
        self.adc.set_codes(list(params))

    async def run_ticks(
        self,
        count: int,
        *,
        step_mode: bool = False,
        short_step: bool = False,
        hold_step: bool = False,
        step_in: bool = False,
        short_rst: bool = False,
        hold_rst: bool = False,
        t_reset: bool = False,
        side: int = 0,
    ) -> None:
        """Advance `count` 32.000 kHz core ticks checking DACs (+ `uo_out` / RTL `pcm_bus`) bit-exact."""
        step_val = step_in or short_step or hold_step
        trst_val = t_reset or short_rst or hold_rst
        sample_ns = 500

        for _ in range(count):
            if self.variant.name == "tt":
                self.dut.ui_in.value = pack_tt_ui(
                    self.dac0_sel, self.dac1_sel, step_mode=step_mode, step_in=step_val
                )
                self.dut.uio_in.value = 1 if trst_val else 0
            else:
                self.dut.step_in.value = 1 if step_val else 0
                self.dut.step_mode.value = 1 if step_mode else 0
                self.dut.t_reset.value = 1 if trst_val else 0
                self.dut.side.value = side & 0x3

            await Timer(sample_ns, unit="ns")

            got_dacs = self.dac.codes()
            if self.variant.name == "tt":
                exp_dacs = [self._held_pcm[self.dac0_sel], self._held_pcm[self.dac1_sel]]
                assert got_dacs == exp_dacs, (
                    f"[tt] Transport DAC mismatch at tick={self.tick} t=0x{self.t:08x}: "
                    f"got {got_dacs}, expected {exp_dacs}"
                )
                got_uo = int(self.dut.uo_out.value)
                assert got_uo == exp_dacs[0], (
                    f"[tt] Transport uo_out mismatch at tick={self.tick} t=0x{self.t:08x}: "
                    f"got 0x{got_uo:02x}, expected 0x{exp_dacs[0]:02x}"
                )
            else:
                if self.adapter.has_pcm_bus():
                    got_pcm = unpack_pcm_bus(int(self.dut.u_dut.pcm_bus.value))
                    assert got_pcm == self._held_pcm, (
                        f"[ishikai] PCM mismatch at tick={self.tick} t=0x{self.t:08x}: "
                        f"got {got_pcm}, expected {self._held_pcm}"
                    )
                exp_dacs = side_dacs(self._held_pcm, self._side_ff1)
                assert got_dacs == exp_dacs, (
                    f"[ishikai] 8-DAC mismatch (side_sync={self._side_ff1}) "
                    f"at tick={self.tick} t=0x{self.t:08x}: got {got_dacs}, expected {exp_dacs}"
                )

            self.seen_grains.add((self.t >> 8) & 0xFFFFFF)

            await RisingEdge(self.adapter.core_clk)

            step_rising = self._step_ff1 and not self._step_prev
            step_mode_now = self._mode_ff1
            t_rst_now = self._trst_ff1

            if (self.tick % 16) == 0:
                if self.tick > 0:
                    self._active_params = self._in_flight_params
                self._in_flight_params = self._sweep_params

            sample_tick = (self.tick % 4) == 3
            if sample_tick:
                self._held_pcm = eval_tracks_24(self.t, *self._active_params)

            if t_rst_now:
                self.t = 0
            elif step_mode_now:
                grain = ((self.t >> 8) + (1 if step_rising else 0)) & 0xFFFFFF
                osc = ((self.t & 0xFF) + (1 if sample_tick else 0)) & 0xFF
                self.t = (grain << 8) | osc
            else:
                self.t = (self.t + (1 if sample_tick else 0)) & 0xFFFFFFFF

            self._step_prev = self._step_ff1
            self._step_ff1 = self._step_ff0
            self._step_ff0 = step_val
            self._mode_ff1 = self._mode_ff0
            self._mode_ff0 = step_mode
            self._trst_ff1 = self._trst_ff0
            self._trst_ff0 = trst_val
            self._side_ff1 = self._side_ff0
            self._side_ff0 = side & 0x3
            self.tick += 1

            await FallingEdge(self.dut.clk)
