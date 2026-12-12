# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
"""Host-side variant metadata, simulator build cache, SDF/SPEF resolution, and cocotb runner.

Contains zero cocotb DUT driver code (see `stuff/harness.py`) and zero WAV I/O (see `stuff/wav.py`).
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
import os
from pathlib import Path
import re
import sys

from cocotb_tools.check_results import get_results
from cocotb_tools.runner import get_runner

STUFF_DIR = Path(__file__).resolve().parent
REPO_ROOT = STUFF_DIR.parent
ADC_DIR = REPO_ROOT / "adc"
DAC_DIR = REPO_ROOT / "dac"
TTGF_DIR = REPO_ROOT / "ttgf"
ISHIKAI_DIR = REPO_ROOT / "ishikai"
GEN_DIR = REPO_ROOT / "gen"
SIM_BUILD_DIR = GEN_DIR / "sim_build"
OUTPUT_DIR = GEN_DIR / "output"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import dac as dac_mod  # noqa: E402
from stuff.wav import SAMPLE_RATE  # noqa: E402

SAMPLE_TICKS = 4
CORE_PERIOD_PS = 31_250_000  # 32.000 kHz core tick = 1/4 of 8000 Hz audio sample
INIT_PARAMS = (0xA, 0x2, 0xA, 0x0)  # AdcState reset default 0x0a2a

_SPEF_DISABLE_VALUES = frozenset({"0", "none", "off", "false"})
_BUILD_CACHE: dict[tuple, Path] = {}

_CHILD_PATH_ENV_VARS: tuple[tuple[str, bool], ...] = (
    ("SPEF_FILE", True),
    ("R2R_SPICE", False),
    ("ADC_R2R_SPICE", False),
    ("PDK_ROOT", False),
)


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
        rtl_default=REPO_ROOT / "gen/ttgf/megabytebeat.sv",
        gl_netlist_default=GEN_DIR / "ttgf/gate_level_netlist.v",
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
        rtl_default=REPO_ROOT / "gen/ishikai/megabytebeat.v",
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


def is_gates_mode() -> bool:
    return os.environ.get("GATES") == "yes"


def is_sdf_mode() -> bool:
    return bool(os.environ.get("SDF_FILE", "").strip())


def sim_suffix() -> str:
    return "glsim" if is_gates_mode() else "sim"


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
    """Validate `SDF_FILE` and `SDF_TIMING` before invoking the simulator.

    Note on Icarus Verilog 12.0 `-gspecify` limitations:
    Icarus 12.0 annotates unconditional cell `IOPATH` delays rounded to integer 1 ns,
    while ignoring `INTERCONNECT` delays, `TIMINGCHECK` (`$setup`/`$hold`/`$width`),
    and edge-sensitive `ifnone` cell specify paths. Consequently, SDF GL runs serve as
    a sanity check for functional gate-level activity under non-zero cell delays, while
    LibreLane OpenSTA 9-corner static timing analysis (`final/metrics.json`) is the
    authoritative signoff gate for interconnect delay, slew, cap, and setup/hold closure.
    """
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
        sources.append(STUFF_DIR / "verilator.vlt")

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

        tb_v = (TTGF_DIR / "tb.v") if variant.name == "tt" else (ISHIKAI_DIR / "tb_ishikai_macro.v")
        gl_sources = [
            primitives_v,
            stdcells_v,
            ADC_DIR / "sc_adc_ramp_1ch_4b.v",
            DAC_DIR / "r2r_ladder_8bit.v",
        ]
        if variant.name == "ishikai":
            gl_sources.append(ADC_DIR / "sc_adc_ramp_1ch_8b.v")
        gl_sources.extend([gl_netlist, tb_v])
        sources.extend(gl_sources)
        return sources, (gl_netlist.resolve(),)

    common = [
        STUFF_DIR / "xls_fifo_wrapper.v",
        ADC_DIR / "sc_adc_ramp_1ch_4b.v",
        DAC_DIR / "sc_r2r_dac_8bit.v",
        DAC_DIR / "r2r_ladder_8bit.v",
    ]
    core_rtl = _resolve_file(variant.rtl_env, variant.rtl_default, "generate XLS RTL first")
    if variant.name == "tt":
        sources.extend(
            [
                TTGF_DIR / "tb.v",
                TTGF_DIR / "tt_um_proppy_megabytebeat.v",
                STUFF_DIR / "input_sync.v",
                core_rtl,
                *common,
            ]
        )
        return sources, (core_rtl.resolve(),)

    if variant.name == "ishikai":
        clk_div_v = _resolve_file(
            "ISHIKAI_CLK_DIV_RTL",
            REPO_ROOT / "gen/ishikai/clk_div.v",
            "generate XLS clk_div RTL first",
        )
        adc8_v = _resolve_file(
            "ISHIKAI_ADC8_RTL",
            REPO_ROOT / "gen/ishikai/adc_ramp_8b.v",
            "generate XLS adc_ramp_8b RTL first",
        )
        sources.extend(
            [
                ISHIKAI_DIR / "tb_ishikai_macro.v",
                ISHIKAI_DIR / "megabytebeat_macro.sv",
                STUFF_DIR / "input_sync.v",
                clk_div_v,
                adc8_v,
                core_rtl,
                ADC_DIR / "sc_adc_ramp_1ch_8b.v",
                *common,
            ]
        )
        return sources, (core_rtl.resolve(), clk_div_v.resolve(), adc8_v.resolve())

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
    """Compile (once per pytest session & unique config) into an isolated `gen/sim_build/` dir."""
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
    build_dir = SIM_BUILD_DIR / f"{variant.name}_{sim}_{mode}"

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
        includes=[TTGF_DIR, ADC_DIR, DAC_DIR, STUFF_DIR],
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
        test_args.extend(["--trace-file", str(GEN_DIR / trace_name)])

    py_entries = [str(REPO_ROOT)]
    if os.environ.get("PYTHONPATH"):
        py_entries.append(os.environ["PYTHONPATH"])
    env: dict[str, str] = {
        "PYTHONPATH": os.pathsep.join(py_entries),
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
    # CWD = `gen/sim_build/<variant>_<sim>_<mode>/`) against caller CWD / `REPO_ROOT`.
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
