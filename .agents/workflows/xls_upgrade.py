"""Dynamic Workflow: benchmark and verify a `proppy/xls` release upgrade.

Usage:
  /run-workflow Run .agents/workflows/xls_upgrade.py
  /run-workflow Run .agents/workflows/xls_upgrade.py with xls_version=v0.0.0-...
"""

import asyncio
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

DSLX_PATH = "adc:dac:bytebeat:ttgf:ishikai"
TARGETS = [
    ("TT", "ttgf/tt_megabytebeat.x", "MegaBytebeatTT", "31250000", "gf180mcu_3v3", "500"),
    (
        "ISHIKAI",
        "ishikai/ishikai_megabytebeat.x",
        "MegaBytebeatIshikai",
        "31250000",
        "gf180mcu_5v0",
        "500",
    ),
    ("ClkDiv250", "ishikai/clk_div.x", "ClkDiv250", "125000", "gf180mcu_5v0", ""),
    ("AdcRamp8b", "adc/adc_ramp.x", "AdcRamp8b", "3125000", "gf180mcu_5v0", "500"),
]


def _discover_versions() -> tuple[str, str]:
    versions: set[str] = set()
    scan_files = [
        *sorted(Path(".github/workflows").glob("*.yaml")),
        *sorted(Path(".github/actions").glob("*/action.yml")),
    ]
    for cfg in scan_files:
        text = cfg.read_text(encoding="utf-8")
        versions.update(re.findall(r"xls-version:\s*(v[0-9A-Za-z._-]+)", text))
        versions.update(re.findall(r'XLS_VERSION="(v[0-9A-Za-z._-]+)"', text))
        versions.update(re.findall(r"VER:-(v[0-9A-Za-z._-]+)", text))
    if not versions:
        raise RuntimeError(
            "No xls-version found in .github/workflows/*.yaml or .github/actions/*/action.yml"
        )
    old_ver = sorted(
        versions,
        key=lambda v: [int(t) if t.isdigit() else t for t in re.split(r"([0-9]+)", v)],
    )[-1]

    new_ver = str(args.get("xls_version", "")).strip()
    if not new_ver:
        out = subprocess.run(
            ["gh", "release", "list", "--repo", "proppy/xls", "--limit", "1", "--json", "tagName"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout
        new_ver = json.loads(out)[0]["tagName"]
    return old_ver, new_ver


def _ensure_xls(ver: str) -> Path:
    xls_dir = Path(f"/tmp/xls-{ver}-linux-x64")
    if (xls_dir / "codegen_main").is_file():
        return xls_dir
    url = f"https://github.com/proppy/xls/releases/download/{ver}/xls-{ver}-linux-x64.tar.gz"
    dl = subprocess.run(["curl", "-fsSL", url], capture_output=True, check=True)
    subprocess.run(["tar", "xzf", "-", "-C", "/tmp"], input=dl.stdout, check=True)
    return xls_dir


async def _run_proc(cmd: list[str], *, env: dict[str, str] | None = None) -> tuple[int, str]:
    proc = await asyncio.create_subprocess_exec(
        *cmd,
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE,
        env=env,
    )
    out, err = await proc.communicate()
    if proc.returncode != 0:
        raise RuntimeError(
            f"Command failed (rc={proc.returncode}): {' '.join(cmd)}\n"
            f"{err.decode('utf-8', errors='replace')[-1000:]}"
        )
    return proc.returncode, out.decode("utf-8", errors="replace")


async def _compile_one(xls_dir: Path, target: tuple[str, ...], out_dir: Path) -> tuple[str, str]:
    name, dslx_path, top, clk_ps, delay_model, ffi_ps = target
    stdlib = str(xls_dir / "xls/dslx/stdlib")
    _, ir_text = await _run_proc(
        [
            str(xls_dir / "ir_converter_main"),
            f"--dslx_stdlib_path={stdlib}",
            f"--dslx_path={DSLX_PATH}",
            f"--top={top}",
            dslx_path,
        ]
    )
    ir_file = out_dir / f"{name}.ir"
    ir_file.write_text(ir_text, encoding="utf-8")
    _, opt_text = await _run_proc([str(xls_dir / "opt_main"), str(ir_file)])
    opt_file = out_dir / f"{name}.opt.ir"
    opt_file.write_text(opt_text, encoding="utf-8")

    sv_file = out_dir / f"{name}.v"
    cg_cmd = [
        str(xls_dir / "codegen_main"),
        "--generator=pipeline",
        f"--clock_period_ps={clk_ps}",
        f"--delay_model={delay_model}",
        "--module_name=dut",
        "--reset=reset",
        "--reset_active_low=false",
        "--reset_asynchronous=false",
        "--reset_data_path=true",
        "--use_system_verilog=false",
        f"--output_verilog_path={sv_file}",
    ]
    if ffi_ps:
        cg_cmd.append(f"--ffi_fallback_delay_ps={ffi_ps}")
    cg_cmd.append(str(opt_file))
    await _run_proc(cg_cmd)
    return opt_text, sv_file.read_text(encoding="utf-8")


async def _benchmark_target(
    old_dir: Path, new_dir: Path, target: tuple[str, ...]
) -> dict[str, object]:
    with tempfile.TemporaryDirectory(prefix=f"xls_bench_{target[0]}_") as tmp:
        old_out = Path(tmp) / "old"
        new_out = Path(tmp) / "new"
        old_out.mkdir()
        new_out.mkdir()
        (old_opt, old_sv), (new_opt, new_sv) = await asyncio.gather(
            _compile_one(old_dir, target, old_out),
            _compile_one(new_dir, target, new_out),
        )

    def _muls(ir: str) -> int:
        return len(re.findall(r"\b(?:umul|smul)\(", ir))

    return {
        "target": target[0],
        "sv_identical": old_sv == new_sv,
        "sv_lines_delta": len(new_sv.splitlines()) - len(old_sv.splitlines()),
        "opt_lines_old": len(old_opt.splitlines()),
        "opt_lines_new": len(new_opt.splitlines()),
        "opt_lines_delta": len(new_opt.splitlines()) - len(old_opt.splitlines()),
        "mul_delta": _muls(new_opt) - _muls(old_opt),
    }


phase("Deterministic Discover & Download")
old_ver, new_ver = _discover_versions()
old_dir = _ensure_xls(old_ver)
new_dir = _ensure_xls(new_ver)
log(f"Comparing {old_ver} -> {new_ver}")

phase("Deterministic Parallel Benchmark & Changelog")
bench_task = asyncio.gather(*(_benchmark_target(old_dir, new_dir, t) for t in TARGETS))
changelog_task = agent(
    f"Read `proppy/xls` release notes and compare `{old_ver}...{new_ver}` via `gh api`. "
    f"Highlight commits affecting DSLX, IR opt passes, JIT/libxls, or codegen.",
    schema={"type": "string"},
    role="Analyze Changelog",
    model="flash",
)
bench_results, changelog = await asyncio.gather(bench_task, changelog_task)
for r in bench_results:
    log(
        f"{r['target']}: sv_identical={r['sv_identical']} (sv_lines={r['sv_lines_delta']:+d}) "
        f"opt_lines={r['opt_lines_old']}->{r['opt_lines_new']} ({r['opt_lines_delta']:+d}) "
        f"mul_delta={r['mul_delta']:+d}"
    )
log("Changelog highlights:", changelog)

phase("Deterministic DSLX & IR-JIT Verification")
stdlib_new = str(new_dir / "xls/dslx/stdlib")
dslx_files = [
    p for d in ("adc", "dac", "bytebeat", "ttgf", "ishikai") for p in sorted(Path(d).glob("*.x"))
]
for f in dslx_files:
    subprocess.run(
        [
            str(new_dir / "interpreter_main"),
            "--compare=jit",
            f"--dslx_stdlib_path={stdlib_new}",
            f"--dslx_path={DSLX_PATH}",
            str(f),
        ],
        check=True,
    )
    log(f"DSLX OK: {f}")

env = dict(os.environ)
env["PATH"] = f"{new_dir}:{env.get('PATH', '')}"
env["LIBXLS_PATH"] = str(new_dir / "lib/libxls.so")
env["XLS_STDLIB_PATH"] = stdlib_new
try:
    subprocess.run(
        ["uv", "run", "pytest", "-v", "bytebeat/test_wav_xls_jit.py"], env=env, check=True
    )
    log("IR-JIT WAV parity PASSED.")
finally:
    shutil.rmtree(Path("gen/output/dslx"), ignore_errors=True)
