"""Dynamic Workflow: characterize and repair GF180MCU analog macros post-sim / post-PnR.

Usage:
  /run-workflow Run .agents/workflows/analog_repair.py
  /run-workflow Run .agents/workflows/analog_repair.py with spef_dir=ishikai/final/spef
"""

import asyncio
from pathlib import Path

spef_dir = args.get("spef_dir", "").strip()
mc_runs = str(args.get("mc", "")).strip()

MACRO_CMDS: list[tuple[str, list[list[str]]]] = [
    ("r2r_ladder_8bit", [["uv", "run", "python", "src/dac.py"]]),
    ("r2r_ladder_4bit_sum", [["uv", "run", "python", "src/adc.py"]]),
    ("r2r_ladder_8bit_sum", [["uv", "run", "python", "src/adc.py", "--bits", "8"]]),
]
if mc_runs:
    MACRO_CMDS[0][1].append(["uv", "run", "python", "src/dac.py", "--mc", mc_runs])
    MACRO_CMDS[1][1].append(["uv", "run", "python", "src/adc.py", "--mc", mc_runs])
    MACRO_CMDS[2][1].append(["uv", "run", "python", "src/adc.py", "--bits", "8", "--mc", mc_runs])
if spef_dir and Path(spef_dir).exists():
    MACRO_CMDS[0][1].append(
        [
            "uv",
            "run",
            "python",
            "src/dac.py",
            "--check-spef",
            spef_dir,
            "--channels",
            "8",
            "--out-nets",
            "ua[4],ua[5],ua[6],ua[7],ua[8],ua[9],ua[10],ua[11]",
        ]
    )
    MACRO_CMDS[1][1].append(["uv", "run", "python", "src/adc.py", "--check-spef", spef_dir])
    MACRO_CMDS[2][1].append(
        [
            "uv",
            "run",
            "python",
            "src/adc.py",
            "--bits",
            "8",
            "--check-spef",
            spef_dir,
            "--channels",
            "4",
            "--in-nets",
            "ua[12],ua[13],ua[14],ua[15]",
        ]
    )


async def _run_macro(macro: str, cmds: list[list[str]]) -> dict:
    results = []
    ok = True
    for cmd in cmds:
        proc = await asyncio.create_subprocess_exec(
            *cmd,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        raw, _ = await proc.communicate()
        text = raw.decode("utf-8", errors="replace")
        tail = "\n".join(text.splitlines()[-40:])
        results.append({"cmd": " ".join(cmd), "rc": proc.returncode, "tail": tail})
        if proc.returncode != 0:
            ok = False
    return {"macro": macro, "ok": ok, "runs": results}


phase("Parallel Deterministic Characterization")
reports = await asyncio.gather(*(_run_macro(m, cmds) for m, cmds in MACRO_CMDS))
for r in reports:
    summary = ", ".join(f"rc={x['rc']} ({x['cmd']})" for x in r["runs"])
    log(f"{r['macro']}: ok={r['ok']} | {summary}")

failing = [r for r in reports if not r["ok"]]
if not failing:
    log("All analog macros passed — no repair needed.")
else:
    phase("Targeted Repair Plan")
    repair = await agent(
        f"Following `.agents/rules/analog-python.md` and `.agents/rules/pnr-sdc.md`, analyze these "
        f"failing analog macro characterization runs:\n{failing}\n\n"
        f"Identify the minimal geometry, resistor finger, LEF antenna, or `src/chip.py` bay-placement "
        f"fix and specify the exact verification commands to confirm zero regression across all "
        f"macros (do NOT edit files until approved).",
        schema={
            "type": "object",
            "properties": {
                "root_causes": {"type": "array", "items": {"type": "string"}},
                "proposed_edits": {"type": "array", "items": {"type": "string"}},
                "verify_cmds": {"type": "array", "items": {"type": "string"}},
            },
            "required": ["root_causes", "proposed_edits", "verify_cmds"],
        },
        role="Plan Analog Repair",
        model="pro",
    )
    log("Repair plan:", repair)
