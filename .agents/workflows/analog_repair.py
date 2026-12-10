"""Dynamic Workflow: characterize and repair GF180MCU analog macros post-sim / post-PnR.

Usage:
  /run-workflow Run .agents/workflows/analog_repair.py
  /run-workflow Run .agents/workflows/analog_repair.py with spef_dir=ishikai/final/spef
"""

MACROS = ["r2r_ladder_8bit", "r2r_ladder_4bit_sum", "r2r_ladder_8bit_sum"]
spef_dir = args.get("spef_dir", "")

phase("Parallel Characterization")
reports = await parallel(
    MACROS,
    lambda macro: agent(
        f"Characterize GF180MCU analog macro `{macro}` using `src/dac.py` / `src/adc.py` "
        f"(build + DRC/LVS/PEX + ngspice PVT/MC where available; if spef_dir={spef_dir!r} exists, "
        f"also run `--check-spef {spef_dir}`). Return structured pass/fail metrics without leaving "
        f"untracked build artifacts.",
        schema={
            "type": "object",
            "properties": {
                "macro": {"type": "string"},
                "ok": {"type": "boolean"},
                "drc_lvs_summary": {"type": "string"},
                "spice_pvt_mc_summary": {"type": "string"},
                "spef_summary": {"type": "string"},
                "violations": {"type": "array", "items": {"type": "string"}},
            },
            "required": ["macro", "ok", "violations"],
        },
        role=f"Check {macro}",
        model="flash",
    ),
)

for r in reports:
    log(f"{r['macro']}: ok={r['ok']} violations={r['violations']}")

failing = [r for r in reports if not r["ok"]]
if not failing:
    log("All analog macros passed — no repair needed.")
else:
    phase("Targeted Repair Plan")
    repair = await agent(
        f"Following `.agents/rules/analog-python.md` and `.agents/rules/pnr-sdc.md`, analyze these "
        f"failing analog macro reports:\n{failing}\n\n"
        f"Identify the minimal geometry, resistor finger, LEF antenna, or `src/chip.py` bay-placement "
        f"fix and specify the exact verification commands to confirm zero regression across all "
        f"3 macros (do NOT edit files until approved).",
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
