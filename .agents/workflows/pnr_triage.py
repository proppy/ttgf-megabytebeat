"""Dynamic Workflow: profile and diagnose a failing LibreLane PnR/signoff CI run.

Usage:
  /run-workflow Run .agents/workflows/pnr_triage.py with pr=100
  /run-workflow Run .agents/workflows/pnr_triage.py with run_id=... job_id=...
"""

phase("Profile CI Log")
profile = await agent(
    f"Fetch the failing LibreLane (`macro` or `gds`) CI job log for args={args!r} using `gh`. "
    f"Extract per-step durations (flag any step >10 min), `RSZ-0032` hold buffer count, "
    f"`RSZ-0038` repair buffer counts, final `DPL-0009` utilization, violated STA corners, "
    f"SPEF check violations, and exact failure message. Keep raw logs out of your output.",
    schema={
        "type": "object",
        "properties": {
            "job_url": {"type": "string"},
            "failed_step": {"type": "string"},
            "error_summary": {"type": "string"},
            "slowest_steps": {"type": "array", "items": {"type": "string"}},
            "hold_buffers_rsz0032": {"type": "integer"},
            "repair_buffers_rsz0038": {"type": "integer"},
            "final_util_pct": {"type": "number"},
            "violated_corners": {"type": "array", "items": {"type": "string"}},
            "spef_violations": {"type": "array", "items": {"type": "string"}},
        },
        "required": [
            "job_url",
            "failed_step",
            "error_summary",
            "slowest_steps",
            "hold_buffers_rsz0032",
            "final_util_pct",
        ],
    },
    role="Profile PnR Log",
    model="flash",
)
log("Profile:", profile)

phase("Root-Cause Diagnosis")
diagnosis = await agent(
    f"Following `.agents/rules/pnr-sdc.md`, diagnose this LibreLane failure profile:\n{profile}\n\n"
    f"Check clock/SDC/hold-buffer root causes FIRST (if hold_buffers_rsz0032 > 600, inspect "
    f"CTS tree depths and SDC `-edges` before touching density/slew knobs). Inspect the relevant "
    f"repo files (`ishikai/config.yaml`, `ishikai/megabytebeat_macro.sdc`, `src/clk_div.x`, "
    f"`src/chip.py`) and return a concrete, minimal repair plan (do NOT edit files).",
    schema={
        "type": "object",
        "properties": {
            "category": {
                "type": "string",
                "enum": ["clock_hold", "slew_margin", "spef_routing", "drc_lvs", "other"],
            },
            "root_cause": {"type": "string"},
            "recommended_edits": {"type": "array", "items": {"type": "string"}},
            "local_verification_cmds": {"type": "array", "items": {"type": "string"}},
        },
        "required": ["category", "root_cause", "recommended_edits", "local_verification_cmds"],
    },
    role="Diagnose Signoff Failure",
    model="pro",
)
log("Diagnosis:", diagnosis)
