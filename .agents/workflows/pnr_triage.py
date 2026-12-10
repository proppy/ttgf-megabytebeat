"""Dynamic Workflow: profile and diagnose a failing LibreLane PnR/signoff CI run.

Usage:
  /run-workflow Run .agents/workflows/pnr_triage.py with pr=100
  /run-workflow Run .agents/workflows/pnr_triage.py with job_id=149214731917
"""

from datetime import datetime
import json
import re
import subprocess


def _gh(*cmd: str) -> str:
    res = subprocess.run(["gh", *cmd], capture_output=True, text=True, check=True)
    return res.stdout


def _resolve_job() -> tuple[str, str]:
    job_id = str(args.get("job_id", "")).strip()
    if job_id:
        return job_id, f"job:{job_id}"
    pr = str(args.get("pr", "")).strip()
    if pr:
        checks = json.loads(_gh("pr", "checks", pr, "--json", "name,state,link"))
        # Prefer failing macro/gds jobs; fall back to any macro/gds job.
        for wanted in ("FAILURE", "FAIL", ""):
            for c in checks:
                name = c.get("name", "")
                if name not in ("macro", "gds"):
                    continue
                if wanted and wanted not in c.get("state", "").upper():
                    continue
                m = re.search(r"/job/(\d+)", c.get("link", ""))
                if m:
                    return m.group(1), c["link"]
    run_id = str(args.get("run_id", "")).strip()
    if run_id:
        data = json.loads(_gh("run", "view", run_id, "--json", "jobs"))
        for j in data.get("jobs", []):
            if j.get("name") in ("macro", "gds"):
                return str(j["databaseId"]), j.get("url", f"run:{run_id}")
    raise ValueError(f"Could not resolve a macro/gds job from args={args!r}")


def _parse_ts(line: str) -> datetime | None:
    m = re.search(r"(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2})\.\d+Z", line)
    if not m:
        return None
    return datetime.fromisoformat(m.group(1))


def _profile_log(job_id: str, job_url: str) -> dict:
    raw = _gh("run", "view", "--job", job_id, "--log")
    lines = raw.splitlines()

    step_starts: list[tuple[str, datetime]] = []
    hold_bufs = 0
    repair_bufs = 0
    final_util = None
    violated_corners: set[str] = set()
    spef_violations: list[str] = []
    error_lines: list[str] = []

    for line in lines:
        ts = _parse_ts(line)
        if m := re.search(r"Running '([^']+)'", line):
            if ts is not None:
                step_starts.append((m.group(1), ts))
        if m := re.search(r"\[INFO RSZ-0032\] Inserted (\d+) hold buffers", line):
            hold_bufs = max(hold_bufs, int(m.group(1)))
        if m := re.search(r"\[INFO RSZ-0038\] Inserted (\d+) buffers", line):
            repair_bufs += int(m.group(1))
        if m := re.search(r"\[INFO DPL-0009\].*?(\d+\.\d+)%", line):
            final_util = float(m.group(1))
        if "max_slew" in line.lower() or "max_cap" in line.lower() or "VIOLATED" in line:
            if m := re.search(r"((?:nom|min|max)_[a-z]{2}_n?\d+C_\dv\d+)", line):
                violated_corners.add(m.group(1))
        if "SPEF" in line and ("FAIL" in line or "violation" in line.lower() or "Ohm" in line):
            if "FAIL" in line or "violation" in line.lower():
                spef_violations.append(line[-200:])
        if re.search(r"\[ERROR|##\[error\]|Traceback|AssertionError|VIOLATION", line):
            error_lines.append(line[-200:])

    durations: list[tuple[float, str]] = []
    for i, (name, start) in enumerate(step_starts):
        end = step_starts[i + 1][1] if i + 1 < len(step_starts) else (_parse_ts(lines[-1]) or start)
        durations.append(((end - start).total_seconds(), name))
    durations.sort(reverse=True)
    slowest = [f"{name}: {sec / 60:.1f}m" for sec, name in durations[:6]]

    return {
        "job_url": job_url,
        "failed_step": step_starts[-1][0] if step_starts else "unknown",
        "slowest_steps": slowest,
        "hold_buffers_rsz0032": hold_bufs,
        "repair_buffers_rsz0038": repair_bufs,
        "final_util_pct": final_util,
        "violated_corners": sorted(violated_corners),
        "spef_violations": spef_violations[:10],
        "error_tail": error_lines[-15:],
    }


phase("Deterministic CI Log Profile")
job_id, job_url = _resolve_job()
profile = _profile_log(job_id, job_url)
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
