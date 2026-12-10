---
trigger: glob
globs: "ishikai/**, src/config.json"
description: "LibreLane/OpenROAD PnR configs, multi-clock ICG SDC constraints, placement, and signoff debugging rules."
---

# LibreLane PnR, SDC & Signoff Rules

- **Stagger harmonic ICG domains across unbalanced CTS trees**: Never fire coincident ticks for two ICG domains derived from one master clock (`SUB_DIV` and `SUB_DIV * MAIN_DIV`) when their CTS depths differ (creates 0 ns hold windows → 1,500+ hold buffers and 40–60+ min `ResizerTimingPostCTS` blowups). Stagger the slower tick to `SUB_DIV / 2` and guard it with automated SDC↔RTL contract + waveform tests checking harmonic ratio, edge-offset parity, `rst == 1` flush safety, and non-overlap.
- **Profile PnR logs before tuning knobs**: On slowdowns or slew/SPEF failures, inspect per-step timestamps and `RSZ-0032` (hold buffers) / `RSZ-0038` (repair buffers) counts first (see `@.agents/workflows/pnr_triage.py`). Never bump `PL_TARGET_DENSITY_PCT` or repair margins on top of an undiagnosed hold-buffer blowup (clumps stdcells, worsens detours, and trips analog SPEF `term_drv R` limits).
- **Gate on structured `metrics.json`**: Never regex-parse STA text reports when LibreLane's `metrics.json` reports exact `design__max_slew_violation__count`, `design__max_cap_violation__count`, DRC, LVS, Setup, and Hold across all corners.
- **GF180MCU / OpenROAD invariants**:
  - Size against slow `DEFAULT_CORNER` (`nom_ss_125C_4v50` / `nom_ss_125C_3v30`).
  - Never match `u_icg` in `RSZ_DONT_TOUCH_RX` (`(* keep *)` already protects it in Yosys; `dont_touch` blocks buffering `u_icg/E`).
  - Pin both analog comparator `u_cmp` and its driven `u_post` inverter near the macro bay; keep below-ladder driver bays for low `term_drv R`.
  - Keep `/// sta-blackbox` Verilog models in standalone `.v` files (file-scoped in OpenROAD).
  - Comment non-obvious config overrides (`meta.substituting_steps`, `EXTRA_EXCLUDED_CELLS`, `LAYERS_RC` units, `MAX_CAPACITANCE_CONSTRAINT`), and keep unrelated placement fixes in separate PRs.
