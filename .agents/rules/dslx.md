---
trigger: glob
globs: "**/*.x"
description: "DSLX and XLS proc/formula design, parameterization, codegen, and testing rules."
---

# DSLX & XLS Rules

- **Parameterize over copy-pasting**: Maintain one parametric proc/struct (`MegaBytebeat<N_TRACKS, ...>`, `AdcState<BITS: u32>`, `ClkDivDual<SUB_DIV, MAIN_DIV>`) with named constants/types (`N_TRACKS`, `TrackSel = uN[std::clog2(N_TRACKS)]`) instead of duplicated variants or magic literals (`u3:5`).
- **Modern DSLX idioms**: Use `#![feature(explicit_state_access)]` proc syntax, `struct` + `impl` for state methods and per-formula constants/LUTs, exhaustive `enum`s (`Track : u5`, `Side : u2`) instead of raw integers with `_ =>`, and bit-slice width syntax (`t[8+:u24]`).
- **Pure formulas & clean proc boundaries**: Keep formula math pure on domain parameters (LUT/mode selection inline at call site; model debug/DMM modes as extra track formulas rather than ad-hoc flags). Never expose unconnected channels, and do not spawn wrapper procs with dead internal channels (`codegen_main` fails with `Channel ... has no fifo config` — extract shared logic into `State::step` so each top-level proc is direct).
- **Watch Verilator GL scope-name length**: Deeply nested spawned sub-procs lengthen escaped GL instance names beyond Verilator 5.x's 128-char `_____Vhsh...` hash threshold and can collide identical macro instances during VPI discovery.
- **Clean tests & diffs**: Write one `#[test] proc` (or `#[test] fn`) per scenario, test pure helpers (`samples`, `advance_t`) alongside procs, do not relocate untouched tests in diffs, and update comments whenever changing idioms (`unroll_for!` → `array_slice`).
- **XLS toolchain bumps**: Keep identical codegen flags across workflows and verify changelog + `opt_main` IR, generated SV, and CI Yosys/PnR area before/after (see `@.agents/workflows/xls_upgrade.py`).
