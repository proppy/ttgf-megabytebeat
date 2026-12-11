---
trigger: glob
globs: "**/*.x"
description: "DSLX and XLS proc/formula design, parameterization, codegen, and testing rules."
---

# DSLX & XLS Rules

- **Keep shared blocks target-agnostic**: Keep building blocks (`bytebeat`, `adc_ramp`, `dac`, `clk_div`) parametric on domain parameters (`BITS`, `N_DAC`, `SUB_DIV`, `MAIN_DIV`) with named constants/types (`TrackSel = uN[std::clog2(N_TRACKS)]`) instead of copy-pasting variants, magic literals (`u3:5`), or leaking target-only modes (`DEBUG_MODE`, `Side`, `adc_mode`) into a shared mega-proc.
- **Modern DSLX idioms**: Use `#![feature(explicit_state_access)]` proc syntax, `struct` + `impl` for state methods and per-formula constants/LUTs, exhaustive `enum`s (`Track : u5`, `Side : u2`) instead of raw integers with `_ =>`, and bit-slice width syntax (`t[8+:u24]`).
- **Pure formulas & clean proc boundaries**: Keep formula math pure on domain parameters (LUT/mode selection inline at call site; model debug/DMM modes as extra track formulas rather than ad-hoc flags). Wrapper procs are fine as units of composition as long as every channel has a real producer and consumer (never pass unused channels into a proc; use XLS's `--fifo_module` / `--materialize_internal_fifos` for real same-clock child procs).
- **Watch Verilator GL scope-name length**: Deeply nested spawned sub-procs lengthen escaped GL instance names beyond Verilator 5.x's 128-char `_____Vhsh...` hash threshold and can collide identical macro instances during VPI discovery.
- **Clean tests & diffs**: Write one `#[test] proc` (or `#[test] fn`) per scenario, test pure helpers (`samples`, `advance_t`) alongside procs, do not relocate untouched tests in diffs, and update comments whenever changing idioms (`unroll_for!` → `array_slice`).
- **XLS toolchain bumps**: Keep identical codegen flags across workflows and verify changelog + `opt_main` IR, generated SV, and CI Yosys/PnR area before/after (see `@.agents/workflows/xls_upgrade.py`).
