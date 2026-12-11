---
trigger: glob
globs: "**/*.x"
description: "DSLX and XLS proc/formula design, parameterization, codegen, and testing rules."
---

# DSLX & XLS Rules

- **Keep shared blocks target-agnostic**: Parameterize building blocks (`bytebeat`, `adc_ramp`, `dac`, and `ishikai/clk_div.x`) on domain parameters (`BITS`, `N_DAC`, `SUB_DIV`, `MAIN_DIV`) with named constants/types (`TrackSel = uN[std::clog2(N_TRACKS)]`) instead of copy-pasting variants, magic literals, or leaking target-only modes (`DEBUG_MODE`, `Side`, `adc_mode`) into shared procs.
- **Modern DSLX idioms**: Use `#![feature(explicit_state_access)]` proc syntax, `struct` + `impl` for state methods and per-formula LUTs, exhaustive `enum`s instead of raw integers with `_ =>`, and bit-slice width syntax (`t[8+:u24]`).
- **Pure formulas & clean proc boundaries**: Keep formula math pure on domain parameters. Wrapper procs are fine as units of composition as long as every channel has a real producer and consumer (never pass unused channels into a proc; use XLS's `--fifo_module` / `--materialize_internal_fifos` for same-clock child procs).
- **Granular tests**: Write one `#[test] proc` or `#[test] fn` per scenario and test pure helpers alongside procs.
- **XLS toolchain bumps**: Keep identical codegen flags across workflows and verify changelog, `opt_main` IR, generated SV, and IR-JIT parity before bumping (see `@.agents/workflows/xls_upgrade.py`).
