---
trigger: glob
globs: "test/**, .github/workflows/*.yaml"
description: "HDL testbench wiring, cocotb/SDF/AMS/WAV test organization, and CI workflow rules."
---

# HDL Testbench & CI Workflow Rules

- **Keep `tb*.v` dumb wiring in real `.v` files**: Never inline Verilog strings inside `.py`, and never write file/string parsers (`$fgetc`, comment strippers, header scanners) in Verilog when Python launches the sim. Validate inputs (SDF `(DELAYFILE` header for Icarus 12.0, SPEF, paths) once in Python (`test/runner.py`), keeping `tb*.v` to port wiring + minimal `$value$plusargs` / `$sdf_annotate`. Treat any procedural/`ifdef` block > ~15 lines in a TB wrapper as a red flag.
- **Delete obsolete workarounds during refactors**: When migrating from `Makefile`/shell to Python or adding a variant TB, audit legacy `ifdef` blocks and delete anything the new host layer already handles instead of copy-pasting it.
- **Organize tests by scope + tool**: Use tool-suffixed parametric suites across variants (`test_*_cocotb.py`, `test_*_cocotb_extams.py`, `test_*_ngspice.py`, `test_wav_*.py`); reserve variant-suffixed files for variant-specific behavior. Split distinct scenarios into separate pytest/`@cocotb.test()` functions; prefer async context-manager harnesses over lambda runners, and memoize expensive simulator setups (`ngspice d_cosim`).
- **Reuse real RTL & avoid duplicate glue**: Resolve prebuilt RTL via `_resolve_rtl` (no mock digital cores), avoid standalone scripts (`scripts/render_previews.py`) or grab-bag helpers (`sim_utils.py`), and verify lowering integrity (`model ↔ ir-jit` via bundled `libxls.so`, `rtl`, `gl`, `ams`) against canonical `test/formulas.py`.
- **Coverage & CI discipline**: Never silently drop existing test checks (mid-frame/windowed/bit-exact diffs) during refactors. Run top-integration AMS/SDF GL/SPICE checks in the target integration workflow (`gds.yaml` / `ishikai.yaml`) instead of duplicating them in `test.yaml`.
