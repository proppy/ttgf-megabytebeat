---
trigger: glob
globs: "test/**, .github/workflows/*.yaml"
description: "HDL testbench wiring, cocotb/SDF/AMS/WAV test organization, and CI workflow rules."
---

# HDL Testbench & CI Workflow Rules

- **Keep `tb*.v` dumb wiring in real `.v` files**: Never inline Verilog strings inside `.py`, and never write file/string parsers in Verilog when Python launches the sim. Validate inputs (SDF, SPEF, paths) in Python (`test/runner.py`), keeping `tb*.v` to port wiring + minimal `$value$plusargs` / `$sdf_annotate`. Treat any procedural/`ifdef` block > ~15 lines in a TB wrapper as a red flag.
- **Organize tests by scope + tool**: Use tool-suffixed parametric suites across variants (`test_*_cocotb.py`, `test_*_cocotb_extams.py`, `test_*_ngspice.py`, `test_wav_*.py`); reserve variant-suffixed files for variant-specific behavior. Split distinct scenarios into separate pytest/`@cocotb.test()` functions and memoize expensive simulator setups (`ngspice d_cosim`).
- **Reuse real RTL & canonical golden**: Resolve prebuilt RTL via `_resolve_rtl` (no mock digital cores) and verify lowering integrity (`model ↔ ir-jit`, `rtl`, `gl`, `ams`, `spice`) against canonical `test/formulas.py`.
- **CI job placement**: Run heavy post-PnR AMS, SDF GL, and SPICE checks in the target integration workflow (`gds.yaml` / `ishikai.yaml`) instead of duplicating them in `test.yaml`.
