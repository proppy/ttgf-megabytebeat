---
trigger: glob
globs: "**/test_*.py, **/tb*.v, **/*_tb.v, conftest.py, stuff/runner.py, stuff/harness.py, stuff/analog_model.py, stuff/wav.py, stuff/cosim.py, stuff/formal.py, stuff/*_cocotb*.py, .github/workflows/*.yaml, .github/actions/**/*.yml"
description: "HDL testbench wiring, cocotb/SDF/AMS/WAV test organization, and CI workflow rules."
---

# HDL Testbench & CI Workflow Rules

- **Keep `tb*.v` dumb wiring in real `.v` files**: Never inline Verilog strings inside `.py`, and never write file/string parsers in Verilog when Python launches the sim. Validate inputs (SDF, SPEF, paths) in Python (`stuff/runner.py`), keeping `tb*.v` to port wiring + minimal `$value$plusargs` / `$sdf_annotate`. Treat any procedural/`ifdef` block > ~15 lines in a TB wrapper as a red flag.
- **Organize tests by scope + tool**: Keep block-owned tests inside their block directory (`bytebeat/`, `stuff/`, `ttgf/`, `ishikai/`) and shared multi-target cocotb/WAV testbases in `stuff/*_cocotb*.py` instantiated per target (`ttgf/test_ttgf_cocotb*.py`, `ishikai/test_ishikai_cocotb*.py`), using tool-suffixed suites (`test_*_cocotb.py`, `test_*_cocotb_extams.py`, `test_*_ngspice.py`, `test_wav_*.py`). Split distinct scenarios into separate pytest/`@cocotb.test()` functions and memoize expensive simulator setups (`ngspice d_cosim`).
- **Reuse real RTL & canonical golden**: Resolve prebuilt RTL via `_resolve_rtl` (no mock digital cores) and verify lowering integrity (`model ↔ ir-jit`, `rtl`, `gl`, `ams`, `spice`) against canonical `bytebeat/formulas.py`.
- **CI job placement**: Run heavy post-PnR AMS, SDF GL, and SPICE checks in the path-scoped target workflow (`gds.yaml` / `ishikai.yaml`) and analog DRC/LVS/PEX/MC in per-block `adc.yaml` / `dac.yaml` instead of duplicating them in `bytebeat.yaml` / `stuff.yaml`.
