# ttgf-megabytebeat

Mixed-signal GF180MCU bytebeat synthesizer with two tapeout targets:
- **Tiny Tapeout (`src/`, `gds.yaml`)**: 2×2 analog tile, 3.3 V (`gf180mcu_fd_sc_mcu7t5v0` / `gf180mcu_3v3` XLS model), 5 tracks, 2× 8-bit R-2R DACs, 4× 4-bit ramp ADCs — **pinout & RTL frozen** unless explicitly changing TT.
- **ISHI-KAI (`ishikai/`, `ishikai.yaml`)**: 0.5×1 macro (`megabytebeat_macro`), 5.0 V `VDD_BB` (`gf180mcu_5v0` XLS model), 24 tracks across 4 LP banks, 8× simultaneous 8-bit R-2R DACs, 8.000 MHz divided via ICGs.

## Repo-wide invariants
- **Hand-written HDL only**: Never generate `.x` or top-level `.v`/`.sv` wrappers from Python — refactor existing DSLX/Verilog directly. Python under `src/` is strictly for analog macro generators, PDK/EDA wrappers, and PnR config orchestration.
- **Module ownership under `src/`**: `gf180.py` (PDK constants/models) · `analog.py` (generic DRC/LVS/PEX/ngspice/SPEF) · `r2r.py` (R-2R geometry/SPICE) · `dac.py` / `adc.py` (macro builders, PVT/MC, SPEF checks) · `chip.py` (floorplan/config) · `tools.py` (tool version checks).
- **Local checks**: `uv run ruff check src ishikai test && uv run ruff format --check src ishikai test` and `uv run pytest`.
- **Rules**: glob-scoped guardrails live in `.agents/rules/*.md`.
- **Dynamic Workflows (`/run-workflow`)**:
  - `@.agents/workflows/xls_upgrade.py`: benchmark old vs. new `proppy/xls` across TT, ISHI-KAI, and `ClkDiv250` + changelog + IR-JIT check.
  - `@.agents/workflows/pnr_triage.py`: profile failing LibreLane CI step timings, `RSZ-0032`/`RSZ-0038` counts, corners, and SPEF before tuning knobs.
  - `@.agents/workflows/analog_repair.py`: parallel DRC/LVS/PEX, PVT/MC, and SPEF characterization + repair plan for GF180MCU analog macros.
