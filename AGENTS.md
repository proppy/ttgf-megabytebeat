# ttgf-megabytebeat

Mixed-signal GF180MCU bytebeat synthesizer organized by block (`adc/`, `dac/`, `bytebeat/`, shared substrate `stuff/` incl. `input_sync.v` & zero-FF `xls_fifo_wrapper.v`) with two tapeout targets:
- **Tiny Tapeout (`ttgf/`, `src -> ttgf` symlink, `gds.yaml`)**: 2×2 analog tile, 3.3 V (`gf180mcu_fd_sc_mcu7t5v0` / `gf180mcu_3v3` XLS model), 5 tracks, 2× 8-bit R-2R DACs, 4× self-contained `sc_adc_ramp_1ch_4b` ramp ADCs, `stuff/input_sync.v` 2-FF CDC on transport/pico inputs (taped-out revision is tagged; `src -> ttgf` symlink is required by TT precheck/docs).
- **ISHI-KAI (`ishikai/`, `ishikai.yaml`)**: 0.5×1 macro (`megabytebeat_macro`), 5.0 V `VDD_BB` (`gf180mcu_5v0` XLS model), 24 tracks across 4 LP banks, 8× simultaneous 8-bit R-2R DACs, 4× `sc_adc_ramp_1ch_4b` + 4× `sc_adc_ramp_1ch_8b` ramp ADCs, `ishikai/clk_div.x` 8.000 MHz `/25` & `/250` ICG divider, `grain_up`/`grain_down` variable grain-size control, `stuff/input_sync.v` CDC.

## Repo-wide invariants
- **Hand-written HDL only**: Never generate `.x` or top-level `.v`/`.sv` wrappers from Python — refactor existing DSLX/Verilog directly. Python is strictly for analog macro generators, PDK/EDA wrappers, PnR config orchestration, and verification.
- **Local checks**: `uv run ruff check && uv run ruff format --check` and `uv run pytest` (or per-block `uv run python -m <block>`).
- **Rules**: glob-scoped guardrails live in `.agents/rules/*.md`.
- **Dynamic Workflows (`/run-workflow`)**:
  - `@.agents/workflows/xls_upgrade.py`: benchmark old vs. new `proppy/xls` across TT, ISHI-KAI, `ClkDiv250`, and `AdcRamp8b` + changelog + IR-JIT check.
  - `@.agents/workflows/pnr_triage.py`: profile failing LibreLane CI step timings, `RSZ-0032`/`RSZ-0038` counts, corners, and SPEF before tuning knobs.
  - `@.agents/workflows/analog_repair.py`: parallel DRC/LVS/PEX, PVT/MC, and SPEF characterization + repair plan for GF180MCU analog macros.
