---
trigger: glob
globs: "src/**/*.py"
description: "GF180MCU Python analog macro generator, PDK/EDA helper, and verification rules."
---

# GF180MCU Analog Python Macro Rules

- **Strict module ownership**: Keep PDK constants/models in `gf180.py`, generic DRC/LVS/PEX/ngspice/SPEF helpers in `analog.py`, block builders/sweeps/SPEF checks in per-block modules or packages (`dac`, `adc`, and any new block), floorplan/config orchestration in `chip.py`, and tool checks in `tools.py`. Use module-prefixed imports rather than bare imports.
- **Pure builders, caller-owned I/O**: Layout, netlist, and verification helpers should return dataclasses/strings rather than performing hidden file writes or ad-hoc prints; keep CLI file writing, printing, and exit assertions in `main()`.
- **Split `build()` and `verify()` cleanly**: Keep generation and verification composable, and expose single-pass `build_and_verify()` called from `chip.py` (with `--skip-*` flags for dry runs) so CI never builds the same macro twice.
- **Signoff collaterals for every analog block**: Emit LEF `ANTENNAGATEAREA` / `ANTENNADIFFAREA` properties on custom macro pins, verify tool versions against LibreLane (`tools.py`), and cover PVT corners + Monte Carlo local mismatch σ (see `@.agents/workflows/analog_repair.py`).
- **Analog driver & comparator placement (`src/chip.py`)**: Pin analog comparator `u_cmp` and its driven `u_post` near each ADC bay, keep below-ladder `clkbuf_20` driver bays, and alternate top/bottom ladder pin assignments so mid-ladder bits cannot starve `u_term` past the 60 Ω SPEF budget.
