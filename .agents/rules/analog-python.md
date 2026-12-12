---
trigger: glob
globs: "adc/**/*.py, dac/**/*.py, stuff/**/*.py"
description: "GF180MCU Python analog macro generator, PDK/EDA helper, and verification rules."
---

# GF180MCU Analog Python Macro Rules

- **Strict module ownership**: Keep PDK constants/models in `stuff/gf180.py`, generic DRC/LVS/PEX/ngspice/SPEF helpers in `stuff/analog.py`, block builders/sweeps/SPEF checks in per-block packages (`dac/`, `adc/`, and any new block), target-agnostic LibreLane/PDN/VSRC/IR-drop/netlist utilities in `stuff/chip.py`, target-specific floorplans/configs in `ttgf/floorplan.py` and `ishikai/floorplan.py`, and tool checks in `stuff/tools.py`. Use package-qualified imports (`from stuff import ...`).
- **Pure builders, caller-owned I/O**: Layout, netlist, and verification helpers should return dataclasses/strings rather than performing hidden file writes or ad-hoc prints; keep CLI file writing, printing, and exit assertions in `main()`.
- **Split `build()` and `verify()` cleanly**: Keep generation and verification composable, and expose single-pass `build_and_verify()` called from target entrypoints (`python -m ttgf`, `python -m ishikai` via `stuff/chip.py`, with `--skip-*` flags for dry runs) so CI never builds the same macro twice.
- **Signoff collaterals for every analog block**: Emit LEF `ANTENNAGATEAREA` / `ANTENNADIFFAREA` properties on custom macro pins, verify tool versions against LibreLane (`python -m stuff.tools`), and cover PVT corners + Monte Carlo local mismatch σ (see `@.agents/workflows/analog_repair.py`).
