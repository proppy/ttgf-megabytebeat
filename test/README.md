# Mixed-Signal Verification Suite (`test/`)

This directory contains the converged `pytest` + `cocotb` + `cocotbext-ams` + `ngspice` verification suite spanning both top-level targets:

- **`tt`**: Tiny Tapeout `tt_um_proppy_megabytebeat` (3.3 V, 5 tracks, 2 muxed R-2R DACs on `ua[5:4]`, 4 ramp ADCs on `ua[3:0]`, direct 32.000 kHz `clk`)
- **`ishikai`**: ISHI-KAI `megabytebeat_macro` (5.0 V, 24 tracks across Side A/B/Bonus + DMM, 8 simultaneous R-2R DACs on `ua[11:4]`, 4 ramp ADCs on `ua[3:0]`, 8.000 MHz `/250` `clk_div` + `u_icg`)

## Module Taxonomy & Pytest Markers

Markers registered in `pyproject.toml`: `cocotb`, `cocotb_extams`, `ngspice`, `gl` (dynamically attached when `GATES=yes`).

| Module | Markers | Scope |
| --- | --- | --- |
| `test_formulas.py`, `test_lef_antenna.py`, `test_monte_carlo.py` | *(none — pure Python)* | Fast unit tests (<1 s, no HDL/SPICE simulator) |
| `test_input_sync_cocotb.py` | `cocotb` | Shared `src/input_sync.v` 2-FF CDC & pulse-stretch unit tests |
| `test_top_cocotb.py` | `cocotb` (`gl` when `GATES=yes`) | Parametric `tt` & `ishikai` RTL, GL, and SDF GL: reset/standby, end-to-end mixed-signal sweep, transport controls, digital WAV verification |
| `test_top_cocotb_extams.py` | `cocotb`, `cocotb_extams` (`gl` when `GATES=yes`) | Parametric `tt` (3.3 V) & `ishikai` (5.0 V + optional `SPEF_FILE`) live `libngspice0` `cocotbext-ams`: mixed-signal end-to-end + VCD, DAC DC-vs-tran, DAC PVT, ADC PVT, AMS WAV |
| `test_tt_cocotb.py` | `cocotb` (`gl` when `GATES=yes`) | TT-only RTL/GL: Modes 5–7 characterization & `ui_in` 2-DAC mux |
| `test_ishikai_cocotb.py` | `cocotb` (`gl` when `GATES=yes`) | ISHI-KAI-only RTL/GL: `vdd_bb_hi_s`/`vss_lo_s` ties, `/250` `clk_div` + `u_icg` quiet/active/flush, 2-FF `side[1:0]` Side A/B/Bonus/DMM |
| `test_ishikai_ngspice.py` | `ngspice` | Closed-loop 5 V Eurorack padring + bondwire `ngspice` `d_cosim` suite |

## Common Commands

Pure-Python tests (no simulator required):

```sh
uv run pytest test/test_formulas.py test/test_lef_antenna.py test/test_monte_carlo.py -v
```

Digital RTL tests (Verilator; set `TT_CORE_RTL`, `ISHIKAI_CORE_RTL`, `ISHIKAI_CLK_DIV_RTL` if XLS RTL lives outside `src/`):

```sh
uv run pytest test/test_input_sync_cocotb.py test/test_top_cocotb.py test/test_tt_cocotb.py test/test_ishikai_cocotb.py -v
```

Live `cocotbext-ams` (`libngspice0`, requires `PDK_ROOT` pointing to the parent of `gf180mcuD`):

```sh
PDK_ROOT=~/.ciel AMS_NGSPICE=1 uv run pytest test/test_top_cocotb_extams.py -v
```

Gate-Level & SDF GL simulation:

```sh
# Tiny Tapeout Verilator GL + 3.3 V AMS (uses test/gate_level_netlist.v by default)
PDK_ROOT=~/.ciel GATES=yes SIM=verilator AMS_NGSPICE=1 uv run pytest test/test_top_cocotb.py test/test_tt_cocotb.py test/test_top_cocotb_extams.py -k tt -v

# ISHI-KAI 4-state Icarus SDF GL (worst-case max corner)
PDK_ROOT=~/.ciel GATES=yes SIM=icarus AMS_NGSPICE=0 \
  GL_NETLIST=ishikai/final/pnl/megabytebeat_macro.pnl.v \
  SDF_FILE=ishikai/final/sdf/max_ss_125C_4v50/megabytebeat_macro__max_ss_125C_4v50.sdf \
  SDF_TIMING=max \
  uv run pytest test/test_top_cocotb.py -k "ishikai and (reset or mixed_signal)" -v
```

## Tiny Tapeout `Makefile` Wrapper

`test/Makefile` delegates to the converged `pytest` suite for TT while preserving `SIM`, `GATES`, `SDF_FILE`, `SDF_TIMING`, `WAVES`, `AMS_NGSPICE`, `COCOTB_TEST_FILTER`, `results.xml`, and `clean`:

```sh
make -C test
make -C test GATES=yes SIM=verilator AMS_NGSPICE=1
make -C test clean
```
