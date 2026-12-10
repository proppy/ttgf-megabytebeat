# ISHI会 `slot 0p5x1` Integration Target (`megabytebeat_macro`)

This directory maintains the standalone hardened mixed-signal `megabytebeat_macro` target
for ISHI会 `slot 0p5x1` integration directly from `src/` (single source of truth, zero duplicated RTL).

## Contract

- **Macro**: `megabytebeat_macro` (`960 × 960 µm`, dedicated `VDD_BB` / shared `VSS`, `8.000 MHz` external clock divided `/250` via `u_icg` to `32.000 kHz` core tick -> `2.000 kHz` ADC CV refresh and `/4 = 8000.000 Hz` exact DAC audio, `RT_MAX_LAYER: Metal4`, `60 µm` Metal4/Metal5 PDN pins, 4× passive `r2r_ladder_4bit_sum` ramp ADCs on `ua[3:0]` + 8× simultaneous passive `r2r_ladder_8bit` poly-resistor DACs on `ua[11:4]` with 2-bit `side[1:0]` bank selector for 24 tracks + DMM bring-up mode, repaired against `DEFAULT_CORNER: nom_ss_125C_4v50`)
- **Wrapper**: [`megabytebeat_macro.sv`](megabytebeat_macro.sv) divides `8.000 MHz` `/250` right at `clk` and gates `u_icg` (`gf180mcu_fd_sc_mcu7t5v0__icgtp_4`) to `32.000 kHz` (quiet by default when `ena == 0` with all 4 ADC and 8 DAC ladders clamped to `0 V`) so zero `8 MHz` edges reach XLS `megabytebeat` or the East R-2R DACs, 2-FF synchronizes the 3 South transport inputs (`step_in`, `step_mode`, `t_reset`) and 2 East bank-select inputs (`side[1:0]`) on `gclk` via [`src/input_sync.v`](../src/input_sync.v), and exposes `VDD_BB`-domain padring tie outputs (`vdd_bb_hi_s`, `vss_lo_s`).
- **Config / Pins / SDC / PDN**: [`config.yaml`](config.yaml), [`pin_order.cfg`](pin_order.cfg), [`megabytebeat_macro.sdc`](megabytebeat_macro.sdc), and [`pdn_cfg.tcl`](pdn_cfg.tcl) serve as the base config; [`src/chip.py`](../src/chip.py) programmatically builds/verifies the passive ADC & DAC macros, computes macro and tapcell-free `clkbuf_20` driver placements, and emits a self-contained drop-in `config.yaml` and hardened macro bundle for downstream chip integration.

## Automated CI Verification

[`.github/workflows/ishikai.yaml`](../.github/workflows/ishikai.yaml) runs on every push:

1. **`macro`**: compiles `ishikai/ishikai_megabytebeat.x` (`MegaBytebeatIshikai`) and `src/clk_div.x` (`ClkDiv250`) via Google XLS (`gf180mcu_5v0`, `32.000 kHz` core tick), runs pre-PnR RTL tests (`test/test_top_cocotb.py`, `test/test_ishikai_cocotb.py`, `test/test_wav_cocotb.py`), builds & verifies `gen/adc/r2r_ladder_4bit_sum` and `gen/dac/r2r_ladder_8bit` (DRC, LVS, PVT ngspice, Magic PEX), generates programmatic placements via [`src/chip.py`](../src/chip.py), hardens `megabytebeat_macro` with LibreLane (`gf180mcuD`), verifies post-PnR 4× ADC + 8× DAC SPEF parasitics, stages & validates the self-contained `ishikai-megabytebeat-macro` bundle (asserting zero DRC/LVS/XOR/Antenna/STA errors), and uploads both the drop-in bundle and post-PnR artifacts.
2. **Parallel post-PnR signoff (`gl_test`, `ams_test`, `cosim_test`)**: runs post-PnR Verilator GL (`megabytebeat_macro.nl.v`), 4-state Icarus GL & SDF GL (`megabytebeat_macro.pnl.v`, `max_ss_125C_4v50` & `min_ff_n40C_5v50`), post-PnR GL 5 V `cocotbext-ams` + 24-track WAV verification with extracted SPEF (`test/test_top_cocotb_extams.py`, `test/test_wav_cocotb_extams.py`), and closed-loop 8-DAC Eurorack SPICE co-simulation (`test/test_ishikai_ngspice.py`) in parallel.
