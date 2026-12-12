# SPDX-FileCopyrightText: © 2026 GNSS AFE + megabytebeat Authors
# SPDX-License-Identifier: Apache-2.0
#
# Timing constraints for ISHI-KAI 5.0 V VDD_BB `megabytebeat_macro`
# (8.000 MHz external clk, /25 clock-gated via u_icg_adc to 320.000 kHz gclk_adc -> 1.250 kHz
#  8-bit ADC refresh; /250 clock-gated via u_icg to 32.000 kHz gclk -> 2.000 kHz 4-bit ADC refresh,
#  /4 = 8000.000 Hz exact DAC audio, 4x 4-bit + 4x 8-bit ADC + 8x simultaneous DAC + side[1:0] +
#  adc_mode[1:0] + grain_up/grain_down).
# Excludes passive analog inout ports `ua[15:0]` from digital delay/load/driving-cell checks.
# Keeps u_clk_div, rst_n_s0/s1, ena_s0/s1, ena_q, and u_icg*/E strictly at 1-cycle (125 ns) while constraining registers on
# u_icg/Q (`gclk`, -edges {27 28 527} -> 31.25 us, half-phase staggered) and u_icg_adc/Q (`gclk_adc`, -edges {1 2 51} -> 3.125 us).

create_clock [get_ports clk] -name clk -period $::env(CLOCK_PERIOD)

set input_delay_value [expr $::env(CLOCK_PERIOD) * $::env(IO_DELAY_CONSTRAINT) / 100.0]
set output_delay_value [expr $::env(CLOCK_PERIOD) * $::env(IO_DELAY_CONSTRAINT) / 100.0]
puts "\[INFO\] Setting input/output delay to: $input_delay_value / $output_delay_value"

set_max_fanout $::env(MAX_FANOUT_CONSTRAINT) [current_design]
if { [info exists ::env(MAX_TRANSITION_CONSTRAINT)] } {
    set_max_transition $::env(MAX_TRANSITION_CONSTRAINT) [current_design]
}
if { [info exists ::env(MAX_CAPACITANCE_CONSTRAINT)] } {
    set_max_capacitance $::env(MAX_CAPACITANCE_CONSTRAINT) [current_design]
}

set clocks [get_clocks clk]
set dig_inputs [get_ports {ena rst_n step_in step_mode t_reset grain_up grain_down side[*] adc_mode[*]}]
set dig_outputs [get_ports {vdd_bb_hi_s vss_lo_s}]
set ana_ports [get_ports {ua[*]}]

set_input_delay $input_delay_value -clock $clocks $dig_inputs
set_output_delay $output_delay_value -clock $clocks $dig_outputs

set_driving_cell \
    -lib_cell [lindex [split $::env(SYNTH_DRIVING_CELL) "/"] 0] \
    -pin [lindex [split $::env(SYNTH_DRIVING_CELL) "/"] 1] \
    $dig_inputs

if { ![info exists ::env(SYNTH_CLK_DRIVING_CELL)] } {
    set ::env(SYNTH_CLK_DRIVING_CELL) $::env(SYNTH_DRIVING_CELL)
}
set_driving_cell \
    -lib_cell [lindex [split $::env(SYNTH_CLK_DRIVING_CELL) "/"] 0] \
    -pin [lindex [split $::env(SYNTH_CLK_DRIVING_CELL) "/"] 1] \
    [get_ports clk]

set cap_load [expr $::env(OUTPUT_CAP_LOAD) / 1000.0]
puts "\[INFO\] Setting digital output load to: $cap_load"
set_load $cap_load $dig_outputs

# Analog pins ua[15:0] (4x 4-bit + 4x 8-bit passive ramp ADC sum_in + 8x passive R-2R DAC out) are non-timed.
set_false_path -from $ana_ports
set_false_path -to $ana_ports

# u_megabytebeat and input_sync are clocked by u_icg/Q (gclk = 1 clk pulse per 250 cycles = 32.000 kHz).
# u_adc_ramp_8b is clocked by u_icg_adc/Q (gclk_adc = 1 clk pulse per 25 cycles = 320.000 kHz).
# In `ishikai/clk_div.x`, `tick_adc` fires at `sub_cnt == 24` and `tick_en` fires at `sub_cnt == 12`
# (`main_cnt == 9`), permanently locking `gclk` 13 master cycles (1.625 us) after `gclk_adc` and
# 12 master cycles (1.500 us) before the next `gclk_adc` (zero phase drift because 250 = 10 * 25).
# Modeling both as exact half-phase staggered harmonic generated clocks (`-edges {1 2 51}` and
# `-edges {27 28 527}`) gives >= 1.50 us setup AND hold margin in both directions across the two
# unbalanced ICG clock trees while keeping u_clk_div, rst_n_s0/s1, ena_s0/s1, ena_q, and u_icg*/E at 125 ns.
# (During reset/disable flush `(~rst_n_s1) | (ena_q & ~ena_s1)` both ICGs pulse together while `rst == 1`,
# which overrides all data paths synchronously.)
create_generated_clock -name gclk \
    -source [get_ports clk] \
    -edges {27 28 527} \
    [get_pins u_icg/Q]

create_generated_clock -name gclk_adc \
    -source [get_ports clk] \
    -edges {1 2 51} \
    [get_pins u_icg_adc/Q]

set all_clks [all_clocks]
set_clock_uncertainty $::env(CLOCK_UNCERTAINTY_CONSTRAINT) $all_clks
set_clock_transition $::env(CLOCK_TRANSITION_CONSTRAINT) $all_clks
set_timing_derate -early [expr 1.0 - $::env(TIME_DERATING_CONSTRAINT) / 100.0]
set_timing_derate -late  [expr 1.0 + $::env(TIME_DERATING_CONSTRAINT) / 100.0]

if { [info exists ::env(OPENLANE_SDC_IDEAL_CLOCKS)] && $::env(OPENLANE_SDC_IDEAL_CLOCKS) } {
    unset_propagated_clock [all_clocks]
} else {
    set_propagated_clock [all_clocks]
}

# Provide supply voltage to OpenROAD PSM when VSRC_LOC_FILES is set
# (LibreLane's irdrop.tcl omits set_pdnsim_net_voltage in that branch, causing PSM-0079 on VDD_BB/VSS).
if { [info exists ::env(LIB_VOLTAGE)] } {
    set_voltage $::env(LIB_VOLTAGE)
    if { [llength [info commands set_pdnsim_net_voltage]] } {
        set_pdnsim_net_voltage -net VDD_BB -voltage $::env(LIB_VOLTAGE)
        set_pdnsim_net_voltage -net VSS -voltage 0
    }
}
