# SPDX-FileCopyrightText: © 2026 GNSS AFE + megabytebeat Authors
# SPDX-License-Identifier: Apache-2.0
#
# Timing constraints for ISHI-KAI 5.0 V VDD_BB `megabytebeat_macro`
# (8.000 MHz external clk, /250 clock-gated via u_icg to 32.000 kHz gclk -> 2.000 kHz ADC refresh,
#  /4 = 8000.000 Hz exact DAC audio, 4x ADC + 8x simultaneous DAC + 2-bit side selector).
# Excludes passive analog inout ports `ua[11:0]` from digital delay/load/driving-cell checks.
# Keeps u_clk_div, ena_q, and u_icg/E strictly at 1-cycle (125 ns) while constraining u_megabytebeat
# registers on u_icg/Q as an exact generated clock `gclk` (-edges {1 2 501} -> 31.25 us).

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
set dig_inputs [get_ports {ena rst_n step_in step_mode t_reset side[*]}]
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

# Analog pins ua[11:0] (4x passive ramp ADC sum_in + 8x passive R-2R DAC out) are non-timed.
set_false_path -from $ana_ports
set_false_path -to $ana_ports

# u_megabytebeat is physically clocked by u_icg/Q (gclk = 1 clk pulse per 250 cycles = 32.000 kHz).
# Modeling gclk as an exact generated clock (-edges {1 2 501}) applies the 31.25 us period by
# netlist topology with zero wildcard matching, keeping u_clk_div, ena_q, and u_icg/E at 125 ns.
create_generated_clock -name gclk \
    -source [get_ports clk] \
    -edges {1 2 501} \
    [get_pins u_icg/Q]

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
