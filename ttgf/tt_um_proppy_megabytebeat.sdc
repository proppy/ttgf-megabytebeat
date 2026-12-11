# Copyright 2026 Google LLC.
# SPDX-License-Identifier: Apache-2.0
#
# Timing constraints for TTGF26c 2x2 mixed-signal `tt_um_proppy_megabytebeat` (32.000 kHz = 31,250 ns).
# Pure single-cycle timing closure (zero multicycle path exceptions):
#   - Excludes passive analog inout ports `ua[*]` from digital delay/load/driving-cell checks.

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
set dig_inputs [get_ports {ui_in[*] uio_in[*] ena rst_n}]
set dig_outputs [get_ports {uo_out[*] uio_out[*] uio_oe[*]}]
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

# Analog pins ua[5:0] (4x ramp ADC sum_in, 2x R-2R DAC out) & unused ua[7:6] are non-timed.
set_false_path -from $ana_ports
set_false_path -to $ana_ports

set_clock_uncertainty $::env(CLOCK_UNCERTAINTY_CONSTRAINT) $clocks
set_clock_transition $::env(CLOCK_TRANSITION_CONSTRAINT) $clocks
set_timing_derate -early [expr 1.0 - $::env(TIME_DERATING_CONSTRAINT) / 100.0]
set_timing_derate -late  [expr 1.0 + $::env(TIME_DERATING_CONSTRAINT) / 100.0]

if { [info exists ::env(OPENLANE_SDC_IDEAL_CLOCKS)] && $::env(OPENLANE_SDC_IDEAL_CLOCKS) } {
    unset_propagated_clock [all_clocks]
} else {
    set_propagated_clock [all_clocks]
}

# Provide supply voltage to OpenROAD PSM when VSRC_LOC_FILES is set
# (LibreLane's irdrop.tcl omits set_pdnsim_net_voltage in that branch, causing PSM-0079 on VPWR/VGND).
if { [info exists ::env(LIB_VOLTAGE)] } {
    set_voltage $::env(LIB_VOLTAGE)
    if { [llength [info commands set_pdnsim_net_voltage]] } {
        set_pdnsim_net_voltage -net VPWR -voltage $::env(LIB_VOLTAGE)
        set_pdnsim_net_voltage -net VGND -voltage 0
    }
}
