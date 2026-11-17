# Out-of-context synthesis + implementation of fir_symmetric on Artix-7.
#
#   vivado -mode batch -source scripts/synth.tcl                 ;# 4.0 ns (250 MHz) target
#   vivado -mode batch -source scripts/synth.tcl -tclargs 3.0    ;# custom clock period
#
# Reports land in build/synth/.

set root   [file normalize [file join [file dirname [info script]] ..]]
set part   xc7a100tcsg324-1
set period [expr {$argc > 0 ? [lindex $argv 0] : 4.0}]
set out    [file join $root build synth]
file mkdir $out

read_verilog -sv [list \
  [file join $root rtl fir_coeffs_pkg.sv] \
  [file join $root rtl fir_symmetric.sv]]

synth_design -top fir_symmetric -part $part -mode out_of_context
create_clock -name clk -period $period [get_ports clk]

opt_design
place_design
phys_opt_design
route_design

file mkdir $out
report_utilization    -file [file join $out utilization.rpt]
report_timing_summary -file [file join $out timing.rpt]
report_power          -file [file join $out power.rpt]

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set fmax [expr {1000.0 / ($period - $wns)}]
puts [format "RESULT: period=%.2f ns  WNS=%.3f ns  Fmax~%.1f MHz" $period $wns $fmax]
puts "DSP48E1: [llength [get_cells -hier -filter {REF_NAME == DSP48E1}]]"
puts "LUTs:    [llength [get_cells -hier -filter {REF_NAME =~ LUT*}]]"
puts "FFs:     [llength [get_cells -hier -filter {REF_NAME =~ FD*}]]"
