set root [file normalize [file join [file dirname [info script]] ../..]]
set top  [lindex $argv 0]
set out  [file join $root build synth $top]
file mkdir $out

read_verilog [glob $root/hw/rtl/*.v]
synth_design -top $top -part xck26-sfvc784-2LV-c -mode out_of_context
create_clock -name clk -period 10.000 [get_ports clk]
report_utilization -file $out/utilization.rpt
report_timing_summary -file $out/timing.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
if {$wns eq ""} {
    puts "RESULT $top has no internal timing paths"
    exit 0
}
puts "RESULT $top WNS=$wns"
if {$wns < 0} { exit 1 }
