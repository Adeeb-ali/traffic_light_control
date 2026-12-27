set_param general.maxThreads 8
set root [file normalize [file join [file dirname [info script]] ../..]]
set part xck26-sfvc784-2LV-c

create_project -in_memory -part $part
read_verilog [concat [glob $root/hw/rtl/*.v] [glob $root/hw/board/*.v]]
read_xdc $root/hw/board/kv260_selftest.xdc
read_mem [list selftest_stimulus.mem selftest_expected.mem]

create_ip -name vio -vendor xilinx.com -library ip -module_name vio_selftest -dir .
set widths {32 32 32 16 32 32 16 16 13}
set cfg [list CONFIG.C_NUM_PROBE_IN [llength $widths] CONFIG.C_NUM_PROBE_OUT 1 \
    CONFIG.C_PROBE_OUT0_WIDTH 5]
set i 0
foreach w $widths {
    lappend cfg CONFIG.C_PROBE_IN${i}_WIDTH $w
    incr i
}
set_property -dict $cfg [get_ips vio_selftest]
generate_target all [get_ips vio_selftest]
synth_ip [get_ips vio_selftest]

lassign [read [set f [open selftest_params.txt]]] events frames errors
close $f
synth_design -top kv260_selftest_top -part $part \
    -generic NUM_EVENTS=$events -generic NUM_FRAMES=$frames -generic NUM_ERRORS=$errors
opt_design
place_design
route_design

report_utilization -file utilization.rpt
report_timing_summary -file timing.rpt
report_drc -file drc.rpt
set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
puts "RESULT WNS=$wns WHS=$whs"
if {$wns < 0 || $whs < 0} { exit 1 }

write_debug_probes -force kv260_selftest.ltx
write_bitstream -force kv260_selftest.bit
puts "RESULT bitstream written"
