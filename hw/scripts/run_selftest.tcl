set failures 0

proc snapshot {} {
    global vio
    refresh_hw_vio $vio
    set result {}
    foreach p [get_hw_probes -of_objects $vio -filter {TYPE == vio_input}] {
        set bits [get_property INPUT_VALUE $p]
        dict set result [lindex [split [get_property NAME $p] /] end] $bits
    }
    return $result
}

proc value {snap name} {
    foreach key [dict keys $snap] {
        if {[string match "$name*" $key]} { return [expr 0x[dict get $snap $key]] }
    }
    error "probe $name not found in [dict keys $snap]"
}

proc control {bits} {
    global vio
    set p [get_hw_probes -of_objects $vio -filter {TYPE == vio_output}]
    set_property OUTPUT_VALUE [format %02X $bits] $p
    commit_hw_vio $p
}

proc check {name ok detail} {
    global failures
    if {!$ok} { incr failures }
    puts "RESULT [expr {$ok ? {PASS} : {FAIL}}] $name: $detail"
}

proc summary {s} {
    set text {}
    foreach n {frames_ok frames_bad passes_bad walk_count conflicts bad_steps interlock_fault} {
        lappend text "$n=[value $s $n]"
    }
    return [join $text " "]
}

proc clean {s} {
    foreach n {frames_bad passes_bad conflicts bad_steps interlock_fault} {
        if {[value $s $n] != 0} { return 0 }
    }
    return [expr {[value $s frames_ok] > 0}]
}

open_hw_manager
connect_hw_server
open_hw_target
set dev [lindex [get_hw_devices xck26*] 0]
current_hw_device $dev
set_property PROGRAM.FILE kv260_selftest.bit $dev
set_property PROBES.FILE kv260_selftest.ltx $dev
set_property FULL_PROBES.FILE kv260_selftest.ltx $dev
program_hw_devices $dev
refresh_hw_device $dev
set vio [lindex [get_hw_vios -of_objects $dev] 0]
foreach p [get_hw_probes -of_objects $vio -filter {TYPE == vio_input}] {
    set_property INPUT_VALUE_RADIX HEX $p
}
set_property OUTPUT_VALUE_RADIX HEX [get_hw_probes -of_objects $vio -filter {TYPE == vio_output}]

control 0x01
control 0x00
set t0 [clock milliseconds]
set a [snapshot]
after 20000
set b [snapshot]
set wall [expr {[clock milliseconds] - $t0}]
set ticks [expr {[value $b ms_count] - [value $a ms_count]}]
puts "RESULT INFO clock: about [format %.1f [expr {50.0 * $ticks / $wall}]] MHz (nominal 50)"
check "normal speed" [expr {[clean $b] && $ticks > 0}] [summary $b]

control 0x02
after 15000
set c [snapshot]
check "fast traffic" [expr {[clean $c] && [value $c walk_count] > 100}] [summary $c]

control 0x06
control 0x02
after 1000
set d [snapshot]
check "forced conflict" [expr {[value $d interlock_fault] == 1 && [value $d conflicts] == 0 && [value $d bad_steps] == 0 && [value $d frames_bad] == 0}] [summary $d]
control 0x0A
control 0x02
after 1000
set e [snapshot]
check "fault reset" [expr {[value $e interlock_fault] == 0 && [value $e walk_count] > [value $d walk_count] && [clean $e]}] [summary $e]

control 0x12
after 1000
set f [snapshot]
check "corrupted data detected" [expr {[value $f frames_bad] > 0}] [summary $f]

control 0x01
control 0x00
after 3000
set g [snapshot]
check "clean restart" [clean $g] [summary $g]

close_hw_target
disconnect_hw_server
puts "RESULT [expr {$failures ? {FAIL} : {PASS}}] selftest: $failures failures"
exit [expr {$failures != 0}]
