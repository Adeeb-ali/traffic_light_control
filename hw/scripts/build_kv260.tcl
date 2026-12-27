set root [file normalize [file join [file dirname [info script]] ../..]]
set_param general.maxThreads 8
set boards [file join $::env(XILINX_VIVADO) .. data xhub boards XilinxBoardStore boards Xilinx]
set_param board.repoPaths [file normalize $boards]

create_project -force nightcross project -part xck26-sfvc784-2LV-c
set_property board_part [lindex [lsort [get_board_parts *kv260_som:part0*]] end] [current_project]
puts "RESULT board [get_property board_part [current_project]]"
add_files [concat [glob $root/hw/rtl/*.v] $root/hw/board/uart_tx.v $root/hw/kv260/nightcross_axi.v]
add_files -fileset constrs_1 $root/hw/kv260/kv260_system.xdc
update_compile_order -fileset sources_1

create_bd_design system
set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e ps]
apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset 1} $ps
set_property -dict [list \
    CONFIG.PSU__USE__M_AXI_GP0 1 CONFIG.PSU__USE__M_AXI_GP1 0 CONFIG.PSU__USE__M_AXI_GP2 0 \
    CONFIG.PSU__MAXIGP0__DATA_WIDTH 128 \
    CONFIG.PSU__FPGA_PL0_ENABLE 1 CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ 100] $ps

set nc  [create_bd_cell -type module -reference nightcross_axi nightcross]
set rst [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset reset]
set sc  [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi]
set_property -dict {CONFIG.NUM_SI 1 CONFIG.NUM_MI 1} $sc

connect_bd_net [get_bd_pins ps/pl_clk0] [get_bd_pins ps/maxihpm0_fpd_aclk] \
    [get_bd_pins reset/slowest_sync_clk] [get_bd_pins axi/aclk] [get_bd_pins nightcross/s_axi_aclk]
connect_bd_net [get_bd_pins ps/pl_resetn0] [get_bd_pins reset/ext_reset_in]
connect_bd_net [get_bd_pins reset/peripheral_aresetn] [get_bd_pins axi/aresetn] \
    [get_bd_pins nightcross/s_axi_aresetn]
connect_bd_intf_net [get_bd_intf_pins ps/M_AXI_HPM0_FPD] [get_bd_intf_pins axi/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi/M00_AXI] [get_bd_intf_pins nightcross/s_axi]
make_bd_pins_external -name radar_rxd [get_bd_pins nightcross/radar_rxd]
make_bd_pins_external -name fan_en_b  [get_bd_pins nightcross/fan_en_b]
assign_bd_address -offset 0xA0000000 -range 4K [get_bd_addr_segs nightcross/s_axi/reg0]
validate_bd_design
save_bd_design

make_wrapper -files [get_files system.bd] -top -import
set_property top system_wrapper [current_fileset]
set_property synth_checkpoint_mode None [get_files system.bd]
generate_target all [get_files system.bd]

synth_design -top system_wrapper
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
write_bitstream -force nightcross_kv260.bit
puts "RESULT bitstream written"
