set_property PACKAGE_PIN A12 [get_ports fan_en_b]
set_property IOSTANDARD LVCMOS33 [get_ports fan_en_b]
set_property SLEW SLOW [get_ports fan_en_b]
set_property DRIVE 4 [get_ports fan_en_b]

create_clock -name cfgmclk -period 15.000 [get_pins u_startup/CFGMCLK]
set_false_path -to [get_cells {ctrl_meta_reg[*]}]

set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
