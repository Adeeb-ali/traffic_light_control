set_property PACKAGE_PIN A12 [get_ports fan_en_b]
set_property IOSTANDARD LVCMOS33 [get_ports fan_en_b]
set_property SLEW SLOW [get_ports fan_en_b]
set_property DRIVE 4 [get_ports fan_en_b]

set_property PACKAGE_PIN H12 [get_ports radar_rxd]
set_property IOSTANDARD LVCMOS33 [get_ports radar_rxd]
set_property PULLTYPE PULLUP [get_ports radar_rxd]
set_false_path -from [get_ports radar_rxd]
set_false_path -to [get_ports fan_en_b]

set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
