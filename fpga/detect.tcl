open_hw_manager
connect_hw_server -allow_non_jtag
open_hw_target
foreach d [get_hw_devices] { puts "DEVICE: $d PART: [get_property PART $d]" }
close_hw_manager
