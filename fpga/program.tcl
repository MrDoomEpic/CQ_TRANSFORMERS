# Program the FPGA over JTAG (volatile, lost on power cycle)
#   vivado -mode batch -source program.tcl -tclargs <bitfile>
set bit [lindex $argv 0]
open_hw_manager
connect_hw_server -allow_non_jtag
open_hw_target
set dev [lindex [get_hw_devices xc7a*] 0]
puts "Programming $dev ([get_property PART $dev]) with $bit"
current_hw_device $dev
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
close_hw_manager
