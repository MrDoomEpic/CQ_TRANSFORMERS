# Write a design into the Nexys A7 Quad-SPI configuration flash (survives
# power cycles) and load it into the FPGA now as well.
#   vivado -mode batch -source flash.tcl -tclargs <bitfile> <mcsfile>
# For power-on loading from the flash, set the JP1 mode jumper to "QSPI".
set bit [lindex $argv 0]
set mcs [lindex $argv 1]

# 16 MB flash, 4-bit SPI, design at address 0
write_cfgmem -force -format mcs -size 16 -interface SPIx4 \
    -loadbit "up 0x00000000 $bit" -file $mcs

open_hw_manager
connect_hw_server -allow_non_jtag
open_hw_target
set dev [lindex [get_hw_devices xc7a*] 0]
current_hw_device $dev
refresh_hw_device -update_hw_probes false $dev

# The board carries either part, depending on revision (reference manual,
# table 3.2.1): try both.
set done 0
foreach name {s25fl128sxxxxxx0-spi-x1_x2_x4 s25fl127s-spi-x1_x2_x4} {
    set part [lindex [get_cfgmem_parts $name] 0]
    if {$part eq ""} { puts "flash part $name unknown to this Vivado"; continue }
    puts "Trying flash part $name"
    create_hw_cfgmem -hw_device $dev $part
    set mem [get_property PROGRAM.HW_CFGMEM $dev]
    set_property PROGRAM.ADDRESS_RANGE          {use_file}  $mem
    set_property PROGRAM.FILES                  [list $mcs] $mem
    set_property PROGRAM.PRM_FILE               {}          $mem
    set_property PROGRAM.UNUSED_PIN_TERMINATION {pull-none} $mem
    set_property PROGRAM.BLANK_CHECK 0 $mem
    set_property PROGRAM.ERASE       1 $mem
    set_property PROGRAM.CFG_PROGRAM 1 $mem
    set_property PROGRAM.VERIFY      1 $mem
    set_property PROGRAM.CHECKSUM    0 $mem
    # The FPGA reaches the flash through a helper design loaded first
    create_hw_bitstream -hw_device $dev [get_property PROGRAM.HW_CFGMEM_BITFILE $dev]
    program_hw_devices $dev
    refresh_hw_device -update_hw_probes false $dev
    if {[catch {program_hw_cfgmem -hw_cfgmem $mem} err]} {
        puts "flash part $name failed: $err"
        delete_hw_cfgmem $mem
        continue
    }
    set done 1
    break
}
if {!$done} { error "could not program the configuration flash" }
puts "Flash written and verified: $mcs"

# Run the design now (the flash helper design is still loaded)
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
close_hw_manager
