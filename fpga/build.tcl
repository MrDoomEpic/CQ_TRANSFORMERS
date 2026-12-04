# Non-project Vivado build.
#   vivado -mode batch -source build.tcl -tclargs <design> <part> [<outdir> [NAME=VALUE ...]]
# NAME=VALUE pairs override top-level parameters (e.g. RED_S=12).
# Reads src/<design>/*.v (+ *.mem for $readmemh) or, if there is no such folder,
# src/<design>.v; then constr/<design>.xdc. Top module = <design>.
set design [lindex $argv 0]
set part   [lindex $argv 1]
set out    [expr {[llength $argv] > 2 && [lindex $argv 2] ne "" ? [lindex $argv 2] : "build/$design"}]
set generics [lrange $argv 3 end]
file mkdir $out

if {[file isdirectory src/$design]} {
    read_verilog [glob src/$design/*.v]
    foreach mem [glob -nocomplain src/$design/*.mem] { read_mem $mem }
} else {
    read_verilog src/$design.v
}
read_xdc     constr/$design.xdc

if {[llength $generics]} {
    synth_design -top $design -part $part -generic $generics
} else {
    synth_design -top $design -part $part
}
opt_design
place_design
route_design
report_utilization    -file $out/utilization.rpt
report_timing_summary -file $out/timing.rpt
# Configuration from the on-board Quad-SPI flash (make flash): compressed,
# 4-bit bus at 33 MHz, so power-on configuration takes well under a second.
# Harmless for JTAG programming.
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4  [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE  33  [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
write_bitstream -force $out/$design.bit
