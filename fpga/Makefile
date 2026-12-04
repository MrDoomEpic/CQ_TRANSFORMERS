# Usage: make [DESIGN=semaphore] [GENERICS="RED_S=12 GREEN_S=12"] [bit|prog|flash|detect|clean]
#   GENERICS  override top-level parameters; builds into build/<design>-<variant>
#   prog   load the design over JTAG (lost at power off)
#   flash  write it into the Quad-SPI flash too: loads itself at power on
#          with the JP1 mode jumper on QSPI
VIVADO_SETTINGS ?= /opt/Xilinx/2025.2/Vivado/settings64.sh
PART   ?= xc7a100tcsg324-1
DESIGN ?= board_test
GENERICS ?=
OUT     = build/$(DESIGN)$(if $(strip $(GENERICS)),-$(subst =,,$(subst $() ,_,$(strip $(GENERICS)))))
BIT     = $(OUT)/$(DESIGN).bit
MCS     = $(OUT)/$(DESIGN).mcs
SRCS    = $(wildcard src/$(DESIGN).v src/$(DESIGN)/*)
VIVADO  = bash -c 'source $(VIVADO_SETTINGS) && vivado -mode batch -nojournal -log build/vivado.log -source "$$0" -tclargs "$$@"'

.PHONY: all bit prog flash detect clean
all: bit

bit: $(BIT)
$(BIT): $(SRCS) constr/$(DESIGN).xdc build.tcl
	@mkdir -p build
	$(VIVADO) build.tcl $(DESIGN) $(PART) $(OUT) $(GENERICS)

prog: $(BIT)
	$(VIVADO) program.tcl $(BIT)

flash: $(BIT)
	$(VIVADO) flash.tcl $(BIT) $(MCS)

detect:
	@mkdir -p build
	$(VIVADO) detect.tcl

clean:
	rm -rf build .Xil *.jou *.log
