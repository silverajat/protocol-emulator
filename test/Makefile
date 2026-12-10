# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v host_spi.v pe_core.v pe_engine.v pe_fifo.v

ifeq ($(HARDCAML),chip)

# RTL simulation of the whole chip generated from Hardcaml (hardcaml/build/project.v):
SIM_BUILD = sim_build/hardcaml_chip
VERILOG_SOURCES += $(PWD)/../hardcaml/build/project.v $(PWD)/../hardcaml/build/pe_core.v

else ifeq ($(HARDCAML),yes)

# RTL simulation with the engine (and its FIFOs) generated from Hardcaml (hardcaml/):
SIM_BUILD = sim_build/hardcaml
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,project.v host_spi.v pe_core.v)
VERILOG_SOURCES += $(PWD)/../hardcaml/build/pe_engine.v

else ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
# Cell models for the PDK in $(PDK) (ihp-sg13cmos5l or ihp-sg13g2), e.g. sg13cmos5l_stdcell.v
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
# Newer PDK versions ship the UDP (user-defined primitive) models in a separate file
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
ifneq ($(GATES),yes)
COCOTB_TEST_MODULES = test,test_buses,test_can,test_bench,test_more,test_diff,test_usb,test_mic
else
# gate level: the host port, UART, and the whole bench (CAN + I2C + SPI at once)
COCOTB_TEST_MODULES = test,test_bench
endif

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim
