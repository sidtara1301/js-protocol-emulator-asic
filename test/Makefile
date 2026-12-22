# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = framing_coprocessor.sv execution_core_v2.sv dmem_dma_engine.sv protocol_emulator_v2_top.sv

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD = sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
COMPILE_ARGS += -g2012 -DSIM_BEHAVIORAL_SRAM

else

# Gate level simulation:
SIM_BUILD = sim_build/gl
COMPILE_ARGS += -DGL_TEST
COMPILE_ARGS += -DFUNCTIONAL
COMPILE_ARGS += -DSIM

# Dynamically resolve PDK (supports ihp-sg13cmos5l and ihp-sg13g2)
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref

VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v)
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v)

# Prefer the active PDK's SRAM behavioral Verilog; fall back to sg13g2_sram, then local model
PDK_SRAM_VERILOG := $(sort $(wildcard \
	$(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_sram/verilog/RM_IHPSG13_1P_1024x32_c2_bm_bist.v \
	$(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_sram/verilog/RM_IHPSG13_1P_core_behavioral_bm_bist.v))

ifeq ($(strip $(PDK_SRAM_VERILOG)),)
PDK_SRAM_VERILOG := $(sort $(wildcard \
	$(PDK_LIBS_REF)/sg13g2_sram/verilog/RM_IHPSG13_1P_1024x32_c2_bm_bist.v \
	$(PDK_LIBS_REF)/sg13g2_sram/verilog/RM_IHPSG13_1P_core_behavioral_bm_bist.v))
endif

LOCAL_SRAM_MODEL := $(firstword $(wildcard $(PWD)/sram_model.v $(PWD)/sram_gl_model.v))
ifeq ($(strip $(LOCAL_SRAM_MODEL)),)
LOCAL_SRAM_MODEL := $(PWD)/sram_model.v
endif

ifneq ($(strip $(PDK_SRAM_VERILOG)),)
VERILOG_SOURCES += $(PDK_SRAM_VERILOG)
else
VERILOG_SOURCES += $(LOCAL_SRAM_MODEL)
endif

VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS += -I$(SRC_DIR)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES = test
FST ?= -fst
COCOTB_PLUSARGS += $(FST)
# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim
