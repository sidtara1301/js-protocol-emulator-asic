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
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

# Use PDK SRAM behavioral Verilog if present, otherwise fall back to local model
PDK_SRAM_VERILOG := $(sort $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_sram/verilog/RM_IHPSG13_1P_1024x32_c2_bm_bist.v $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_sram/verilog/RM_IHPSG13_1P_core_behavioral_bm_bist.v $(PDK_LIBS_REF)/sg13g2_sram/verilog/RM_IHPSG13_1P_1024x32_c2_bm_bist.v $(PDK_LIBS_REF)/sg13g2_sram/verilog/RM_IHPSG13_1P_core_behavioral_bm_bist.v))

ifneq ($(strip $(PDK_SRAM_VERILOG)),)
VERILOG_SOURCES += $(PDK_SRAM_VERILOG)
else
VERILOG_SOURCES += $(PWD)/sram_gl_model.v
endif

VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

COMPILE_ARGS += -I$(SRC_DIR)
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb
COCOTB_TEST_MODULES = test

include $(shell cocotb-config --makefiles)/Makefile.sim
