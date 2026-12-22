# Protocol Emulator ASIC (v2.2) - Root Build & Verification Makefile
PYTHON     := python3
IVERILOG   := iverilog
VVP        := vvp
VERILATOR  := verilator

RTL_SRC    := src/framing_coprocessor.sv \
              src/execution_core_v2.sv \
              src/dmem_dma_engine.sv \
              src/protocol_emulator_v2_top.sv
SRAM_MODEL := $(firstword $(wildcard test/sram_model.v test/sram_gl_model.v))
TB_FW      := test/tb_firmware_v2.sv
WAVES_VCD  := firmware_v2_waves.vcd
PROTOS     := $(sort $(basename $(notdir $(wildcard firmware/*.asm))))

.PHONY: all test-tools assemble lint sim-fw sim-fw-macro formal mutate lec waves clean clean-all

all: test-tools assemble lint sim-fw sim-fw-macro

test-tools:
	$(PYTHON) tools/assembler.py --self-test
	$(PYTHON) tools/host_driver.py --self-test
	$(PYTHON) tools/host_driver.py --mock status
	$(PYTHON) tools/host_driver.py --mock timestamps
	$(PYTHON) tools/demo_showcase.py --mock
	$(PYTHON) tools/tt_rp2040_demo.py --verify-hex

assemble:
	mkdir -p firmware/build
	@for p in $(PROTOS); do \
		echo "=== Assembling firmware/$$p.asm ==="; \
		$(PYTHON) tools/assembler.py firmware/$$p.asm -o firmware/build/$$p.hex --bin --lst; \
	done

lint:
	$(VERILATOR) --lint-only -Wall -Wno-DECLFILENAME -DSIM_BEHAVIORAL_SRAM --top-module tt_um_protocol_emulator $(RTL_SRC)

sim-fw: assemble
	$(IVERILOG) -g2012 -DSIM_BEHAVIORAL_SRAM -o sim_fw_behav.vvp $(RTL_SRC) $(TB_FW)
	$(VVP) sim_fw_behav.vvp

sim-fw-macro: assemble
	@if [ -z "$(SRAM_MODEL)" ]; then \
		echo "ERROR: No SRAM macro model found in test/ (expected test/sram_model.v or test/sram_gl_model.v)"; \
		exit 1; \
	fi
	$(IVERILOG) -g2012 -o sim_fw_macro.vvp $(SRAM_MODEL) $(RTL_SRC) $(TB_FW)
	$(VVP) sim_fw_macro.vvp

formal:
	$(MAKE) -f formal/Makefile all

mutate:
	$(MAKE) -f formal/Makefile mutate

lec:
	$(MAKE) -f formal/Makefile lec

waves:
	gtkwave $(WAVES_VCD) &

clean:
	rm -f *.vvp *.vcd

clean-all: clean
	rm -rf firmware/build
	$(MAKE) -f formal/Makefile clean
