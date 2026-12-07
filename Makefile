# Protocol Emulator ASIC - Root Build & Verification Makefile
PYTHON    := python3
IVERILOG  := iverilog
VVP       := vvp
VERILATOR := verilator

RTL_SRC   := src/emulator_core.sv
TB_FW     := test/tb_firmware_suite.sv
PROTOS    := uart_tx uart_rx spi_master i2c_master

.PHONY: all test-tools assemble lint sim-fw sim-fw-macro waves clean

all: test-tools assemble lint sim-fw sim-fw-macro

test-tools:
	$(PYTHON) tools/assembler.py --self-test
	$(PYTHON) tools/host_driver.py --self-test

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
	$(IVERILOG) -g2012 -o sim_fw_macro.vvp $(RTL_SRC) $(TB_FW)
	$(VVP) sim_fw_macro.vvp

waves:
	gtkwave firmware_suite_waves.vcd &

clean:
	rm -f *.vvp *.vcd
