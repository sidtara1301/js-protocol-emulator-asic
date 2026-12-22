SBY ?= sby

.PHONY: all safety fifo core_isa crc nrzi manchester dma_arb dma_iso mutate clean check-env lec

check-env:
	@command -v $(SBY) >/dev/null 2>&1 || { \
		echo "ERROR: 'sby' not found. Run 'formal-env' first."; \
		exit 1; \
	}

safety: check-env
	cd formal/safety && $(SBY) -f top_safety.sby

fifo: check-env
	cd formal/fifo && $(SBY) -f sync_fifo.sby

core_isa: check-env
	cd formal/core_isa && $(SBY) -f core_isa.sby

crc: check-env
	cd formal/framing && $(SBY) -f crc.sby

nrzi: check-env
	cd formal/framing && $(SBY) -f nrzi_bitstuff.sby

manchester: check-env
	cd formal/framing && $(SBY) -f manchester.sby

dma_arb: check-env
	cd formal/dma_arb && $(SBY) -f dma_arb.sby

dma_iso: check-env
	cd formal/dma_arb && $(SBY) -f dma_iso.sby

lec: check-env
	ulimit -v 6291456 && python3 -u formal/lec/run_cegar_lec.py

all: safety fifo core_isa crc nrzi manchester dma_arb dma_iso

mutate: check-env
	python3 formal/mutate.py

clean:
	rm -rf formal/safety/top_safety formal/safety/top_safety_* formal/fifo/sync_fifo formal/fifo/sync_fifo_* formal/core_isa/core_isa formal/core_isa/core_isa_* \
	       formal/framing/crc formal/framing/crc_* formal/framing/nrzi_bitstuff formal/framing/nrzi_bitstuff_* formal/framing/manchester formal/framing/manchester_* \
	       formal/dma_arb/dma_arb formal/dma_arb/dma_arb_* formal/dma_arb/dma_iso formal/dma_arb/dma_iso_* \
	       formal/lec/*.json formal/lec/*.aig formal/lec/*.log formal/lec/pdr_cex.txt
