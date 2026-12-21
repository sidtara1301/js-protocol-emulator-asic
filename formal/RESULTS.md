# Phase 5 Formal Verification & Mutation Scorecard (`v2.2-gl-verified`)

All formal proofs run against the **byte-identical frozen `v2.2` RTL** (`src/*.sv`) using external SystemVerilog verification wrappers under `formal/`.

## 1. Formal Proof Suites (8 Suites — Prove / BMC + Non-Vacuity Cover)

| Suite | Target | Method & Engine | Verified Contract |
| :--- | :--- | :--- | :--- |
| `safety` | `formal/safety/top_safety.sby` | k-induction (smtbmc bitwuzla) | Top-level reset hygiene & TT pad deselect clamp |
| `fifo` | `formal/fifo/sync_fifo.sby` | Unbounded IC3 (abc pdr) | sync_fifo_v2 data integrity, ordering & wrap |
| `core_isa` | `formal/core_isa/core_isa.sby` | BMC depth 12 (smtbmc bitwuzla) | execution_core_v2 golden ISA, OD lock & JSRC_TX_DONE |
| `crc` | `formal/framing/crc.sby` | BMC depth 45 (smtbmc bitwuzla) | ETH32/USB16/USB5/CAN15 soundness & 1-bit err detect |
| `nrzi` | `formal/framing/nrzi_bitstuff.sby` | Unbounded IC3 (abc pdr) | USB NRZI & CAN bit-stuffing bijection & run bounds |
| `manchester` | `formal/framing/manchester.sby` | BMC depth 52 (smtbmc bitwuzla) | 10BASE-T differential safety, bijection & TP_IDL EOF |
| `dma_arb` | `formal/dma_arb/dma_arb.sby` | BMC depth 18 (smtbmc bitwuzla) | DMA arbiter mutex, 2-clk liveness & RX ring/EOF |
| `dma_iso` | `formal/dma_arb/dma_iso.sby` | Unbounded IC3 (abc pdr) | Physical SRAM macro 2 KB TX/RX spatial isolation |

## 2. Automated Formal Mutation Testing (12/12 Mutants Killed — 100%)

| ID | Target File | Injected Silicon Bug | Suite | Result | Time | Triggered Assertion / CEX |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `M01` | `src/protocol_emulator_v2_top.sv` | Top-level pad clamp drives uio_oe=0xFF in reset/deselect | `top_safety.sby` | **KILLED** | 1.3s | `fv_top_safety.a_rst_uio_oe_zero` |
| `M02` | `src/protocol_emulator_v2_top.sv` | Tiny Tapeout tile-deselect pad clamp bypassed (active_tile stuck HIGH) | `top_safety.sby` | **KILLED** | 1.9s | `fv_top_safety.a_desel_uio_oe_zero` |
| `M03` | `src/execution_core_v2.sv` | sync_fifo_v2 silently overwrites on push while full | `sync_fifo.sby` | **KILLED** | 0.7s | `fv_sync_fifo.a_count_bound` |
| `M04` | `src/execution_core_v2.sv` | sync_fifo_v2 corrupts count on simultaneous push+pop | `sync_fifo.sby` | **KILLED** | 0.3s | `fv_sync_fifo.a_count_exact` |
| `M05` | `src/execution_core_v2.sv` | Open-drain hardware safety mask bypassed on gpio_out | `core_isa.sby` | **KILLED** | 0.8s | `fv_core_isa._witness_.assert_for_loop_9_0__a_od_out_zero` |
| `M06` | `src/execution_core_v2.sv` | v2.2 osr_empty asserts 1 bit early (premature JSRC_TX_DONE) | `core_isa.sby` | **KILLED** | 1.1s | `fv_core_isa.a_osr_empty_eq` |
| `M07` | `src/execution_core_v2.sv` | execution_core_v2 escapes ST_HALTED back to ST_EXECUTE | `core_isa.sby` | **KILLED** | 0.9s | `fv_core_isa.a_cp_tx_crc_eq` |
| `M08` | `src/framing_coprocessor.sv` | Ethernet CRC-32 polynomial 1-bit tap corruption (0xEDB88321) | `crc.sby` | **KILLED** | 86.7s | `fv_crc.a_crc_clean_match` |
| `M09` | `src/framing_coprocessor.sv` | CAN 2.0 bit-stuffer resets run counter to 0 (allows 6 same bits) | `nrzi_bitstuff.sby` | **KILLED** | 0.3s | `fv_nrzi_bitstuff.a_can_max_run_5` |
| `M10` | `src/framing_coprocessor.sv` | 10BASE-T Manchester TX drives common-mode (1,1) instead of diff | `manchester.sby` | **KILLED** | 0.2s | `fv_manchester.a_diff_complementary` |
| `M11` | `src/dmem_dma_engine.sv` | DMEM SRAM arbiter allows Host SPI + RX DMA grant collision | `dma_arb.sby` | **KILLED** | 0.3s | `fv_dma_arb.a_mutex_host_rx` |
| `M12` | `src/dmem_dma_engine.sv` | RX Ring DMA writes into Lower 2 KB TX buffer (spatial breach) | `dma_iso.sby` | **KILLED** | 0.4s | `fv_dma_iso.dut.u_dmem.u_ihp_data_sram.a_rx_dma_upper_2kb_only` |

## 3. RTL-to-Post-PnR Gate-Level Formal LEC (`make -f formal/Makefile lec`)

Full sequential Logical Equivalence Checking between the frozen `v2.2` RTL (`src/*.sv`) and the flattened post-PnR IHP SG13CMOS5L gate-level netlist (`formal/lec/tt_um_protocol_emulator.v`), with both hard SRAM macros (`RM_IHPSG13_1P_512x32_c2_bm_bist`, `RM_IHPSG13_1P_1024x32_c2_bm_bist`) cutpointed to top-level interfaces.

| Metric | Result |
| :--- | :--- |
| **Verdict** | **PROVED (100% Unbounded Sequential Equivalence)** |
| **Checked Interfaces** | 42 ports (all Tiny Tapeout I/O + cutpointed IMEM/DMEM SRAM ports, incl. direct `clk` pass-through verification on `data_sram_A_CLK` and `imem_sram_A_CLK`) |
| **Flip-Flop Coverage** | 4,244 live DFFs (`4,101` inductive FF cutpoints + `143` GOLD / `157` GATE sequential latches, covering 98 inverted reset-to-1 SG13CMOS5L `dfrbpq_1` FFs and 14 dead PnR flops removed by `scleanup`) |
| **CEGAR Refinement** | 3 iterations (`4,133 → 4,128 → 4,101` cutpoints; frame-0 `cec` + PDR cone-guided refinement) |
| **ABC `scorr -F 1`** | `88,876 → 10,006` AND gates (`88.74%` reduction), `291 → 135` latches (`53.61%` reduction) |
| **ABC `pdr` Proof** | `Property proved` in `0.79 s` — verified 19-clause inductive invariant at `F[65]` (`cex = 0`) |
