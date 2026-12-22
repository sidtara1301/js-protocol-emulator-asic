![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# Quad-Core Dual-SRAM Protocol Emulator SoC

A 60 MHz programmable digital protocol emulator ASIC targeting Tiny Tapeout on IHP SG13CMOS5L (`8x4` tiles, top module `tt_um_protocol_emulator`).

Instead of hardwiring fixed UART, SPI, I2C, CAN, USB, or Ethernet peripherals, this chip combines four single-cycle PIO-style state machines (`SM0`–`SM3`), two 4 KB SRAM macros (8 KB total), and a shared hardware framing and DMA engine. A host controller uploads small 16-bit programs over SPI Mode 0 to emulate standard buses, run custom protocols, bridge buses autonomously, or inject cycle-accurate faults for testing other hardware.

- **Full hardware reference, pinout, and register map:** [docs/info.md](docs/info.md)
- **Formal verification, mutation, and gate-level LEC report:** [formal/RESULTS.md](formal/RESULTS.md)

## Architecture at a Glance

```text
                       Host SPI Mode 0 (ui_in[3:0], uo_out[1])
                                         |
                                         v
             +-------------------------------------------------------+
             |  host_spi_bridge_v2 + Register File (0x00..0x3F)      |
             |  + 24-bit RX Frame Timestamps                         |
             +----------+-------------------+------------------------+
                        |                   |                        |
                        v                   v                        v
     +------------------+   +---------------+----------+   +---------+----------------+
     | 4 KB Main IMEM   |   | 4x 1-Cycle Cores (SM0-3) |   | 4 KB Data SRAM (DMEM)    |
     | 32 slots x 64w   |-->| 32x16b L0 IMEM each      |   | 2 KB TX + 2 KB RX Ring   |
     | 33-clk Fast-Boot |   | 8B TX/RX FIFOs, 16.8 Div |   | Arbiter:                 |
     +------------------+   | 8-bit Shared IRQ Bus     |<->| RLE > RX > TX > Host     |
                            | Zero-Host FIFO Crossbar  |   +---------+----------------+
                            +----+---------------+-----+             |
                                 | SM0 TX        | SM2 RX            |
                                 v               ^                   |
                            +----+---------------+-----+             |
                            | Framing Co-Processor     |             |
                            | CRC-32/16/5/15 (TX & RX) |             |
                            | 10BASE-T Manch + 0xD5    |             |
                            | USB NRZI + CAN Bit-Stuff |             |
                            +------------+-------------+             |
                                         |                           |
                                         v                           v
                            +------------+---------------------------+---+
                            | Pattern-Match Fault Injector -> uo_out[2]  |
                            | Bus Arbiter (RLE > CoProc > SM0..3) + LB   |
                            +---------------------+----------------------+
                                                  |
                                                  v
                                        uio[7:0] Protocol Bus
```

## What Is on the Chip

- **Four 1-cycle PIO cores (`SM0`–`SM3`):** Each core executes 16-bit instructions from a 32-word register-file L0 memory with 1-bit side-set (`uo_out[0,4,5,6]`), 0–7 tick delays, 1/2/4-bit parallel shifting, AutoPull/AutoPush, hardware open-drain pin locking (`ODPIN`), collision detection, and a shared 8-bit inter-core IRQ bus.
- **16.8 fractional clock dividers + DPLL:** Per-core fractional baud generation (`div_int + div_frac / 256`) with optional edge-triggered phase resync on a chosen RX pin.
- **Shared framing co-processor:** Handles 10BASE-T differential Manchester (with `TP_IDL` hold and hardware `0xD5` SFD lock), Low-Speed USB NRZI + 6-ones stuffing, CAN 2.0 5-bit stuffing, and independent TX/RX CRC engines (CRC-32, CRC-16, CRC-5, CRC-15).
- **Dual 4 KB IHP SRAMs + DMA:** Two `RM_IHPSG13_1P_1024x32_c2_bm_bist` macros—one holding a 32-slot firmware library with a 33-clock hardware fast-boot loader, and one split into a 2 KB TX packet buffer and 2 KB RX ring buffer with EOF frame descriptors.
- **Hardware lab & test features:**
  - **60 MHz RLE Bus Replay:** Zero-bubble arbitrary pattern generator from Data SRAM down to 16.67 ns pulse width.
  - **Pattern-Matched Fault Injector:** Flips bits or glitches `TX+`/`TX-` at a programmed offset or after matching a 1-byte or 2-byte masked serial pattern, pulsing `uo_out[2]` as a hardware scope trigger.
  - **24-bit Hardware Timestamps:** Captures cycle-accurate RX SOF and EOF at 16.67 ns resolution.
  - **Zero-Host Gateway & Zero-Wire Loopback:** Hardware FIFO bridging between cores plus internal GPIO, pair-swap, open-drain pull-up, and co-processor loopback for wire-free self-testing.

## Included Firmware Library (`firmware/`)

All 13 programs are written in the `v2.2` assembly language, fit inside a 32-word L0 slot, and ship with pre-built `.hex`, `.bin`, and `.lst` files in `firmware/build/`.

| Protocol / Demo | Firmware File(s) | L0 Words | Verified Rate @ 60 MHz | Notes |
| :--- | :--- | :--- | :--- | :--- |
| UART 8N1 Full-Duplex | `uart_tx.asm`, `uart_rx.asm` | 9 / 7 | 115,200 bps (-0.002% err) | Frac div `65 + 27/256` + RX DPLL |
| SPI Mode 0 Master | `spi_master.asm` | 8 | 5.0 MHz | Full-duplex with `uo_out[0]` side-set SCLK |
| SPI Aux Master (`SM3`) | `spi_aux_master.asm` | 11 | 5.0 MHz | Runs on `uo_out[6]` + `uio[5:3]` alongside Ethernet |
| I2C Fast-Mode Master | `i2c_master.asm` | 23 | 400 kHz | Hardware-locked open-drain SDA/SCL + ACK |
| CAN 2.0 + Arb Loss | `can_tx.asm`, `can_arb.asm` | 26 / 8 | 1.0 Mbps | 5-bit stuff, CRC-15, open-drain collision detect |
| Low-Speed USB TX | `usb_ls_tx.asm` | 27 | 1.5 Mbps | Differential `D+`/`D-` NRZI, 6-ones stuff, CRC-16 |
| 10BASE-T Ethernet | `eth_10baset_tx.asm`, `eth_10baset_rx.asm`, `eth_10baset_nlp.asm` | 13 / 6 / 6 | 10.0 Mbps | Variable length up to 1,518B MTU, CRC-32, 100 ns NLP |
| Custom QBus-4 Demo | `custom_qbus_tx.asm`, `custom_qbus_rx.asm` | 8 / 6 | 30.0 Mbps | 4-bit parallel sync bus + `IRQ0` core handshake |

## Quick Start

### 1. Run Full Verification Locally

```bash
# Assemble all 13 firmware images, test SDK/CLI/RP2040 parity, lint RTL,
# and run all 9 firmware suites at 60 MHz (behavioral + IHP SRAM macro models)
make all

# Run the Tiny Tapeout Cocotb testbench
make -C test -B
```

### 2. Assemble & Flash Firmware with the Host SDK

```bash
# Assemble a custom program
python3 tools/assembler.py firmware/uart_tx.asm -o firmware/build/uart_tx.hex --lst firmware/build/uart_tx.lst

# Run the 7-feature SDK showcase offline (or pass --spidev 0:0 on Raspberry Pi / Linux)
python3 tools/demo_showcase.py --mock

# Flash & run directly from the CLI (use --spidev 0:0 for live silicon)
python3 tools/host_driver.py --mock flash firmware/uart_tx.asm --sm 0 --start
python3 tools/host_driver.py --mock status
```

### 3. Zero-Wire Bring-Up on the Tiny Tapeout Demo Board (RP2040)

Copy `tools/tt_rp2040_demo.py` onto the Tiny Tapeout Demo Board (pure MicroPython, zero external dependencies or jumper wires):

```python
from ttboard.demoboard import DemoBoard
import tt_rp2040_demo

tt = DemoBoard()
tt.shuttle.tt_um_protocol_emulator.enable()
tt.clock_project_PWM(50_000_000)
tt_rp2040_demo.run_zero_wire_bist(tt, f_clk=50_000_000)
```

## Verification Summary

Every check below runs against the frozen `v2.2` RTL in `src/`.

| Check | Scope | Result |
| :--- | :--- | :--- |
| Assembled Firmware Suite (`make all`) | 9 tests @ 60 MHz via top-level TT pins (all 6 standard protocols, 1,518B Ethernet MTU + pattern fault, 30 Mbps QBus-4, 60 MHz RLE replay, 33-clk fast-boot + UART→I2C gateway, and Quad-Core Concurrent running `SM0`–`SM3` together) on behavioral and IHP SRAM macro models | **9/9 PASS** |
| Verilator Lint (`make lint`) | Strict `-Wall` lint with and without `-DSYNTHESIS` | **0 warnings** |
| Formal Proofs (`make formal`) | 8 SymbiYosys suites (pad safety, FIFO, core ISA, CRC, NRZI/CAN stuff, Manchester, DMA arbiter, SRAM TX/RX spatial isolation) | **8/8 PASS** |
| Formal Mutation (`make mutate`) | 12 injected silicon bugs across all 4 RTL files | **12/12 KILLED (100%)** |
| RTL-to-Gate Formal LEC (`make lec`) | Unbounded sequential equivalence against post-PnR IHP SG13CMOS5L netlist (4,244 live DFFs, 42 ports, ABC `pdr` in 0.79 s) | **PROVED** |

## Repository Layout

- `src/` — Frozen `v2.2` SystemVerilog RTL (`framing_coprocessor.sv`, `execution_core_v2.sv`, `dmem_dma_engine.sv`, `protocol_emulator_v2_top.sv`), SRAM blackbox, and LibreLane PDN config.
- `firmware/` — 13 `v2.2` assembly programs and pre-assembled outputs in `firmware/build/`.
- `tools/` — Assembler (`assembler.py`), Host SPI Mode 0 SDK & CLI (`host_driver.py`), 7-feature showcase & BIST (`demo_showcase.py`), and RP2040 MicroPython bring-up script (`tt_rp2040_demo.py`).
- `test/` — Tiny Tapeout Cocotb suite (`test.py`), 60 MHz firmware verification suite (`tb_firmware_v2.sv`), unit testbenches, and SRAM simulation model.
- `formal/` — SymbiYosys formal harnesses, mutation runner, gate-level LEC scripts, and [formal/RESULTS.md](formal/RESULTS.md).
- `docs/info.md` — Tiny Tapeout project datasheet (ISA, pinout, SPI commands, register map, and test guide).
