<!---
This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.
-->

## How it works

This chip is a programmable digital protocol emulator running at 60 MHz on IHP SG13CMOS5L (`8x4` tiles). Instead of fixed UART, SPI, I2C, CAN, USB, or Ethernet peripherals, it puts four small single-cycle PIO-style state machines (`SM0` to `SM3`) next to two 4 KB SRAMs and shared framing and DMA hardware. You upload short 16-bit programs over Host SPI, and the same silicon can run standard interfaces, custom bus timings, or several protocols at the same time.

The RTL in `src/` is split into four files:

- `src/execution_core_v2.sv` — The four 1-cycle state machines, 8-byte TX/RX FIFOs, 16.8 fractional clock dividers, and inter-core IRQ logic.
- `src/framing_coprocessor.sv` — Shared TX/RX CRC engines, 10BASE-T Manchester codec, and USB/CAN NRZI and bit-stuffing hardware.
- `src/dmem_dma_engine.sv` — The 4 KB Data SRAM wrapper, priority arbiter, TX/RX ring DMA, RLE bus replay engine, and fault injector.
- `src/protocol_emulator_v2_top.sv` — The 4 KB Main Instruction SRAM, Host SPI Mode 0 bridge, register file, 24-bit timestamp counter, internal loopback mux, and Tiny Tapeout pad gating.

### The four execution cores (`SM0`–`SM3`)

Each core runs from its own 32 x 16-bit register-file instruction memory (L0), so instructions execute in one clock tick with no SRAM fetch latency. Each core also gets its own 8-byte TX and RX FIFOs and a dedicated side-set output pin (`uo_out[0]`, `uo_out[4]`, `uo_out[5]`, `uo_out[6]`).

Every instruction is 16 bits wide:

| Bits | Field | What it does |
| :--- | :--- | :--- |
| `[15:13]` | `opcode` | `SET`, `WAIT`, `OUT`, `IN`, `JMP`, `PULL`, `PUSH`, or `MOV` |
| `[12]` | `ss_en` | Updates the core's side-set pin on this cycle when `1` |
| `[11]` | `ss_val` | Logic level driven to the side-set pin |
| `[10:8]` | `delay` | Extra stall ticks after execution (`0` to `7`) |
| `[7:0]` | `operand` | Pin mask/value, shift width/direction, jump target, or `MOV` sub-op |

A few hardware features keep firmware small enough to fit inside 32 instructions:

- **Parallel and co-processor shifting:** `OUT` and `IN` can shift 1, 2, or 4 GPIO bits in parallel (LSB-first or MSB-first), or stream 1 bit at a time directly to and from the framing co-processor.
- **AutoPull / AutoPush:** Automatically refills the output shift register (`OSR`) and drains the input shift register (`ISR`) on byte boundaries without spending extra instructions.
- **Variable-length frame termination (`JSRC_TX_DONE`):** On TX cores, jump source `JSRC_TX_DONE` goes high only when the OSR, TX FIFO, and (for `SM0` with DMA enabled) TX DMA are all empty. Because of that, one 13-instruction Ethernet TX program handles any frame length from 1 byte up to the full 1,518-byte IEEE 802.3 MTU just by changing `REG_TX_DMA_LEN`.
- **16.8 fractional clock dividers + DPLL:** Each core has a fractional divider (`clks_per_tick = div_int + div_frac / 256`) with optional edge-triggered phase resync on a chosen RX pin. At 60 MHz, `65 + 27/256` at 8 ticks/bit produces 115,198 bps UART (-0.002% error).
- **Hardware open-drain lock (`ODPIN`):** Permanently locks a pin into open-drain mode so it can only pull low or float High-Z. If a released open-drain pin reads low during `IN`, hardware latches `collision_flag` (`JSRC_COLLISION`) for CAN arbitration loss or multi-master bus checks.
- **Inter-core IRQ sync:** All four cores share an 8-bit IRQ register (`REG_IRQ_SET`, `REG_IRQ_CLR`, and `WAIT` on IRQ with optional auto-clear) so one core can wake another in a single cycle.

### Shared framing co-processor

`SM0` (TX) and `SM2` (RX) connect to a shared framing block that handles line coding and CRCs in hardware:

- **CRC engines (separate TX and RX):** One 32-bit shift register per direction covers Ethernet CRC-32 (`0xEDB88320`), USB CRC-16 (`0xA001`), USB CRC-5 (`0x14`), and CAN CRC-15 (`0x4599`). On TX, firmware flushes the FCS straight onto the wire; on RX, hardware checks the protocol's residue live (`rx_crc_match`).
- **10BASE-T Manchester codec:** Drives complementary `TX+`/`TX-` and appends an IEEE 802.3 `TP_IDL` hold at end-of-frame. On RX, an edge-synced lockout decoder runs at 6 clocks/bit at 60 MHz (`clks_per_half_bit = 3`) and feeds a hardware `0xD5` Start Frame Delimiter (SFD) matcher.
- **NRZI and bit-stuffing:** Supports Low-Speed USB (NRZI plus stuffing a `0` after six `1`s) and CAN 2.0 (stuffing the opposite bit after five identical bits), stalling TX cleanly on stuffed bits and flagging RX stuff violations.

### Dual 4 KB SRAMs, DMA, RLE replay, and debug tools

The chip instantiates two `RM_IHPSG13_1P_1024x32_c2_bm_bist` single-port SRAM macros (8 KB total):

- **Main IMEM SRAM (4 KB):** Stores up to 32 firmware slots (2,048 instructions packed two per 32-bit word, 64-word stride). A hardware fast-boot loader copies any 32-word slot into any core's L0 memory in 33 clocks (550 ns at 60 MHz).
- **Data SRAM (4 KB):** Split into a 2 KB TX buffer (`0x000..0x7FF`) and a 2 KB RX ring buffer (`0x800..0xFFF`). A fixed-priority arbiter services `RLE replay > RX ring DMA > TX packet DMA > Host SPI`.
- **TX and RX ring DMA:** Streams multi-byte TX frames into `SM0` and drains received bytes from `SM2` (or `SM0`) into the upper 2 KB ring. At RX end-of-frame, hardware latches a frame descriptor with start offset, byte length, CRC pass/fail, and ring overflow flags.
- **60 MHz RLE Bus Replay:** Plays back 32-bit `(oe, out, hold_cycles)` vectors from Data SRAM directly onto `uio[7:0]` with zero bubbles between vectors, down to 1-clock (16.67 ns) pulses, either one-shot or continuously looped.
- **Pattern-Matched Fault Injector:** Can invert/force a serial bit or glitch `TX+`/`TX-` wires at a programmed offset from SOF or immediately after matching a 1-byte or 2-byte masked pattern. Fires a hardware scope trigger on `uo_out[2]`.
- **24-bit Hardware Timestamps:** Free-running 60 MHz counter that latches exact RX Start-of-Frame and End-of-Frame cycle counts (16.67 ns resolution).
- **Zero-Host Gateway & Internal Loopback:** `REG_SM_SEL` can route one core's RX FIFO directly into another core's TX FIFO without host SPI traffic. `REG_LOOPBACK_CFG` provides internal GPIO loopback, adjacent pin pair-swap (`0<->1`, `2<->3`, `4<->5`, `6<->7`), simulated open-drain pull-ups, and internal co-processor TX-to-RX loopback.

### Pinout

When `ena == 0` or `rst_n == 0`, all outputs and `uio_oe` enables are clamped to `0` (Hi-Z on `uio[7:0]`).

| Pin Group | Bit | Signal | Direction | Description |
| :--- | :--- | :--- | :--- | :--- |
| `ui_in` | `[0]` | `host_load_mode` | Input | `1` = raw IMEM bootloader, `0` = SPI command mode |
| `ui_in` | `[1]` | `host_spi_cs_n` | Input | Host SPI Chip Select (active low) |
| `ui_in` | `[2]` | `host_spi_sck` | Input | Host SPI Clock (Mode 0, `f_SPI <= f_clk / 8`) |
| `ui_in` | `[3]` | `host_spi_mosi` | Input | Host SPI MOSI |
| `ui_in` | `[4]` | `ext_rx_carrier` | Input | Optional external squelch / carrier detect |
| `ui_in` | `[7:5]` | Unused | Input | Ignored internally |
| `uo_out` | `[0]` | `sm0_side_set` | Output | `SM0` dedicated side-set output |
| `uo_out` | `[1]` | `host_spi_miso` | Output | Host SPI MISO |
| `uo_out` | `[2]` | `fault_trig_out` | Output | Hardware scope trigger on fault injection |
| `uo_out` | `[3]` | `host_irq_out` | Output | RX descriptor ready or active RX FIFO not empty |
| `uo_out` | `[4]` | `sm1_side_set` | Output | `SM1` dedicated side-set output |
| `uo_out` | `[5]` | `sm2_side_set` | Output | `SM2` dedicated side-set output |
| `uo_out` | `[6]` | `sm3_side_set` | Output | `SM3` dedicated side-set output |
| `uo_out` | `[7]` | `coproc_or_rle_act` | Output | High when Co-Processor TX or RLE replay is active |
| `uio` | `[7:0]` | `PROTO[7:0]` | Bidir | Shared protocol GPIO / Co-Processor / RLE bus |

### Host SPI Mode 0 Commands & Register Map

All host transactions use SPI Mode 0 (`CPOL=0`, `CPHA=0`) with `f_SPI <= f_clk / 8` (up to 7.5 MHz at 60 MHz).

| Opcode | Command | Payload Format |
| :--- | :--- | :--- |
| `0x00` | `CMD_WRITE_IMEM` | `[addr_hi, addr_lo, w0_hi, w0_lo, ...]` — Write 16-bit instructions to 4 KB Main IMEM |
| `0x02` | `CMD_WRITE_TX` | `[b0, b1, ...]` — Push bytes into active SM TX FIFO |
| `0x03` | `CMD_READ_RX` | `[dummy, ...]` — Pop bytes from active SM RX FIFO |
| `0x04` | `CMD_CTRL` | `[ctrl_byte]` — Global run mask `[3:0]`, reset all `[4]`, clear FIFOs `[5]`, clear errors `[6]` |
| `0x05` | `CMD_STATUS` | `[0x00]` — Read 8-bit global status byte |
| `0x06` | `CMD_WRITE_REG` | `[reg_addr, v0, v1, ...]` — Auto-incrementing register write (`0x00..0x3F`) |
| `0x07` | `CMD_READ_REG` | `[reg_addr, dummy, ...]` — Auto-incrementing register read (`0x00..0x3F`) |
| `0x08` | `CMD_WRITE_DMEM` | `[addr_hi, addr_lo, b0, b1, ...]` — Burst write into 4 KB Data SRAM |
| `0x09` | `CMD_READ_DMEM` | `[addr_hi, addr_lo, 0x00, dummy, ...]` — Burst read from 4 KB Data SRAM (1 dummy byte) |
| `0x0A` | `CMD_LOAD_L0` | `[{sm_id[1:0], addr[5:0]}, w0_hi, w0_lo, ...]` — Direct write into an SM's L0 memory |

Key register groups (`0x00..0x3F`):

- `0x00`–`0x06`: Core control (`SM_RUN`, `SM_RESET`, `SM_SEL`/gateway/DMA routing, `SM_HALTED`/collisions, `IRQ_SET`/`IRQ_CLR`, `IMEM_LOAD` fast-boot trigger)
- `0x08`–`0x0C`: Framing co-processor config/status (`COPROC_CFG`, `COPROC_CFG2`, `COPROC_STAT`), `CARRIER_CFG`, and `LOOPBACK_CFG`
- `0x10`–`0x1D`: TX Packet DMA (`BASE`, `LEN`, `CTRL`), RX Ring DMA (`CTRL`, `DESC_START`, `DESC_LEN`, `RING_CNT`)
- `0x20`–`0x24`: RLE Bus Replay (`START`, `COUNT`, `CTRL`)
- `0x28`–`0x2F`, `0x38`: Pattern-Match Fault Injector (`CFG`, `OFFSET`, `LEN`, `PAT_CFG`, `PAT0/1`, `MASK0/1`)
- `0x30`–`0x37`: `CLKDIV` (`INT`, `FRAC`, `APPLY`) and live 32-bit `RX_CRC` readback
- `0x39`–`0x3F`: 24-bit `TS_CTRL`, `TS_SOF[23:0]`, and `TS_EOF[23:0]` hardware timestamps

## How to test

### Zero-wire silicon bring-up (Tiny Tapeout Demo Board)

Because the chip has internal GPIO, pair-swap, and co-processor loopback paths (`REG_LOOPBACK_CFG`), you can test the silicon on a Tiny Tapeout Demo Board with **no external wiring**. Load `tools/tt_rp2040_demo.py` onto the board's RP2040 and run:

```python
from ttboard.demoboard import DemoBoard
import tt_rp2040_demo

tt = DemoBoard()
tt.shuttle.tt_um_protocol_emulator.enable()
tt.clock_project_PWM(50_000_000)
tt_rp2040_demo.run_zero_wire_bist(tt, f_clk=50_000_000)
```

This runs three on-chip tests automatically:
1. **4-bit parallel QBus-4 loopback** (`SM0` → `SM1` with `IRQ0` handshake).
2. **115,200 bps UART pair-swap loopback** (`uio[0] <-> uio[1]` internally, fractional divider).
3. **10BASE-T Ethernet loopback** (TX/RX DMA, CRC-32 pass, 24-bit timestamp delta, then arms the `0xDE 0xAD` 2-byte pattern fault injector and verifies CRC-32 flips to fail).

### Host SDK & Simulation

From a Linux/Raspberry Pi host (or offline mock):

```bash
# Assemble all 13 firmware programs, test tools, lint RTL, and run all 9 60 MHz suites
make all

# Run the 7-feature showcase on live silicon via spidev (or --mock offline)
python3 tools/demo_showcase.py --spidev 0:0

# Run the Tiny Tapeout Cocotb testbench
make -C test -B
```

## External hardware

- **None required for self-test:** Internal loopback modes let the Tiny Tapeout Demo Board RP2040 verify UART, QBus-4, 10BASE-T framing, CRC-32, DMA, timestamps, and fault injection with zero jumper wires.
- **External buses (optional):**
  - 4.7 kΩ pull-up resistors to 3.3 V on `uio[2]` (`SDA`) and `uio[3]` (`SCL`) when talking to external I2C devices.
  - A standard 3.3 V CAN transceiver or Ethernet magnetics/line driver when connecting `uio[1:0]`/`uio[2]` to real automotive or 10BASE-T hardware.
  - A logic analyzer or oscilloscope probe on `uo_out[2]` to capture hardware-triggered fault events.
