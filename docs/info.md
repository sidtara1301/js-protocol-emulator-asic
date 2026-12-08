<!---
This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.
-->

## How it works

This ASIC is a programmable, PIO-inspired protocol emulator built around an on-chip IHP `RM_IHPSG13_1P_1024x32_c2_bm_bist` single-port SRAM macro. It implements a custom 16-bit instruction set architecture (ISA) packed two instructions per 32-bit SRAM word, providing 2,048 instructions of cycle-deterministic firmware storage.

### Architecture Overview

The RTL (`src/emulator_core.sv`) is partitioned into six modules:

1. **`isa_pkg`**: 16-bit instruction encodings, SPI command opcodes, and status flags.
2. **`sync_fifo`**: 4-byte synchronous TX and RX FIFOs supporting simultaneous push/pop when full.
3. **`sram_wrapper`**: Byte/half-word bit-masked wrapper around the 1024×32 IHP SRAM macro (with a `-DSIM_BEHAVIORAL_SRAM` behavioral fallback for standalone simulation).
4. **`bootloader_host_if`**: SPI Mode 0 slave command decoder for firmware loading, TX/RX FIFO streaming, CPU control (`START`/`STOP`/`RESET_CPU`), and status readback. Runtime instruction-memory writes while the CPU is executing are rejected and flagged via `IMEM_ERR`.
5. **`execution_core`**: Deterministic 3-phase execution engine featuring:
   - 8-bit Output/Input Shift Registers (`OSR`/`ISR`) with selectable **MSB-first or LSB-first** shifting on both `OP_OUT` and `OP_IN`.
   - Zero-overhead 1-bit **Side-Set** clock output (`uo_out[0]`) and 0–7 cycle per-instruction delay.
   - Hardware-enforced 8-bit **open-drain mask** (`open_drain_mask`) for safe I²C bus sharing and clock stretching (`OP_WAIT`).
   - Configurable conditional branch pin (`JMPPIN`), 6-bit scratch counter, and explicit `HALT` state.
6. **`protocol_emulator_top` / `tt_um_protocol_emulator`**: Top-level integration and Tiny Tapeout I/O gating (all `uo_out`, `uio_out`, and `uio_oe` pins are forced to `0` when `ena == 0` or `rst_n == 0`).

### Pinout Summary

| Pin Group | Bit | Signal | Direction | Description |
| :--- | :--- | :--- | :--- | :--- |
| `ui_in` | `[0]` | `host_load_mode` | Input | Forces CPU paused for bootloader access when high |
| `ui_in` | `[1]` | `host_spi_cs_n` | Input | Host SPI Chip Select (active low) |
| `ui_in` | `[2]` | `host_spi_sck` | Input | Host SPI Clock (Mode 0, $f_{\text{SPI}} \le f_{\text{clk}}/8$) |
| `ui_in` | `[3]` | `host_spi_mosi` | Input | Host SPI MOSI |
| `ui_in` | `[7:4]` | Unused | Input | Tied off internally |
| `uo_out` | `[0]` | `side_set_clk` | Output | Dedicated Side-Set clock output (e.g., SPI SCLK) |
| `uo_out` | `[1]` | `spi_miso` | Output | Host SPI MISO |
| `uo_out` | `[2]` | `tx_full` | Output | TX FIFO full status flag |
| `uo_out` | `[3]` | `rx_ready` | Output | RX FIFO not-empty (`~rx_empty`) status flag |
| `uo_out` | `[7:4]` | `proto_tx[3:0]` | Output | Debug mirror of `uio[3:0]` output latches |
| `uio` | `[7:0]` | `protocol_gpio[7:0]` | Bidir | Programmable protocol I/O (Hi-Z on reset) |

## How to test

1. **Assemble Firmware**: Compile any `.asm` program in `firmware/` (`uart_tx`, `uart_rx`, `spi_master`, `i2c_master`) using `python3 tools/assembler.py`.
2. **Load Program over Host SPI (Mode 0, $f_{\text{SPI}} \le f_{\text{clk}}/8$)**:
   - Follow the safe programming sequence: **STOP → RESET_CPU → WRITE_IMEM → START** (automated in `tools/host_driver.py`).
   - Stream outbound protocol bytes with `CMD_WRITE_TX` and read received bytes with `CMD_READ_RX`.
3. **Run Verified Protocol Examples**:
   - **UART TX / RX (8N1)**: Transmits on `uio[0]` and receives on `uio[1]` with cycle-exact bit timing.
   - **SPI Mode 0 Master**: Drives `SCLK` on `uo_out[0]` via Side-Set, `MOSI` on `uio[1]`, and samples `MISO` on `uio[2]`.
   - **I²C Open-Drain Master**: Drives `SCL` (`uio[3]`) and `SDA` in hardware-enforced open-drain mode, supporting slave clock stretching and ACK/NACK readback.
4. **Local Verification**: Run `make all` for the SystemVerilog suite (both behavioral and IHP macro models) and `make -C test -B` for the Cocotb suite.

## External hardware

- An external host microcontroller (e.g., RP2040, STM32, or Raspberry Pi) connected to `ui_in[3:0]` and `uo_out[1]` over SPI Mode 0 to upload protocol firmware and stream TX/RX FIFO payloads.
- External pull-up resistors (e.g., 4.7 kΩ to 3.3 V) on `SDA` and `SCL` (`uio[3]`) when running open-drain I²C firmware.
