#!/usr/bin/env python3
"""
tools/host_driver.py — Host SPI Mode 0 Control SDK for the Frozen v2.2
Quad-Core + Dual-SRAM Protocol Emulator SoC (tt_um_protocol_emulator).

Implements all 11 SPI Mode 0 commands (0x00..0x0A) and the full register map
(0x00..0x3F) in src/protocol_emulator_v2_top.sv (soc_v2_pkg):
    - 4 KB Main IMEM SRAM flashing & 33-clock Hardware Fast-Boot L0 loader
    - Direct SM0..SM3 L0 IMEM flashing (CMD_LOAD_L0)
    - 4 KB Data SRAM byte streaming (2 KB TX buffer + 2 KB RX ring / RLE)
    - 16.8 Fractional Clock Divider + DPLL edge-sync programming
    - Framing Co-Processor (Manchester / USB NRZI / CAN Stuff + CRC-32/16/5/15)
    - Autonomous TX/RX Ring DMA & EOF Frame Descriptors
    - Zero-Bubble RLE Bus Replay / Arbitrary Pattern Generator
    - 1-Byte / 2-Byte Masked Pattern-Match Deterministic Fault Injector
    - 24-Bit Hardware RX SOF/EOF Frame Timestamps (16.67 ns @ 60 MHz)
    - Internal Silicon Self-Test Loopback (GPIO, OD Pull-Up, Pair-Swap, CoProc)

Compatible with Linux/Raspberry Pi (`spidev`), FT232H/RP2040 callbacks
(`CallableSpiTransport`), or offline testing (`MockAsicV2SpiTransport`).

Usage:
    python3 tools/host_driver.py --self-test
"""

from __future__ import annotations

import argparse
import time
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Deque, Dict, List, Optional, Sequence, Tuple


# =============================================================================
# Frozen v2.2 SPI Commands & Register Map (Matches soc_v2_pkg)
# =============================================================================
CMD_NOP = 0x00
CMD_WRITE_IMEM = 0x01
CMD_WRITE_TX = 0x02
CMD_READ_RX = 0x03
CMD_CTRL = 0x04
CMD_STATUS = 0x05
CMD_WRITE_REG = 0x06
CMD_READ_REG = 0x07
CMD_WRITE_DMEM = 0x08
CMD_READ_DMEM = 0x09
CMD_LOAD_L0 = 0x0A

REG_SM_RUN = 0x00
REG_SM_RESET = 0x01
REG_SM_SEL = 0x02
REG_SM_HALTED = 0x03
REG_IRQ_SET = 0x04
REG_IRQ_CLR = 0x05
REG_IMEM_LOAD = 0x06
REG_FIFO_STAT = 0x07
REG_COPROC_CFG = 0x08
REG_COPROC_CFG2 = 0x09
REG_COPROC_STAT = 0x0A
REG_CARRIER_CFG = 0x0B
REG_LOOPBACK_CFG = 0x0C

REG_TX_DMA_BASE_LO = 0x10
REG_TX_DMA_BASE_HI = 0x11
REG_TX_DMA_LEN_LO = 0x12
REG_TX_DMA_LEN_HI = 0x13
REG_TX_DMA_CTRL = 0x14
REG_RX_DMA_CTRL = 0x15
REG_RX_CONSUME_LO = 0x16
REG_RX_CONSUME_HI = 0x17
REG_RX_DESC_START_LO = 0x18
REG_RX_DESC_START_HI = 0x19
REG_RX_DESC_LEN_LO = 0x1A
REG_RX_DESC_LEN_HI = 0x1B
REG_RX_RING_CNT_LO = 0x1C
REG_RX_RING_CNT_HI = 0x1D

REG_RLE_START_LO = 0x20
REG_RLE_START_HI = 0x21
REG_RLE_COUNT_LO = 0x22
REG_RLE_COUNT_HI = 0x23
REG_RLE_CTRL = 0x24

REG_FAULT_CFG = 0x28
REG_FAULT_OFF_LO = 0x29
REG_FAULT_OFF_HI = 0x2A
REG_FAULT_LEN = 0x2B
REG_FAULT_PAT_CFG = 0x2C
REG_FAULT_PAT0 = 0x2D
REG_FAULT_PAT1 = 0x2E
REG_FAULT_MASK0 = 0x2F

REG_CLKDIV_INT_LO = 0x30
REG_CLKDIV_INT_HI = 0x31
REG_CLKDIV_FRAC = 0x32
REG_CLKDIV_APPLY = 0x33
REG_RX_CRC_0 = 0x34
REG_RX_CRC_1 = 0x35
REG_RX_CRC_2 = 0x36
REG_RX_CRC_3 = 0x37
REG_FAULT_MASK1 = 0x38
REG_TS_CTRL = 0x39
REG_TS_SOF_0 = 0x3A
REG_TS_SOF_1 = 0x3B
REG_TS_SOF_2 = 0x3C
REG_TS_EOF_0 = 0x3D
REG_TS_EOF_1 = 0x3E
REG_TS_EOF_2 = 0x3F

# Framing Co-Processor Modes
LINE_BYPASS = 0
LINE_MANCHESTER = 1
LINE_USB_NRZI = 2
LINE_CAN_STUFF = 3

CRC_MODE_ETH32 = 0
CRC_MODE_USB16 = 1
CRC_MODE_USB5 = 2
CRC_MODE_CAN15 = 3

# Fault Injector Modes
FAULT_OFF = 0
FAULT_BIT_FLIP = 1
FAULT_BIT_FORCE0 = 2
FAULT_BIT_FORCE1 = 3
FAULT_GLITCH_INV = 4
FAULT_GLITCH_0 = 5
FAULT_GLITCH_1 = 6

# Gateway Crossbar Modes
GW_OFF = 0
GW_SM0_TO_SM1 = 1
GW_SM2_TO_SM0 = 2
GW_BIDIR_SM0_SM1 = 3

MAX_IMEM_WORDS = 2048
MAX_DMEM_BYTES = 4096
MAX_L0_WORDS = 32
SLOT_STRIDE = 64
FIFO_DEPTH = 8
DEFAULT_FCLK_HZ = 60_000_000


# =============================================================================
# Decoded Hardware Structs & Exceptions
# =============================================================================
class ProtocolEmulatorError(RuntimeError):
    """Raised on hardware status errors or invalid host commands."""


@dataclass(frozen=True)
class AsicStatusV2:
    """Decoded 8-bit CMD_STATUS (0x05) word from protocol_emulator_v2_top."""

    raw: int
    rx_desc_valid: bool
    tx_dma_done: bool
    fault_triggered: bool
    replay_active: bool
    rx_ring_ovf: bool
    imem_err: bool
    any_halted: bool
    any_running: bool

    @classmethod
    def from_byte(cls, value: int) -> "AsicStatusV2":
        b = value & 0xFF
        return cls(
            raw=b,
            rx_desc_valid=bool(b & (1 << 7)),
            tx_dma_done=bool(b & (1 << 6)),
            fault_triggered=bool(b & (1 << 5)),
            replay_active=bool(b & (1 << 4)),
            rx_ring_ovf=bool(b & (1 << 3)),
            imem_err=bool(b & (1 << 2)),
            any_halted=bool(b & (1 << 1)),
            any_running=bool(b & (1 << 0)),
        )


@dataclass(frozen=True)
class RxFrameDescriptor:
    valid: bool
    crc_ok: bool
    ring_ovf: bool
    start_offset: int
    length: int


@dataclass(frozen=True)
class FrameTimestamps:
    sof_valid: bool
    eof_valid: bool
    sof_cycles: int
    eof_cycles: int

    @property
    def duration_cycles(self) -> int:
        return (self.eof_cycles - self.sof_cycles) & 0xFFFFFF

    def duration_ns(self, f_clk: int = DEFAULT_FCLK_HZ) -> float:
        return (self.duration_cycles * 1e9) / f_clk


# =============================================================================
# Stateless SPI Mode 0 Frame Builders
# =============================================================================
class SpiFrameBuilderV2:
    """Builds exact SPI Mode 0 frames for host_spi_bridge_v2."""

    @staticmethod
    def write_imem(words: Sequence[int], start_addr: int = 0) -> bytes:
        if not (0 <= start_addr < MAX_IMEM_WORDS) or start_addr + len(words) > MAX_IMEM_WORDS:
            raise ValueError(f"IMEM write [{start_addr}..{start_addr+len(words)-1}] exceeds 2048 words")
        buf = bytearray([CMD_WRITE_IMEM, (start_addr >> 8) & 0xFF, start_addr & 0xFF])
        for w in words:
            buf.extend([(w >> 8) & 0xFF, w & 0xFF])
        return bytes(buf)

    @staticmethod
    def load_l0(sm_id: int, words: Sequence[int], start_addr: int = 0) -> bytes:
        if not (0 <= sm_id <= 3):
            raise ValueError(f"Invalid sm_id {sm_id} (expected 0..3)")
        if not (0 <= start_addr < MAX_L0_WORDS) or start_addr + len(words) > MAX_L0_WORDS:
            raise ValueError(f"L0 write exceeds 32 instructions for SM{sm_id}")
        hdr = ((sm_id & 0x3) << 6) | (start_addr & 0x3F)
        buf = bytearray([CMD_LOAD_L0, hdr])
        for w in words:
            buf.extend([(w >> 8) & 0xFF, w & 0xFF])
        return bytes(buf)

    @staticmethod
    def write_tx(payload: Sequence[int] | bytes) -> bytes:
        return bytes([CMD_WRITE_TX]) + bytes(payload)

    @staticmethod
    def read_rx(count: int) -> bytes:
        return bytes([CMD_READ_RX]) + bytes([0xFF] * count)

    @staticmethod
    def ctrl(run_mask: int = 0, rst_all: bool = False, clr_fifos: bool = False, clr_errs: bool = False) -> bytes:
        val = (run_mask & 0xF) | (0x10 if rst_all else 0) | (0x20 if clr_fifos else 0) | (0x40 if clr_errs else 0)
        return bytes([CMD_CTRL, val])

    @staticmethod
    def status() -> bytes:
        return bytes([CMD_STATUS, 0x00])

    @staticmethod
    def write_regs(start_reg: int, values: Sequence[int] | bytes) -> bytes:
        return bytes([CMD_WRITE_REG, start_reg & 0xFF]) + bytes(values)

    @staticmethod
    def read_regs(start_reg: int, count: int = 1) -> bytes:
        return bytes([CMD_READ_REG, start_reg & 0xFF]) + bytes([0x00] * count)

    @staticmethod
    def write_dmem(start_addr: int, data: Sequence[int] | bytes) -> bytes:
        if not (0 <= start_addr < MAX_DMEM_BYTES) or start_addr + len(data) > MAX_DMEM_BYTES:
            raise ValueError("DMEM write exceeds 4096 bytes")
        return bytes([CMD_WRITE_DMEM, (start_addr >> 8) & 0xFF, start_addr & 0xFF]) + bytes(data)

    @staticmethod
    def read_dmem(start_addr: int, count: int) -> bytes:
        if not (0 <= start_addr < MAX_DMEM_BYTES) or start_addr + count > MAX_DMEM_BYTES:
            raise ValueError("DMEM read exceeds 4096 bytes")
        # 1 dummy byte after 16-bit address for 1-cycle SRAM prefetch
        return bytes([CMD_READ_DMEM, (start_addr >> 8) & 0xFF, start_addr & 0xFF, 0x00]) + bytes([0x00] * count)


# =============================================================================
# Transport Abstraction Layer
# =============================================================================
class SpiTransport(ABC):
    @abstractmethod
    def transfer(self, tx_bytes: bytes) -> bytes:
        """Asserts CS_N low, transfers tx_bytes MSB-first in SPI Mode 0, deasserts CS_N."""


class CallableSpiTransport(SpiTransport):
    def __init__(self, xfer_fn: Callable[[bytes], bytes]) -> None:
        self._xfer_fn = xfer_fn

    def transfer(self, tx_bytes: bytes) -> bytes:
        return bytes(self._xfer_fn(tx_bytes))


class SpidevTransport(SpiTransport):
    """Linux/Raspberry Pi hardware SPI transport (ensure f_SPI <= f_clk / 8, e.g. <= 7.5 MHz @ 60 MHz)."""

    def __init__(self, bus: int = 0, device: int = 0, max_speed_hz: int = 4_000_000) -> None:
        try:
            import spidev  # type: ignore[import-not-found]
        except ImportError as exc:
            raise ImportError("Install spidev (pip install spidev) to use SpidevTransport.") from exc
        self._spi = spidev.SpiDev()
        self._spi.open(bus, device)
        self._spi.mode = 0
        self._spi.max_speed_hz = max_speed_hz

    def transfer(self, tx_bytes: bytes) -> bytes:
        return bytes(self._spi.xfer2(list(tx_bytes)))

    def close(self) -> None:
        self._spi.close()


class MicroPythonSpiTransport(SpiTransport):
    """
    Tiny Tapeout Demo Board RP2040 MicroPython SPI transport.

    Wire mapping on TT Demo Board:
        ui_in[0]  = host_load_mode (tie LOW for command mode)
        ui_in[1]  = host_spi_cs_n  (pass as `cs_pin`)
        ui_in[2]  = host_spi_sck   (SPI SCK, Mode 0, <= f_clk / 8)
        ui_in[3]  = host_spi_mosi  (SPI MOSI)
        uo_out[1] = host_spi_miso  (SPI MISO)

    Example (MicroPython on RP2040):
        from machine import Pin, SPI
        spi = SPI(0, baudrate=2_000_000, polarity=0, phase=0, sck=Pin(2), mosi=Pin(3), miso=Pin(4))
        cs  = Pin(5, Pin.OUT, value=1)
        asic = ProtocolEmulatorV2(MicroPythonSpiTransport(spi, cs), f_clk=50_000_000)
    """

    def __init__(self, spi_obj: object, cs_pin: object) -> None:
        self._spi = spi_obj
        self._cs = cs_pin

    def transfer(self, tx_bytes: bytes) -> bytes:
        rx = bytearray(len(tx_bytes))
        self._cs.value(0)  # type: ignore[attr-defined]
        try:
            self._spi.write_readinto(tx_bytes, rx)  # type: ignore[attr-defined]
        finally:
            self._cs.value(1)  # type: ignore[attr-defined]
        return bytes(rx)


# =============================================================================
# High-Level v2.2 Protocol Emulator Host SDK
# =============================================================================
class ProtocolEmulatorV2:
    """High-level Python SDK for the frozen v2.2 tt_um_protocol_emulator ASIC."""

    def __init__(self, transport: SpiTransport, f_clk: int = DEFAULT_FCLK_HZ) -> None:
        self.transport = transport
        self.f_clk = f_clk

    # --- Low-Level Register & Status Access ---
    def get_status(self) -> AsicStatusV2:
        rx = self.transport.transfer(SpiFrameBuilderV2.status())
        return AsicStatusV2.from_byte(rx[1])

    def write_reg(self, reg_addr: int, value: int) -> None:
        self.transport.transfer(SpiFrameBuilderV2.write_regs(reg_addr, [value & 0xFF]))

    def write_regs(self, start_reg: int, values: Sequence[int] | bytes) -> None:
        self.transport.transfer(SpiFrameBuilderV2.write_regs(start_reg, values))

    def read_reg(self, reg_addr: int) -> int:
        rx = self.transport.transfer(SpiFrameBuilderV2.read_regs(reg_addr, 1))
        return rx[2]

    def read_regs(self, start_reg: int, count: int) -> List[int]:
        rx = self.transport.transfer(SpiFrameBuilderV2.read_regs(start_reg, count))
        return list(rx[2:])

    # --- Core Execution, Reset & Routing Control ---
    def reset_all(self, clear_fifos: bool = True, clear_errors: bool = True) -> None:
        self.transport.transfer(SpiFrameBuilderV2.ctrl(0, rst_all=True, clr_fifos=clear_fifos, clr_errs=clear_errors))

    def reset_sms(self, reset_mask: int = 0xF, fifo_clear_mask: int = 0xF) -> None:
        self.write_reg(REG_SM_RESET, ((fifo_clear_mask & 0xF) << 4) | (reset_mask & 0xF))

    def run_sms(self, run_mask: int) -> None:
        self.write_reg(REG_SM_RUN, run_mask & 0xF)

    def stop_all(self) -> None:
        self.write_reg(REG_SM_RUN, 0x00)

    def select_sm(
        self,
        active_sm: int = 0,
        gateway_mode: int = GW_OFF,
        tx_dma_route: bool = False,
        rx_dma_sm: int = 2,
    ) -> None:
        if rx_dma_sm not in (0, 2):
            raise ValueError("rx_dma_sm must be 0 (SM0) or 2 (SM2)")
        val = (
            (active_sm & 0x3)
            | ((gateway_mode & 0x3) << 2)
            | (0x10 if tx_dma_route else 0)
            | (0x20 if rx_dma_sm == 0 else 0)
        )
        self.write_reg(REG_SM_SEL, val)

    def read_halted_and_collisions(self) -> Tuple[int, int]:
        v = self.read_reg(REG_SM_HALTED)
        return (v & 0xF), ((v >> 4) & 0xF)

    # --- IMEM (4 KB Main SRAM + 33-Clock Fast-Boot + Direct L0) ---
    @staticmethod
    def parse_hex_file(hex_path: str | Path) -> List[int]:
        words: List[int] = []
        for raw in Path(hex_path).read_text(encoding="utf-8").splitlines():
            tok = raw.strip()
            if not tok or tok.startswith("//") or tok.startswith(";"):
                continue
            words.append(int(tok, 16))
        return words

    def write_imem_words(self, words: Sequence[int], start_addr: int = 0) -> None:
        self.transport.transfer(SpiFrameBuilderV2.write_imem(words, start_addr=start_addr))
        if self.get_status().imem_err:
            raise ProtocolEmulatorError("IMEM_ERR flagged during CMD_WRITE_IMEM (fast-boot loader busy)")

    def write_imem_slot(self, slot_id: int, words: Sequence[int]) -> None:
        if not (0 <= slot_id < 32):
            raise ValueError("slot_id must be in [0..31]")
        if len(words) > MAX_L0_WORDS:
            raise ValueError(f"Slot program length {len(words)} exceeds 32 L0 instructions")
        self.write_imem_words(words, start_addr=slot_id * SLOT_STRIDE)

    def write_imem_slot_hex(self, slot_id: int, hex_path: str | Path) -> List[int]:
        words = self.parse_hex_file(hex_path)
        self.write_imem_slot(slot_id, words)
        return words

    def load_l0_words(self, sm_id: int, words: Sequence[int], start_addr: int = 0) -> None:
        self.transport.transfer(SpiFrameBuilderV2.load_l0(sm_id, words, start_addr=start_addr))

    def load_l0_hex(self, sm_id: int, hex_path: str | Path) -> List[int]:
        words = self.parse_hex_file(hex_path)
        self.load_l0_words(sm_id, words, start_addr=0)
        return words

    def fast_boot_l0(self, sm_id: int, slot_id: int, max_polls: int = 50) -> None:
        self.write_reg(REG_IMEM_LOAD, 0x80 | ((sm_id & 0x3) << 5) | (slot_id & 0x1F))
        for _ in range(max_polls):
            if (self.read_reg(REG_IMEM_LOAD) & 0x80) == 0:
                return
        raise TimeoutError(f"Fast-boot loader timed out loading slot {slot_id} -> SM{sm_id}")

    # --- 8-Byte Per-SM FIFOs ---
    def write_tx(self, payload: Sequence[int] | bytes) -> None:
        if payload:
            self.transport.transfer(SpiFrameBuilderV2.write_tx(payload))

    def read_rx(self, count: int) -> bytes:
        if count <= 0:
            return b""
        return self.transport.transfer(SpiFrameBuilderV2.read_rx(count))[1:]

    def read_fifo_status(self) -> Dict[str, int | bool]:
        v = self.read_reg(REG_FIFO_STAT)
        return {
            "rx_full": bool(v & 0x80),
            "rx_empty": bool(v & 0x40),
            "tx_full": bool(v & 0x20),
            "tx_empty": bool(v & 0x10),
            "rx_count": v & 0x0F,
        }

    def drain_rx(self, max_bytes: int = 64) -> bytes:
        out = bytearray()
        for _ in range(max_bytes):
            if self.read_fifo_status()["rx_empty"]:
                break
            out.extend(self.read_rx(1))
        return bytes(out)

    # --- 16.8 Fractional Clock Divider & DPLL ---
    def set_clkdiv(
        self,
        sm_id: int,
        div_int: int,
        div_frac: int = 0,
        dpll_en: bool = False,
        dpll_pin: int = 0,
    ) -> None:
        self.write_regs(
            REG_CLKDIV_INT_LO,
            [
                div_int & 0xFF,
                (div_int >> 8) & 0xFF,
                div_frac & 0xFF,
                0x80 | ((dpll_pin & 0x7) << 3) | (0x04 if dpll_en else 0) | (sm_id & 0x3),
            ],
        )

    def set_baud(
        self,
        sm_id: int,
        target_hz: float,
        ticks_per_bit: int = 1,
        dpll_en: bool = False,
        dpll_pin: int = 0,
    ) -> Tuple[int, int]:
        ideal = self.f_clk / (target_hz * ticks_per_bit)
        div_int = int(ideal)
        div_frac = int(round((ideal - div_int) * 256.0))
        if div_frac == 256:
            div_int += 1
            div_frac = 0
        self.set_clkdiv(sm_id, div_int, div_frac, dpll_en=dpll_en, dpll_pin=dpll_pin)
        return div_int, div_frac

    # --- Framing Co-Processor & Loopback Self-Test ---
    def configure_coproc(
        self,
        line_mode: int = LINE_BYPASS,
        crc_mode: int = CRC_MODE_ETH32,
        tp_idl_en: bool = True,
        sfd_match_en: bool = False,
        tx_pin_en: bool = False,
        diff_en: bool = False,
        manch_half_clks: int = 3,
        rx_pin_sel: int = 2,
        coproc_loopback: bool = False,
    ) -> None:
        cfg1 = (
            (line_mode & 0x3)
            | ((crc_mode & 0x3) << 2)
            | (0x10 if tp_idl_en else 0)
            | (0x20 if sfd_match_en else 0)
            | (0x40 if tx_pin_en else 0)
            | (0x80 if diff_en else 0)
        )
        cfg2 = (manch_half_clks & 0xF) | (0x10 if coproc_loopback else 0) | ((rx_pin_sel & 0x7) << 5)
        self.write_regs(REG_COPROC_CFG, [cfg1, cfg2])

    def configure_loopback(
        self,
        gpio: bool = False,
        coproc: bool = False,
        od_pullup: bool = False,
        pair_swap: bool = False,
    ) -> None:
        val = (
            (0x01 if gpio else 0)
            | (0x02 if coproc else 0)
            | (0x04 if od_pullup else 0)
            | (0x08 if pair_swap else 0)
        )
        self.write_reg(REG_LOOPBACK_CFG, val)

    # --- 4 KB Data SRAM & TX/RX Ring DMA ---
    def write_dmem(self, start_addr: int, data: Sequence[int] | bytes) -> None:
        self.transport.transfer(SpiFrameBuilderV2.write_dmem(start_addr, data))

    def read_dmem(self, start_addr: int, count: int) -> bytes:
        if count <= 0:
            return b""
        return self.transport.transfer(SpiFrameBuilderV2.read_dmem(start_addr, count))[4:]

    def start_tx_dma(self, base: int, length: int) -> None:
        self.write_regs(
            REG_TX_DMA_BASE_LO,
            [
                base & 0xFF,
                (base >> 8) & 0x07,
                length & 0xFF,
                (length >> 8) & 0x0F,
                0x01,  # tx_dma_start pulse
            ],
        )

    def configure_rx_dma(self, enable: bool = True, clear: bool = False, ack_desc: bool = False) -> None:
        val = (0x01 if enable else 0) | (0x02 if clear else 0) | (0x04 if ack_desc else 0)
        self.write_reg(REG_RX_DMA_CTRL, val)

    def read_rx_descriptor(self) -> RxFrameDescriptor:
        b = self.read_regs(REG_RX_DESC_START_LO, 4)
        return RxFrameDescriptor(
            valid=bool(b[1] & 0x80),
            crc_ok=bool(b[1] & 0x40),
            ring_ovf=bool(b[1] & 0x20),
            start_offset=((b[1] & 0x07) << 8) | b[0],
            length=((b[3] & 0x0F) << 8) | b[2],
        )

    def consume_rx_ring(self, length: int, keep_enabled: bool = True) -> None:
        self.write_regs(REG_RX_CONSUME_LO, [length & 0xFF, (length >> 8) & 0x0F])
        self.write_reg(REG_RX_DMA_CTRL, (0x01 if keep_enabled else 0) | 0x08)

    # --- RLE Bus Replay ---
    def load_rle_vectors(
        self,
        vectors: Sequence[Tuple[int, int, int]],
        start_word: int = 512,
        loop: bool = False,
    ) -> None:
        """
        Loads `(oe, out, hold_cycles)` RLE tuples into DMEM starting at 32-bit word
        `start_word` (each vector holds for `hold_cycles + 1` clocks).
        """
        raw = bytearray()
        for oe, out, hold in vectors:
            raw.extend([hold & 0xFF, (hold >> 8) & 0xFF, out & 0xFF, oe & 0xFF])
        self.write_dmem(start_word * 4, raw)
        cnt = len(vectors)
        self.write_regs(
            REG_RLE_START_LO,
            [start_word & 0xFF, (start_word >> 8) & 0x03, cnt & 0xFF, (cnt >> 8) & 0x07, 0x04 if loop else 0x00],
        )

    def start_rle_replay(self, loop: bool = False) -> None:
        self.write_reg(REG_RLE_CTRL, 0x01 | (0x04 if loop else 0))

    def stop_rle_replay(self) -> None:
        self.write_reg(REG_RLE_CTRL, 0x02)

    # --- Deterministic Pattern-Match Fault Injector ---
    def configure_fault_injector(
        self,
        enable: bool,
        mode: int = FAULT_GLITCH_INV,
        offset: int = 0,
        length: int = 0,
        pin_mask: int = 0b11,
        pat_en: bool = False,
        pat_2byte: bool = False,
        pat_msb: bool = False,
        pat0: int = 0x00,
        pat1: int = 0x00,
        mask0: int = 0xFF,
        mask1: int = 0xFF,
    ) -> None:
        pat_cfg = (0x01 if pat_en else 0) | (0x02 if pat_2byte else 0) | (0x04 if pat_msb else 0)
        cfg = (0x01 if enable else 0) | ((mode & 0x7) << 1) | ((pin_mask & 0x3) << 4)
        self.write_regs(
            REG_FAULT_CFG,
            [cfg, offset & 0xFF, (offset >> 8) & 0xFF, length & 0xFF, pat_cfg, pat0 & 0xFF, pat1 & 0xFF, mask0 & 0xFF],
        )
        self.write_reg(REG_FAULT_MASK1, mask1 & 0xFF)

    def disable_fault_injector(self) -> None:
        self.write_reg(REG_FAULT_CFG, 0x00)

    # --- One-Call Assembly + Flash Helpers (.asm -> Silicon) ---
    @staticmethod
    def assemble_source(source_or_path: str | Path, is_inline: bool = False) -> List[int]:
        """Assembles a v2.2 .asm file (or inline assembly string) into 16-bit machine words."""
        import sys as _sys
        tools_dir = str(Path(__file__).resolve().parent)
        if tools_dir not in _sys.path:
            _sys.path.insert(0, tools_dir)
        from assembler import ProtocolAssemblerV2

        if is_inline:
            asm = ProtocolAssemblerV2("<inline>")
            asm.assemble(str(source_or_path))
        else:
            path = Path(source_or_path)
            asm = ProtocolAssemblerV2(str(path))
            asm.assemble(path.read_text(encoding="utf-8"))
        return asm.to_contiguous_words()

    def load_asm_to_l0(self, sm_id: int, source_or_path: str | Path, is_inline: bool = False) -> List[int]:
        """Assembles a v2.2 .asm program and writes it directly to target SM L0 IMEM."""
        words = self.assemble_source(source_or_path, is_inline=is_inline)
        self.load_l0_words(sm_id, words)
        return words

    def write_imem_slot_asm(
        self,
        slot_id: int,
        source_or_path: str | Path,
        is_inline: bool = False,
        fast_boot_sm: Optional[int] = None,
    ) -> List[int]:
        """Assembles a v2.2 .asm program into Main IMEM slot (0..31) and optionally fast-boots an SM."""
        words = self.assemble_source(source_or_path, is_inline=is_inline)
        self.write_imem_slot(slot_id, words)
        if fast_boot_sm is not None:
            self.fast_boot_l0(fast_boot_sm, slot_id)
        return words

    # --- 24-Bit Hardware RX Timestamps ---
    def clear_timestamps(self) -> None:
        self.write_reg(REG_TS_CTRL, 0x01)

    def read_timestamps(self) -> FrameTimestamps:
        b = self.read_regs(REG_TS_CTRL, 7)
        sof = b[1] | (b[2] << 8) | (b[3] << 16)
        eof = b[4] | (b[5] << 8) | (b[6] << 16)
        return FrameTimestamps(sof_valid=bool(b[0] & 1), eof_valid=bool(b[0] & 2), sof_cycles=sof, eof_cycles=eof)

    # --- Complete v2.2 Register & Live Silicon Polling Helpers ---
    def read_coproc_status(self) -> Dict[str, bool]:
        """Reads REG_COPROC_STAT (0x0A): rx_active, tx_busy, rx_crc_match, rx_stuff_err, sfd_locked."""
        v = self.read_reg(REG_COPROC_STAT)
        return {
            "rx_active": bool(v & 0x80),
            "tx_busy": bool(v & 0x40),
            "rx_crc_match": bool(v & 0x20),
            "rx_stuff_err": bool(v & 0x10),
            "sfd_locked": bool(v & 0x08),
        }

    def read_rx_crc(self) -> int:
        """Reads live 32-bit finalized Co-Processor RX CRC (REG_RX_CRC_0..3, 0x34..0x37)."""
        b0, b1, b2, b3 = self.read_regs(REG_RX_CRC_0, 4)
        return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)

    def read_irqs(self) -> int:
        """Reads the shared 8-bit inter-core IRQ sync register (REG_IRQ_SET, 0x04)."""
        return self.read_reg(REG_IRQ_SET)

    def set_irq(self, mask: int) -> None:
        """Sets one or more shared IRQ flags (bitmask 0..255) via REG_IRQ_SET (0x04)."""
        self.write_reg(REG_IRQ_SET, mask & 0xFF)

    def clear_irq(self, mask: int) -> None:
        """Clears one or more shared IRQ flags (bitmask 0..255) via REG_IRQ_CLR (0x05)."""
        self.write_reg(REG_IRQ_CLR, mask & 0xFF)

    def configure_carrier_and_irq(self, ext_carrier_en: bool = False, tx_dma_irq7_en: bool = False) -> None:
        """Configures REG_CARRIER_CFG (0x0B): external RX carrier detect & TX DMA done -> IRQ7."""
        self.write_reg(REG_CARRIER_CFG, (0x01 if ext_carrier_en else 0) | (0x02 if tx_dma_irq7_en else 0))

    def read_rx_ring_count(self) -> int:
        """Reads current occupied byte count in the 2 KB RX Ring Buffer (REG_RX_RING_CNT_LO/HI)."""
        lo, hi = self.read_regs(REG_RX_RING_CNT_LO, 2)
        return lo | ((hi & 0x0F) << 8)

    def wait_sm_halted(self, sm_mask: int, timeout_s: float = 1.0, poll_s: float = 0.001) -> Tuple[int, int]:
        """Polls REG_SM_HALTED until all bits in `sm_mask` are halted."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            halted, coll = self.read_halted_and_collisions()
            if (halted & sm_mask) == sm_mask:
                return halted, coll
            time.sleep(poll_s)
        raise TimeoutError(f"SM mask 0b{sm_mask:04b} did not halt within {timeout_s:.3f}s")

    def wait_tx_dma_done(self, timeout_s: float = 1.0, poll_s: float = 0.001) -> AsicStatusV2:
        """Polls CMD_STATUS until tx_dma_done asserts."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            st = self.get_status()
            if st.tx_dma_done:
                return st
            time.sleep(poll_s)
        raise TimeoutError(f"TX DMA did not complete within {timeout_s:.3f}s")

    def wait_rx_descriptor(self, timeout_s: float = 1.0, poll_s: float = 0.001) -> RxFrameDescriptor:
        """Polls RX descriptor until a completed frame is ready."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            desc = self.read_rx_descriptor()
            if desc.valid:
                return desc
            time.sleep(poll_s)
        raise TimeoutError(f"RX frame descriptor did not arrive within {timeout_s:.3f}s")

    def wait_rle_done(self, timeout_s: float = 1.0, poll_s: float = 0.001) -> None:
        """Polls REG_RLE_CTRL until one-shot RLE Bus Replay finishes."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.read_reg(REG_RLE_CTRL) & 0x02:
                return
            time.sleep(poll_s)
        raise TimeoutError(f"RLE Bus Replay did not finish within {timeout_s:.3f}s")



# =============================================================================
# Offline Behavioral Mock for host_spi_bridge_v2 (Software Unit Testing)
# =============================================================================
class MockAsicV2SpiTransport(SpiTransport):
    """Functional mirror of host_spi_bridge_v2 for offline SDK verification."""

    def __init__(self) -> None:
        self.imem: List[int] = [0x0000] * MAX_IMEM_WORDS
        self.l0: List[List[int]] = [[0x0000] * MAX_L0_WORDS for _ in range(4)]
        self.dmem: bytearray = bytearray(MAX_DMEM_BYTES)
        self.regs: bytearray = bytearray(64)
        self.tx_fifos: List[Deque[int]] = [deque() for _ in range(4)]
        self.rx_fifos: List[Deque[int]] = [deque() for _ in range(4)]
        self.clkdiv: List[Tuple[int, int, bool, int]] = [(1, 0, False, 0) for _ in range(4)]
        self.imem_err = False
        self.rx_desc_valid = False
        self.tx_dma_done = False

    def _active_sm(self) -> int:
        return self.regs[REG_SM_SEL] & 0x3

    def _status_byte(self) -> int:
        run_mask = self.regs[REG_SM_RUN] & 0xF
        return (
            ((1 if self.rx_desc_valid else 0) << 7)
            | ((1 if self.tx_dma_done else 0) << 6)
            | ((1 if self.imem_err else 0) << 2)
            | (1 if run_mask else 0)
        )

    def _read_reg(self, addr: int) -> int:
        addr &= 0x3F
        if addr == REG_FIFO_STAT:
            sm = self._active_sm()
            rxq, txq = self.rx_fifos[sm], self.tx_fifos[sm]
            return (
                ((1 if len(rxq) >= FIFO_DEPTH else 0) << 7)
                | ((1 if len(rxq) == 0 else 0) << 6)
                | ((1 if len(txq) >= FIFO_DEPTH else 0) << 5)
                | ((1 if len(txq) == 0 else 0) << 4)
                | (len(rxq) & 0xF)
            )
        return self.regs[addr]

    def _write_reg(self, addr: int, val: int) -> None:
        addr &= 0x3F
        val &= 0xFF
        if addr == REG_IRQ_SET:
            self.regs[REG_IRQ_SET] = (self.regs[REG_IRQ_SET] | val) & 0xFF
            self.regs[REG_IRQ_CLR] = self.regs[REG_IRQ_SET]
            return
        if addr == REG_IRQ_CLR:
            self.regs[REG_IRQ_SET] = (self.regs[REG_IRQ_SET] & ~val) & 0xFF
            self.regs[REG_IRQ_CLR] = self.regs[REG_IRQ_SET]
            return
        self.regs[addr] = val
        if addr == REG_IMEM_LOAD and (val & 0x80):
            sm_id = (val >> 5) & 0x3
            slot_id = val & 0x1F
            base = slot_id * SLOT_STRIDE
            self.l0[sm_id] = list(self.imem[base : base + MAX_L0_WORDS])
            self.regs[REG_IMEM_LOAD] = val & 0x7F  # Loader finishes immediately in mock
        elif addr == REG_CLKDIV_APPLY and (val & 0x80):
            sm_id = val & 0x3
            d_int = self.regs[REG_CLKDIV_INT_LO] | (self.regs[REG_CLKDIV_INT_HI] << 8)
            d_frac = self.regs[REG_CLKDIV_FRAC]
            self.clkdiv[sm_id] = (d_int, d_frac, bool(val & 0x04), (val >> 3) & 0x7)

    def transfer(self, tx_bytes: bytes) -> bytes:
        if not tx_bytes:
            return b""
        cmd = tx_bytes[0]
        rx = bytearray([self._status_byte()])

        if cmd == CMD_WRITE_IMEM and len(tx_bytes) >= 3:
            addr = ((tx_bytes[1] << 8) | tx_bytes[2]) & 0x7FF
            for i in range(3, len(tx_bytes) - 1, 2):
                self.imem[addr] = (tx_bytes[i] << 8) | tx_bytes[i + 1]
                addr = (addr + 1) & 0x7FF
            rx.extend([0x00] * (len(tx_bytes) - 1))

        elif cmd == CMD_LOAD_L0 and len(tx_bytes) >= 2:
            sm_id = (tx_bytes[1] >> 6) & 0x3
            addr = tx_bytes[1] & 0x1F
            for i in range(2, len(tx_bytes) - 1, 2):
                self.l0[sm_id][addr] = (tx_bytes[i] << 8) | tx_bytes[i + 1]
                addr = (addr + 1) & 0x1F
            rx.extend([0x00] * (len(tx_bytes) - 1))

        elif cmd == CMD_WRITE_TX:
            q = self.tx_fifos[self._active_sm()]
            for b in tx_bytes[1:]:
                if len(q) < FIFO_DEPTH:
                    q.append(b)
                rx.append(0x00)

        elif cmd == CMD_READ_RX:
            q = self.rx_fifos[self._active_sm()]
            for _ in tx_bytes[1:]:
                rx.append(q.popleft() if q else 0x00)

        elif cmd == CMD_CTRL and len(tx_bytes) >= 2:
            ctrl = tx_bytes[1]
            self.regs[REG_SM_RUN] = ctrl & 0xF
            if ctrl & 0x20:
                for q in self.tx_fifos + self.rx_fifos:
                    q.clear()
            if ctrl & 0x50:
                self.imem_err = False
            rx.extend([0x00] * (len(tx_bytes) - 1))

        elif cmd == CMD_STATUS:
            rx.extend([self._status_byte()] * (len(tx_bytes) - 1))

        elif cmd == CMD_WRITE_REG and len(tx_bytes) >= 2:
            addr = tx_bytes[1]
            rx.append(0x00)
            for b in tx_bytes[2:]:
                self._write_reg(addr, b)
                addr = (addr + 1) & 0xFF
                rx.append(0x00)

        elif cmd == CMD_READ_REG and len(tx_bytes) >= 2:
            addr = tx_bytes[1]
            rx.append(0x00)
            for _ in tx_bytes[2:]:
                rx.append(self._read_reg(addr))
                addr = (addr + 1) & 0xFF

        elif cmd == CMD_WRITE_DMEM and len(tx_bytes) >= 3:
            addr = ((tx_bytes[1] << 8) | tx_bytes[2]) & 0xFFF
            rx.extend([0x00, 0x00])
            for b in tx_bytes[3:]:
                self.dmem[addr] = b
                addr = (addr + 1) & 0xFFF
                rx.append(0x00)

        elif cmd == CMD_READ_DMEM and len(tx_bytes) >= 4:
            addr = ((tx_bytes[1] << 8) | tx_bytes[2]) & 0xFFF
            rx.extend([0x00, 0x00, 0x00])  # addr_hi, addr_lo, dummy
            for _ in tx_bytes[4:]:
                rx.append(self.dmem[addr])
                addr = (addr + 1) & 0xFFF
        else:
            rx.extend([0x00] * (len(tx_bytes) - 1))

        return bytes(rx)


# =============================================================================
# Built-In v2.2 SDK Self-Test
# =============================================================================
def run_self_test() -> None:
    mock = MockAsicV2SpiTransport()
    soc = ProtocolEmulatorV2(mock, f_clk=60_000_000)

    # 1. Main 4 KB IMEM Slot Flash + 33-Clock Fast-Boot into SM0 L0
    eth_tx = [0xE0DB, 0xE0DD, 0xE0D3, 0xA000, 0xE03F, 0x4030, 0x80C5, 0x4031, 0x8047, 0xE01F, 0x4032, 0x80CA, 0xE0F8]
    soc.write_imem_slot(2, eth_tx)
    soc.fast_boot_l0(sm_id=0, slot_id=2)
    assert mock.l0[0][: len(eth_tx)] == eth_tx
    print("[PASS] SDK Test 1: 4 KB IMEM slot write & 33-clk hardware fast-boot into SM0 L0")

    # 2. Direct L0 load + 16.8 Fractional Clock Divider + Loopback config
    soc.load_l0_words(1, [0xE0DE, 0xE0D6, 0x6031, 0x8085, 0x8002, 0xE0F8])
    d_int, d_frac = soc.set_baud(sm_id=1, target_hz=115200, ticks_per_bit=8, dpll_en=True, dpll_pin=1)
    assert (d_int, d_frac) == (65, 27)
    assert mock.clkdiv[1] == (65, 27, True, 1)
    soc.configure_loopback(gpio=True, od_pullup=True, pair_swap=True)
    assert soc.read_reg(REG_LOOPBACK_CFG) == 0x0D
    print("[PASS] SDK Test 2: Direct L0 load, 16.8 frac baud (65+27/256) & loopback config")

    # 3. 4 KB Data SRAM burst write/read (with dummy byte) & RLE vector packing
    payload = bytes(range(32, 96))
    soc.write_dmem(0x0000, payload)
    assert soc.read_dmem(0x0000, len(payload)) == payload
    soc.load_rle_vectors([(0xFF, 0xA5, 1), (0x0F, 0x0C, 0)], start_word=512, loop=False)
    assert soc.read_dmem(0x0800, 8) == bytes([0x01, 0x00, 0xA5, 0xFF, 0x00, 0x00, 0x0C, 0x0F])
    print("[PASS] SDK Test 3: 4 KB Data SRAM burst R/W & 32-bit RLE vector packing")

    # 4. Pattern-match fault injector & 8-byte FIFO partial drain
    soc.configure_fault_injector(
        enable=True, mode=FAULT_GLITCH_INV, offset=6, length=6, pin_mask=0b11,
        pat_en=True, pat_2byte=True, pat_msb=False, pat0=0x48, pat1=0x49, mask0=0xFF, mask1=0xFF,
    )
    assert soc.read_reg(REG_FAULT_CFG) == 0x39
    assert soc.read_reg(REG_FAULT_PAT0) == 0x48 and soc.read_reg(REG_FAULT_PAT1) == 0x49
    soc.select_sm(active_sm=0)
    mock.rx_fifos[0].extend([0xDE, 0xAD, 0xBE, 0xEF])
    assert soc.read_rx(1) == b"\xDE"
    assert soc.drain_rx() == b"\xAD\xBE\xEF"
    print("[PASS] SDK Test 4: 2-byte pattern fault config & partial 8B FIFO drain")
    # 5. Verify IRQ bus, Carrier/IRQ7 config, CoProc status, RX CRC & RX Ring count APIs
    soc.configure_carrier_and_irq(ext_carrier_en=True, tx_dma_irq7_en=True)
    assert soc.read_reg(REG_CARRIER_CFG) == 0x03
    soc.set_irq(0x81)
    assert (soc.read_irqs() & 0x81) == 0x81
    soc.clear_irq(0x01)
    assert (soc.read_irqs() & 0x81) == 0x80
    assert isinstance(soc.read_coproc_status()["rx_crc_match"], bool)
    assert soc.read_rx_crc() >= 0 and soc.read_rx_ring_count() == 0
    print("[PASS] SDK Test 5: IRQ sync bus, Carrier/DMA-IRQ7, CoProc status, RX CRC & ring APIs")

    print("\nALL v2.2 HOST DRIVER SDK SELF-TESTS PASSED!")


def _parse_int(val: str) -> int:
    return int(val.replace("_", ""), 0)


def _open_driver(args: argparse.Namespace) -> Tuple[ProtocolEmulatorV2, Optional[SpidevTransport]]:
    if args.spidev:
        bus_s, dev_s = args.spidev.split(":", 1)
        tr = SpidevTransport(bus=int(bus_s), device=int(dev_s), max_speed_hz=args.spi_hz)
        return ProtocolEmulatorV2(tr, f_clk=args.fclk), tr
    return ProtocolEmulatorV2(MockAsicV2SpiTransport(), f_clk=args.fclk), None


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="v2.2 Host SPI SDK & CLI for tt_um_protocol_emulator"
    )
    parser.add_argument("--self-test", action="store_true", help="Run offline v2.2 SDK self-test")
    parser.add_argument("--mock", action="store_true", help="Use offline behavioral mock ASIC (default if --spidev omitted)")
    parser.add_argument("--spidev", metavar="BUS:DEV", help="Linux/RPi hardware SPI device (e.g. 0:0)")
    parser.add_argument("--spi-hz", type=int, default=4_000_000, help="Host SPI clock in Hz (<= f_clk/8, default 4 MHz)")
    parser.add_argument("--fclk", type=int, default=DEFAULT_FCLK_HZ, help="ASIC system clock in Hz (default 60 MHz)")

    sub = parser.add_subparsers(dest="cmd")
    sub.add_parser("self-test", help="Run offline v2.2 SDK self-test")
    sub.add_parser("status", help="Print decoded global status, SM halted/collision, FIFO, CoProc, RLE & Fault registers")
    sub.add_parser("reset", help="Stop all cores, reset all SMs/IRQs, clear FIFOs and sticky errors")
    sub.add_parser("stop", help="Stop all 4 state machines immediately")

    p_run = sub.add_parser("run", help="Start selected state machines (bitmask 0..15)")
    p_run.add_argument("--mask", type=_parse_int, required=True, help="4-bit SM run mask (e.g. 0x1, 0b0011, 0xF)")

    p_flash = sub.add_parser("flash", help="Assemble (.asm) or load (.hex) firmware into SM L0 or Main IMEM slot")
    p_flash.add_argument("file", help="Path to .asm or .hex firmware file")
    p_flash.add_argument("--sm", type=int, default=0, choices=[0, 1, 2, 3], help="Target SM (0..3)")
    p_flash.add_argument("--slot", type=int, default=None, help="Load into Main IMEM slot (0..31) instead of direct L0")
    p_flash.add_argument("--fast-boot", action="store_true", help="Trigger 33-clock hardware Fast-Boot from --slot to --sm")
    p_flash.add_argument("--start", action="store_true", help="Start --sm immediately after flashing")

    p_clk = sub.add_parser("clkdiv", help="Configure 16.8 fractional clock divider & optional DPLL edge sync")
    p_clk.add_argument("--sm", type=int, default=0, choices=[0, 1, 2, 3])
    p_clk.add_argument("--baud", type=float, default=None, help="Target baud/bit rate in Hz")
    p_clk.add_argument("--ticks", type=int, default=1, help="Protocol ticks per bit (used with --baud)")
    p_clk.add_argument("--int", dest="div_int", type=_parse_int, default=1, help="Manual 16-bit integer divider")
    p_clk.add_argument("--frac", dest="div_frac", type=_parse_int, default=0, help="Manual 8-bit fractional divider (/256)")
    p_clk.add_argument("--dpll-pin", type=int, default=None, choices=range(8), help="Enable DPLL edge resync on GPIO pin 0..7")

    p_tx = sub.add_parser("tx", help="Push bytes into an SM TX FIFO")
    p_tx.add_argument("--sm", type=int, default=0, choices=[0, 1, 2, 3])
    p_tx.add_argument("--hex", dest="hex_bytes", default=None, help="Hex bytes (e.g. '55 A3 C9' or '55A3C9')")
    p_tx.add_argument("--ascii", default=None, help="ASCII string payload")

    p_rx = sub.add_parser("rx", help="Read bytes from an SM RX FIFO")
    p_rx.add_argument("--sm", type=int, default=0, choices=[0, 1, 2, 3])
    p_rx.add_argument("--count", type=int, default=None, help="Exact number of bytes to read (omit to drain)")

    p_rle = sub.add_parser("replay", help="Load & control 60 MHz zero-bubble RLE Bus Replay")
    p_rle.add_argument("--vectors", default=None, help="Comma-separated oe:out:hold tuples (e.g. '0xFF:0xA5:3,0xFF:0x5A:1')")
    p_rle.add_argument("--word", type=_parse_int, default=512, help="Starting 32-bit DMEM word (0..1023)")
    p_rle.add_argument("--loop", action="store_true", help="Continuous zero-bubble loop mode")
    p_rle.add_argument("--stop", action="store_true", help="Stop active RLE replay")

    p_flt = sub.add_parser("fault", help="Configure or disable Deterministic Pattern-Match Fault Injector")
    p_flt.add_argument("--off", action="store_true", help="Disable fault injector")
    p_flt.add_argument("--mode", default="glitch_inv",
                       choices=["bit_flip", "bit_force0", "bit_force1", "glitch_inv", "glitch_0", "glitch_1"])
    p_flt.add_argument("--offset", type=_parse_int, default=0, help="Bit or clock offset after SOF/pattern match")
    p_flt.add_argument("--len", type=_parse_int, default=1, help="Mutation length in bits or clocks")
    p_flt.add_argument("--pin-mask", type=_parse_int, default=0b11, help="Wire glitch pin mask ([0]=TX+, [1]=TX-)")
    p_flt.add_argument("--pat0", type=_parse_int, default=None, help="Enable pattern match arming on byte 0")
    p_flt.add_argument("--pat1", type=_parse_int, default=None, help="Enable 2-byte pattern match (pat0 -> pat1)")
    p_flt.add_argument("--mask0", type=_parse_int, default=0xFF)
    p_flt.add_argument("--mask1", type=_parse_int, default=0xFF)
    p_flt.add_argument("--msb", action="store_true", help="MSB-first pattern shift (CAN/SPI/I2C)")

    p_ts = sub.add_parser("timestamps", help="Read or clear cycle-accurate 24-bit SOF/EOF hardware timestamps")
    p_ts.add_argument("--clear", action="store_true", help="Clear 24-bit timestamp counter & latches")

    p_lb = sub.add_parser("loopback", help="Configure zero-wire internal silicon loopback self-test")
    p_lb.add_argument("--gpio", action="store_true", help="Enable internal GPIO loopback")
    p_lb.add_argument("--coproc", action="store_true", help="Enable internal CoProc TX->RX loopback")
    p_lb.add_argument("--od-pullup", action="store_true", help="Simulate external pull-ups on High-Z pins")
    p_lb.add_argument("--pair-swap", action="store_true", help="Swap adjacent pin pairs (0<->1, 2<->3, 4<->5, 6<->7)")
    p_lb.add_argument("--off", action="store_true", help="Disable all internal loopback paths")

    args = parser.parse_args(argv)

    if args.self_test or args.cmd == "self-test":
        run_self_test()
        return 0

    if not args.cmd:
        parser.print_help()
        return 0

    drv, spidev_tr = _open_driver(args)
    try:
        if args.cmd == "status":
            st = drv.get_status()
            halted, coll = drv.read_halted_and_collisions()
            fifo = drv.read_fifo_status()
            rle_ctrl = drv.read_reg(REG_RLE_CTRL)
            flt_cfg = drv.read_reg(REG_FAULT_CFG)
            print(f"Global Status : {st}")
            print(f"SM Halted     : 0b{halted:04b} | Collisions: 0b{coll:04b}")
            print(f"Active FIFO   : {fifo}")
            print(f"RLE Replay    : active={bool(rle_ctrl & 1)} done={bool(rle_ctrl & 2)} loop={bool(rle_ctrl & 4)}")
            print(f"Fault Injector: en={bool(flt_cfg & 1)} mode={(flt_cfg >> 1) & 7} armed={bool(flt_cfg & 0x40)} trig={bool(flt_cfg & 0x80)}")

        elif args.cmd == "reset":
            drv.reset_all()
            print("ASIC reset complete (all SMs stopped & reset, FIFOs/IRQs/errors cleared).")

        elif args.cmd == "stop":
            drv.stop_all()
            print("All 4 state machines stopped.")

        elif args.cmd == "run":
            drv.run_sms(args.mask & 0xF)
            print(f"Started SMs with run_mask=0b{args.mask & 0xF:04b}.")

        elif args.cmd == "flash":
            fpath = Path(args.file)
            is_asm = fpath.suffix.lower() == ".asm"
            if args.slot is not None:
                words = (
                    drv.write_imem_slot_asm(args.slot, fpath, fast_boot_sm=(args.sm if args.fast_boot else None))
                    if is_asm
                    else drv.write_imem_slot_hex(args.slot, fpath)
                )
                if not is_asm and args.fast_boot:
                    drv.fast_boot_l0(args.sm, args.slot)
                print(f"Flashed {len(words)} words from {fpath} -> Main IMEM slot {args.slot}" +
                      (f" & fast-booted SM{args.sm}" if args.fast_boot else ""))
            else:
                words = drv.load_asm_to_l0(args.sm, fpath) if is_asm else drv.load_l0_hex(args.sm, fpath)
                print(f"Flashed {len(words)} words from {fpath} -> SM{args.sm} L0 IMEM.")
            if args.start:
                drv.reset_sms(reset_mask=(1 << args.sm), fifo_clear_mask=(1 << args.sm))
                drv.run_sms(1 << args.sm)
                print(f"Started SM{args.sm}.")

        elif args.cmd == "clkdiv":
            dpll_en = args.dpll_pin is not None
            dpll_pin = args.dpll_pin or 0
            if args.baud is not None:
                di, df = drv.set_baud(args.sm, args.baud, ticks_per_bit=args.ticks, dpll_en=dpll_en, dpll_pin=dpll_pin)
                actual = args.fclk / ((di + df / 256.0) * args.ticks)
                err_pct = 100.0 * (actual - args.baud) / args.baud
                print(f"SM{args.sm} clkdiv={di} + {df}/256 -> {actual:,.2f} Hz (err {err_pct:+.4f}%), DPLL={dpll_en}")
            else:
                drv.set_clkdiv(args.sm, args.div_int, args.div_frac, dpll_en=dpll_en, dpll_pin=dpll_pin)
                print(f"SM{args.sm} clkdiv={args.div_int} + {args.div_frac}/256, DPLL={dpll_en} (pin {dpll_pin})")

        elif args.cmd == "tx":
            drv.select_sm(active_sm=args.sm)
            if args.ascii is not None:
                payload = args.ascii.encode("ascii")
            elif args.hex_bytes is not None:
                payload = bytes.fromhex(args.hex_bytes.replace(",", " "))
            else:
                parser.error("tx requires --hex or --ascii")
            drv.write_tx(payload)
            print(f"Pushed {len(payload)} byte(s) to SM{args.sm} TX FIFO: {payload.hex(' ').upper()}")

        elif args.cmd == "rx":
            drv.select_sm(active_sm=args.sm)
            data = drv.read_rx(args.count) if args.count is not None else drv.drain_rx()
            print(f"Read {len(data)} byte(s) from SM{args.sm} RX FIFO: {data.hex(' ').upper() or '(empty)'}")

        elif args.cmd == "replay":
            if args.stop:
                drv.stop_rle_replay()
                print("RLE Bus Replay stopped.")
            else:
                if not args.vectors:
                    parser.error("replay requires --vectors or --stop")
                vecs = []
                for item in args.vectors.split(","):
                    oe_s, out_s, hold_s = [t.strip() for t in item.split(":")]
                    vecs.append((_parse_int(oe_s), _parse_int(out_s), _parse_int(hold_s)))
                drv.load_rle_vectors(vecs, start_word=args.word, loop=args.loop)
                drv.start_rle_replay(loop=args.loop)
                print(f"Started RLE Bus Replay: {len(vecs)} vector(s) at DMEM word {args.word} (loop={args.loop}).")

        elif args.cmd == "fault":
            if args.off:
                drv.disable_fault_injector()
                print("Fault Injector disabled.")
            else:
                mode_map = {"bit_flip": 1, "bit_force0": 2, "bit_force1": 3, "glitch_inv": 4, "glitch_0": 5, "glitch_1": 6}
                pat_en = args.pat0 is not None
                pat_2b = pat_en and (args.pat1 is not None)
                drv.configure_fault_injector(
                    enable=True,
                    mode=mode_map[args.mode],
                    offset=args.offset,
                    length=args.len,
                    pin_mask=args.pin_mask,
                    pat_en=pat_en,
                    pat_2byte=pat_2b,
                    pat_msb=args.msb,
                    pat0=args.pat0 or 0,
                    pat1=args.pat1 or 0,
                    mask0=args.mask0,
                    mask1=args.mask1,
                )
                print(f"Armed Fault Injector: mode={args.mode}, offset={args.offset}, len={args.len}, pat_en={pat_en}.")

        elif args.cmd == "timestamps":
            if args.clear:
                drv.clear_timestamps()
                print("Cleared 24-bit hardware timestamps.")
            else:
                ts = drv.read_timestamps()
                print(f"SOF={ts.sof_cycles} (valid={ts.sof_valid}) | EOF={ts.eof_cycles} (valid={ts.eof_valid}) | "
                      f"duration={ts.duration_cycles} clks ({ts.duration_ns(args.fclk):.1f} ns)")

        elif args.cmd == "loopback":
            if args.off:
                drv.configure_loopback(gpio=False, coproc=False, od_pullup=False, pair_swap=False)
                print("Internal silicon loopback disabled.")
            else:
                drv.configure_loopback(gpio=args.gpio, coproc=args.coproc, od_pullup=args.od_pullup, pair_swap=args.pair_swap)
                print(f"Configured silicon loopback: gpio={args.gpio}, coproc={args.coproc}, od_pullup={args.od_pullup}, pair_swap={args.pair_swap}")
    finally:
        if spidev_tr is not None:
            spidev_tr.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())