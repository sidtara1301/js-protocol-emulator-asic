#!/usr/bin/env python3
"""
tools/host_driver.py — Host SPI Command Protocol Driver for the
Deterministic PIO Protocol Emulator ASIC (tt_um_protocol_emulator).

Implements the exact 5-command SPI Mode 0 (CPOL=0, CPHA=0) interface hardened
in bootloader_host_if (src/emulator_core.sv):

    CMD_NOP        = 0x00
    CMD_WRITE_IMEM = 0x01  (16-bit start addr + 16-bit words; stopped CPU only)
    CMD_WRITE_TX   = 0x02  (stream 8-bit payload bytes into 4-deep TX FIFO)
    CMD_READ_RX    = 0x03  (stream 8-bit payload bytes out of 4-deep RX FIFO)
    CMD_CTRL       = 0x04  (bit[0]=RUN, bit[1]=RESET_CPU, bit[2]=CLEAR_FIFO)
    CMD_STATUS     = 0x05  (read 8-bit status word)

Timing Requirement:
    Because the ASIC synchronizes SPI CS_N, SCK, and MOSI into the system clock
    domain, the host SPI clock must satisfy f_clk >= 8 * f_SPI (e.g. <= 6.25 MHz
    for a 50 MHz ASIC system clock).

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
from typing import Callable, Deque, List, Optional, Sequence


# =============================================================================
# Hardware SPI Command & Control Constants (Matches isa_pkg in emulator_core.sv)
# =============================================================================
CMD_NOP = 0x00
CMD_WRITE_IMEM = 0x01
CMD_WRITE_TX = 0x02
CMD_READ_RX = 0x03
CMD_CTRL = 0x04
CMD_STATUS = 0x05

CTRL_RUN = 1 << 0
CTRL_RESET_CPU = 1 << 1
CTRL_CLEAR_FIFO = 1 << 2

MAX_IMEM_WORDS = 2048
FIFO_DEPTH = 4


# =============================================================================
# Custom Driver Exceptions & Decoded Status Struct
# =============================================================================
class ProtocolEmulatorError(RuntimeError):
    """Raised when the ASIC reports an illegal operation or hardware fault."""


@dataclass(frozen=True)
class AsicStatus:
    """Decoded representation of the 8-bit CMD_STATUS (0x05) register."""

    raw: int
    halted: bool
    running: bool
    imem_err: bool
    fifo_ovf: bool
    rx_full: bool
    rx_empty: bool
    tx_full: bool
    tx_empty: bool

    @classmethod
    def from_byte(cls, value: int) -> "AsicStatus":
        b = value & 0xFF
        return cls(
            raw=b,
            halted=bool(b & (1 << 7)),
            running=bool(b & (1 << 6)),
            imem_err=bool(b & (1 << 5)),
            fifo_ovf=bool(b & (1 << 4)),
            rx_full=bool(b & (1 << 3)),
            rx_empty=bool(b & (1 << 2)),
            tx_full=bool(b & (1 << 1)),
            tx_empty=bool(b & (1 << 0)),
        )

    def __str__(self) -> str:
        flags = []
        if self.halted:
            flags.append("HALTED")
        if self.running:
            flags.append("RUNNING")
        if self.imem_err:
            flags.append("IMEM_ERR")
        if self.fifo_ovf:
            flags.append("FIFO_OVF")
        if self.rx_full:
            flags.append("RX_FULL")
        if self.rx_empty:
            flags.append("RX_EMPTY")
        if self.tx_full:
            flags.append("TX_FULL")
        if self.tx_empty:
            flags.append("TX_EMPTY")
        return f"AsicStatus(0x{self.raw:02X}: {' | '.join(flags) or 'IDLE'})"


# =============================================================================
# Stateless SPI Frame Builders (Reusable by Synchronous & Async Cocotb Drivers)
# =============================================================================
class SpiFrameBuilder:
    """Constructs exact Mode 0 SPI byte frames for bootloader_host_if."""

    @staticmethod
    def write_imem(words: Sequence[int], start_addr: int = 0) -> bytes:
        if not (0 <= start_addr < MAX_IMEM_WORDS):
            raise ValueError(f"start_addr {start_addr} out of range [0..{MAX_IMEM_WORDS - 1}]")
        if start_addr + len(words) > MAX_IMEM_WORDS:
            raise ValueError(
                f"Program of {len(words)} words at addr {start_addr} exceeds {MAX_IMEM_WORDS}-word SRAM"
            )
        frame = bytearray([CMD_WRITE_IMEM, (start_addr >> 8) & 0xFF, start_addr & 0xFF])
        for w in words:
            if not (0 <= w <= 0xFFFF):
                raise ValueError(f"Instruction word 0x{w:X} out of 16-bit range")
            frame.append((w >> 8) & 0xFF)
            frame.append(w & 0xFF)
        return bytes(frame)

    @staticmethod
    def write_tx(payload: Sequence[int] | bytes) -> bytes:
        return bytes([CMD_WRITE_TX]) + bytes(payload)

    @staticmethod
    def read_rx(num_bytes: int) -> bytes:
        if num_bytes < 0:
            raise ValueError("num_bytes must be non-negative")
        return bytes([CMD_READ_RX]) + bytes([0xFF] * num_bytes)

    @staticmethod
    def ctrl(run: bool = False, reset_cpu: bool = False, clear_fifo: bool = False) -> bytes:
        ctrl_byte = (
            (CTRL_RUN if run else 0)
            | (CTRL_RESET_CPU if reset_cpu else 0)
            | (CTRL_CLEAR_FIFO if clear_fifo else 0)
        )
        return bytes([CMD_CTRL, ctrl_byte])

    @staticmethod
    def status() -> bytes:
        return bytes([CMD_STATUS, 0x00])


# =============================================================================
# Transport Abstraction Layer (Hardware SPI / Cocotb Callback / Mock ASIC)
# =============================================================================
class SpiTransport(ABC):
    """Abstract full-duplex SPI Mode 0 transaction interface (asserts CS_N per call)."""

    @abstractmethod
    def transfer(self, tx_bytes: bytes) -> bytes:
        """Asserts CS_N low, clocks `tx_bytes` MSB-first, deasserts CS_N, returns MISO bytes."""


class CallableSpiTransport(SpiTransport):
    """Adapts any `fn(tx_bytes: bytes) -> bytes` callback (useful for FTDI or bridges)."""

    def __init__(self, xfer_fn: Callable[[bytes], bytes]) -> None:
        self._xfer_fn = xfer_fn

    def transfer(self, tx_bytes: bytes) -> bytes:
        return bytes(self._xfer_fn(tx_bytes))


class SpidevTransport(SpiTransport):
    """Linux/Raspberry Pi hardware SPI transport using `spidev` (f_SPI <= f_clk / 8)."""

    def __init__(self, bus: int = 0, device: int = 0, max_speed_hz: int = 1_000_000) -> None:
        try:
            import spidev  # type: ignore[import-not-found]
        except ImportError as exc:
            raise ImportError(
                "The 'spidev' package is required for SpidevTransport (pip install spidev)."
            ) from exc

        self._spi = spidev.SpiDev()
        self._spi.open(bus, device)
        self._spi.mode = 0  # CPOL=0, CPHA=0
        self._spi.max_speed_hz = max_speed_hz

    def transfer(self, tx_bytes: bytes) -> bytes:
        rx = self._spi.xfer2(list(tx_bytes))
        return bytes(rx)

    def close(self) -> None:
        self._spi.close()


# =============================================================================
# High-Level Protocol Emulator Driver
# =============================================================================
class ProtocolEmulatorDriver:
    """High-level host controller for the Protocol Emulator ASIC."""

    def __init__(self, transport: SpiTransport) -> None:
        self.transport = transport

    def get_status(self) -> AsicStatus:
        """Queries CMD_STATUS (0x05) and returns the decoded 8-bit status register."""
        rx = self.transport.transfer(SpiFrameBuilder.status())
        return AsicStatus.from_byte(rx[1])

    def write_ctrl(self, run: bool = False, reset_cpu: bool = False, clear_fifo: bool = False) -> None:
        """Issues CMD_CTRL (0x04) to start/stop execution or reset CPU/FIFOs."""
        self.transport.transfer(SpiFrameBuilder.ctrl(run=run, reset_cpu=reset_cpu, clear_fifo=clear_fifo))

    def stop(self) -> None:
        """Safely pauses CPU execution without clearing registers or SRAM."""
        self.write_ctrl(run=False, reset_cpu=False, clear_fifo=False)

    def start(self) -> None:
        """Starts CPU execution from the current PC."""
        self.write_ctrl(run=True, reset_cpu=False, clear_fifo=False)

    def reset_cpu(self) -> None:
        """Stops and performs a full architectural reset (clears registers, pins, and errors)."""
        self.write_ctrl(run=False, reset_cpu=True, clear_fifo=False)

    def clear_fifos(self) -> None:
        """Clears TX/RX FIFOs and sticky FIFO overflow flags while keeping CPU stopped."""
        self.write_ctrl(run=False, reset_cpu=False, clear_fifo=True)

    def reset_and_stop(self) -> None:
        """Recommended pre-load sequence: STOP + RESET_CPU + CLEAR_FIFO."""
        self.write_ctrl(run=False, reset_cpu=True, clear_fifo=True)

    def load_words(
        self,
        words: Sequence[int],
        start_addr: int = 0,
        ensure_stopped: bool = True,
        verify_no_error: bool = True,
    ) -> None:
        """
        Loads 16-bit instruction words into SRAM via CMD_WRITE_IMEM (0x01).
        Enforces the hardware rule: STOP -> RESET_CPU -> WRITE_IMEM -> START.
        """
        if ensure_stopped:
            status = self.get_status()
            if status.running:
                raise ProtocolEmulatorError(
                    "Refusing CMD_WRITE_IMEM while CPU is running. Call stop() or reset_and_stop() first."
                )

        frame = SpiFrameBuilder.write_imem(words, start_addr=start_addr)
        self.transport.transfer(frame)

        if verify_no_error:
            post_status = self.get_status()
            if post_status.imem_err:
                raise ProtocolEmulatorError(
                    f"ASIC flagged IMEM_ERR during CMD_WRITE_IMEM ({post_status})"
                )

    def load_hex_file(self, hex_path: str | Path, start_addr: int = 0) -> List[int]:
        """Reads a .hex file generated by tools/assembler.py and loads it into SRAM."""
        path = Path(hex_path)
        words: List[int] = []
        for raw in path.read_text(encoding="utf-8").splitlines():
            tok = raw.strip()
            if not tok or tok.startswith("//") or tok.startswith(";"):
                continue
            words.append(int(tok, 16))
        self.load_words(words, start_addr=start_addr)
        return words

    def load_bin_file(self, bin_path: str | Path, start_addr: int = 0) -> List[int]:
        """Reads a big-endian .bin file generated by tools/assembler.py and loads it into SRAM."""
        raw = Path(bin_path).read_bytes()
        if len(raw) % 2 != 0:
            raise ValueError(f"Binary file {bin_path} has odd byte length ({len(raw)})")
        words = [(raw[i] << 8) | raw[i + 1] for i in range(0, len(raw), 2)]
        self.load_words(words, start_addr=start_addr)
        return words

    def write_tx(self, payload: Sequence[int] | bytes, check_overflow: bool = False) -> None:
        """Streams 8-bit payload bytes into the TX FIFO via CMD_WRITE_TX (0x02)."""
        if not payload:
            return
        self.transport.transfer(SpiFrameBuilder.write_tx(payload))
        if check_overflow:
            status = self.get_status()
            if status.fifo_ovf:
                raise ProtocolEmulatorError(f"TX FIFO overflow detected ({status})")

    def read_rx(self, num_bytes: int) -> bytes:
        """
        Reads exactly `num_bytes` from the RX FIFO via CMD_READ_RX (0x03).
        Because bootloader_host_if only pops on completed 8-bit data transfers,
        unrequested bytes remain intact in the RX FIFO.
        """
        if num_bytes <= 0:
            return b""
        rx = self.transport.transfer(SpiFrameBuilder.read_rx(num_bytes))
        return rx[1:]

    def drain_rx(self, max_bytes: int = 64) -> bytes:
        """Safely drains all currently buffered bytes from the RX FIFO without over-popping."""
        collected = bytearray()
        for _ in range(max_bytes):
            if self.get_status().rx_empty:
                break
            collected.extend(self.read_rx(1))
        return bytes(collected)

    def wait_until_halted(self, timeout_s: float = 2.0, poll_interval_s: float = 0.005) -> AsicStatus:
        """Polls CMD_STATUS until the CPU reaches ST_HALTED or raises TimeoutError."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            status = self.get_status()
            if status.halted:
                return status
            time.sleep(poll_interval_s)
        raise TimeoutError(f"ASIC did not halt within {timeout_s:.3f}s (last status: {self.get_status()})")


# =============================================================================
# Behavioral Mock ASIC SPI Slave (For Standalone Software Unit Testing)
# =============================================================================
class MockAsicSpiTransport(SpiTransport):
    """
    Cycle-accurate functional mirror of bootloader_host_if (src/emulator_core.sv)
    for testing host_driver.py without physical hardware.
    """

    def __init__(self) -> None:
        self.imem: List[int] = [0x0000] * MAX_IMEM_WORDS
        self.tx_fifo: Deque[int] = deque()
        self.rx_fifo: Deque[int] = deque()
        self.running = False
        self.halted = False
        self.imem_err = False
        self.fifo_ovf = False

    def _status_byte(self) -> int:
        return (
            ((1 if self.halted else 0) << 7)
            | ((1 if (self.running and not self.halted) else 0) << 6)
            | ((1 if self.imem_err else 0) << 5)
            | ((1 if self.fifo_ovf else 0) << 4)
            | ((1 if len(self.rx_fifo) >= FIFO_DEPTH else 0) << 3)
            | ((1 if len(self.rx_fifo) == 0 else 0) << 2)
            | ((1 if len(self.tx_fifo) >= FIFO_DEPTH else 0) << 1)
            | (1 if len(self.tx_fifo) == 0 else 0)
        )

    def transfer(self, tx_bytes: bytes) -> bytes:
        if not tx_bytes:
            return b""
        cmd = tx_bytes[0]
        rx = bytearray([self._status_byte()])

        if cmd == CMD_WRITE_IMEM:
            if self.running:
                self.imem_err = True
                rx.extend([self._status_byte()] * (len(tx_bytes) - 1))
            else:
                if len(tx_bytes) >= 3:
                    addr = ((tx_bytes[1] << 8) | tx_bytes[2]) & 0x7FF
                    for i in range(3, len(tx_bytes) - 1, 2):
                        word = (tx_bytes[i] << 8) | tx_bytes[i + 1]
                        self.imem[addr] = word
                        addr = (addr + 1) & 0x7FF
                rx.extend([0x00] * (len(tx_bytes) - 1))

        elif cmd == CMD_WRITE_TX:
            for b in tx_bytes[1:]:
                if len(self.tx_fifo) < FIFO_DEPTH:
                    self.tx_fifo.append(b)
                else:
                    self.fifo_ovf = True
                rx.append(0x00)

        elif cmd == CMD_READ_RX:
            # Mirrors fixed RTL: pop ONLY per completed data byte after command header
            for _ in tx_bytes[1:]:
                rx.append(self.rx_fifo.popleft() if self.rx_fifo else 0x00)

        elif cmd == CMD_CTRL:
            if len(tx_bytes) >= 2:
                ctrl = tx_bytes[1]
                self.running = bool(ctrl & CTRL_RUN)
                if ctrl & CTRL_RESET_CPU:
                    self.halted = False
                    self.imem_err = False
                    self.fifo_ovf = False
                if ctrl & CTRL_CLEAR_FIFO:
                    self.tx_fifo.clear()
                    self.rx_fifo.clear()
                    self.fifo_ovf = False
            rx.extend([0x00] * (len(tx_bytes) - 1))

        elif cmd == CMD_STATUS:
            for _ in tx_bytes[1:]:
                rx.append(self._status_byte())
        else:
            rx.extend([0x00] * (len(tx_bytes) - 1))

        return bytes(rx)


# =============================================================================
# Self-Test Suite
# =============================================================================
def run_self_test() -> None:
    mock = MockAsicSpiTransport()
    drv = ProtocolEmulatorDriver(mock)

    # 1. Reset & Load UART TX machine code
    drv.reset_and_stop()
    uart_words = [0xE080, 0x0011, 0xE241, 0xA000, 0xE007, 0x0710, 0x4300, 0x83C6, 0x0711, 0x8003]
    drv.load_words(uart_words, start_addr=0)
    assert mock.imem[: len(uart_words)] == uart_words
    print("[PASS] Driver Test 1: CMD_WRITE_IMEM loaded 10 words cleanly at addr 0")

    # 2. Verify runtime IMEM protection (both driver guard & hardware IMEM_ERR flag)
    drv.start()
    assert drv.get_status().running is True
    try:
        drv.load_words([0xFFFF], ensure_stopped=True)
        raise AssertionError("Expected ProtocolEmulatorError when loading while running")
    except ProtocolEmulatorError:
        pass

    # Bypass driver guard to verify ASIC-side IMEM_ERR detection
    try:
        drv.load_words([0xFFFF], ensure_stopped=False, verify_no_error=True)
        raise AssertionError("Expected hardware IMEM_ERR to be detected")
    except ProtocolEmulatorError as err:
        assert "IMEM_ERR" in str(err)
    print("[PASS] Driver Test 2: Runtime CMD_WRITE_IMEM blocked and IMEM_ERR caught")

    # 3. Verify partial CMD_READ_RX (mirrors tb_emulator_core.sv Test 3)
    drv.reset_and_stop()
    mock.rx_fifo.extend([0x11, 0x22, 0x33])
    b0 = drv.read_rx(1)
    assert b0 == b"\x11", f"Expected 0x11, got {b0!r}"
    rem = drv.drain_rx()
    assert rem == b"\x22\x33", f"Expected remaining 0x22 0x33, got {rem!r}"
    assert drv.get_status().rx_empty is True
    print("[PASS] Driver Test 3: Partial CMD_READ_RX preserved remaining RX FIFO bytes")

    # 4. Verify TX FIFO streaming & overflow detection
    drv.write_tx(b"\x55\xA5\xDE\xAD", check_overflow=True)
    assert drv.get_status().tx_full is True
    try:
        drv.write_tx(b"\xFF", check_overflow=True)
        raise AssertionError("Expected TX FIFO overflow detection")
    except ProtocolEmulatorError as err:
        assert "overflow" in str(err).lower()
    print("[PASS] Driver Test 4: TX FIFO streaming and overflow detection verified")
    print("\nALL HOST DRIVER SELF-TESTS PASSED!")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Host SPI Driver for the Protocol Emulator ASIC")
    parser.add_argument("--self-test", action="store_true", help="Run behavioral host driver self-test")
    args = parser.parse_args(argv)

    if args.self_test:
        run_self_test()
        return 0

    parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())