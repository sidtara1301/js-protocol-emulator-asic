# SPDX-FileCopyrightText: © 2026 Sidtara
# SPDX-License-Identifier: Apache-2.0
"""
test/test.py — Cocotb End-to-End Firmware Verification for Tiny Tapeout CI.

Reuses SpiFrameBuilder and AsicStatus directly from tools/host_driver.py to
load compiled .hex firmware images from firmware/build/ into tt_um_protocol_emulator
over the SPI Mode 0 host interface and verify UART TX, UART RX, and SPI Mode 0.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import List

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

# Add repository tools/ directory to PYTHONPATH so we reuse the production driver
REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

from host_driver import AsicStatus, SpiFrameBuilder  # noqa: E402


# =============================================================================
# Cocotb Async SPI Mode 0 Host Master (f_clk >= 8 * f_SPI)
# =============================================================================
class CocotbHostSpi:
    """Drives ui_in[3:0] (MOSI, SCK, CS_N, LOAD_MODE) and reads uo_out[1] (MISO)."""

    def __init__(self, dut) -> None:
        self.dut = dut
        self.load_mode = 0
        self.cs_n = 1
        self.sck = 0
        self.mosi = 0
        self._apply_ui()

    def _apply_ui(self) -> None:
        self.dut.ui_in.value = (
            ((self.mosi & 1) << 3)
            | ((self.sck & 1) << 2)
            | ((self.cs_n & 1) << 1)
            | (self.load_mode & 1)
        )

    async def transfer(self, tx_bytes: bytes) -> bytes:
        """Executes a full-duplex SPI Mode 0 frame with synchronizer margin."""
        rx = bytearray()
        self.cs_n = 0
        self._apply_ui()
        await ClockCycles(self.dut.clk, 5)

        for byte in tx_bytes:
            rx_byte = 0
            for bit in range(7, -1, -1):
                self.mosi = (byte >> bit) & 1
                self._apply_ui()
                await ClockCycles(self.dut.clk, 4)

                self.sck = 1
                self._apply_ui()
                await ClockCycles(self.dut.clk, 2)

                miso_bit = (int(self.dut.uo_out.value) >> 1) & 1
                rx_byte = (rx_byte << 1) | miso_bit
                await ClockCycles(self.dut.clk, 2)

                self.sck = 0
                self._apply_ui()
            await ClockCycles(self.dut.clk, 2)
            rx.append(rx_byte)

        await ClockCycles(self.dut.clk, 5)
        self.cs_n = 1
        self._apply_ui()
        await ClockCycles(self.dut.clk, 5)
        return bytes(rx)

    async def get_status(self) -> AsicStatus:
        rx = await self.transfer(SpiFrameBuilder.status())
        return AsicStatus.from_byte(rx[1])

    async def reset_and_stop(self) -> None:
        await self.transfer(SpiFrameBuilder.ctrl(run=False, reset_cpu=True, clear_fifo=True))

    async def start(self) -> None:
        await self.transfer(SpiFrameBuilder.ctrl(run=True, reset_cpu=False, clear_fifo=False))

    async def load_hex(self, hex_path: Path) -> List[int]:
        words = [
            int(line.strip(), 16)
            for line in hex_path.read_text(encoding="utf-8").splitlines()
            if line.strip() and not line.strip().startswith(("//", ";"))
        ]
        await self.reset_and_stop()
        await self.transfer(SpiFrameBuilder.write_imem(words, start_addr=0))
        st = await self.get_status()
        assert not st.imem_err, f"Unexpected IMEM_ERR loading {hex_path}: {st}"
        return words

    async def write_tx(self, payload: bytes) -> None:
        await self.transfer(SpiFrameBuilder.write_tx(payload))

    async def read_rx(self, count: int) -> bytes:
        rx = await self.transfer(SpiFrameBuilder.read_rx(count))
        return rx[1:]


async def reset_dut(dut) -> CocotbHostSpi:
    """Starts 50 MHz system clock and executes safe active-low reset."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    dut.ena.value = 1
    dut.uio_in.value = 0xFF
    dut.rst_n.value = 0
    spi = CocotbHostSpi(dut)
    await ClockCycles(dut.clk, 6)

    # Verify reset output gating safety
    assert int(dut.uio_oe.value) == 0, "uio_oe must be High-Z (0) during reset"
    assert int(dut.uo_out.value) == 0, "uo_out must be gated to 0 during reset"

    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)
    return spi


# =============================================================================
# Test 1: UART 8N1 TX End-to-End (loads firmware/build/uart_tx.hex)
# =============================================================================
@cocotb.test()
async def test_uart_tx_firmware(dut):
    """Loads uart_tx.hex via SPI and verifies cycle-exact 8N1 UART frames."""
    spi = await reset_dut(dut)
    hex_file = REPO_ROOT / "firmware" / "build" / "uart_tx.hex"
    await spi.load_hex(hex_file)

    test_bytes = [0x55, 0xA5]
    await spi.write_tx(bytes(test_bytes))

    async def capture_uart_frame(expected: int, clks_per_bit: int = 24) -> None:
        # Wait for TX enabled & idle HIGH, then falling edge of Start bit
        while not ((int(dut.uio_oe.value) & 1) and (int(dut.uio_out.value) & 1)):
            await RisingEdge(dut.clk)
        while int(dut.uio_out.value) & 1:
            await RisingEdge(dut.clk)

        expected_frame = (1 << 9) | (expected << 1) | 0
        for bit_i in range(10):
            for c in range(clks_per_bit):
                await RisingEdge(dut.clk)
                if c == clks_per_bit // 2:
                    tx_bit = int(dut.uio_out.value) & 1
                    exp_bit = (expected_frame >> bit_i) & 1
                    assert tx_bit == exp_bit, (
                        f"UART bit {bit_i} mismatch for 0x{expected:02X}: "
                        f"expected {exp_bit}, got {tx_bit}"
                    )

    async def monitor_all() -> None:
        for b in test_bytes:
            await capture_uart_frame(b, clks_per_bit=24)

    mon_task = cocotb.start_soon(monitor_all())
    await spi.start()
    await mon_task
    dut._log.info("Cocotb UART TX verified 0x55 and 0xA5 at exact 24 clks/bit!")


# =============================================================================
# Test 2: UART 8N1 RX End-to-End (loads firmware/build/uart_rx.hex)
# =============================================================================
@cocotb.test()
async def test_uart_rx_firmware(dut):
    """Loads uart_rx.hex via SPI, drives back-to-back UART frames, checks RX FIFO."""
    spi = await reset_dut(dut)
    dut.uio_in.value = 0xFF
    hex_file = REPO_ROOT / "firmware" / "build" / "uart_rx.hex"
    await spi.load_hex(hex_file)
    await spi.start()
    await ClockCycles(dut.clk, 30)

    payload = [0xA5, 0x5A, 0x3C]
    for byte in payload:
        frame = (1 << 9) | (byte << 1) | 0
        for bit_i in range(10):
            bit_val = (frame >> bit_i) & 1
            dut.uio_in.value = (0xFF & ~(1 << 1)) | (bit_val << 1)
            await ClockCycles(dut.clk, 24)

    await ClockCycles(dut.clk, 60)
    got = await spi.read_rx(len(payload))
    assert list(got) == payload, f"UART RX mismatch: expected {payload}, got {list(got)}"
    dut._log.info(f"Cocotb UART RX verified back-to-back bytes: {[hex(x) for x in got]}")


# =============================================================================
# Test 3: Full-Duplex SPI Mode 0 Master (loads firmware/build/spi_master.hex)
# =============================================================================
@cocotb.test()
async def test_spi_master_firmware(dut):
    """Loads spi_master.hex via SPI and exchanges full-duplex data with a Slave BFM."""
    spi = await reset_dut(dut)
    hex_file = REPO_ROOT / "firmware" / "build" / "spi_master.hex"
    await spi.load_hex(hex_file)

    mosi_expected = [0x96, 0xA5]
    miso_to_drive = [0xC3, 0x5A]
    mosi_captured: List[int] = []

    await spi.write_tx(bytes(mosi_expected))

    async def spi_slave_bfm() -> None:
        for tx_slave in miso_to_drive:
            # Wait for CS_N (GPIO[0]) active LOW
            while not ((int(dut.uio_oe.value) & 1) and ((int(dut.uio_out.value) & 1) == 0)):
                await RisingEdge(dut.clk)

            dut.uio_in.value = (0xFF & ~(1 << 2)) | (((tx_slave >> 7) & 1) << 2)
            rx_val = 0
            for b in range(7, -1, -1):
                # Rising edge of Side-Set SCLK (uo_out[0])
                while (int(dut.uo_out.value) & 1) == 0:
                    await RisingEdge(dut.clk)
                rx_val = (rx_val << 1) | ((int(dut.uio_out.value) >> 1) & 1)

                # Falling edge of Side-Set SCLK
                while (int(dut.uo_out.value) & 1) == 1:
                    await RisingEdge(dut.clk)
                if b > 0:
                    dut.uio_in.value = (0xFF & ~(1 << 2)) | (((tx_slave >> (b - 1)) & 1) << 2)

            mosi_captured.append(rx_val)
            # Wait for CS_N deassertion
            while (int(dut.uio_out.value) & 1) == 0:
                await RisingEdge(dut.clk)

    slave_task = cocotb.start_soon(spi_slave_bfm())
    await spi.start()
    await slave_task
    await ClockCycles(dut.clk, 40)

    got_miso = list(await spi.read_rx(len(miso_to_drive)))
    assert mosi_captured == mosi_expected, f"SPI MOSI mismatch: {mosi_captured} vs {mosi_expected}"
    assert got_miso == miso_to_drive, f"SPI MISO mismatch: {got_miso} vs {miso_to_drive}"
    dut._log.info("Cocotb SPI Mode 0 Master full-duplex verification PASSED!")


@cocotb.test()
async def test_i2c_master_firmware(dut):
    """Loads i2c_master.hex via SPI and verifies Open-Drain TX, SCL clock stretching, and ACK/NACK."""
    from pathlib import Path
    from cocotb.triggers import RisingEdge, ClockCycles, Timer

    host = await reset_dut(dut)
    i2c_hex = Path(__file__).resolve().parent.parent / "firmware" / "build" / "i2c_master.hex"
    await host.load_hex(i2c_hex)

    tx_payload = bytes([0xA6, 0x53])
    ack_plan = [True, False]  # Byte 0 -> ACK (0x00), Byte 1 -> NACK (0x01)
    captured_bytes = []
    start_count = 0
    stop_count = 0
    stretch_events = 0

    async def i2c_slave_bfm() -> None:
        nonlocal start_count, stop_count, stretch_events
        SDA_BIT = 2
        SCL_BIT = 3
        prev_sda = 1
        prev_scl = 1
        in_frame = False
        bit_idx = 0
        shift_reg = 0
        tx_idx = 0
        slave_sda_low = False
        slave_scl_low = False
        stretch_remaining = 0
        stretched_this_frame = False
        prev_master_scl_low = False

        dut.uio_in.value = (1 << SCL_BIT) | (1 << SDA_BIT)

        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")

            oe = int(dut.uio_oe.value)
            out = int(dut.uio_out.value)

            sda_oe = (oe >> SDA_BIT) & 1
            sda_out = (out >> SDA_BIT) & 1
            scl_oe = (oe >> SCL_BIT) & 1
            scl_out = (out >> SCL_BIT) & 1

            # Hardware open-drain safety: master must never actively drive SDA or SCL HIGH
            assert not (sda_oe == 1 and sda_out == 1), "Open-drain violation: master drove SDA HIGH"
            assert not (scl_oe == 1 and scl_out == 1), "Open-drain violation: master drove SCL HIGH"

            master_sda_low = (sda_oe == 1 and sda_out == 0)
            master_scl_low = (scl_oe == 1 and scl_out == 0)

            # Inject 20-cycle SCL clock stretch on bit 3 of each frame
            if (
                in_frame
                and not stretched_this_frame
                and bit_idx == 3
                and prev_master_scl_low
                and not master_scl_low
            ):
                stretch_remaining = 20
                stretched_this_frame = True
                stretch_events += 1

            if stretch_remaining > 0:
                slave_scl_low = True
                stretch_remaining -= 1
            else:
                slave_scl_low = False

            prev_master_scl_low = master_scl_low

            sda_bus = 0 if (master_sda_low or slave_sda_low) else 1
            scl_bus = 0 if (master_scl_low or slave_scl_low) else 1
            dut.uio_in.value = (scl_bus << SCL_BIT) | (sda_bus << SDA_BIT)

            if prev_scl == 1 and scl_bus == 1 and prev_sda == 1 and sda_bus == 0:
                in_frame = True
                start_count += 1
                bit_idx = 0
                shift_reg = 0
                stretched_this_frame = False
                slave_sda_low = False
            elif prev_scl == 1 and scl_bus == 1 and prev_sda == 0 and sda_bus == 1:
                if in_frame:
                    in_frame = False
                    stop_count += 1
                    tx_idx += 1
                    slave_sda_low = False
            elif in_frame:
                if prev_scl == 0 and scl_bus == 1:
                    if bit_idx < 8:
                        shift_reg = ((shift_reg << 1) | sda_bus) & 0xFF
                        bit_idx += 1
                        if bit_idx == 8:
                            captured_bytes.append(shift_reg)
                elif prev_scl == 1 and scl_bus == 0:
                    if bit_idx == 8:
                        slave_sda_low = ack_plan[tx_idx] if tx_idx < len(ack_plan) else False
                        bit_idx = 9
                    elif bit_idx == 9:
                        slave_sda_low = False
                        bit_idx = 10

            prev_sda = sda_bus
            prev_scl = scl_bus

    bfm_task = cocotb.start_soon(i2c_slave_bfm())
    try:
        await host.write_tx(tx_payload)
        await host.start()

        for _ in range(5000):
            if stop_count >= len(tx_payload):
                break
            await ClockCycles(dut.clk, 10)

        # Allow the final PUSH instruction after STOP to write into RX FIFO
        await ClockCycles(dut.clk, 40)
    finally:
        bfm_task.cancel()

    assert start_count == len(tx_payload), f"Expected {len(tx_payload)} STARTs, saw {start_count}"
    assert stop_count == len(tx_payload), f"Expected {len(tx_payload)} STOPs, saw {stop_count}"
    assert stretch_events >= len(tx_payload), f"Expected clock stretch on every frame, saw {stretch_events}"
    assert bytes(captured_bytes) == tx_payload, f"I2C byte mismatch: got {captured_bytes!r}, expected {list(tx_payload)!r}"

    ack_bytes = await host.read_rx(len(tx_payload))
    assert ack_bytes == bytes([0x00, 0x01]), f"Expected ACK/NACK [0x00, 0x01], got {list(ack_bytes)!r}"
    dut._log.info("Cocotb I2C Master verified Open-Drain TX, 20-clk stretching, and ACK/NACK!")
