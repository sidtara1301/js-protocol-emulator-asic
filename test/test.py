# SPDX-FileCopyrightText: © 2026 sidtara
# SPDX-License-Identifier: Apache-2.0
"""
Phase 4A: 60 MHz Cocotb RTL & Gate-Level (GATES=yes) Verification Suite
for the v2.1 Quad-Core + Dual-SRAM Protocol Emulator SoC (tt_um_protocol_emulator).

Drives ONLY Tiny Tapeout top-level pins (ui_in, uo_out, uio_in, uio_out, uio_oe,
ena, clk, rst_n) with zero hierarchical probes so every test passes identically
on both RTL and the flattened post-PnR SG13CMOS5L gate-level netlist.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

# =============================================================================
# v2.1 Host SPI Command Opcodes & Register Map Constants
# =============================================================================
CMD_WRITE_IMEM = 0x01
CMD_WRITE_TX   = 0x02
CMD_READ_RX    = 0x03
CMD_CTRL       = 0x04
CMD_STATUS     = 0x05
CMD_WRITE_REG  = 0x06
CMD_READ_REG   = 0x07
CMD_WRITE_DMEM = 0x08
CMD_READ_DMEM  = 0x09
CMD_LOAD_L0    = 0x0A

REG_SM_RUN           = 0x00
REG_SM_RESET         = 0x01
REG_SM_SEL           = 0x02
REG_SM_HALTED        = 0x03
REG_IRQ_SET          = 0x04
REG_IRQ_CLR          = 0x05
REG_IMEM_LOAD        = 0x06
REG_FIFO_STAT        = 0x07
REG_COPROC_CFG       = 0x08
REG_COPROC_CFG2      = 0x09
REG_COPROC_STAT      = 0x0A
REG_CARRIER_CFG      = 0x0B
REG_LOOPBACK_CFG     = 0x0C
REG_TX_DMA_BASE_LO   = 0x10
REG_TX_DMA_BASE_HI   = 0x11
REG_TX_DMA_LEN_LO    = 0x12
REG_TX_DMA_LEN_HI    = 0x13
REG_TX_DMA_CTRL      = 0x14
REG_RX_DMA_CTRL      = 0x15
REG_RX_DESC_START_LO = 0x18
REG_RX_DESC_START_HI = 0x19
REG_RX_DESC_LEN_LO   = 0x1A
REG_RX_DESC_LEN_HI   = 0x1B
REG_RLE_START_LO     = 0x20
REG_RLE_START_HI     = 0x21
REG_RLE_COUNT_LO     = 0x22
REG_RLE_COUNT_HI     = 0x23
REG_RLE_CTRL         = 0x24
REG_FAULT_CFG        = 0x28
REG_FAULT_OFF_LO     = 0x29
REG_FAULT_OFF_HI     = 0x2A
REG_FAULT_LEN        = 0x2B
REG_FAULT_PAT_CFG    = 0x2C
REG_FAULT_PAT0       = 0x2D
REG_FAULT_PAT1       = 0x2E
REG_FAULT_MASK0      = 0x2F
REG_FAULT_MASK1      = 0x38
REG_TS_CTRL          = 0x39

# v2 ISA Opcodes & Sub-Encodings
OP_SET  = 0
OP_WAIT = 1
OP_OUT  = 2
OP_IN   = 3
OP_JMP  = 4
OP_PULL = 5
OP_PUSH = 6
OP_MOV  = 7

JMP_ALWAYS    = 0
JMP_COND_LOW  = 1
JMP_COND_HIGH = 2
JMP_X_NZ_DEC  = 3

JSRC_RX_EOF   = 2
JSRC_TX_DONE  = 3

MOV_DEST_X      = 0
MOV_DEST_PINDIR = 1
MOV_DEST_CLKDIV = 2
MOV_DEST_SYS    = 3

SYS_IRQ_SET    = 0
SYS_IRQ_CLR    = 1
SYS_JMP_CFG    = 2
SYS_COPROC_CFG = 3
SYS_OD_LOCK    = 6
SYS_HALT       = 7


def asm(op, ss_en, ss_val, delay, operand):
    return (
        ((op & 0x7) << 13)
        | ((ss_en & 0x1) << 12)
        | ((ss_val & 0x1) << 11)
        | ((delay & 0x7) << 8)
        | (operand & 0xFF)
    )


def start_60mhz_clock(dut):
    """Start 60 MHz clock (16,666 ps period), compatible with cocotb 2.0 and 1.9."""
    try:
        clk = Clock(dut.clk, 16666, unit="ps")
    except TypeError:
        clk = Clock(dut.clk, 16666, units="ps")
    cocotb.start_soon(clk.start())


class HostSPI:
    """Metastability-safe SPI Mode 0 host driver (f_clk >= 8 * f_SPI)."""

    def __init__(self, dut):
        self.dut = dut
        self.load_mode = 0
        self.cs_n = 1
        self.sck = 0
        self.mosi = 0
        self.ext_carrier = 0

    def _drive_ui(self):
        val = (
            ((self.ext_carrier & 1) << 4)
            | ((self.mosi & 1) << 3)
            | ((self.sck & 1) << 2)
            | ((self.cs_n & 1) << 1)
            | (self.load_mode & 1)
        )
        self.dut.ui_in.value = val

    async def reset_and_enable(self):
        self.load_mode = 0
        self.cs_n = 1
        self.sck = 0
        self.mosi = 0
        self.ext_carrier = 0
        self._drive_ui()
        self.dut.uio_in.value = 0
        self.dut.ena.value = 0
        self.dut.rst_n.value = 0
        await ClockCycles(self.dut.clk, 6)
        self.dut.rst_n.value = 1
        self.dut.ena.value = 1
        await ClockCycles(self.dut.clk, 4)

    async def cs_low(self):
        await RisingEdge(self.dut.clk)
        self.cs_n = 0
        self._drive_ui()
        await ClockCycles(self.dut.clk, 5)

    async def cs_high(self):
        await ClockCycles(self.dut.clk, 5)
        self.cs_n = 1
        self._drive_ui()
        await ClockCycles(self.dut.clk, 5)

    async def xfer_byte(self, tx_b):
        rx_b = 0
        for b in range(7, -1, -1):
            self.mosi = (tx_b >> b) & 1
            self._drive_ui()
            await ClockCycles(self.dut.clk, 4)
            self.sck = 1
            self._drive_ui()
            await ClockCycles(self.dut.clk, 2)
            miso = (int(self.dut.uo_out.value) >> 1) & 1
            rx_b |= miso << b
            await ClockCycles(self.dut.clk, 2)
            self.sck = 0
            self._drive_ui()
        await ClockCycles(self.dut.clk, 2)
        return rx_b

    async def send16(self, word):
        await self.xfer_byte((word >> 8) & 0xFF)
        await self.xfer_byte(word & 0xFF)

    async def write_reg(self, addr, val):
        await self.cs_low()
        await self.xfer_byte(CMD_WRITE_REG)
        await self.xfer_byte(addr)
        await self.xfer_byte(val)
        await self.cs_high()

    async def read_reg(self, addr):
        await self.cs_low()
        await self.xfer_byte(CMD_READ_REG)
        await self.xfer_byte(addr)
        val = await self.xfer_byte(0x00)
        await self.cs_high()
        return val

    async def read_regs(self, start_addr, count):
        await self.cs_low()
        await self.xfer_byte(CMD_READ_REG)
        await self.xfer_byte(start_addr)
        vals = [await self.xfer_byte(0x00) for _ in range(count)]
        await self.cs_high()
        return vals

    async def read_status(self):
        await self.cs_low()
        await self.xfer_byte(CMD_STATUS)
        st = await self.xfer_byte(0x00)
        await self.cs_high()
        return st

    async def write_imem_slot(self, start_addr, insts):
        await self.cs_low()
        await self.xfer_byte(CMD_WRITE_IMEM)
        await self.send16(start_addr)
        for inst in insts:
            await self.send16(inst)
        await self.cs_high()

    async def load_l0(self, sm_id, start_addr, insts):
        await self.cs_low()
        await self.xfer_byte(CMD_LOAD_L0)
        await self.xfer_byte(((sm_id & 0x3) << 6) | (start_addr & 0x3F))
        for inst in insts:
            await self.send16(inst)
        await self.cs_high()

    async def fast_boot_l0(self, sm_id, slot_id):
        await self.write_reg(REG_IMEM_LOAD, 0x80 | ((sm_id & 0x3) << 5) | (slot_id & 0x1F))
        for _ in range(20):
            if (await self.read_reg(REG_IMEM_LOAD) & 0x80) == 0:
                return
        raise AssertionError("IMEM fast-boot loader timed out")

    async def write_tx(self, data_bytes):
        await self.cs_low()
        await self.xfer_byte(CMD_WRITE_TX)
        for b in data_bytes:
            await self.xfer_byte(b)
        await self.cs_high()

    async def read_rx(self, count):
        await self.cs_low()
        await self.xfer_byte(CMD_READ_RX)
        out = [await self.xfer_byte(0xFF) for _ in range(count)]
        await self.cs_high()
        return out

    async def write_dmem(self, start_addr, data_bytes):
        await self.cs_low()
        await self.xfer_byte(CMD_WRITE_DMEM)
        await self.send16(start_addr)
        for b in data_bytes:
            await self.xfer_byte(b)
        await self.cs_high()

    async def read_dmem(self, start_addr, count):
        await self.cs_low()
        await self.xfer_byte(CMD_READ_DMEM)
        await self.send16(start_addr)
        await self.xfer_byte(0x00)  # Dummy prefetch byte
        out = [await self.xfer_byte(0x00) for _ in range(count)]
        await self.cs_high()
        return out


# Shared compact 10BASE-T TX (8B payload + 4B FCS) & RX microcode builders
def build_eth_tx_8b_prog():
    prog = [
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_COPROC_CFG << 3) | 0b011),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_COPROC_CFG << 3) | 0b101),
        asm(OP_PULL, 0, 0, 0, 0x00),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_X << 6) | 23),  # 24 bits = 2B Pre + 1B SFD
        asm(OP_OUT,  0, 0, 0, 0b00_11_0000),
        asm(OP_JMP,  0, 0, 0, (JMP_X_NZ_DEC << 6) | 4),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_X << 6) | 7),   # 8 payload bytes
    ]
    for _ in range(8):
        prog.append(asm(OP_OUT, 0, 0, 0, 0b00_11_0001))
    prog.extend([
        asm(OP_JMP,  0, 0, 0, (JMP_X_NZ_DEC << 6) | 7),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_X << 6) | 31),  # 32-bit CRC-32 FCS
        asm(OP_OUT,  0, 0, 0, 0b00_11_0010),
        asm(OP_JMP,  0, 0, 0, (JMP_X_NZ_DEC << 6) | 17),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_HALT << 3)),
    ])
    return prog


def build_eth_rx_prog():
    return [
        asm(OP_MOV, 0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_COPROC_CFG << 3) | 0b110),
        asm(OP_MOV, 0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_JMP_CFG << 3) | 0b100 | JSRC_RX_EOF),
        asm(OP_IN,  0, 0, 0, 0b00_11_0001),
        asm(OP_JMP, 0, 0, 0, (JMP_COND_HIGH << 6) | 5),
        asm(OP_JMP, 0, 0, 0, (JMP_ALWAYS << 6) | 2),
        asm(OP_MOV, 0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_HALT << 3)),
    ]


# =============================================================================
# TEST 1: Tiny Tapeout Reset / ena Pad Gating Safety & SPI Register File R/W
# =============================================================================
@cocotb.test()
async def test_1_reset_ena_and_regs(dut):
    start_60mhz_clock(dut)
    spi = HostSPI(dut)
    spi._drive_ui()
    dut.uio_in.value = 0
    dut.ena.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_out.value) == 0
    assert int(dut.uio_oe.value) == 0

    # Release reset with ena == 0: pads MUST remain High-Z / 0
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_out.value) == 0
    assert int(dut.uio_oe.value) == 0

    # Enable tile and verify SPI register read/write
    dut.ena.value = 1
    await ClockCycles(dut.clk, 4)
    await spi.write_reg(REG_FAULT_OFF_LO, 0x5A)
    await spi.write_reg(REG_FAULT_OFF_HI, 0xA5)
    await spi.write_reg(REG_LOOPBACK_CFG, 0x05)
    assert await spi.read_reg(REG_FAULT_OFF_LO) == 0x5A
    assert await spi.read_reg(REG_FAULT_OFF_HI) == 0xA5
    assert await spi.read_reg(REG_LOOPBACK_CFG) == 0x05
    await spi.write_reg(REG_LOOPBACK_CFG, 0x00)


# =============================================================================
# TEST 2: 1st 4 KB IMEM SRAM -> 33-Clk Hardware Fast-Boot + Dual-Core IRQ Sync
# =============================================================================
@cocotb.test()
async def test_2_imem_fastboot_and_irq_sync(dut):
    start_60mhz_clock(dut)
    spi = HostSPI(dut)
    await spi.reset_and_enable()

    # Slot 0 (addr 0): SM0 waits 4 clocks, raises IRQ #2 & SM0 side-set, halts
    await spi.write_imem_slot(0, [
        asm(OP_SET, 0, 0, 3, 0x00),
        asm(OP_MOV, 1, 1, 0, (MOV_DEST_SYS << 6) | (SYS_IRQ_SET << 3) | 2),
        asm(OP_MOV, 0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_HALT << 3)),
    ])
    # Slot 1 (addr 64): SM1 blocks on IRQ #2 == 1 w/ auto-clear, sets SM1 side-set, halts
    await spi.write_imem_slot(64, [
        asm(OP_WAIT, 0, 0, 0, 0b1_1_1_00_010),
        asm(OP_MOV,  1, 1, 0, (MOV_DEST_SYS << 6) | (SYS_HALT << 3)),
    ])

    await spi.fast_boot_l0(0, 0)
    await spi.fast_boot_l0(1, 1)
    await spi.write_reg(REG_SM_RESET, 0xFF)
    await spi.write_reg(REG_SM_RUN, 0x03)
    await ClockCycles(dut.clk, 35)

    halted = await spi.read_reg(REG_SM_HALTED)
    irq_fl = await spi.read_reg(REG_IRQ_SET)
    uo = int(dut.uo_out.value)
    assert (halted & 0x03) == 0x03, f"Expected SM0/SM1 halted, got 0x{halted:02x}"
    assert (irq_fl & 0x04) == 0, f"Expected IRQ #2 auto-cleared, got 0x{irq_fl:02x}"
    assert (uo & 0x01) == 1 and ((uo >> 4) & 0x01) == 1, f"Expected SM0/SM1 side-sets high, uo=0x{uo:02x}"


# =============================================================================
# TEST 3: Internal Silicon Loopback (OD Pull-Up + Pair-Swap) + Gateway Crossbar
# =============================================================================
@cocotb.test()
async def test_3_silicon_loopback_and_gateway(dut):
    start_60mhz_clock(dut)
    spi = HostSPI(dut)
    await spi.reset_and_enable()

    # SM0: Open-drain Pin 0 -> internally pulled-up & pair-swapped to Pin 1 -> SM0 RX FIFO
    await spi.load_l0(0, 0, [
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_OD_LOCK << 3) | 0),
        asm(OP_PULL, 0, 0, 0, 0x00),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_X << 6) | 7),
        asm(OP_OUT,  0, 0, 2, 0b11_00_0_000),  # OD MSB-first Pin 0, delay=2
        asm(OP_IN,   0, 0, 0, 0b10_00_0_001),  # MSB-first Pin 1
        asm(OP_JMP,  0, 0, 0, (JMP_X_NZ_DEC << 6) | 3),
        asm(OP_PUSH, 0, 0, 0, 0x00),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_HALT << 3)),
    ])

    # SM1: Receives byte via Gateway (SM0 RX -> SM1 TX), loops Pin 2 -> Pin 3 -> SM1 RX FIFO
    await spi.load_l0(1, 0, [
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_PINDIR << 6) | 0b000100),
        asm(OP_PULL, 0, 0, 0, 0x00),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_X << 6) | 7),
        asm(OP_OUT,  0, 0, 2, 0b01_00_0_010),  # Push-pull MSB-first Pin 2, delay=2
        asm(OP_IN,   0, 0, 0, 0b10_00_0_011),  # MSB-first Pin 3
        asm(OP_JMP,  0, 0, 0, (JMP_X_NZ_DEC << 6) | 3),
        asm(OP_PUSH, 0, 0, 0, 0x00),
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_HALT << 3)),
    ])

    await spi.write_reg(REG_SM_RESET, 0xFF)
    await spi.write_reg(REG_SM_SEL, 0b00_00_01_00)       # Active=SM0, Gateway=SM0->SM1
    await spi.write_reg(REG_LOOPBACK_CFG, 0b0000_1101)   # pair_swap=1, od_pullup=1, gpio_lb=1
    await spi.write_tx([0xC6])
    await spi.write_reg(REG_SM_RUN, 0x03)
    await ClockCycles(dut.clk, 120)

    await spi.write_reg(REG_SM_SEL, 0x01)                # Read back from SM1 RX FIFO
    rx = await spi.read_rx(1)
    await spi.write_reg(REG_LOOPBACK_CFG, 0x00)
    assert rx == [0xC6], f"Expected bridged byte [0xC6], got {[hex(x) for x in rx]}"


# =============================================================================
# TEST 4: 60 MHz 10BASE-T Ethernet (Dual 4 KB SRAMs + DMA + 24-Bit Timestamps)
# =============================================================================
@cocotb.test()
async def test_4_60mhz_ethernet_dma_and_timestamps(dut):
    start_60mhz_clock(dut)
    spi = HostSPI(dut)
    await spi.reset_and_enable()

    await spi.write_imem_slot(128, build_eth_tx_8b_prog())
    await spi.write_imem_slot(192, build_eth_rx_prog())
    await spi.fast_boot_l0(0, 2)
    await spi.fast_boot_l0(2, 3)

    payload = [0x40 + i for i in range(8)]
    await spi.write_dmem(0x0000, [0x55, 0x55, 0xD5] + payload)

    await spi.write_reg(REG_TS_CTRL, 0x01)
    await spi.write_reg(REG_COPROC_CFG, 0b1_1_1_1_00_01)  # Manch, CRC32, TP_IDL, SFD, TX+Diff
    await spi.write_reg(REG_COPROC_CFG2, 0b010_0_0011)    # half_clks=3 (60 MHz -> 10 Mbps)
    await spi.write_reg(REG_LOOPBACK_CFG, 0x02)           # coproc_lb=1
    await spi.write_reg(REG_FAULT_CFG, 0x00)
    await spi.write_reg(REG_SM_SEL, 0b00_0_1_00_00)       # TX DMA -> SM0, RX DMA <- SM2
    await spi.write_reg(REG_SM_RESET, 0xFF)
    await spi.write_reg(REG_RX_DMA_CTRL, 0x02)
    await spi.write_reg(REG_TX_DMA_BASE_LO, 0x00)
    await spi.write_reg(REG_TX_DMA_BASE_HI, 0x00)
    await spi.write_reg(REG_TX_DMA_LEN_LO, 11)
    await spi.write_reg(REG_TX_DMA_LEN_HI, 0x00)

    await spi.write_reg(REG_RX_DMA_CTRL, 0x01)
    await spi.write_reg(REG_TX_DMA_CTRL, 0x01)
    await spi.write_reg(REG_SM_RUN, 0x05)

    for _ in range(30):
        await ClockCycles(dut.clk, 60)
        if (await spi.read_status()) & 0x80:
            break
    else:
        raise AssertionError("Timed out waiting for RX Ethernet frame descriptor")

    desc = await spi.read_regs(REG_RX_DESC_START_LO, 4)
    desc_start = ((desc[1] & 0x07) << 8) | desc[0]
    desc_crc_ok = (desc[1] >> 6) & 1
    desc_len = ((desc[3] & 0x0F) << 8) | desc[2]
    host_irq = (int(dut.uo_out.value) >> 3) & 1

    assert desc_len == 12, f"Expected 12B RX frame (8B+4B FCS), got {desc_len}"
    assert desc_crc_ok == 1, "Expected hardware CRC-32 match == 1"
    assert host_irq == 1, "Expected host_irq_out (uo_out[3]) == 1"

    rx_payload = await spi.read_dmem(0x0800 + desc_start, 8)
    assert rx_payload == payload, f"RX payload mismatch: {rx_payload} != {payload}"

    ts_bytes = await spi.read_regs(REG_TS_CTRL, 7)
    ts_st = ts_bytes[0]
    ts_sof = ts_bytes[1] | (ts_bytes[2] << 8) | (ts_bytes[3] << 16)
    ts_eof = ts_bytes[4] | (ts_bytes[5] << 8) | (ts_bytes[6] << 16)
    ts_dur = (ts_eof - ts_sof) & 0xFFFFFF
    assert (ts_st & 0x03) == 0x03, f"Expected SOF+EOF timestamp valid, got 0x{ts_st:02x}"
    assert 570 <= ts_dur <= 615, f"Unexpected 12B 10BASE-T frame duration: {ts_dur} clks"


# =============================================================================
# TEST 5: 2-Byte Pattern-Match Fault Trigger + Hardware Scope Trigger (uo_out[2])
# =============================================================================
@cocotb.test()
async def test_5_pattern_match_fault_trigger(dut):
    start_60mhz_clock(dut)
    spi = HostSPI(dut)
    await spi.reset_and_enable()

    await spi.write_imem_slot(128, build_eth_tx_8b_prog())
    await spi.write_imem_slot(192, build_eth_rx_prog())
    await spi.fast_boot_l0(0, 2)
    await spi.fast_boot_l0(2, 3)

    payload = [0x40 + i for i in range(8)]
    await spi.write_dmem(0x0000, [0x55, 0x55, 0xD5] + payload)

    await spi.write_reg(REG_COPROC_CFG, 0b1_1_1_1_00_01)
    await spi.write_reg(REG_COPROC_CFG2, 0b010_0_0011)
    await spi.write_reg(REG_LOOPBACK_CFG, 0x02)
    await spi.write_reg(REG_SM_SEL, 0b00_0_1_00_00)
    await spi.write_reg(REG_TX_DMA_BASE_LO, 0x00)
    await spi.write_reg(REG_TX_DMA_BASE_HI, 0x00)
    await spi.write_reg(REG_TX_DMA_LEN_LO, 11)
    await spi.write_reg(REG_TX_DMA_LEN_HI, 0x00)

    # Arm ONLY on 2-byte pattern (0x42, 0x43) -> skip 6 clks -> invert 6 clks of Byte 4 Bit 0!
    await spi.write_reg(REG_FAULT_PAT0, 0x42)
    await spi.write_reg(REG_FAULT_PAT1, 0x43)
    await spi.write_reg(REG_FAULT_MASK0, 0xFF)
    await spi.write_reg(REG_FAULT_MASK1, 0xFF)
    await spi.write_reg(REG_FAULT_PAT_CFG, 0b0000_0011)  # pat_en=1, 2byte=1, LSB-first
    await spi.write_reg(REG_FAULT_OFF_LO, 6)
    await spi.write_reg(REG_FAULT_OFF_HI, 0)
    await spi.write_reg(REG_FAULT_LEN, 6)
    await spi.write_reg(REG_FAULT_CFG, 0x39)             # en=1, GLITCH_INV, pin_mask=11

    await spi.write_reg(REG_SM_RESET, 0xFF)
    await spi.write_reg(REG_RX_DMA_CTRL, 0x02)
    await spi.write_reg(REG_RX_DMA_CTRL, 0x01)
    await spi.write_reg(REG_TX_DMA_CTRL, 0x01)

    pre_cfg = await spi.read_reg(REG_FAULT_CFG)
    assert ((pre_cfg >> 6) & 1) == 0, f"Fault injector armed before pattern match! 0x{pre_cfg:02x}"

    trig_seen = False

    async def watch_trig():
        nonlocal trig_seen
        for _ in range(1200):
            await RisingEdge(dut.clk)
            await ReadOnly()
            if (int(dut.uo_out.value) >> 2) & 1:
                trig_seen = True

    watcher = cocotb.start_soon(watch_trig())
    await spi.write_reg(REG_SM_RUN, 0x05)

    for _ in range(30):
        await ClockCycles(dut.clk, 60)
        if (await spi.read_status()) & 0x80:
            break
    else:
        raise AssertionError("Timed out waiting for faulted Ethernet frame")
    await watcher

    fcfg = await spi.read_reg(REG_FAULT_CFG)
    desc_hi = await spi.read_reg(REG_RX_DESC_START_HI)
    b4 = (await spi.read_dmem(0x0804, 1))[0]

    assert trig_seen, "Expected hardware scope trigger uo_out[2] to pulse"
    assert (fcfg & 0xC0) == 0xC0, f"Expected armed+triggered, got 0x{fcfg:02x}"
    assert ((desc_hi >> 6) & 1) == 0, "Expected hardware CRC-32 mismatch (0) on faulted frame"
    assert b4 == (payload[4] ^ 0x01), f"Expected flipped byte 0x{payload[4]^1:02x}, got 0x{b4:02x}"


# =============================================================================
# TEST 6: Zero-Bubble RLE Bus Replay on Physical Tiny Tapeout uio Pads
# =============================================================================
@cocotb.test()
async def test_6_rle_bus_replay(dut):
    start_60mhz_clock(dut)
    spi = HostSPI(dut)
    await spi.reset_and_enable()

    # Load 3 RLE vectors at DMEM word 512..514 (byte addr 0x0800):
    #   {oe=0xFF, out=0xA5, hold=1} -> 2 clks
    #   {oe=0x0F, out=0x0C, hold=0} -> 1 clk
    #   {oe=0xF0, out=0x90, hold=2} -> 3 clks (total 6 clks)
    await spi.write_dmem(0x0800, [
        0x01, 0x00, 0xA5, 0xFF,
        0x00, 0x00, 0x0C, 0x0F,
        0x02, 0x00, 0x90, 0xF0,
    ])

    await spi.write_reg(REG_RLE_START_LO, 0x00)
    await spi.write_reg(REG_RLE_START_HI, 0x02)  # Word 512
    await spi.write_reg(REG_RLE_COUNT_LO, 3)
    await spi.write_reg(REG_RLE_COUNT_HI, 0)

    expected = [
        (0xFF, 0xA5),
        (0xFF, 0xA5),
        (0x0F, 0x0C),
        (0xF0, 0x90),
        (0xF0, 0x90),
        (0xF0, 0x90),
    ]
    captured = []
    ended_clean = False

    async def capture_rle():
        nonlocal ended_clean
        for _ in range(400):
            await RisingEdge(dut.clk)
            await ReadOnly()
            if (int(dut.uo_out.value) >> 7) & 1:
                break
        else:
            raise AssertionError("RLE replay never asserted uo_out[7]")

        for _ in range(len(expected)):
            captured.append((int(dut.uio_oe.value), int(dut.uio_out.value)))
            await RisingEdge(dut.clk)
            await ReadOnly()

        ended_clean = (int(dut.uio_oe.value) == 0x00) and (((int(dut.uo_out.value) >> 7) & 1) == 0)

    cap_task = cocotb.start_soon(capture_rle())
    await spi.write_reg(REG_RLE_CTRL, 0x01)
    await cap_task

    assert captured == expected, f"RLE sequence mismatch: {captured} != {expected}"
    assert ended_clean, "RLE replay did not release uio_oe back to 0x00 cleanly"


def build_eth_tx_varlen_prog():
    """Universal 13-instruction 10BASE-T TX microcode for ANY payload length (1..2,040B)."""
    return [
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_COPROC_CFG << 3) | 0b011),  # 0: Init TX/RX
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_COPROC_CFG << 3) | 0b101),  # 1: AutoPull=1
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_JMP_CFG << 3)    | JSRC_TX_DONE),  # 2: JMP=TX_DONE
        asm(OP_PULL, 0, 0, 0, 0x00),                                                 # 3: Pull Pre[0]
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_X << 6)   | 63),                             # 4: 64b Pre+SFD
        asm(OP_OUT,  0, 0, 0, 0b00_11_0000),                                         # 5: OUT no CRC
        asm(OP_JMP,  0, 0, 0, (JMP_X_NZ_DEC << 6) | 5),                              # 6: Loop 64b
        asm(OP_OUT,  0, 0, 0, 0b00_11_0001),                                         # 7: OUT + CRC32
        asm(OP_JMP,  0, 0, 0, (JMP_COND_LOW << 6) | 7),                              # 8: Until TX_DONE
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_X << 6)   | 31),                             # 9: 32b FCS
        asm(OP_OUT,  0, 0, 0, 0b00_11_0010),                                         # 10: Flush FCS
        asm(OP_JMP,  0, 0, 0, (JMP_X_NZ_DEC << 6) | 10),                             # 11: Loop 32b
        asm(OP_MOV,  0, 0, 0, (MOV_DEST_SYS << 6) | (SYS_HALT << 3)),                # 12: HALT->TP_IDL
    ]


# =============================================================================
# TEST 7: v2.2 Variable-Length TX (> 64B & Back-to-Back Lengths, Zero Edits!)
#         Loads universal 13-instruction TX program ONCE, then streams a 76B
#         frame (72B payload > old 64B limit) followed by a 20B frame (16B
#         payload) purely by changing REG_TX_DMA_LEN.
# =============================================================================
@cocotb.test()
async def test_7_varlen_ethernet_over_64b(dut):
    start_60mhz_clock(dut)
    spi = HostSPI(dut)
    await spi.reset_and_enable()

    # Load universal variable-length TX & RX microcode ONCE
    await spi.write_imem_slot(128, build_eth_tx_varlen_prog())
    await spi.write_imem_slot(192, build_eth_rx_prog())
    await spi.fast_boot_l0(0, 2)
    await spi.fast_boot_l0(2, 3)

    await spi.write_reg(REG_COPROC_CFG, 0b1_1_1_1_00_01)  # Manch, CRC32, TP_IDL, SFD, TX+Diff
    await spi.write_reg(REG_COPROC_CFG2, 0b010_0_0011)    # half_clks=3 (60 MHz -> 10 Mbps)
    await spi.write_reg(REG_LOOPBACK_CFG, 0x02)           # coproc_lb=1
    await spi.write_reg(REG_FAULT_CFG, 0x00)
    await spi.write_reg(REG_SM_SEL, 0b00_0_1_00_00)       # TX DMA -> SM0, RX DMA <- SM2

    # Run 72B payload (> 64B!) then 16B payload WITHOUT reloading L0 microcode
    for pay_len, seed in [(72, 0x10), (16, 0x90)]:
        payload = [(seed + i) & 0xFF for i in range(pay_len)]
        tx_len = 8 + pay_len
        await spi.write_dmem(0x0000, [0x55] * 7 + [0xD5] + payload)

        await spi.write_reg(REG_TS_CTRL, 0x01)
        await spi.write_reg(REG_SM_RESET, 0xFF)
        await spi.write_reg(REG_RX_DMA_CTRL, 0x02)
        await spi.write_reg(REG_TX_DMA_BASE_LO, 0x00)
        await spi.write_reg(REG_TX_DMA_BASE_HI, 0x00)
        await spi.write_reg(REG_TX_DMA_LEN_LO, tx_len & 0xFF)
        await spi.write_reg(REG_TX_DMA_LEN_HI, (tx_len >> 8) & 0x0F)

        await spi.write_reg(REG_RX_DMA_CTRL, 0x01)
        await spi.write_reg(REG_TX_DMA_CTRL, 0x01)
        await spi.write_reg(REG_SM_RUN, 0x05)

        for _ in range(50):
            await ClockCycles(dut.clk, 120)
            if (await spi.read_status()) & 0x80:
                break
        else:
            raise AssertionError(f"Timed out waiting for {pay_len}B variable-length Ethernet frame")

        desc = await spi.read_regs(REG_RX_DESC_START_LO, 4)
        desc_start = ((desc[1] & 0x07) << 8) | desc[0]
        desc_crc_ok = (desc[1] >> 6) & 1
        desc_len = ((desc[3] & 0x0F) << 8) | desc[2]
        assert desc_len == pay_len + 4, f"Expected {pay_len+4}B RX frame, got {desc_len}"
        assert desc_crc_ok == 1, f"Expected CRC_OK=1 for {pay_len}B variable-length frame"

        rx_payload = await spi.read_dmem(0x0800 + desc_start, pay_len)
        assert rx_payload == payload, f"Variable-length {pay_len}B RX payload mismatch"
