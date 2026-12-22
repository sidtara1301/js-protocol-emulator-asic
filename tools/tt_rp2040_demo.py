#!/usr/bin/env python3
"""
tools/tt_rp2040_demo.py — Zero-Dependency MicroPython Bring-Up & Zero-Wire
Silicon BIST for the Tiny Tapeout Demo Board RP2040.

Runs directly on the Tiny Tapeout Demo Board RP2040 (MicroPython) with ZERO
external jumper wires using the ASIC's internal loopback crossbar:
  Test 1: 4-Bit Parallel QBus-4 Loopback (REG_LOOPBACK_CFG=0x01, 30 Mbps @ 60 MHz)
  Test 2: 115,200 bps UART Pair-Swap Loopback (REG_LOOPBACK_CFG=0x09, 0.002% err)
  Test 3: 10BASE-T Ethernet + CRC-32 + 24-Bit Timestamps + 2-Byte Pattern Fault

Tiny Tapeout Demo Board Usage (MicroPython REPL):
    from ttboard.demoboard import DemoBoard
    import tt_rp2040_demo
    tt = DemoBoard()
    tt.shuttle.tt_um_protocol_emulator.enable()
    tt.clock_project_PWM(50_000_000)
    tt_rp2040_demo.run_zero_wire_bist(tt, f_clk=50_000_000)

Desktop CI Verification (checks embedded hex matches firmware/build/*.hex):
    python3 tools/tt_rp2040_demo.py --verify-hex
"""

import time

# Host SPI Mode 0 Commands & Registers (v2.2 Frozen Silicon)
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
REG_COPROC_CFG = 0x08
REG_LOOPBACK_CFG = 0x0C
REG_TX_DMA_BASE_LO = 0x10
REG_TX_DMA_CTRL = 0x14
REG_RX_DMA_CTRL = 0x15
REG_RX_DESC_START_LO = 0x18
REG_FAULT_CFG = 0x28
REG_FAULT_MASK1 = 0x38
REG_CLKDIV_INT_LO = 0x30
REG_TS_CTRL = 0x39

# Pre-assembled v2.2 Firmware Images (bit-exact mirror of firmware/build/*.hex)
FW_QBUS_TX = (0xF04F, 0xE0DD, 0xE0D3, 0xB000, 0xF0C0, 0x5860, 0x9045, 0xF0F8)
FW_QBUS_RX = (0xE0DE, 0xE007, 0x20E0, 0x60A0, 0x80C3, 0xE0F8)
FW_UART_TX = (0x0011, 0xE741, 0xA000, 0xE007, 0x0710, 0x4500, 0x81C5, 0x0711, 0x8002)
FW_UART_RX = (0x2081, 0x2701, 0xE307, 0x6501, 0x81C3, 0xC000, 0x8000)
FW_ETH_TX = (0xE0DB, 0xE0DD, 0xE0D3, 0xA000, 0xE03F, 0x4030, 0x80C5, 0x4031, 0x8047, 0xE01F, 0x4032, 0x80CA, 0xE0F8)
FW_ETH_RX = (0xE0DE, 0xE0D6, 0x6031, 0x8085, 0x8002, 0xE0F8)


class TTDemoBoardSpi:
    """Bit-banged SPI Mode 0 over Tiny Tapeout ui_in[3:1] and uo_out[1] (zero extra wiring)."""

    def __init__(self, tt_board):
        self.tt = tt_board
        self.tt.ui_in.value = 0x02  # CS_N=1, SCK=0, MOSI=0, load_mode=0

    def transfer(self, tx_bytes):
        rx = bytearray(len(tx_bytes))
        self.tt.ui_in.value = 0x00  # Assert CS_N LOW
        for idx, b in enumerate(tx_bytes):
            val = 0
            for bit in range(7, -1, -1):
                mosi = (b >> bit) & 1
                self.tt.ui_in.value = (mosi << 3)            # SCK=0, setup MOSI
                self.tt.ui_in.value = (mosi << 3) | (1 << 2) # SCK=1, ASIC samples MOSI
                val = (val << 1) | ((self.tt.uo_out.value >> 1) & 1)
                self.tt.ui_in.value = (mosi << 3)            # SCK=0, ASIC shifts MISO
            rx[idx] = val
        self.tt.ui_in.value = 0x02  # Deassert CS_N HIGH
        return bytes(rx)


class MiniAsicV2:
    """Minimal MicroPython driver (no dataclasses/typing/pathlib dependencies)."""

    def __init__(self, transport, f_clk=50_000_000):
        self.tr = transport
        self.f_clk = f_clk

    def reset_all(self):
        self.tr.transfer(bytes([CMD_CTRL, 0x70]))

    def write_regs(self, reg, vals):
        self.tr.transfer(bytes([CMD_WRITE_REG, reg]) + bytes(vals))

    def read_regs(self, reg, count):
        return self.tr.transfer(bytes([CMD_READ_REG, reg]) + bytes(count))[2:]

    def load_l0(self, sm, words):
        frame = bytearray([CMD_LOAD_L0, (sm & 3) << 6])
        for w in words:
            frame.append((w >> 8) & 0xFF)
            frame.append(w & 0xFF)
        self.tr.transfer(bytes(frame))

    def set_clkdiv(self, sm, div_int, div_frac=0):
        self.write_regs(REG_CLKDIV_INT_LO, [
            div_int & 0xFF, (div_int >> 8) & 0xFF, div_frac & 0xFF, 0x80 | (sm & 3)
        ])

    def write_tx(self, data):
        self.tr.transfer(bytes([CMD_WRITE_TX]) + bytes(data))

    def read_rx(self, count):
        return self.tr.transfer(bytes([CMD_READ_RX]) + bytes([0xFF] * count))[1:]

    def write_dmem(self, addr, data):
        self.tr.transfer(bytes([CMD_WRITE_DMEM, (addr >> 8) & 0x0F, addr & 0xFF]) + bytes(data))

    def read_dmem(self, addr, count):
        return self.tr.transfer(bytes([CMD_READ_DMEM, (addr >> 8) & 0x0F, addr & 0xFF, 0x00]) + bytes(count))[4:]


def run_zero_wire_bist(tt_board, f_clk=50_000_000):
    """Runs 3 zero-wire silicon self-tests directly on the Tiny Tapeout Demo Board."""
    asic = MiniAsicV2(TTDemoBoardSpi(tt_board), f_clk=f_clk)

    # 1. QBus-4 4-Bit Parallel + IRQ0 Sync Loopback
    asic.reset_all()
    asic.load_l0(0, FW_QBUS_TX)
    asic.load_l0(1, FW_QBUS_RX)
    asic.set_clkdiv(0, 4, 0)
    asic.set_clkdiv(1, 4, 0)
    asic.write_regs(REG_LOOPBACK_CFG, [0x01])
    asic.write_regs(REG_SM_SEL, [0x00])
    q_tx = bytes([0xA5, 0x3C, 0xF0, 0x19])
    asic.write_tx(q_tx)
    asic.write_regs(REG_SM_RUN, [0x03])
    time.sleep(0.005)
    asic.write_regs(REG_SM_SEL, [0x01])
    q_rx = asic.read_rx(4)
    assert q_rx == q_tx, "QBus-4 failed: " + str(q_rx)
    print("[PASS] BIST 1: 4-Bit Parallel QBus-4 + IRQ0 Sync (" + q_rx.hex().upper() + ")")

    # 2. UART 115,200 bps Fractional Baud + Pair-Swap Loopback (uio[0] <-> uio[1])
    asic.reset_all()
    asic.load_l0(0, FW_UART_TX)
    asic.load_l0(1, FW_UART_RX)
    ideal = f_clk / (115200.0 * 8.0)
    di = int(ideal)
    df = int(round((ideal - di) * 256.0))
    asic.set_clkdiv(0, di, df)
    asic.set_clkdiv(1, di, df)
    asic.write_regs(REG_LOOPBACK_CFG, [0x09])  # gpio=1, pair_swap=1
    asic.write_regs(REG_SM_SEL, [0x00])
    u_tx = bytes([0x55, 0xA3, 0xC9])
    asic.write_tx(u_tx)
    asic.write_regs(REG_SM_RUN, [0x03])
    time.sleep(0.01)
    asic.write_regs(REG_SM_RUN, [0x00])
    asic.write_regs(REG_SM_SEL, [0x01])
    u_rx = asic.read_rx(3)
    assert u_rx == u_tx, "UART failed: " + str(u_rx)
    print("[PASS] BIST 2: 115,200 bps UART Pair-Swap Loopback (" + u_rx.hex().upper() + ")")

    # 3. 10BASE-T Ethernet + CRC-32 + 24-Bit Timestamps + 2-Byte Pattern Fault
    asic.reset_all()
    asic.load_l0(0, FW_ETH_TX)
    asic.load_l0(2, FW_ETH_RX)
    asic.write_regs(REG_COPROC_CFG, [0xF1, 0x53])  # Manchester, ETH32, TP_IDL, SFD, diff, loopback
    payload = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xDE, 0xAD]) + bytes(range(52))
    frame = bytes([0x55] * 7 + [0xD5]) + payload
    asic.write_dmem(0x000, frame)
    asic.write_regs(REG_SM_SEL, [0x10])            # TX DMA -> SM0, SM2 -> RX DMA
    asic.write_regs(REG_RX_DMA_CTRL, [0x02])
    asic.write_regs(REG_RX_DMA_CTRL, [0x01])
    asic.write_regs(REG_TS_CTRL, [0x01])
    asic.write_regs(REG_TX_DMA_BASE_LO, [0x00, 0x00, len(frame) & 0xFF, (len(frame) >> 8) & 0x0F, 0x01])
    asic.write_regs(REG_SM_RUN, [0x05])
    time.sleep(0.01)
    desc = asic.read_regs(REG_RX_DESC_START_LO, 4)
    ts = asic.read_regs(REG_TS_CTRL, 7)
    sof = ts[1] | (ts[2] << 8) | (ts[3] << 16)
    eof = ts[4] | (ts[5] << 8) | (ts[6] << 16)
    dur = (eof - sof) & 0xFFFFFF
    assert (desc[1] & 0xC0) == 0xC0, "Clean Ethernet CRC failed!"
    rx_got = asic.read_dmem(0x800, len(payload))
    assert rx_got == payload, "Ethernet payload mismatch!"
    print("[PASS] BIST 3A: 10BASE-T 64B Clean Frame (CRC-32=OK, dur=" + str(dur) + " clks)")

    # Re-run with 2-Byte Pattern Fault (0xDE 0xAD) armed -> prove CRC-32 FAIL
    asic.write_regs(REG_SM_RUN, [0x00])
    asic.write_regs(REG_SM_RESET, [0x55])
    asic.write_regs(REG_RX_DMA_CTRL, [0x02])
    asic.write_regs(REG_RX_DMA_CTRL, [0x01])
    asic.write_regs(REG_FAULT_CFG, [0x39, 0x04, 0x00, 0x02, 0x03, 0xDE, 0xAD, 0xFF])
    asic.write_regs(REG_FAULT_MASK1, [0xFF])
    asic.write_regs(REG_TX_DMA_BASE_LO, [0x00, 0x00, len(frame) & 0xFF, (len(frame) >> 8) & 0x0F, 0x01])
    asic.write_regs(REG_SM_RUN, [0x05])
    time.sleep(0.01)
    desc_f = asic.read_regs(REG_RX_DESC_START_LO, 4)
    st = asic.tr.transfer(bytes([CMD_STATUS, 0x00]))[1]
    assert (st & 0x20) and (desc_f[1] & 0x80) and not (desc_f[1] & 0x40), "Fault injection failed!"
    print("[PASS] BIST 3B: Pattern Fault (0xDE 0xAD) triggered & flipped CRC-32 -> FAIL!")
    asic.reset_all()
    print("ALL ZERO-WIRE SILICON BIST CHECKS PASSED!")


if __name__ == "__main__":
    import sys
    if "--verify-hex" in sys.argv:
        from pathlib import Path
        root = Path(__file__).resolve().parent.parent
        checks = {
            "custom_qbus_tx": FW_QBUS_TX,
            "custom_qbus_rx": FW_QBUS_RX,
            "uart_tx": FW_UART_TX,
            "uart_rx": FW_UART_RX,
            "eth_10baset_tx": FW_ETH_TX,
            "eth_10baset_rx": FW_ETH_RX,
        }
        for name, embedded in checks.items():
            disk = tuple(
                int(l.strip(), 16)
                for l in (root / "firmware/build" / (name + ".hex")).read_text().splitlines()
                if l.strip()
            )
            assert embedded == disk, f"RP2040 embedded hex out of sync with firmware/build/{name}.hex"
        print("[PASS] tt_rp2040_demo.py: All 6 embedded MicroPython firmware images match firmware/build/*.hex bit-for-bit!")
