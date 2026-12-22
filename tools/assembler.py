#!/usr/bin/env python3
"""
tools/assembler.py — Two-Pass Assembler, Disassembler, Bundle Builder &
Fractional Clock-Divider Calculator for the v2.2 Quad-Core + Dual-SRAM
Protocol Emulator SoC (tt_um_protocol_emulator).

Matches the frozen v2.2 16-bit ISA in src/execution_core_v2.sv (isa_v2_pkg):

    +------------+-------+--------+-----------+--------------+
    | Bits 15:13 | Bit12 | Bit 11 | Bits 10:8 |  Bits 7:0    |
    |   opcode   | ss_en | ss_val |   delay   |   operand    |
    +------------+-------+--------+-----------+--------------+

v2.2 ISA Capabilities Supported:
    - All 8 core opcodes: SET, WAIT, OUT, IN, JMP, PULL, PUSH, MOV
    - Optional RP2040-style `side <0|1>` and `[<0..7>]` delay modifiers
    - 1-bit, 2-bit (2B/DUAL), 4-bit (4B/QUAD) parallel OUT/IN + COPROC streams
    - Inter-core Shared IRQ bus: IRQ_SET, IRQ_CLR, WAIT <0|1>, IRQ [CLR], <0..7>
    - Jump source config: JMPCFG [CLR] <GPIO|COLLISION|RX_EOF|CRC_MATCH|TX_DONE>
    - Co-processor config: COPROC_INIT [TX] [RX], COPROC_AUTO [PULL] [PUSH|NONE]
    - System ops: JMPPIN, PINDIR_HI, ODPIN, HALT, NOP
    - Assembler directives: .define/.equ, .org, .slot <0..31>, .rept N ... .endr
    - 32-slot Main 4 KB IMEM bundle builder (--bundle) & 16.8 frac clkdiv helper

Usage:
    python3 tools/assembler.py firmware/eth_10baset_tx.asm -o firmware/build/eth_10baset_tx.hex --bin --lst
    python3 tools/assembler.py --bundle 0:firmware/uart_tx.asm 1:firmware/uart_rx.asm -o firmware/build/imem_bundle.hex
    python3 tools/assembler.py --calc-clkdiv 115200 --ticks-per-bit 8 --fclk 60000000
    python3 tools/assembler.py --disasm firmware/build/eth_10baset_tx.hex
    python3 tools/assembler.py --self-test
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple


# =============================================================================
# Frozen v2.2 Hardware ISA Constants (1-to-1 with src/execution_core_v2.sv)
# =============================================================================
MAX_IMEM_WORDS = 2048      # 4 KB Main IMEM SRAM (32 slots x 64-word stride)
SLOT_STRIDE = 64           # Main IMEM address stride per slot ({slot[4:0], 0, idx[4:0]})
MAX_L0_WORDS = 32          # Local L0 Register-File IMEM capacity per SM (0..31)
MAX_SLOTS = 32             # 32 firmware slots (0..31)
DEFAULT_FCLK_HZ = 60_000_000

OP_SET = 0b000
OP_WAIT = 0b001
OP_OUT = 0b010
OP_IN = 0b011
OP_JMP = 0b100
OP_PULL = 0b101
OP_PUSH = 0b110
OP_MOV = 0b111

JMP_ALWAYS = 0b00
JMP_COND_LOW = 0b01
JMP_COND_HIGH = 0b10
JMP_X_NZ_DEC = 0b11

JSRC_GPIO_PIN = 0b00
JSRC_COLLISION = 0b01
JSRC_RX_EOF = 0b10
JSRC_CRC_MATCH = 0b11
JSRC_TX_DONE = 0b11

MOV_DEST_X = 0b00
MOV_DEST_PINDIR = 0b01
MOV_DEST_CLKDIV = 0b10
MOV_DEST_SYS = 0b11

SYS_IRQ_SET = 0b000
SYS_IRQ_CLR = 0b001
SYS_JMP_CFG = 0b010
SYS_COPROC_CFG = 0b011
SYS_JMP_PIN = 0b100
SYS_PINDIR_HI = 0b101
SYS_OD_LOCK = 0b110
SYS_HALT = 0b111

SHIFT_1BIT = 0b00
SHIFT_2BIT = 0b01
SHIFT_4BIT = 0b10
SHIFT_COPROC = 0b11


# =============================================================================
# Fractional Clock Divider Calculator (16.8 Divider in execution_core_v2.sv)
# =============================================================================
def calc_clkdiv(
    target_hz: float,
    ticks_per_bit: int = 1,
    f_clk: int = DEFAULT_FCLK_HZ,
) -> Tuple[int, int, float, float]:
    """
    Computes exact 16.8 fractional divider settings for execution_core_v2:
        clks_per_tick = eff_div_int + (div_frac / 256.0)
        actual_hz     = f_clk / (ticks_per_bit * clks_per_tick)

    Returns (div_int, div_frac, actual_hz, error_percent).
    """
    if target_hz <= 0 or ticks_per_bit <= 0 or f_clk <= 0:
        raise ValueError("target_hz, ticks_per_bit, and f_clk must be positive")

    ideal_clks_per_tick = f_clk / (target_hz * ticks_per_bit)
    if ideal_clks_per_tick < 1.0:
        raise ValueError(
            f"Target {target_hz:.2f} Hz x {ticks_per_bit} ticks/bit exceeds f_clk={f_clk} Hz"
        )

    div_int = int(ideal_clks_per_tick)
    div_frac = int(round((ideal_clks_per_tick - div_int) * 256.0))
    if div_frac == 256:
        div_int += 1
        div_frac = 0
    if div_int > 65535:
        raise ValueError(f"div_int={div_int} exceeds 16-bit maximum (65535)")

    actual_clks = div_int + (div_frac / 256.0)
    actual_hz = f_clk / (ticks_per_bit * actual_clks)
    err_pct = ((actual_hz - target_hz) / target_hz) * 100.0
    return div_int, div_frac, actual_hz, err_pct


# =============================================================================
# Exceptions & IR Structures
# =============================================================================
class AssemblyError(Exception):
    """Raised when assembly source contains a syntax, range, or L0 size error."""

    def __init__(self, message: str, filename: str = "<input>", line_no: int = 0) -> None:
        self.filename = filename
        self.line_no = line_no
        loc = f"{filename}:{line_no}: " if line_no > 0 else f"{filename}: "
        super().__init__(f"{loc}{message}")


@dataclass
class SourceLine:
    line_no: int
    address: int
    raw_text: str
    mnemonic: str
    operands_str: str
    ss_en: int
    ss_val: int
    delay: int


@dataclass
class AssembledInstruction:
    address: int
    word: int
    line_no: int
    raw_text: str


# =============================================================================
# Bit Packing, Unpacking & Disassembler (Bit-Exact to isa_v2_pkg)
# =============================================================================
def pack_instruction(opcode: int, ss_en: int, ss_val: int, delay: int, operand: int) -> int:
    if not (0 <= opcode <= 7):
        raise ValueError(f"Opcode out of range (0..7): {opcode}")
    if ss_en not in (0, 1) or ss_val not in (0, 1):
        raise ValueError(f"Side-set bits must be 0/1 (got ss_en={ss_en}, ss_val={ss_val})")
    if not (0 <= delay <= 7):
        raise ValueError(f"Delay out of range (0..7): {delay}")
    if not (0 <= operand <= 0xFF):
        raise ValueError(f"Operand out of range (0..255): {operand}")
    return (
        ((opcode & 0x7) << 13)
        | ((ss_en & 0x1) << 12)
        | ((ss_val & 0x1) << 11)
        | ((delay & 0x7) << 8)
        | (operand & 0xFF)
    )


def unpack_instruction(word: int) -> Tuple[int, int, int, int, int]:
    word &= 0xFFFF
    return (
        (word >> 13) & 0x7,
        (word >> 12) & 0x1,
        (word >> 11) & 0x1,
        (word >> 8) & 0x7,
        word & 0xFF,
    )


def format_word_binary(word: int) -> str:
    op, ss_en, ss_val, dly, oper = unpack_instruction(word)
    return f"{op:03b} {ss_en:1b}{ss_val:1b} {dly:03b} {oper:08b}"


def disassemble_word(word: int) -> str:
    """Disassembles a 16-bit v2.2 machine word into canonical assembly syntax."""
    op, ss_en, ss_val, dly, oper = unpack_instruction(word)

    if op == OP_SET:
        mask = (oper >> 4) & 0xF
        val = oper & 0xF
        base = "NOP" if (mask == 0 and val == 0) else f"SET 0x{mask:X}, 0x{val:X}"

    elif op == OP_WAIT:
        pol = (oper >> 7) & 0x1
        is_irq = (oper >> 6) & 0x1
        irq_clr = (oper >> 5) & 0x1
        idx = oper & 0x7
        if is_irq:
            base = f"WAIT {pol}, IRQ CLR, {idx}" if irq_clr else f"WAIT {pol}, IRQ, {idx}"
        else:
            base = f"WAIT {pol}, {idx}"

    elif op == OP_OUT:
        od = (oper >> 7) & 0x1
        msb = (oper >> 6) & 0x1
        mode = (oper >> 4) & 0x3
        low3 = oper & 0x7
        order = "MSB" if msb else "LSB"
        if mode == SHIFT_COPROC:
            fl = (low3 >> 1) & 0x1
            crc = low3 & 0x1
            if fl and crc:
                tag = "CRC FLUSH"
            elif fl:
                tag = "FLUSH"
            elif crc:
                tag = "CRC"
            else:
                tag = "RAW"
            base = f"OUT COPROC {order} {tag}"
        else:
            flags: List[str] = []
            if od:
                flags.append("OD")
            flags.append(order)
            if mode == SHIFT_2BIT:
                flags.append("2B")
            elif mode == SHIFT_4BIT:
                flags.append("4B")
            base = f"OUT {' '.join(flags)}, {low3}"

    elif op == OP_IN:
        msb = (oper >> 7) & 0x1
        mode = (oper >> 4) & 0x3
        low3 = oper & 0x7
        order = "MSB" if msb else "LSB"
        if mode == SHIFT_COPROC:
            tag = "CRC" if (low3 & 0x1) else "RAW"
            base = f"IN COPROC {order} {tag}"
        else:
            flags = [order]
            if mode == SHIFT_2BIT:
                flags.append("2B")
            elif mode == SHIFT_4BIT:
                flags.append("4B")
            base = f"IN {' '.join(flags)}, {low3}"

    elif op == OP_JMP:
        cond = (oper >> 6) & 0x3
        target = oper & 0x3F
        cond_map = {
            JMP_ALWAYS: None,
            JMP_COND_LOW: "COND_LOW",
            JMP_COND_HIGH: "COND_HIGH",
            JMP_X_NZ_DEC: "X--",
        }
        cstr = cond_map[cond]
        base = f"JMP {target}" if cstr is None else f"JMP {cstr}, {target}"

    elif op == OP_PULL:
        base = f"PULL IMM, 0x{oper & 0x7F:02X}" if (oper & 0x80) else "PULL"

    elif op == OP_PUSH:
        base = "PUSH"

    elif op == OP_MOV:
        dest = (oper >> 6) & 0x3
        imm6 = oper & 0x3F
        if dest == MOV_DEST_X:
            base = f"MOV X, {imm6}"
        elif dest == MOV_DEST_PINDIR:
            base = f"MOV PINDIR, 0b{imm6:06b}"
        elif dest == MOV_DEST_CLKDIV:
            base = f"MOV CLKDIV, {imm6}"
        else:
            sub = (imm6 >> 3) & 0x7
            low3 = imm6 & 0x7
            if sub == SYS_IRQ_SET:
                base = f"IRQ_SET {low3}"
            elif sub == SYS_IRQ_CLR:
                base = f"IRQ_CLR {low3}"
            elif sub == SYS_JMP_CFG:
                clr = (low3 >> 2) & 0x1
                src_map = {0: "GPIO", 1: "COLLISION", 2: "RX_EOF", 3: "TX_DONE"}
                src_s = src_map[low3 & 0x3]
                base = f"JMPCFG CLR, {src_s}" if clr else f"JMPCFG {src_s}"
            elif sub == SYS_COPROC_CFG:
                if (low3 & 0x4) == 0:
                    parts = []
                    if low3 & 0x1:
                        parts.append("TX")
                    if low3 & 0x2:
                        parts.append("RX")
                    base = f"COPROC_INIT {', '.join(parts) if parts else 'NONE'}"
                else:
                    parts = []
                    if low3 & 0x1:
                        parts.append("PULL")
                    if low3 & 0x2:
                        parts.append("PUSH")
                    base = f"COPROC_AUTO {', '.join(parts) if parts else 'NONE'}"
            elif sub == SYS_JMP_PIN:
                base = f"JMPPIN {low3}"
            elif sub == SYS_PINDIR_HI:
                base = f"PINDIR_HI 0b{low3 & 0x3:02b}"
            elif sub == SYS_OD_LOCK:
                base = f"ODPIN {low3}"
            elif sub == SYS_HALT:
                base = "HALT"
            else:
                base = f"MOV SYS, 0x{imm6:02X}"
    else:
        base = f".word 0x{word:04X}"

    suffixes: List[str] = []
    if ss_en:
        suffixes.append(f"side {ss_val}")
    if dly > 0:
        suffixes.append(f"[{dly}]")
    return f"{base} {' '.join(suffixes)}".strip()


# =============================================================================
# Two-Pass v2.2 Assembler Implementation
# =============================================================================
class ProtocolAssemblerV2:
    """Two-pass assembler targeting the frozen v2.2 16-bit PIO ISA."""

    _SIDE_RE = re.compile(r"(?:^|\s)\.?side(?:\s+|\s*\(\s*)([01])(?:\s*\))?(?=\s|$)", re.IGNORECASE)
    _DELAY_RE = re.compile(r"\[\s*([^\]]+)\s*\]")
    _LABEL_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:(.*)$")

    def __init__(self, filename: str = "<input>", max_words: int = MAX_L0_WORDS) -> None:
        self.filename = filename
        self.max_words = max_words
        self.defines: Dict[str, int] = {}
        self.labels: Dict[str, int] = {}
        self.ir_lines: List[SourceLine] = []
        self.assembled: List[AssembledInstruction] = []

    @staticmethod
    def _strip_comments(line: str) -> str:
        for marker in (";", "//"):
            idx = line.find(marker)
            if idx != -1:
                line = line[:idx]
        return line.strip()

    def _parse_int(self, token: str, line_no: int, allow_labels: bool = False) -> int:
        tok = token.strip()
        if not tok:
            raise AssemblyError("Expected integer or symbol, got empty operand", self.filename, line_no)
        if tok in self.defines:
            return self.defines[tok]
        if tok.upper() in self.defines:
            return self.defines[tok.upper()]
        if allow_labels and tok in self.labels:
            return self.labels[tok]
        try:
            return int(tok.replace("_", ""), 0)
        except ValueError as exc:
            raise AssemblyError(f"Unknown symbol or invalid integer '{tok}'", self.filename, line_no) from exc

    def _check_range(self, val: int, lo: int, hi: int, name: str, line_no: int) -> int:
        if not (lo <= val <= hi):
            raise AssemblyError(f"{name} value {val} out of range [{lo}..{hi}]", self.filename, line_no)
        return val

    def _extract_modifiers(self, text: str, line_no: int) -> Tuple[str, int, int, int]:
        ss_en = 0
        ss_val = 0
        delay = 0

        delay_matches = list(self._DELAY_RE.finditer(text))
        if len(delay_matches) > 1:
            raise AssemblyError("Multiple [delay] modifiers on the same instruction", self.filename, line_no)
        if delay_matches:
            m = delay_matches[0]
            delay = self._check_range(self._parse_int(m.group(1), line_no), 0, 7, "Delay", line_no)
            text = (text[: m.start()] + " " + text[m.end() :]).strip()

        side_matches = list(self._SIDE_RE.finditer(text))
        if len(side_matches) > 1:
            raise AssemblyError("Multiple side-set modifiers on the same instruction", self.filename, line_no)
        if side_matches:
            m = side_matches[0]
            ss_en = 1
            ss_val = int(m.group(1))
            text = (text[: m.start()] + " " + text[m.end() :]).strip()

        return text.strip(), ss_en, ss_val, delay

    def _expand_repeats(self, source: str) -> List[Tuple[int, str]]:
        """Pre-expands `.rept N ... .endr` blocks (supports .define constants)."""
        raw_lines = [(idx, ln) for idx, ln in enumerate(source.splitlines(), start=1)]
        out: List[Tuple[int, str]] = []
        temp_defs: Dict[str, int] = {}

        i = 0
        while i < len(raw_lines):
            ln_no, raw = raw_lines[i]
            stripped = self._strip_comments(raw)
            low = stripped.lower()
            if low.startswith(".define ") or low.startswith(".equ "):
                parts = stripped.split(None, 2)
                if len(parts) == 3:
                    try:
                        temp_defs[parts[1]] = int(parts[2].replace("_", ""), 0)
                    except ValueError:
                        pass
                out.append((ln_no, raw))
                i += 1
                continue

            if low.startswith(".rept ") or low == ".rept":
                parts = stripped.split(None, 1)
                if len(parts) < 2:
                    raise AssemblyError("Usage: .rept COUNT", self.filename, ln_no)
                tok = parts[1].strip()
                if tok in temp_defs:
                    count = temp_defs[tok]
                else:
                    try:
                        count = int(tok.replace("_", ""), 0)
                    except ValueError as exc:
                        raise AssemblyError(f"Invalid .rept count '{tok}'", self.filename, ln_no) from exc
                if count < 0 or count > MAX_IMEM_WORDS:
                    raise AssemblyError(f".rept count {count} out of range", self.filename, ln_no)

                body: List[Tuple[int, str]] = []
                i += 1
                found_end = False
                while i < len(raw_lines):
                    b_no, b_raw = raw_lines[i]
                    if self._strip_comments(b_raw).lower() == ".endr":
                        found_end = True
                        i += 1
                        break
                    body.append((b_no, b_raw))
                    i += 1
                if not found_end:
                    raise AssemblyError("Unterminated .rept block (missing .endr)", self.filename, ln_no)
                for _ in range(count):
                    out.extend(body)
                continue

            if low == ".endr":
                raise AssemblyError("Unexpected .endr without matching .rept", self.filename, ln_no)

            out.append((ln_no, raw))
            i += 1
        return out

    # -------------------------------------------------------------------------
    # Pass 1: Directives, Symbol Collection & Address Assignment
    # -------------------------------------------------------------------------
    def _pass1(self, source: str) -> None:
        self.defines.clear()
        self.labels.clear()
        self.ir_lines.clear()

        expanded = self._expand_repeats(source)
        pc = 0
        used_addresses: Dict[int, int] = {}

        for line_no, raw_line in expanded:
            stripped = self._strip_comments(raw_line)
            if not stripped:
                continue

            while True:
                m_lbl = self._LABEL_RE.match(stripped)
                if not m_lbl:
                    break
                label_name = m_lbl.group(1)
                if label_name in self.labels:
                    raise AssemblyError(f"Duplicate label '{label_name}'", self.filename, line_no)
                if pc >= self.max_words:
                    raise AssemblyError(
                        f"Label '{label_name}' addr {pc} exceeds capacity ({self.max_words} words)",
                        self.filename,
                        line_no,
                    )
                self.labels[label_name] = pc
                stripped = m_lbl.group(2).strip()
                if not stripped:
                    break

            if not stripped:
                continue

            if stripped.startswith("."):
                parts = stripped.split(None, 2)
                directive = parts[0].lower()
                if directive in (".define", ".equ"):
                    if len(parts) < 3:
                        raise AssemblyError(f"Usage: {directive} NAME VALUE", self.filename, line_no)
                    sym = parts[1]
                    if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", sym):
                        raise AssemblyError(f"Invalid constant name '{sym}'", self.filename, line_no)
                    self.defines[sym] = self._parse_int(parts[2], line_no)
                elif directive == ".org":
                    if len(parts) < 2:
                        raise AssemblyError("Usage: .org ADDRESS", self.filename, line_no)
                    pc = self._check_range(
                        self._parse_int(parts[1], line_no), 0, self.max_words - 1, ".org address", line_no
                    )
                elif directive == ".word":
                    # Raw 16-bit word escape hatch
                    if pc >= self.max_words:
                        raise AssemblyError(f"Program exceeds capacity ({self.max_words} words)", self.filename, line_no)
                    self.ir_lines.append(
                        SourceLine(line_no, pc, raw_line.rstrip(), ".WORD", parts[1] if len(parts) > 1 else "", 0, 0, 0)
                    )
                    used_addresses[pc] = line_no
                    pc += 1
                else:
                    raise AssemblyError(f"Unknown directive '{directive}'", self.filename, line_no)
                continue

            core_text, ss_en, ss_val, delay = self._extract_modifiers(stripped, line_no)
            if not core_text:
                raise AssemblyError("Modifiers provided without an instruction mnemonic", self.filename, line_no)

            tokens = core_text.split(None, 1)
            mnemonic = tokens[0].upper()
            operands_str = tokens[1].strip() if len(tokens) > 1 else ""

            if pc >= self.max_words:
                raise AssemblyError(
                    f"Program exceeds L0 IMEM capacity ({self.max_words} instructions max per SM slot)",
                    self.filename,
                    line_no,
                )
            if pc in used_addresses:
                raise AssemblyError(
                    f"Address {pc} overlaps instruction on line {used_addresses[pc]}", self.filename, line_no
                )

            used_addresses[pc] = line_no
            self.ir_lines.append(
                SourceLine(line_no, pc, raw_line.rstrip(), mnemonic, operands_str, ss_en, ss_val, delay)
            )
            pc += 1

    # -------------------------------------------------------------------------
    # Pass 2: Opcode & Operand Encoding
    # -------------------------------------------------------------------------
    @staticmethod
    def _split_csv(operands_str: str) -> List[str]:
        if not operands_str:
            return []
        return [tok.strip() for tok in operands_str.split(",") if tok.strip()]

    def _encode_line(self, ir: SourceLine) -> int:
        mn = ir.mnemonic
        args = self._split_csv(ir.operands_str)
        ln = ir.line_no

        if mn == ".WORD":
            if len(args) != 1:
                raise AssemblyError("Usage: .word <16-bit hex>", self.filename, ln)
            return self._check_range(self._parse_int(args[0], ln), 0, 0xFFFF, ".word", ln)

        # --- Pseudo / System Sub-Op Instructions (OP_MOV + MOV_DEST_SYS) ---
        if mn == "NOP":
            if args:
                raise AssemblyError("NOP takes no operands", self.filename, ln)
            return pack_instruction(OP_SET, ir.ss_en, ir.ss_val, ir.delay, 0x00)

        if mn == "HALT":
            if args:
                raise AssemblyError("HALT takes no operands", self.filename, ln)
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, (MOV_DEST_SYS << 6) | (SYS_HALT << 3))

        if mn in ("IRQ_SET", "IRQ_CLR"):
            if len(args) != 1:
                raise AssemblyError(f"Usage: {mn} <irq 0..7>", self.filename, ln)
            idx = self._check_range(self._parse_int(args[0], ln), 0, 7, mn, ln)
            sub = SYS_IRQ_SET if mn == "IRQ_SET" else SYS_IRQ_CLR
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, (MOV_DEST_SYS << 6) | (sub << 3) | idx)

        if mn == "JMPCFG":
            # Syntax: JMPCFG [CLR,] <GPIO|COLLISION|RX_EOF|CRC_MATCH|TX_DONE>
            #     or: JMPCFG CLR <SRC>
            tokens = [t.upper() for a in args for t in a.split()]
            if not tokens:
                raise AssemblyError(
                    "Usage: JMPCFG [CLR,] <GPIO|COLLISION|RX_EOF|CRC_MATCH|TX_DONE>", self.filename, ln
                )
            clr = 0
            if tokens[0] in ("CLR", "CLEAR"):
                clr = 1
                tokens = tokens[1:]
            if len(tokens) != 1:
                raise AssemblyError(f"Invalid JMPCFG operands '{ir.operands_str}'", self.filename, ln)
            src_map = {
                "GPIO": JSRC_GPIO_PIN,
                "GPIO_PIN": JSRC_GPIO_PIN,
                "PIN": JSRC_GPIO_PIN,
                "COLLISION": JSRC_COLLISION,
                "COLL": JSRC_COLLISION,
                "RX_EOF": JSRC_RX_EOF,
                "EOF": JSRC_RX_EOF,
                "CRC_MATCH": JSRC_CRC_MATCH,
                "CRC": JSRC_CRC_MATCH,
                "TX_DONE": JSRC_TX_DONE,
            }
            if tokens[0] in src_map:
                src = src_map[tokens[0]]
            else:
                src = self._check_range(self._parse_int(tokens[0], ln), 0, 3, "JMPCFG source", ln)
            operand = (MOV_DEST_SYS << 6) | (SYS_JMP_CFG << 3) | (clr << 2) | src
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "COPROC_INIT":
            # Syntax: COPROC_INIT TX | RX | TX, RX | NONE
            tokens = [t.upper() for a in args for t in a.split()]
            if not tokens:
                raise AssemblyError("Usage: COPROC_INIT <TX|RX|TX, RX|NONE>", self.filename, ln)
            bits = 0
            for t in tokens:
                if t == "TX":
                    bits |= 0x1
                elif t == "RX":
                    bits |= 0x2
                elif t == "NONE":
                    pass
                else:
                    raise AssemblyError(f"Unknown COPROC_INIT flag '{t}' (expected TX, RX, NONE)", self.filename, ln)
            operand = (MOV_DEST_SYS << 6) | (SYS_COPROC_CFG << 3) | bits
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "COPROC_AUTO":
            # Syntax: COPROC_AUTO PULL | PUSH | PULL, PUSH | NONE
            tokens = [t.upper() for a in args for t in a.split()]
            if not tokens:
                raise AssemblyError("Usage: COPROC_AUTO <PULL|PUSH|PULL, PUSH|NONE>", self.filename, ln)
            bits = 0x4
            for t in tokens:
                if t in ("PULL", "AUTOPULL"):
                    bits |= 0x1
                elif t in ("PUSH", "AUTOPUSH"):
                    bits |= 0x2
                elif t in ("NONE", "OFF"):
                    pass
                else:
                    raise AssemblyError(
                        f"Unknown COPROC_AUTO flag '{t}' (expected PULL, PUSH, NONE)", self.filename, ln
                    )
            operand = (MOV_DEST_SYS << 6) | (SYS_COPROC_CFG << 3) | bits
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "JMPPIN":
            if len(args) != 1:
                raise AssemblyError("Usage: JMPPIN <pin 0..7>", self.filename, ln)
            pin = self._check_range(self._parse_int(args[0], ln), 0, 7, "JMPPIN", ln)
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, (MOV_DEST_SYS << 6) | (SYS_JMP_PIN << 3) | pin)

        if mn == "ODPIN":
            if len(args) != 1:
                raise AssemblyError("Usage: ODPIN <pin 0..7>", self.filename, ln)
            pin = self._check_range(self._parse_int(args[0], ln), 0, 7, "ODPIN", ln)
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, (MOV_DEST_SYS << 6) | (SYS_OD_LOCK << 3) | pin)

        if mn == "PINDIR_HI":
            if len(args) != 1:
                raise AssemblyError("Usage: PINDIR_HI <2-bit mask 0..3>", self.filename, ln)
            val = self._check_range(self._parse_int(args[0], ln), 0, 3, "PINDIR_HI", ln)
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, (MOV_DEST_SYS << 6) | (SYS_PINDIR_HI << 3) | val)

        # --- Core 8 ISA Opcodes ---
        if mn == "SET":
            if len(args) != 2:
                raise AssemblyError("Usage: SET <mask 0..15>, <value 0..15>", self.filename, ln)
            mask = self._check_range(self._parse_int(args[0], ln), 0, 15, "SET mask", ln)
            val = self._check_range(self._parse_int(args[1], ln), 0, 15, "SET value", ln)
            return pack_instruction(OP_SET, ir.ss_en, ir.ss_val, ir.delay, (mask << 4) | val)

        if mn == "WAIT":
            # Forms:
            #   WAIT <pol>, <pin>
            #   WAIT <pol>, PIN, <pin>
            #   WAIT <pol>, IRQ, <idx>
            #   WAIT <pol>, IRQ CLR, <idx>   /   WAIT <pol>, IRQ_CLR, <idx>
            if len(args) == 2:
                pol = self._check_range(self._parse_int(args[0], ln), 0, 1, "WAIT polarity", ln)
                pin = self._check_range(self._parse_int(args[1], ln), 0, 7, "WAIT pin", ln)
                operand = (pol << 7) | pin
            elif len(args) == 3:
                pol = self._check_range(self._parse_int(args[0], ln), 0, 1, "WAIT polarity", ln)
                kind_toks = args[1].upper().split()
                idx = self._check_range(self._parse_int(args[2], ln), 0, 7, "WAIT index", ln)
                if kind_toks == ["PIN"] or kind_toks == ["GPIO"]:
                    operand = (pol << 7) | idx
                elif kind_toks == ["IRQ"]:
                    operand = (pol << 7) | (1 << 6) | idx
                elif kind_toks in (["IRQ", "CLR"], ["IRQ_CLR"], ["IRQ", "CLEAR"]):
                    operand = (pol << 7) | (1 << 6) | (1 << 5) | idx
                else:
                    raise AssemblyError(
                        f"Unknown WAIT source '{args[1]}' (expected PIN, IRQ, or IRQ CLR)", self.filename, ln
                    )
            else:
                raise AssemblyError("Usage: WAIT <0|1>, [IRQ [CLR],] <pin_or_irq 0..7>", self.filename, ln)
            return pack_instruction(OP_WAIT, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "OUT":
            # Forms:
            #   OUT COPROC [LSB|MSB] [RAW|CRC|FLUSH]
            #   OUT [OD|PP] [LSB|MSB] [1B|2B|4B|DUAL|QUAD], <pin 0..7>
            #   OUT <pin 0..7>
            all_toks = [t.upper() for a in args for t in a.split()]
            if "COPROC" in all_toks:
                msb_bit = 0
                crc_bit = 0
                flush_bit = 0
                for tok in all_toks:
                    if tok == "COPROC" or tok == "RAW":
                        pass
                    elif tok == "MSB":
                        msb_bit = 1
                    elif tok == "LSB":
                        msb_bit = 0
                    elif tok == "CRC":
                        crc_bit = 1
                    elif tok == "FLUSH":
                        flush_bit = 1
                    else:
                        raise AssemblyError(f"Unknown OUT COPROC flag '{tok}'", self.filename, ln)
                operand = (msb_bit << 6) | (SHIFT_COPROC << 4) | (flush_bit << 1) | crc_bit
                return pack_instruction(OP_OUT, ir.ss_en, ir.ss_val, ir.delay, operand)

            od_bit = 0
            msb_bit = 0
            mode_bits = SHIFT_1BIT
            if len(args) == 1:
                pin = self._check_range(self._parse_int(args[0], ln), 0, 7, "OUT pin", ln)
            elif len(args) == 2:
                for tok in args[0].upper().split():
                    if tok == "OD":
                        od_bit = 1
                    elif tok == "PP":
                        od_bit = 0
                    elif tok == "MSB":
                        msb_bit = 1
                    elif tok == "LSB":
                        msb_bit = 0
                    elif tok == "1B":
                        mode_bits = SHIFT_1BIT
                    elif tok in ("2B", "DUAL"):
                        mode_bits = SHIFT_2BIT
                    elif tok in ("4B", "QUAD"):
                        mode_bits = SHIFT_4BIT
                    else:
                        raise AssemblyError(
                            f"Unknown OUT flag '{tok}' (expected OD, PP, MSB, LSB, 1B, 2B, 4B)", self.filename, ln
                        )
                pin = self._check_range(self._parse_int(args[1], ln), 0, 7, "OUT pin", ln)
            else:
                raise AssemblyError("Usage: OUT [OD] [MSB|LSB] [1B|2B|4B], <pin>  OR  OUT COPROC [MSB|LSB] [RAW|CRC|FLUSH]", self.filename, ln)
            operand = (od_bit << 7) | (msb_bit << 6) | (mode_bits << 4) | pin
            return pack_instruction(OP_OUT, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "IN":
            # Forms:
            #   IN COPROC [LSB|MSB] [RAW|CRC]
            #   IN [LSB|MSB] [1B|2B|4B|DUAL|QUAD], <pin 0..7>
            #   IN <pin 0..7>
            all_toks = [t.upper() for a in args for t in a.split()]
            if "COPROC" in all_toks:
                msb_bit = 0
                crc_bit = 0
                for tok in all_toks:
                    if tok in ("COPROC", "RAW"):
                        pass
                    elif tok == "MSB":
                        msb_bit = 1
                    elif tok == "LSB":
                        msb_bit = 0
                    elif tok == "CRC":
                        crc_bit = 1
                    else:
                        raise AssemblyError(f"Unknown IN COPROC flag '{tok}'", self.filename, ln)
                operand = (msb_bit << 7) | (SHIFT_COPROC << 4) | crc_bit
                return pack_instruction(OP_IN, ir.ss_en, ir.ss_val, ir.delay, operand)

            msb_bit = 0
            mode_bits = SHIFT_1BIT
            if len(args) == 1:
                pin = self._check_range(self._parse_int(args[0], ln), 0, 7, "IN pin", ln)
            elif len(args) == 2:
                for tok in args[0].upper().split():
                    if tok == "MSB":
                        msb_bit = 1
                    elif tok == "LSB":
                        msb_bit = 0
                    elif tok == "1B":
                        mode_bits = SHIFT_1BIT
                    elif tok in ("2B", "DUAL"):
                        mode_bits = SHIFT_2BIT
                    elif tok in ("4B", "QUAD"):
                        mode_bits = SHIFT_4BIT
                    else:
                        raise AssemblyError(
                            f"Unknown IN flag '{tok}' (expected MSB, LSB, 1B, 2B, 4B)", self.filename, ln
                        )
                pin = self._check_range(self._parse_int(args[1], ln), 0, 7, "IN pin", ln)
            else:
                raise AssemblyError("Usage: IN [MSB|LSB] [1B|2B|4B], <pin>  OR  IN COPROC [MSB|LSB] [RAW|CRC]", self.filename, ln)
            operand = (msb_bit << 7) | (mode_bits << 4) | pin
            return pack_instruction(OP_IN, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "JMP":
            cond_aliases = {
                "ALWAYS": JMP_ALWAYS,
                "COND_LOW": JMP_COND_LOW,
                "PIN_LOW": JMP_COND_LOW,
                "!PIN": JMP_COND_LOW,
                "!COND": JMP_COND_LOW,
                "LOW": JMP_COND_LOW,
                "COND_HIGH": JMP_COND_HIGH,
                "PIN_HIGH": JMP_COND_HIGH,
                "PIN": JMP_COND_HIGH,
                "COND": JMP_COND_HIGH,
                "HIGH": JMP_COND_HIGH,
                "X--": JMP_X_NZ_DEC,
                "X_NZ_DEC": JMP_X_NZ_DEC,
            }
            if len(args) == 1:
                cond = JMP_ALWAYS
                target_tok = args[0]
            elif len(args) == 2:
                ckey = args[0].upper()
                if ckey not in cond_aliases:
                    raise AssemblyError(
                        f"Unknown JMP condition '{args[0]}' (expected ALWAYS, COND_LOW, COND_HIGH, or X--)",
                        self.filename,
                        ln,
                    )
                cond = cond_aliases[ckey]
                target_tok = args[1]
            else:
                raise AssemblyError("Usage: JMP [COND], <label_or_addr>", self.filename, ln)

            target_addr = self._check_range(
                self._parse_int(target_tok, ln, allow_labels=True), 0, self.max_words - 1, "JMP target", ln
            )
            operand = (cond << 6) | (target_addr & 0x3F)
            return pack_instruction(OP_JMP, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "PULL":
            if len(args) == 0:
                operand = 0x00
            elif len(args) == 2 and args[0].upper() == "IMM":
                imm7 = self._check_range(self._parse_int(args[1], ln), 0, 127, "PULL IMM", ln)
                operand = 0x80 | imm7
            else:
                raise AssemblyError("Usage: PULL  or  PULL IMM, <0..127>", self.filename, ln)
            return pack_instruction(OP_PULL, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "PUSH":
            if args:
                raise AssemblyError("PUSH takes no operands", self.filename, ln)
            return pack_instruction(OP_PUSH, ir.ss_en, ir.ss_val, ir.delay, 0x00)

        if mn == "MOV":
            if len(args) != 2:
                raise AssemblyError("Usage: MOV <X|PINDIR|CLKDIV|SYS>, <imm 0..63>", self.filename, ln)
            dest_map = {
                "X": MOV_DEST_X,
                "PINDIR": MOV_DEST_PINDIR,
                "CLKDIV": MOV_DEST_CLKDIV,
                "SYS": MOV_DEST_SYS,
            }
            dkey = args[0].upper()
            if dkey not in dest_map:
                raise AssemblyError(f"Unknown MOV destination '{args[0]}'", self.filename, ln)
            imm6 = self._check_range(self._parse_int(args[1], ln), 0, 63, f"MOV {dkey}", ln)
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, (dest_map[dkey] << 6) | imm6)

        raise AssemblyError(f"Unknown mnemonic '{mn}'", self.filename, ln)

    def assemble(self, source: str) -> List[AssembledInstruction]:
        self._pass1(source)
        self.assembled = []
        for ir in self.ir_lines:
            word = self._encode_line(ir)
            self.assembled.append(AssembledInstruction(ir.address, word, ir.line_no, ir.raw_text))
        self.assembled.sort(key=lambda item: item.address)
        return self.assembled

    def to_contiguous_words(self) -> List[int]:
        if not self.assembled:
            return []
        max_addr = self.assembled[-1].address
        image = [0x0000] * (max_addr + 1)
        for inst in self.assembled:
            image[inst.address] = inst.word
        return image

    def format_hex(self) -> str:
        return "\n".join(f"{w:04X}" for w in self.to_contiguous_words()) + "\n"

    def to_bytes(self) -> bytes:
        buf = bytearray()
        for w in self.to_contiguous_words():
            buf.append((w >> 8) & 0xFF)
            buf.append(w & 0xFF)
        return bytes(buf)

    def format_listing(self) -> str:
        lines = [
            f"; Listing for {self.filename} (v2.2 ISA — {len(self.assembled)}/{self.max_words} L0 words)",
            f"; Labels: {self.labels}",
            "; ADDR | HEX  | OP  SS DLY OPERAND  | DISASSEMBLY                  | SOURCE",
            "; -----+------+---------------------+------------------------------+-------------------------",
        ]
        for inst in self.assembled:
            bin_str = format_word_binary(inst.word)
            dis_str = disassemble_word(inst.word)
            lines.append(
                f"  {inst.address:04d} | {inst.word:04X} | {bin_str} | {dis_str:<28s} | {inst.raw_text}"
            )
        return "\n".join(lines) + "\n"


# =============================================================================
# 32-Slot Main IMEM SRAM Bundle Builder (for 33-Clock Hardware Fast-Boot)
# =============================================================================
def build_imem_bundle(slot_specs: Sequence[str]) -> Tuple[List[int], Dict[str, object]]:
    """
    Assembles multiple `<slot>:<path.asm>` entries into a single Main 4 KB IMEM
    image where each slot S (0..31) is placed at word address S * 64.
    """
    max_slot = -1
    slot_images: Dict[int, Tuple[str, List[int]]] = {}
    for spec in slot_specs:
        if ":" not in spec:
            raise AssemblyError(f"Bundle entry '{spec}' must have format <slot_id>:<file.asm>")
        slot_str, path_str = spec.split(":", 1)
        slot_id = int(slot_str, 0)
        if not (0 <= slot_id < MAX_SLOTS):
            raise AssemblyError(f"Slot ID {slot_id} out of range [0..{MAX_SLOTS - 1}]")
        if slot_id in slot_images:
            raise AssemblyError(f"Duplicate bundle slot {slot_id}")
        p = Path(path_str)
        asm = ProtocolAssemblerV2(filename=str(p), max_words=MAX_L0_WORDS)
        asm.assemble(p.read_text(encoding="utf-8"))
        words = asm.to_contiguous_words()
        slot_images[slot_id] = (str(p), words)
        max_slot = max(max_slot, slot_id)

    total_words = (max_slot + 1) * SLOT_STRIDE if max_slot >= 0 else 0
    bundle = [0x0000] * total_words
    manifest: Dict[str, object] = {"slot_stride": SLOT_STRIDE, "l0_max_words": MAX_L0_WORDS, "slots": {}}
    for slot_id in sorted(slot_images.keys()):
        src_path, words = slot_images[slot_id]
        base = slot_id * SLOT_STRIDE
        for idx, w in enumerate(words):
            bundle[base + idx] = w
        manifest["slots"][str(slot_id)] = {
            "source": src_path,
            "imem_word_addr": base,
            "instructions": len(words),
        }
    return bundle, manifest


# =============================================================================
# Built-In Bit-Exact v2.2 Self-Test Suite (Matches test/test.py & tb_protocols_60mhz.sv)
# =============================================================================
def run_self_test() -> None:
    # 1. Universal 13-instruction Variable-Length 10BASE-T Ethernet TX (v2.2 JSRC_TX_DONE)
    eth_tx_src = """
        COPROC_INIT TX, RX
        COPROC_AUTO PULL
        JMPCFG TX_DONE
        PULL
        MOV X, 63
    pre_loop:
        OUT COPROC LSB RAW
        JMP X--, pre_loop
    pay_loop:
        OUT COPROC LSB CRC
        JMP COND_LOW, pay_loop
        MOV X, 31
    fcs_loop:
        OUT COPROC LSB FLUSH
        JMP X--, fcs_loop
        HALT
    """
    expected_eth_tx = [
        0xE0DB, 0xE0DD, 0xE0D3, 0xA000, 0xE03F,
        0x4030, 0x80C5, 0x4031, 0x8047, 0xE01F,
        0x4032, 0x80CA, 0xE0F8,
    ]
    a1 = ProtocolAssemblerV2("eth_tx_test")
    a1.assemble(eth_tx_src)
    assert a1.to_contiguous_words() == expected_eth_tx, f"ETH TX mismatch: {[hex(x) for x in a1.to_contiguous_words()]}"
    print("[PASS] Self-Test 1: v2.2 Universal 13-inst 10BASE-T TX matches frozen test.py bit-for-bit")

    # 2. 6-instruction 10BASE-T Ethernet RX (AutoPush + JMPCFG CLR, RX_EOF)
    eth_rx_src = """
        COPROC_AUTO PUSH
        JMPCFG CLR, RX_EOF
    rx_loop:
        IN COPROC LSB CRC
        JMP COND_HIGH, done
        JMP rx_loop
    done:
        HALT
    """
    expected_eth_rx = [0xE0DE, 0xE0D6, 0x6031, 0x8085, 0x8002, 0xE0F8]
    a2 = ProtocolAssemblerV2("eth_rx_test")
    a2.assemble(eth_rx_src)
    assert a2.to_contiguous_words() == expected_eth_rx, f"ETH RX mismatch: {[hex(x) for x in a2.to_contiguous_words()]}"
    print("[PASS] Self-Test 2: v2.2 6-inst 10BASE-T RX matches frozen test.py bit-for-bit")

    # 3. Inter-Core IRQ Set / Wait-with-Auto-Clear + 4-bit Quad Parallel + .rept + CAN/USB
    v2_feat_src = """
        IRQ_SET 2 side 1
        IRQ_CLR 5
        WAIT 1, IRQ CLR, 2
        WAIT 0, IRQ, 7
        OUT MSB 4B, 0 side 1 [2]
        IN  LSB 2B, 4
        .rept 2
        OUT COPROC MSB CRC
        .endr
        OUT COPROC MSB FLUSH
        JMPCFG COLLISION
        ODPIN 2
        JMPPIN 4
        PINDIR_HI 0b11
        HALT
    """
    a3 = ProtocolAssemblerV2("v2_features")
    a3.assemble(v2_feat_src)
    words_v2 = a3.to_contiguous_words()
    assert words_v2[0] == 0xF8C2  # IRQ_SET 2 side 1
    assert words_v2[1] == 0xE0CD  # IRQ_CLR 5
    assert words_v2[2] == 0x20E2  # WAIT 1, IRQ CLR, 2
    assert words_v2[3] == 0x2047  # WAIT 0, IRQ, 7
    assert words_v2[4] == 0x5A60  # OUT MSB 4B, 0 side 1 [2]
    assert words_v2[5] == 0x6014  # IN LSB 2B, 4
    assert words_v2[6] == 0x4071 and words_v2[7] == 0x4071
    assert words_v2[8] == 0x4072
    assert words_v2[9] == 0xE0D1  # JMPCFG COLLISION
    assert words_v2[10] == 0xE0F2
    assert words_v2[11] == 0xE0E4
    assert words_v2[12] == 0xE0EB
    assert words_v2[13] == 0xE0F8
    print("[PASS] Self-Test 3: IRQ Sync, 2B/4B Parallel, .rept, CAN/USB CoProc & SYS ops bit-exact")

    # 4. Disassembler -> Assembler Full Round-Trip
    for w in expected_eth_tx + expected_eth_rx + words_v2:
        dis = disassemble_word(w)
        re_asm = ProtocolAssemblerV2("roundtrip")
        re_asm.assemble(dis)
        assert re_asm.to_contiguous_words() == [w], f"Round-trip failed for 0x{w:04X} -> '{dis}'"
    print("[PASS] Self-Test 4: Full v2.2 Disassembler -> Assembler round-trip verified")

    # 5. Fractional Clock Divider Verification (60 MHz -> 115,200 bps @ 8 ticks/bit)
    d_int, d_frac, actual, err = calc_clkdiv(115200, ticks_per_bit=8, f_clk=60_000_000)
    assert (d_int, d_frac) == (65, 27), f"Expected (65, 27), got {(d_int, d_frac)}"
    assert abs(err) < 0.01, f"Unexpected baud error: {err}%"
    print(f"[PASS] Self-Test 5: Frac clkdiv 115200 bps @ 60 MHz -> int={d_int}, frac={d_frac} ({actual:.1f} bps, {err:+.4f}%)")

    # 6. L0 32-word overflow guard
    try:
        ProtocolAssemblerV2("overflow").assemble(".rept 33\nNOP\n.endr\n")
        raise AssertionError("Expected AssemblyError for >32 instructions in L0 slot")
    except AssemblyError:
        pass
    print("[PASS] Self-Test 6: 32-instruction L0 IMEM overflow guard verified")
    print("\nALL v2.2 ASSEMBLER SELF-TESTS PASSED!")


# =============================================================================
# CLI Entrypoint
# =============================================================================
def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="v2.2 Two-Pass Assembler, Disassembler & Bundle Builder for tt_um_protocol_emulator"
    )
    parser.add_argument("input", nargs="?", help="Input .asm file (or .hex with --disasm)")
    parser.add_argument("-o", "--output", help="Output .hex file path")
    parser.add_argument("--bin", action="store_true", help="Also write big-endian .bin file")
    parser.add_argument("--lst", action="store_true", help="Also write annotated .lst listing")
    parser.add_argument("--print-lst", action="store_true", help="Print listing to stdout")
    parser.add_argument("--disasm", action="store_true", help="Disassemble a .hex file to stdout")
    parser.add_argument(
        "--bundle",
        nargs="+",
        metavar="SLOT:FILE.ASM",
        help="Build a 32-slot Main 4 KB IMEM bundle (e.g. 0:uart_tx.asm 1:uart_rx.asm)",
    )
    parser.add_argument(
        "--calc-clkdiv",
        type=float,
        metavar="TARGET_HZ",
        help="Compute 16.8 fractional divider for TARGET_HZ",
    )
    parser.add_argument("--ticks-per-bit", type=int, default=1, help="Protocol ticks per wire bit (default: 1)")
    parser.add_argument("--fclk", type=int, default=DEFAULT_FCLK_HZ, help="System clock in Hz (default: 60000000)")
    parser.add_argument("--self-test", action="store_true", help="Run built-in bit-exact v2.2 self-test")

    args = parser.parse_args(argv)

    if args.self_test:
        run_self_test()
        return 0

    if args.calc_clkdiv is not None:
        d_int, d_frac, actual, err = calc_clkdiv(args.calc_clkdiv, args.ticks_per_bit, args.fclk)
        print(
            f"Target={args.calc_clkdiv:,.2f} Hz ({args.ticks_per_bit} ticks/bit @ {args.fclk/1e6:.3f} MHz)\n"
            f"  REG_CLKDIV_INT  = {d_int} (0x{d_int:04X}: LO=0x{d_int & 0xFF:02X}, HI=0x{(d_int>>8) & 0xFF:02X})\n"
            f"  REG_CLKDIV_FRAC = {d_frac} (0x{d_frac:02X}, {d_frac}/256)\n"
            f"  Actual Rate     = {actual:,.2f} Hz (error {err:+.5f}%)"
        )
        return 0

    if args.bundle:
        try:
            words, manifest = build_imem_bundle(args.bundle)
            out_hex = Path(args.output) if args.output else Path("firmware/build/imem_bundle.hex")
            out_hex.parent.mkdir(parents=True, exist_ok=True)
            out_hex.write_text("\n".join(f"{w:04X}" for w in words) + "\n", encoding="utf-8")
            print(f"Built {len(args.bundle)}-slot IMEM bundle ({len(words)} words) -> {out_hex}")
            if args.bin:
                raw = bytearray()
                for w in words:
                    raw.extend([(w >> 8) & 0xFF, w & 0xFF])
                out_bin = out_hex.with_suffix(".bin")
                out_bin.write_bytes(bytes(raw))
                print(f"Wrote bundle binary -> {out_bin} ({len(raw)} bytes)")
            out_json = out_hex.with_suffix(".json")
            out_json.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
            print(f"Wrote slot manifest -> {out_json}")
            return 0
        except (AssemblyError, OSError, ValueError) as err:
            print(f"Bundle Error: {err}", file=sys.stderr)
            return 1

    if not args.input:
        parser.error("Provide an input file, --bundle, --calc-clkdiv, or --self-test.")

    in_path = Path(args.input)
    if not in_path.is_file():
        print(f"Error: Input file not found: {in_path}", file=sys.stderr)
        return 1

    if args.disasm:
        addr = 0
        for raw in in_path.read_text(encoding="utf-8").splitlines():
            tok = raw.strip()
            if not tok or tok.startswith("//") or tok.startswith(";"):
                continue
            word = int(tok, 16)
            print(f"{addr:04d} | {word:04X} | {format_word_binary(word)} | {disassemble_word(word)}")
            addr += 1
        return 0

    try:
        asm = ProtocolAssemblerV2(filename=str(in_path), max_words=MAX_L0_WORDS)
        asm.assemble(in_path.read_text(encoding="utf-8"))
        out_hex = Path(args.output) if args.output else in_path.with_suffix(".hex")
        out_hex.parent.mkdir(parents=True, exist_ok=True)
        out_hex.write_text(asm.format_hex(), encoding="utf-8")
        print(f"Assembled {len(asm.assembled):2d}/32 L0 inst(s) -> {out_hex}")
        if args.bin:
            out_bin = out_hex.with_suffix(".bin")
            out_bin.write_bytes(asm.to_bytes())
        if args.lst:
            out_lst = out_hex.with_suffix(".lst")
            out_lst.write_text(asm.format_listing(), encoding="utf-8")
        if args.print_lst:
            print(asm.format_listing())
        return 0
    except (AssemblyError, OSError) as err:
        print(f"Assembly Error: {err}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())