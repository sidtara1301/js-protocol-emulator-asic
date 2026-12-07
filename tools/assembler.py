#!/usr/bin/env python3
"""
tools/assembler.py — Two-Pass Assembler & Disassembler for the
Deterministic PIO Protocol Emulator ASIC (tt_um_protocol_emulator).

Matches the exact 16-bit ISA hardened in src/emulator_core.sv (isa_pkg):

    +------------+-------+--------+-----------+--------------+
    | Bits 15:13 | Bit12 | Bit 11 | Bits 10:8 |  Bits 7:0    |
    |   opcode   | ss_en | ss_val |   delay   |   operand    |
    +------------+-------+--------+-----------+--------------+

Features:
    - Two-pass assembly with full label resolution and `.define` constants
    - RP2040-style optional `side <0|1>` and `[<0..7>]` delay modifiers
    - Ergonomic pseudo-instructions: NOP, HALT, PAGE, JMPPIN, ODPIN, PINDIR_HI
    - Page-boundary validation for 6-bit local JMP targets across 2,048 words
    - Outputs .hex ($readmemh), .bin (big-endian SPI stream), .lst (annotated)
    - Built-in disassembler and bit-exact self-test against tb_emulator_core.sv

Usage:
    python3 tools/assembler.py firmware/uart_tx.asm -o firmware/build/uart_tx.hex --lst --bin
    python3 tools/assembler.py --disasm firmware/build/uart_tx.hex
    python3 tools/assembler.py --self-test
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# =============================================================================
# Hardware ISA Constants (1-to-1 with isa_pkg in src/emulator_core.sv)
# =============================================================================
MAX_IMEM_WORDS = 2048
PAGE_SIZE = 64
MAX_PAGES = MAX_IMEM_WORDS // PAGE_SIZE  # 32 pages (0..31)

OP_SET = 0b000
OP_WAIT = 0b001
OP_OUT = 0b010
OP_IN = 0b011
OP_JMP = 0b100
OP_PULL = 0b101
OP_PUSH = 0b110
OP_MOV = 0b111

JMP_ALWAYS = 0b00
JMP_PIN_LOW = 0b01
JMP_PIN_HIGH = 0b10
JMP_X_NZ_DEC = 0b11

MOV_DEST_X = 0b00
MOV_DEST_PINDIR = 0b01
MOV_DEST_CLKDIV = 0b10
MOV_DEST_SYS = 0b11

# MOV_DEST_SYS sub-opcodes in operand[5:3] (when operand[5] == 1)
SYS_SUB_JMPPIN = 0b100
SYS_SUB_PINDIR_HI = 0b101
SYS_SUB_ODPIN = 0b110
SYS_SUB_HALT = 0b111

OPCODE_NAMES = {
    OP_SET: "SET",
    OP_WAIT: "WAIT",
    OP_OUT: "OUT",
    OP_IN: "IN",
    OP_JMP: "JMP",
    OP_PULL: "PULL",
    OP_PUSH: "PUSH",
    OP_MOV: "MOV",
}


# =============================================================================
# Custom Exception & IR Data Structures
# =============================================================================
class AssemblyError(Exception):
    """Raised when assembly source contains a syntax, range, or page error."""

    def __init__(self, message: str, filename: str = "<input>", line_no: int = 0) -> None:
        self.filename = filename
        self.line_no = line_no
        loc = f"{filename}:{line_no}: " if line_no > 0 else f"{filename}: "
        super().__init__(f"{loc}{message}")


@dataclass
class SourceLine:
    """Intermediate representation of a parsed instruction line from Pass 1."""

    line_no: int
    address: int
    raw_text: str
    mnemonic: str
    operands_str: str
    ss_en: int
    ss_val: int
    delay: int
    expected_page: int


@dataclass
class AssembledInstruction:
    """Final assembled instruction record for output & listing generation."""

    address: int
    word: int
    line_no: int
    raw_text: str


# =============================================================================
# Low-Level Bit Packing & Unpacking Helpers
# =============================================================================
def pack_instruction(opcode: int, ss_en: int, ss_val: int, delay: int, operand: int) -> int:
    """Packs fields into a 16-bit machine word matching isa_pkg::instruction_t."""
    if not (0 <= opcode <= 7):
        raise ValueError(f"Opcode out of range (0..7): {opcode}")
    if ss_en not in (0, 1) or ss_val not in (0, 1):
        raise ValueError(f"Side-set bits must be 0 or 1 (got ss_en={ss_en}, ss_val={ss_val})")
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
    """Unpacks a 16-bit machine word into (opcode, ss_en, ss_val, delay, operand)."""
    word &= 0xFFFF
    opcode = (word >> 13) & 0x7
    ss_en = (word >> 12) & 0x1
    ss_val = (word >> 11) & 0x1
    delay = (word >> 8) & 0x7
    operand = word & 0xFF
    return opcode, ss_en, ss_val, delay, operand


def format_word_binary(word: int) -> str:
    """Formats a 16-bit word as 'OOO S V DDD OOOOOOOO' for annotated listings."""
    opcode, ss_en, ss_val, delay, operand = unpack_instruction(word)
    return f"{opcode:03b} {ss_en:1b}{ss_val:1b} {delay:03b} {operand:08b}"


def disassemble_word(word: int, page: int = 0) -> str:
    """Disassembles a 16-bit machine word into canonical assembly syntax."""
    opcode, ss_en, ss_val, delay, operand = unpack_instruction(word)

    if opcode == OP_SET:
        mask = (operand >> 4) & 0xF
        val = operand & 0xF
        base = "NOP" if (mask == 0 and val == 0) else f"SET 0x{mask:X}, 0x{val:X}"

    elif opcode == OP_WAIT:
        pol = (operand >> 7) & 0x1
        pin = operand & 0x7
        base = f"WAIT {pol}, {pin}"

    elif opcode == OP_OUT:
        od = (operand >> 7) & 0x1
        msb = (operand >> 6) & 0x1
        pin = operand & 0x7
        flags = []
        if od:
            flags.append("OD")
        flags.append("MSB" if msb else "LSB")
        base = f"OUT {' '.join(flags)}, {pin}"

    elif opcode == OP_IN:
        msb = (operand >> 7) & 0x1
        pin = operand & 0x7
        order = "MSB" if msb else "LSB"
        base = f"IN {order}, {pin}"

    elif opcode == OP_JMP:
        cond = (operand >> 6) & 0x3
        offset = operand & 0x3F
        target = (page << 6) | offset
        cond_map = {
            JMP_ALWAYS: None,
            JMP_PIN_LOW: "PIN_LOW",
            JMP_PIN_HIGH: "PIN_HIGH",
            JMP_X_NZ_DEC: "X--",
        }
        cond_str = cond_map[cond]
        base = f"JMP {target}" if cond_str is None else f"JMP {cond_str}, {target}"

    elif opcode == OP_PULL:
        if operand & 0x80:
            base = f"PULL IMM, 0x{operand & 0x7F:02X}"
        else:
            base = "PULL"

    elif opcode == OP_PUSH:
        base = "PUSH"

    elif opcode == OP_MOV:
        dest = (operand >> 6) & 0x3
        imm6 = operand & 0x3F
        if dest == MOV_DEST_X:
            base = f"MOV X, {imm6}"
        elif dest == MOV_DEST_PINDIR:
            base = f"MOV PINDIR, 0b{imm6:06b}"
        elif dest == MOV_DEST_CLKDIV:
            base = f"MOV CLKDIV, {imm6}"
        else:
            if (imm6 & 0x20) == 0:
                base = f"PAGE {imm6 & 0x1F}"
            else:
                sub = (imm6 >> 3) & 0x7
                low3 = imm6 & 0x7
                if sub == SYS_SUB_JMPPIN:
                    base = f"JMPPIN {low3}"
                elif sub == SYS_SUB_PINDIR_HI:
                    base = f"PINDIR_HI 0b{low3 & 0x3:02b}"
                elif sub == SYS_SUB_ODPIN:
                    base = f"ODPIN {low3}"
                elif sub == SYS_SUB_HALT:
                    base = "HALT"
                else:
                    base = f"MOV SYS, 0x{imm6:02X}"
    else:
        base = f".word 0x{word:04X}"

    suffixes: List[str] = []
    if ss_en:
        suffixes.append(f"side {ss_val}")
    if delay > 0:
        suffixes.append(f"[{delay}]")
    return f"{base} {' '.join(suffixes)}".strip()


# =============================================================================
# Two-Pass Assembler Implementation
# =============================================================================
class ProtocolAssembler:
    """Two-pass assembler targeting the tt_um_protocol_emulator 16-bit ISA."""

    # Matches optional side-set modifier: `side 0`, `side 1`, `.side 1`, `side(0)`
    _SIDE_RE = re.compile(r"(?:^|\s)\.?side(?:\s+|\s*\(\s*)([01])(?:\s*\))?(?=\s|$)", re.IGNORECASE)
    # Matches optional bracketed delay modifier: `[0]` .. `[7]`
    _DELAY_RE = re.compile(r"\[\s*([^\]]+)\s*\]")
    # Matches a label prefix at the start of a line: `my_label:`
    _LABEL_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:(.*)$")

    def __init__(self, filename: str = "<input>") -> None:
        self.filename = filename
        self.defines: Dict[str, int] = {}
        self.labels: Dict[str, int] = {}
        self.ir_lines: List[SourceLine] = []
        self.assembled: List[AssembledInstruction] = []

    @staticmethod
    def _strip_comments(line: str) -> str:
        """Removes `;` and `//` style comments from a source line."""
        for marker in (";", "//"):
            idx = line.find(marker)
            if idx != -1:
                line = line[:idx]
        return line.strip()

    def _parse_int(self, token: str, line_no: int, allow_labels: bool = False) -> int:
        """Parses decimal, 0x hex, 0b binary (with underscores), `.define`, or labels."""
        tok = token.strip()
        if not tok:
            raise AssemblyError("Expected integer or symbol, got empty operand", self.filename, line_no)

        # Look up .define constants (case-sensitive first, then uppercase)
        if tok in self.defines:
            return self.defines[tok]
        if tok.upper() in self.defines:
            return self.defines[tok.upper()]

        if allow_labels and tok in self.labels:
            return self.labels[tok]

        # Numeric literal parsing (supports underscores like 0b0001_0000)
        try:
            clean = tok.replace("_", "")
            return int(clean, 0)
        except ValueError as exc:
            raise AssemblyError(f"Unknown symbol or invalid integer '{tok}'", self.filename, line_no) from exc

    def _check_range(self, val: int, lo: int, hi: int, name: str, line_no: int) -> int:
        if not (lo <= val <= hi):
            raise AssemblyError(
                f"{name} value {val} out of valid range [{lo}..{hi}]",
                self.filename,
                line_no,
            )
        return val

    def _extract_modifiers(self, text: str, line_no: int) -> Tuple[str, int, int, int]:
        """Extracts optional `side <0|1>` and `[delay]` modifiers from an instruction."""
        ss_en = 0
        ss_val = 0
        delay = 0

        # Extract delay `[expr]`
        delay_matches = list(self._DELAY_RE.finditer(text))
        if len(delay_matches) > 1:
            raise AssemblyError("Multiple [delay] modifiers on the same instruction", self.filename, line_no)
        if delay_matches:
            m = delay_matches[0]
            delay = self._parse_int(m.group(1), line_no, allow_labels=False)
            self._check_range(delay, 0, 7, "Delay", line_no)
            text = (text[: m.start()] + " " + text[m.end() :]).strip()

        # Extract side-set `side 0` / `side 1`
        side_matches = list(self._SIDE_RE.finditer(text))
        if len(side_matches) > 1:
            raise AssemblyError("Multiple side-set modifiers on the same instruction", self.filename, line_no)
        if side_matches:
            m = side_matches[0]
            ss_en = 1
            ss_val = int(m.group(1))
            text = (text[: m.start()] + " " + text[m.end() :]).strip()

        return text.strip(), ss_en, ss_val, delay

    # -------------------------------------------------------------------------
    # Pass 1: Directives, Symbol Collection, and Address Assignment
    # -------------------------------------------------------------------------
    def _pass1(self, source: str) -> None:
        self.defines.clear()
        self.labels.clear()
        self.ir_lines.clear()

        pc = 0
        current_page = 0
        used_addresses: Dict[int, int] = {}

        for line_no, raw_line in enumerate(source.splitlines(), start=1):
            stripped = self._strip_comments(raw_line)
            if not stripped:
                continue

            # Handle label prefixes (supports multiple chained labels or inline label + inst)
            while True:
                m_lbl = self._LABEL_RE.match(stripped)
                if not m_lbl:
                    break
                label_name = m_lbl.group(1)
                if label_name in self.labels:
                    raise AssemblyError(f"Duplicate label '{label_name}'", self.filename, line_no)
                if pc >= MAX_IMEM_WORDS:
                    raise AssemblyError(
                        f"Label '{label_name}' address {pc} exceeds SRAM capacity ({MAX_IMEM_WORDS})",
                        self.filename,
                        line_no,
                    )
                self.labels[label_name] = pc
                stripped = m_lbl.group(2).strip()
                if not stripped:
                    break

            if not stripped:
                continue

            # Handle assembler directives (.define / .equ / .org / .page)
            if stripped.startswith("."):
                parts = stripped.split(None, 2)
                directive = parts[0].lower()

                if directive in (".define", ".equ"):
                    if len(parts) < 3:
                        raise AssemblyError(f"Usage: {directive} NAME VALUE", self.filename, line_no)
                    sym_name = parts[1]
                    if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", sym_name):
                        raise AssemblyError(f"Invalid constant name '{sym_name}'", self.filename, line_no)
                    val = self._parse_int(parts[2], line_no, allow_labels=False)
                    self.defines[sym_name] = val
                elif directive == ".org":
                    if len(parts) < 2:
                        raise AssemblyError("Usage: .org ADDRESS", self.filename, line_no)
                    new_pc = self._parse_int(parts[1], line_no, allow_labels=False)
                    self._check_range(new_pc, 0, MAX_IMEM_WORDS - 1, ".org address", line_no)
                    pc = new_pc
                elif directive == ".page":
                    if len(parts) < 2:
                        raise AssemblyError("Usage: .page PAGE_NUM (0..31)", self.filename, line_no)
                    current_page = self._parse_int(parts[1], line_no, allow_labels=False)
                    self._check_range(current_page, 0, MAX_PAGES - 1, ".page number", line_no)
                else:
                    raise AssemblyError(f"Unknown directive '{directive}'", self.filename, line_no)
                continue

            # Parse instruction modifiers (side / [delay])
            core_text, ss_en, ss_val, delay = self._extract_modifiers(stripped, line_no)
            if not core_text:
                raise AssemblyError("Modifiers provided without an instruction mnemonic", self.filename, line_no)

            tokens = core_text.split(None, 1)
            mnemonic = tokens[0].upper()
            operands_str = tokens[1].strip() if len(tokens) > 1 else ""

            # Track active pc_page_q when firmware executes PAGE <n>
            if mnemonic == "PAGE":
                page_val = self._parse_int(operands_str, line_no, allow_labels=False)
                self._check_range(page_val, 0, MAX_PAGES - 1, "PAGE number", line_no)
                current_page = page_val

            if pc >= MAX_IMEM_WORDS:
                raise AssemblyError(
                    f"Program exceeds SRAM capacity ({MAX_IMEM_WORDS} instructions)",
                    self.filename,
                    line_no,
                )
            if pc in used_addresses:
                raise AssemblyError(
                    f"Address {pc} overlaps with instruction already defined on line {used_addresses[pc]}",
                    self.filename,
                    line_no,
                )

            used_addresses[pc] = line_no
            self.ir_lines.append(
                SourceLine(
                    line_no=line_no,
                    address=pc,
                    raw_text=raw_line.rstrip(),
                    mnemonic=mnemonic,
                    operands_str=operands_str,
                    ss_en=ss_en,
                    ss_val=ss_val,
                    delay=delay,
                    expected_page=current_page,
                )
            )
            pc += 1

    # -------------------------------------------------------------------------
    # Pass 2: Opcode & Operand Encoding
    # -------------------------------------------------------------------------
    def _split_csv(self, operands_str: str) -> List[str]:
        if not operands_str:
            return []
        return [tok.strip() for tok in operands_str.split(",") if tok.strip()]

    def _encode_line(self, ir: SourceLine) -> int:
        mn = ir.mnemonic
        args = self._split_csv(ir.operands_str)
        ln = ir.line_no

        # --- Pseudo-Instructions ---
        if mn == "NOP":
            if args:
                raise AssemblyError("NOP takes no operands", self.filename, ln)
            return pack_instruction(OP_SET, ir.ss_en, ir.ss_val, ir.delay, 0x00)

        if mn == "HALT":
            if args:
                raise AssemblyError("HALT takes no operands", self.filename, ln)
            operand = (MOV_DEST_SYS << 6) | (SYS_SUB_HALT << 3)
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "PAGE":
            if len(args) != 1:
                raise AssemblyError("Usage: PAGE <page_num 0..31>", self.filename, ln)
            page_num = self._check_range(self._parse_int(args[0], ln), 0, 31, "PAGE", ln)
            operand = (MOV_DEST_SYS << 6) | page_num
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "JMPPIN":
            if len(args) != 1:
                raise AssemblyError("Usage: JMPPIN <pin 0..7>", self.filename, ln)
            pin = self._check_range(self._parse_int(args[0], ln), 0, 7, "JMPPIN", ln)
            operand = (MOV_DEST_SYS << 6) | (SYS_SUB_JMPPIN << 3) | pin
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "ODPIN":
            if len(args) != 1:
                raise AssemblyError("Usage: ODPIN <pin 0..7>", self.filename, ln)
            pin = self._check_range(self._parse_int(args[0], ln), 0, 7, "ODPIN", ln)
            operand = (MOV_DEST_SYS << 6) | (SYS_SUB_ODPIN << 3) | pin
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "PINDIR_HI":
            if len(args) != 1:
                raise AssemblyError("Usage: PINDIR_HI <2-bit mask 0..3>", self.filename, ln)
            val = self._check_range(self._parse_int(args[0], ln), 0, 3, "PINDIR_HI", ln)
            operand = (MOV_DEST_SYS << 6) | (SYS_SUB_PINDIR_HI << 3) | val
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        # --- Core 8 ISA Opcodes ---
        if mn == "SET":
            if len(args) != 2:
                raise AssemblyError("Usage: SET <mask 0..15>, <value 0..15>", self.filename, ln)
            mask = self._check_range(self._parse_int(args[0], ln), 0, 15, "SET mask", ln)
            val = self._check_range(self._parse_int(args[1], ln), 0, 15, "SET value", ln)
            operand = (mask << 4) | val
            return pack_instruction(OP_SET, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "WAIT":
            if len(args) != 2:
                raise AssemblyError("Usage: WAIT <polarity 0|1>, <pin 0..7>", self.filename, ln)
            pol = self._check_range(self._parse_int(args[0], ln), 0, 1, "WAIT polarity", ln)
            pin = self._check_range(self._parse_int(args[1], ln), 0, 7, "WAIT pin", ln)
            operand = (pol << 7) | pin
            return pack_instruction(OP_WAIT, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "OUT":
            # Syntax: OUT [OD] [MSB|LSB], <pin>   OR   OUT <pin> (defaults to PP, LSB)
            od_bit = 0
            msb_bit = 0
            if len(args) == 1:
                pin = self._check_range(self._parse_int(args[0], ln), 0, 7, "OUT pin", ln)
            elif len(args) == 2:
                mode_tokens = args[0].upper().split()
                for tok in mode_tokens:
                    if tok == "OD":
                        od_bit = 1
                    elif tok == "PP":
                        od_bit = 0
                    elif tok == "MSB":
                        msb_bit = 1
                    elif tok == "LSB":
                        msb_bit = 0
                    else:
                        raise AssemblyError(
                            f"Unknown OUT mode flag '{tok}' (expected OD, PP, MSB, or LSB)",
                            self.filename,
                            ln,
                        )
                pin = self._check_range(self._parse_int(args[1], ln), 0, 7, "OUT pin", ln)
            else:
                raise AssemblyError("Usage: OUT [OD] [MSB|LSB], <pin 0..7>", self.filename, ln)
            operand = (od_bit << 7) | (msb_bit << 6) | pin
            return pack_instruction(OP_OUT, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "IN":
            # Syntax: IN [MSB|LSB], <pin>   OR   IN <pin> (defaults to LSB)
            msb_bit = 0
            if len(args) == 1:
                pin = self._check_range(self._parse_int(args[0], ln), 0, 7, "IN pin", ln)
            elif len(args) == 2:
                order = args[0].upper()
                if order == "MSB":
                    msb_bit = 1
                elif order == "LSB":
                    msb_bit = 0
                else:
                    raise AssemblyError(
                        f"Unknown IN bit-order '{args[0]}' (expected MSB or LSB)",
                        self.filename,
                        ln,
                    )
                pin = self._check_range(self._parse_int(args[1], ln), 0, 7, "IN pin", ln)
            else:
                raise AssemblyError("Usage: IN [MSB|LSB], <pin 0..7>", self.filename, ln)
            operand = (msb_bit << 7) | pin
            return pack_instruction(OP_IN, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "JMP":
            cond_aliases = {
                "ALWAYS": JMP_ALWAYS,
                "PIN_LOW": JMP_PIN_LOW,
                "!PIN": JMP_PIN_LOW,
                "PIN_HIGH": JMP_PIN_HIGH,
                "PIN": JMP_PIN_HIGH,
                "X--": JMP_X_NZ_DEC,
                "X_NZ_DEC": JMP_X_NZ_DEC,
            }
            if len(args) == 1:
                cond = JMP_ALWAYS
                target_tok = args[0]
            elif len(args) == 2:
                cond_key = args[0].upper()
                if cond_key not in cond_aliases:
                    raise AssemblyError(
                        f"Unknown JMP condition '{args[0]}' (expected ALWAYS, PIN_LOW, PIN_HIGH, or X--)",
                        self.filename,
                        ln,
                    )
                cond = cond_aliases[cond_key]
                target_tok = args[1]
            else:
                raise AssemblyError("Usage: JMP [COND], <label_or_addr>", self.filename, ln)

            target_addr = self._parse_int(target_tok, ln, allow_labels=True)
            self._check_range(target_addr, 0, MAX_IMEM_WORDS - 1, "JMP target address", ln)

            target_page = target_addr >> 6
            target_offset = target_addr & 0x3F
            if target_page != ir.expected_page:
                raise AssemblyError(
                    f"JMP target '{target_tok}' (addr {target_addr}, page {target_page}) "
                    f"does not match active page {ir.expected_page}. "
                    f"Insert 'PAGE {target_page}' (or '.page {target_page}') before branching.",
                    self.filename,
                    ln,
                )
            operand = (cond << 6) | target_offset
            return pack_instruction(OP_JMP, ir.ss_en, ir.ss_val, ir.delay, operand)

        if mn == "PULL":
            if len(args) == 0:
                operand = 0x00
            elif len(args) == 2 and args[0].upper() == "IMM":
                imm7 = self._check_range(self._parse_int(args[1], ln), 0, 127, "PULL immediate", ln)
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
            dest_key = args[0].upper()
            if dest_key not in dest_map:
                raise AssemblyError(
                    f"Unknown MOV destination '{args[0]}' (expected X, PINDIR, CLKDIV, or SYS)",
                    self.filename,
                    ln,
                )
            imm6 = self._check_range(self._parse_int(args[1], ln), 0, 63, f"MOV {dest_key} immediate", ln)
            operand = (dest_map[dest_key] << 6) | imm6
            return pack_instruction(OP_MOV, ir.ss_en, ir.ss_val, ir.delay, operand)

        raise AssemblyError(f"Unknown mnemonic '{mn}'", self.filename, ln)

    def assemble(self, source: str) -> List[AssembledInstruction]:
        """Runs Pass 1 and Pass 2 and returns sorted AssembledInstruction records."""
        self._pass1(source)
        self.assembled = []
        for ir in self.ir_lines:
            word = self._encode_line(ir)
            self.assembled.append(
                AssembledInstruction(
                    address=ir.address,
                    word=word,
                    line_no=ir.line_no,
                    raw_text=ir.raw_text,
                )
            )
        self.assembled.sort(key=lambda item: item.address)
        return self.assembled

    def to_contiguous_words(self) -> List[int]:
        """Builds a contiguous 0..max_addr list of 16-bit words (NOP-filling any .org gaps)."""
        if not self.assembled:
            return []
        max_addr = self.assembled[-1].address
        image = [0x0000] * (max_addr + 1)
        for inst in self.assembled:
            image[inst.address] = inst.word
        return image

    def format_hex(self) -> str:
        """Formats assembled image as $readmemh-compatible 4-digit hex lines."""
        return "\n".join(f"{w:04X}" for w in self.to_contiguous_words()) + "\n"

    def to_bytes(self) -> bytes:
        """Serializes assembled image as big-endian 16-bit words (CMD_WRITE_IMEM wire format)."""
        buf = bytearray()
        for w in self.to_contiguous_words():
            buf.append((w >> 8) & 0xFF)
            buf.append(w & 0xFF)
        return bytes(buf)

    def format_listing(self) -> str:
        """Formats a detailed annotated listing (.lst) for inspection and debugging."""
        lines = [
            f"; Listing for {self.filename}",
            f"; Assembled {len(self.assembled)} instruction(s) | Labels: {self.labels}",
            "; ADDR | HEX  | OP  SS DLY OPERAND  | DISASSEMBLY              | SOURCE",
            "; -----+------+---------------------+--------------------------+-------------------------",
        ]
        for inst in self.assembled:
            page = inst.address >> 6
            bin_str = format_word_binary(inst.word)
            dis_str = disassemble_word(inst.word, page=page)
            lines.append(
                f"  {inst.address:04d} | {inst.word:04X} | {bin_str} | {dis_str:<24s} | {inst.raw_text}"
            )
        return "\n".join(lines) + "\n"


# =============================================================================
# Built-In Bit-Exact Verification Suite (Matches tb_emulator_core.sv)
# =============================================================================
def run_self_test() -> None:
    """Verifies that assembler.py reproduces tb_emulator_core.sv hand-assembled hex bit-for-bit."""

    # 1. UART 8N1 TX Program (tb_emulator_core.sv Test 6)
    uart_tx_src = """
        .define TX_MASK 0b0001
        .define TX_PIN  0

        MOV CLKDIV, 0               ; 0xE080
        SET TX_MASK, 0b0001         ; 0x0011 (Idle High)
        MOV PINDIR, 0b000001 [2]    ; 0xE241 (Pin 0 = Output)
    tx_loop:
        PULL                        ; 0xA000
        MOV X, 7                    ; 0xE007
        SET TX_MASK, 0b0000 [7]     ; 0x0710 (Start bit = 8 Ticks)
    bit_loop:
        OUT LSB, TX_PIN [3]         ; 0x4300 (4 Ticks)
        JMP X--, bit_loop [3]       ; 0x83C6 (4 Ticks -> 8 Ticks/bit)
        SET TX_MASK, 0b0001 [7]     ; 0x0711 (Stop bit = 8 Ticks)
        JMP tx_loop                 ; 0x8003
    """
    expected_uart = [
        0xE080, 0x0011, 0xE241, 0xA000, 0xE007,
        0x0710, 0x4300, 0x83C6, 0x0711, 0x8003,
    ]
    asm_uart = ProtocolAssembler("uart_tx_test")
    asm_uart.assemble(uart_tx_src)
    got_uart = asm_uart.to_contiguous_words()
    assert got_uart == expected_uart, f"UART mismatch:\n  got:      {[hex(x) for x in got_uart]}\n  expected: {[hex(x) for x in expected_uart]}"
    print("[PASS] Self-Test 1: UART TX assembly matches tb_emulator_core.sv Test 6 bit-for-bit")

    # 2. Full-Duplex SPI Loopback Program with Side-Set (tb_emulator_core.sv Test 3)
    spi_src = """
        MOV PINDIR, 0b000010        ; 0xE042
    loop:
        PULL                        ; 0xA000
        MOV X, 7                    ; 0xE007
    bit_loop:
        OUT MSB, 1 side 0 [1]       ; 0x5141
        IN  MSB, 1 side 1           ; 0x7881
        JMP X--, bit_loop           ; 0x80C3
        PUSH side 0                 ; 0xD000
        JMP loop                    ; 0x8001
    """
    expected_spi = [0xE042, 0xA000, 0xE007, 0x5141, 0x7881, 0x80C3, 0xD000, 0x8001]
    asm_spi = ProtocolAssembler("spi_test")
    asm_spi.assemble(spi_src)
    got_spi = asm_spi.to_contiguous_words()
    assert got_spi == expected_spi, f"SPI mismatch:\n  got:      {[hex(x) for x in got_spi]}\n  expected: {[hex(x) for x in expected_spi]}"
    print("[PASS] Self-Test 2: SPI Mode 0 Side-Set assembly matches tb_emulator_core.sv Test 3 bit-for-bit")

    # 3. Persistent Open-Drain Mask + Selectable Jump Pin + HALT (tb_emulator_core.sv Test 5)
    od_src = """
        ODPIN 2                     ; 0xE0F2
        MOV PINDIR, 0b000100        ; 0xE044
        SET 0b0100, 0b0100 [1]      ; 0x0144
        SET 0b0100, 0b0000 [1]      ; 0x0140
        JMPPIN 4                    ; 0xE0E4
        JMP PIN_LOW, done           ; 0x8047
        SET 0b0001, 0b0001          ; 0x0011
    done:
        HALT                        ; 0xE0F8
    """
    expected_od = [0xE0F2, 0xE044, 0x0144, 0x0140, 0xE0E4, 0x8047, 0x0011, 0xE0F8]
    asm_od = ProtocolAssembler("od_test")
    asm_od.assemble(od_src)
    got_od = asm_od.to_contiguous_words()
    assert got_od == expected_od, f"OD/HALT mismatch:\n  got:      {[hex(x) for x in got_od]}\n  expected: {[hex(x) for x in expected_od]}"
    print("[PASS] Self-Test 3: Open-Drain, JMPPIN, and HALT match tb_emulator_core.sv Test 5 bit-for-bit")

    # 4. Round-trip Disassembler Verification
    for word in expected_uart + expected_spi + expected_od:
        dis = disassemble_word(word, page=0)
        re_asm = ProtocolAssembler("roundtrip")
        re_asm.assemble(dis)
        assert re_asm.to_contiguous_words() == [word], f"Round-trip failed for 0x{word:04X} -> '{dis}'"
    print("[PASS] Self-Test 4: Disassembler -> Assembler round-trip verified across all 26 test words")

    # 5. Cross-Page Jump Guard Verification
    bad_page_src = """
        JMP far_label
        .org 64
    far_label:
        HALT
    """
    try:
        ProtocolAssembler("bad_page").assemble(bad_page_src)
        raise AssertionError("Expected AssemblyError for cross-page JMP without PAGE")
    except AssemblyError as err:
        assert "does not match active page" in str(err)

    good_page_src = """
        PAGE 1
        JMP far_label
        .org 64
    far_label:
        HALT
    """
    asm_good_page = ProtocolAssembler("good_page")
    asm_good_page.assemble(good_page_src)
    assert asm_good_page.assembled[0].word == 0xE0C1  # PAGE 1
    assert asm_good_page.assembled[1].word == 0x8000  # JMP offset 0 in Page 1
    print("[PASS] Self-Test 5: 64-word page-boundary protection verified")
    print("\nALL ASSEMBLER SELF-TESTS PASSED!")


# =============================================================================
# Command-Line Interface
# =============================================================================
def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Two-Pass Assembler & Disassembler for the Protocol Emulator ASIC"
    )
    parser.add_argument("input", nargs="?", help="Input .asm file (or .hex file with --disasm)")
    parser.add_argument("-o", "--output", help="Output .hex file path (default: <input>.hex)")
    parser.add_argument("--bin", action="store_true", help="Also write big-endian .bin file")
    parser.add_argument("--lst", action="store_true", help="Also write annotated .lst listing file")
    parser.add_argument("--print-lst", action="store_true", help="Print annotated listing to stdout")
    parser.add_argument("--disasm", action="store_true", help="Disassemble a .hex file to stdout")
    parser.add_argument("--self-test", action="store_true", help="Run built-in bit-exact verification")

    args = parser.parse_args(argv)

    if args.self_test:
        run_self_test()
        return 0

    if not args.input:
        parser.error("Provide an input file or run with --self-test.")

    in_path = Path(args.input)
    if not in_path.is_file():
        print(f"Error: Input file not found: {in_path}", file=sys.stderr)
        return 1

    if args.disasm:
        try:
            raw_lines = in_path.read_text(encoding="utf-8").splitlines()
            addr = 0
            page = 0
            for raw in raw_lines:
                tok = raw.strip()
                if not tok or tok.startswith("//") or tok.startswith(";"):
                    continue
                word = int(tok, 16)
                dis = disassemble_word(word, page=page)
                print(f"{addr:04d} | {word:04X} | {format_word_binary(word)} | {dis}")
                # Track PAGE updates during disassembly for accurate jump target display
                op, _, _, _, oper = unpack_instruction(word)
                if op == OP_MOV and ((oper >> 6) & 0x3) == MOV_DEST_SYS and (oper & 0x20) == 0:
                    page = oper & 0x1F
                addr += 1
            return 0
        except Exception as exc:
            print(f"Disassembly error: {exc}", file=sys.stderr)
            return 1

    try:
        source_text = in_path.read_text(encoding="utf-8")
        assembler = ProtocolAssembler(filename=str(in_path))
        assembler.assemble(source_text)

        out_hex = Path(args.output) if args.output else in_path.with_suffix(".hex")
        out_hex.parent.mkdir(parents=True, exist_ok=True)
        out_hex.write_text(assembler.format_hex(), encoding="utf-8")
        print(f"Assembled {len(assembler.assembled)} instruction(s) -> {out_hex}")

        if args.bin:
            out_bin = out_hex.with_suffix(".bin")
            out_bin.write_bytes(assembler.to_bytes())
            print(f"Wrote binary stream -> {out_bin} ({out_bin.stat().st_size} bytes)")

        if args.lst:
            out_lst = out_hex.with_suffix(".lst")
            out_lst.write_text(assembler.format_listing(), encoding="utf-8")
            print(f"Wrote listing file  -> {out_lst}")

        if args.print_lst:
            print(assembler.format_listing())

        return 0
    except AssemblyError as err:
        print(f"Assembly Error: {err}", file=sys.stderr)
        return 1
    except OSError as err:
        print(f"I/O Error: {err}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())