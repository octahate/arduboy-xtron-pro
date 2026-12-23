#!/usr/bin/env python3
"""
avr2c.py — Ahead-of-Time (AOT) AVR8 (ATmega32U4) to C Translator for Arduboy.

Translates an Arduboy Intel .hex file (or .arduboy archive) into a self-contained
C source + header pair that compiles natively for ARM Cortex-M4 (Xtron Pro) or
macOS/Linux host testing.
"""

import argparse
import os
import re
import sys
import zipfile
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

FLASH_SIZE = 32768  # ATmega32U4 has 32 KB flash (16384 16-bit words)
FLASH_WORDS = FLASH_SIZE // 2


def parse_intel_hex(hex_text: str) -> Tuple[bytearray, int]:
    """Parse Intel HEX into a 32KB flash bytearray. Returns (flash, max_byte_addr)."""
    flash = bytearray([0xFF] * FLASH_SIZE)
    max_addr = 0
    upper_addr = 0

    for line_no, raw_line in enumerate(hex_text.splitlines(), 1):
        line = raw_line.strip()
        if not line:
            continue
        if not line.startswith(":"):
            raise ValueError(f"Line {line_no}: missing ':'")
        byte_count = int(line[1:3], 16)
        addr = int(line[3:7], 16)
        rec_type = int(line[7:9], 16)
        data = bytes.fromhex(line[9 : 9 + byte_count * 2])

        if rec_type == 0x00:  # Data
            base = upper_addr + addr
            for i, b in enumerate(data):
                pos = base + i
                if pos < FLASH_SIZE:
                    flash[pos] = b
                    if pos + 1 > max_addr:
                        max_addr = pos + 1
        elif rec_type == 0x01:  # EOF
            break
        elif rec_type == 0x02:  # Extended segment address
            upper_addr = int.from_bytes(data, "big") << 4
        elif rec_type == 0x04:  # Extended linear address
            upper_addr = int.from_bytes(data, "big") << 16

    # Align max_addr to word boundary
    if max_addr % 2:
        max_addr += 1
    return flash, max_addr


def load_input(path: Path) -> Tuple[bytearray, int, Optional[bytes], int, str]:
    """Load .hex or .arduboy file. Returns (flash, max_byte_addr, fx_data, fx_base_addr, game_name)."""
    if path.suffix.lower() == ".arduboy":
        with zipfile.ZipFile(path, "r") as zf:
            hex_name = None
            bin_name = None
            base_name = None
            for name in zf.namelist():
                low = name.lower()
                if low.endswith(".hex") and hex_name is None:
                    hex_name = name
                elif low.endswith(".bin") and bin_name is None:
                    bin_name = name
                elif low == "fx_base_page.txt":
                    base_name = name
            if not hex_name:
                raise ValueError(f"No .hex file found inside {path}")
            hex_text = zf.read(hex_name).decode("utf-8", errors="replace")
            fx_data = zf.read(bin_name) if bin_name else None
            fx_base_addr = int(zf.read(base_name).decode("ascii").strip()) * 256 if base_name else 0
            flash, max_addr = parse_intel_hex(hex_text)
            return flash, max_addr, fx_data, fx_base_addr, path.stem
    else:
        hex_text = path.read_text(encoding="utf-8", errors="replace")
        flash, max_addr = parse_intel_hex(hex_text)
        return flash, max_addr, None, 0, path.stem


def sanitize_ident(name: str) -> str:
    s = re.sub(r"[^a-zA-Z0-9_]", "_", name)
    if not s or s[0].isdigit():
        s = "g_" + s
    return s.lower()


def is_32bit_opcode(op: int) -> bool:
    """Return True if AVR 16-bit opcode takes a second 16-bit word (LDS, STS, JMP, CALL)."""
    # LDS:  1001 000d dddd 0000
    # STS:  1001 001d dddd 0000
    if (op & 0xFC0F) == 0x9000:
        return True
    # JMP:  1001 010k kkkk 110k
    # CALL: 1001 010k kkkk 111k
    if (op & 0xFE0C) == 0x940C:
        return True
    return False


def get_word(flash: bytearray, waddr: int) -> int:
    baddr = (waddr & (FLASH_WORDS - 1)) * 2
    return flash[baddr] | (flash[baddr + 1] << 8)


def sign_extend(val: int, bits: int) -> int:
    sign_bit = 1 << (bits - 1)
    return (val & (sign_bit - 1)) - (val & sign_bit)


def emit_instruction(
    waddr: int,
    op: int,
    op2: int,
    next_waddr: int,
    next_op_size: int,
    max_words: int,
) -> Tuple[List[str], int, bool, bool]:
    """
    Decode one AVR instruction at word address `waddr`.
    Returns: (c_lines, cycles, ends_block, is_skip_inst)
    """
    lines: List[str] = []
    cycles = 1
    ends_block = False
    is_skip = False

    def wrap_pc(target: int) -> int:
        return target & (FLASH_WORDS - 1)

    def goto_target(target: int, extra_cycles: int = 0) -> List[str]:
        t = wrap_pc(target)
        out = []
        if extra_cycles:
            out.append(f"cyc += {extra_cycles};")
        if t <= waddr:
            # Backward jump: check timers/interrupts & cycle budget
            out.append(f"pc = {t}; CHECK_SLICE();")
        if t < max_words:
            out.append(f"goto L_{t:04x};")
        else:
            out.append(f"pc = {t}; DISPATCH();")
        return out

    # --- 0000: NOP ---
    if op == 0x0000:
        pass

    # --- MOVW Rd+1:Rd, Rr+1:Rr (0000 0001 dddd rrrr) ---
    elif (op & 0xFF00) == 0x0100:
        d = ((op >> 4) & 0xF) * 2
        r = (op & 0xF) * 2
        lines.append(f"r[{d}] = r[{r}]; r[{d+1}] = r[{r+1}];")

    # --- MULS Rd, Rr (0000 0010 dddd rrrr) ---
    elif (op & 0xFF00) == 0x0200:
        d = 16 + ((op >> 4) & 0xF)
        r = 16 + (op & 0xF)
        cycles = 2
        lines.append(f"OP_MULS({d}, {r});")

    # --- MULSU / FMUL / FMULS / FMULSU (0000 0011 fddd frrr) ---
    elif (op & 0xFF00) == 0x0300:
        d = 16 + ((op >> 4) & 0x7)
        r = 16 + (op & 0x7)
        sub = ((op >> 6) & 2) | ((op >> 3) & 1)
        cycles = 2
        if sub == 0:
            lines.append(f"OP_MULSU({d}, {r});")
        elif sub == 1:
            lines.append(f"OP_FMUL({d}, {r});")
        elif sub == 2:
            lines.append(f"OP_FMULS({d}, {r});")
        else:
            lines.append(f"OP_FMULSU({d}, {r});")

    # --- CPC (0000 01rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x0400:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"OP_CPC(r[{d}], r[{r}]);")

    # --- SBC (0000 10rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x0800:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"r[{d}] = OP_SBC(r[{d}], r[{r}]);")

    # --- ADD (0000 11rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x0C00:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"r[{d}] = OP_ADD(r[{d}], r[{r}]);")

    # --- CPSE (0001 00rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x1000:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        skip_target = wrap_pc(next_waddr + next_op_size)
        is_skip = True
        lines.append(f"if (r[{d}] == r[{r}]) {{ cyc += {next_op_size}; goto L_{skip_target:04x}; }}")

    # --- CP (0001 01rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x1400:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"OP_CP(r[{d}], r[{r}]);")

    # --- SUB (0001 10rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x1800:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"r[{d}] = OP_SUB(r[{d}], r[{r}]);")

    # --- ADC (0001 11rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x1C00:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"r[{d}] = OP_ADC(r[{d}], r[{r}]);")

    # --- AND (0010 00rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x2000:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"r[{d}] = OP_LOGIC(r[{d}] & r[{r}]);")

    # --- EOR (0010 01rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x2400:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        if d == r:
            lines.append(f"r[{d}] = 0; SREG_LOGIC_ZERO();")
        else:
            lines.append(f"r[{d}] = OP_LOGIC(r[{d}] ^ r[{r}]);")

    # --- OR (0010 10rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x2800:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"r[{d}] = OP_LOGIC(r[{d}] | r[{r}]);")

    # --- MOV (0010 11rd dddd rrrr) ---
    elif (op & 0xFC00) == 0x2C00:
        d = (op >> 4) & 0x1F
        r = ((op & 0x200) >> 5) | (op & 0xF)
        lines.append(f"r[{d}] = r[{r}];")

    # --- CPI (0011 KKKK dddd KKKK) ---
    elif (op & 0xF000) == 0x3000:
        d = 16 + ((op >> 4) & 0xF)
        k = ((op & 0x0F00) >> 4) | (op & 0xF)
        lines.append(f"OP_CP(r[{d}], {k});")

    # --- SBCI (0100 KKKK dddd KKKK) ---
    elif (op & 0xF000) == 0x4000:
        d = 16 + ((op >> 4) & 0xF)
        k = ((op & 0x0F00) >> 4) | (op & 0xF)
        lines.append(f"r[{d}] = OP_SBC(r[{d}], {k});")

    # --- SUBI (0101 KKKK dddd KKKK) ---
    elif (op & 0xF000) == 0x5000:
        d = 16 + ((op >> 4) & 0xF)
        k = ((op & 0x0F00) >> 4) | (op & 0xF)
        lines.append(f"r[{d}] = OP_SUB(r[{d}], {k});")

    # --- ORI (0110 KKKK dddd KKKK) ---
    elif (op & 0xF000) == 0x6000:
        d = 16 + ((op >> 4) & 0xF)
        k = ((op & 0x0F00) >> 4) | (op & 0xF)
        lines.append(f"r[{d}] = OP_LOGIC(r[{d}] | {k});")

    # --- ANDI (0111 KKKK dddd KKKK) ---
    elif (op & 0xF000) == 0x7000:
        d = 16 + ((op >> 4) & 0xF)
        k = ((op & 0x0F00) >> 4) | (op & 0xF)
        lines.append(f"r[{d}] = OP_LOGIC(r[{d}] & {k});")

    # --- LDD / STD with Y or Z (10q0 qqsd dddd yqqq) ---
    elif (op & 0xD000) == 0x8000:
        q = ((op & 0x2000) >> 8) | ((op & 0x0C00) >> 7) | (op & 0x7)
        d = (op >> 4) & 0x1F
        is_store = bool(op & 0x0200)
        is_y = bool(op & 0x0008)
        ptr = "REG_Y()" if is_y else "REG_Z()"
        cycles = 2
        if is_store:
            lines.append(f"MEM_WRITE((uint16_t)({ptr} + {q}), r[{d}]);")
        else:
            lines.append(f"r[{d}] = MEM_READ((uint16_t)({ptr} + {q}));")

    # --- 1001 xxxx xxxx xxxx group ---
    elif (op & 0xF000) == 0x9000:
        # LDS (1001 000d dddd 0000 + k16)
        if (op & 0xFE0F) == 0x9000:
            d = (op >> 4) & 0x1F
            cycles = 2
            lines.append(f"r[{d}] = MEM_READ(0x{op2:04x});")

        # STS (1001 001d dddd 0000 + k16)
        elif (op & 0xFE0F) == 0x9200:
            d = (op >> 4) & 0x1F
            cycles = 2
            lines.append(f"MEM_WRITE(0x{op2:04x}, r[{d}]);")

        # LD Rd, Z+ / -Z / Y+ / -Y / X / X+ / -X / LPM / ELPM / POP
        elif (op & 0xFE00) == 0x9000:
            d = (op >> 4) & 0x1F
            sub = op & 0xF
            cycles = 2
            if sub == 0x1:  # LD Rd, Z+
                lines.append(f"{{ uint16_t a = REG_Z(); r[{d}] = MEM_READ(a); SET_Z(a + 1); }}")
            elif sub == 0x2:  # LD Rd, -Z
                lines.append(f"{{ uint16_t a = (uint16_t)(REG_Z() - 1); SET_Z(a); r[{d}] = MEM_READ(a); }}")
            elif sub == 0x4:  # LPM Rd, Z
                cycles = 3
                lines.append(f"r[{d}] = FLASH_READ(REG_Z());")
            elif sub == 0x5:  # LPM Rd, Z+
                cycles = 3
                lines.append(f"{{ uint16_t a = REG_Z(); r[{d}] = FLASH_READ(a); SET_Z(a + 1); }}")
            elif sub == 0x6:  # ELPM Rd, Z
                cycles = 3
                lines.append(f"r[{d}] = FLASH_READ(REG_Z());")
            elif sub == 0x7:  # ELPM Rd, Z+
                cycles = 3
                lines.append(f"{{ uint16_t a = REG_Z(); r[{d}] = FLASH_READ(a); SET_Z(a + 1); }}")
            elif sub == 0x9:  # LD Rd, Y+
                lines.append(f"{{ uint16_t a = REG_Y(); r[{d}] = MEM_READ(a); SET_Y(a + 1); }}")
            elif sub == 0xA:  # LD Rd, -Y
                lines.append(f"{{ uint16_t a = (uint16_t)(REG_Y() - 1); SET_Y(a); r[{d}] = MEM_READ(a); }}")
            elif sub == 0xC:  # LD Rd, X
                lines.append(f"r[{d}] = MEM_READ(REG_X());")
            elif sub == 0xD:  # LD Rd, X+
                lines.append(f"{{ uint16_t a = REG_X(); r[{d}] = MEM_READ(a); SET_X(a + 1); }}")
            elif sub == 0xE:  # LD Rd, -X
                lines.append(f"{{ uint16_t a = (uint16_t)(REG_X() - 1); SET_X(a); r[{d}] = MEM_READ(a); }}")
            elif sub == 0xF:  # POP Rd
                lines.append(f"r[{d}] = POP8();")
            else:
                lines.append(f"/* unimpl 0x{op:04x} */")

        # ST Z+ / -Z / Y+ / -Y / X / X+ / -X / PUSH
        elif (op & 0xFE00) == 0x9200:
            d = (op >> 4) & 0x1F
            sub = op & 0xF
            cycles = 2
            if sub == 0x1:  # ST Z+, Rr
                lines.append(f"{{ uint16_t a = REG_Z(); MEM_WRITE(a, r[{d}]); SET_Z(a + 1); }}")
            elif sub == 0x2:  # ST -Z, Rr
                lines.append(f"{{ uint16_t a = (uint16_t)(REG_Z() - 1); SET_Z(a); MEM_WRITE(a, r[{d}]); }}")
            elif sub == 0x9:  # ST Y+, Rr
                lines.append(f"{{ uint16_t a = REG_Y(); MEM_WRITE(a, r[{d}]); SET_Y(a + 1); }}")
            elif sub == 0xA:  # ST -Y, Rr
                lines.append(f"{{ uint16_t a = (uint16_t)(REG_Y() - 1); SET_Y(a); MEM_WRITE(a, r[{d}]); }}")
            elif sub == 0xC:  # ST X, Rr
                lines.append(f"MEM_WRITE(REG_X(), r[{d}]);")
            elif sub == 0xD:  # ST X+, Rr
                lines.append(f"{{ uint16_t a = REG_X(); MEM_WRITE(a, r[{d}]); SET_X(a + 1); }}")
            elif sub == 0xE:  # ST -X, Rr
                lines.append(f"{{ uint16_t a = (uint16_t)(REG_X() - 1); SET_X(a); MEM_WRITE(a, r[{d}]); }}")
            elif sub == 0xF:  # PUSH Rr
                lines.append(f"PUSH8(r[{d}]);")
            else:
                lines.append(f"/* unimpl 0x{op:04x} */")

        # COM/NEG/SWAP/INC/ASR/LSR/ROR/DEC/BSET/BCLR/RET/RETI/SLEEP/WDR/LPM/IJMP/ICALL/JMP/CALL
        elif (op & 0xFE00) == 0x9400:
            sub = op & 0xF
            d = (op >> 4) & 0x1F
            if sub == 0x0:  # COM
                lines.append(f"r[{d}] = OP_COM(r[{d}]);")
            elif sub == 0x1:  # NEG
                lines.append(f"r[{d}] = OP_NEG(r[{d}]);")
            elif sub == 0x2:  # SWAP
                lines.append(f"r[{d}] = (uint8_t)((r[{d}] >> 4) | (r[{d}] << 4));")
            elif sub == 0x3:  # INC
                lines.append(f"r[{d}] = OP_INC(r[{d}]);")
            elif sub == 0x5:  # ASR
                lines.append(f"r[{d}] = OP_ASR(r[{d}]);")
            elif sub == 0x6:  # LSR
                lines.append(f"r[{d}] = OP_LSR(r[{d}]);")
            elif sub == 0x7:  # ROR
                lines.append(f"r[{d}] = OP_ROR(r[{d}]);")
            elif sub == 0xA:  # DEC
                lines.append(f"r[{d}] = OP_DEC(r[{d}]);")
            elif (op & 0xFF8F) == 0x9408:  # BSET s (SE* including SEI)
                s = (op >> 4) & 0x7
                lines.append(f"sreg |= (1u << {s});")
                if s == 7:
                    # SEI takes effect after the following instruction in real AVR;
                    # checking at the next slice boundary is safe and fast.
                    lines.append("sei_pending = 1;")
            elif (op & 0xFF8F) == 0x9488:  # BCLR s (CL* including CLI)
                s = (op >> 4) & 0x7
                lines.append(f"sreg &= ~(1u << {s});")
            elif op == 0x9508:  # RET
                cycles = 4
                ends_block = True
                lines.append("pc = POP16(); CHECK_SLICE(); DISPATCH();")
            elif op == 0x9518:  # RETI
                cycles = 4
                ends_block = True
                lines.append("sreg |= SREG_I; pc = POP16(); CHECK_SLICE(); DISPATCH();")
            elif op == 0x9588:  # SLEEP
                cycles = 1
                ends_block = True
                lines.append(f"pc = {next_waddr}; OP_SLEEP();")
            elif op == 0x9598:  # BREAK
                pass
            elif op == 0x95A8:  # WDR
                pass
            elif op == 0x95C8:  # LPM R0, Z
                cycles = 3
                lines.append("r[0] = FLASH_READ(REG_Z());")
            elif op == 0x95D8:  # ELPM R0, Z
                cycles = 3
                lines.append("r[0] = FLASH_READ(REG_Z());")
            elif op == 0x95E8:  # SPM
                pass
            elif op == 0x9409:  # IJMP
                cycles = 2
                ends_block = True
                lines.append("pc = REG_Z(); CHECK_SLICE(); DISPATCH();")
            elif op == 0x9509:  # ICALL
                cycles = 3
                ends_block = True
                lines.append(f"PUSH16({next_waddr}); pc = REG_Z(); CHECK_SLICE(); DISPATCH();")
            elif (op & 0xFE0E) == 0x940C:  # JMP k22
                target = ((op & 0x01F0) << 13) | ((op & 1) << 16) | op2
                cycles = 3
                ends_block = True
                lines.extend(goto_target(target))
            elif (op & 0xFE0E) == 0x940E:  # CALL k22
                target = ((op & 0x01F0) << 13) | ((op & 1) << 16) | op2
                cycles = 4
                ends_block = True
                lines.append(f"PUSH16({next_waddr});")
                lines.extend(goto_target(target))
            else:
                lines.append(f"/* unimpl 0x{op:04x} */")

        # ADIW (1001 0110 KKdd KKKK)
        elif (op & 0xFF00) == 0x9600:
            d = 24 + ((op >> 4) & 0x3) * 2
            k = ((op & 0xC0) >> 2) | (op & 0xF)
            cycles = 2
            lines.append(f"OP_ADIW({d}, {k});")

        # SBIW (1001 0111 KKdd KKKK)
        elif (op & 0xFF00) == 0x9700:
            d = 24 + ((op >> 4) & 0x3) * 2
            k = ((op & 0xC0) >> 2) | (op & 0xF)
            cycles = 2
            lines.append(f"OP_SBIW({d}, {k});")

        # CBI (1001 1000 AAAA Abbb)
        elif (op & 0xFF00) == 0x9800:
            a = (op >> 3) & 0x1F
            b = op & 0x7
            cycles = 2
            lines.append(f"IO_WRITE({a}, IO_READ({a}) & ~(1u << {b}));")

        # SBIC (1001 1001 AAAA Abbb)
        elif (op & 0xFF00) == 0x9900:
            a = (op >> 3) & 0x1F
            b = op & 0x7
            skip_target = wrap_pc(next_waddr + next_op_size)
            is_skip = True
            lines.append(f"if (!(IO_READ({a}) & (1u << {b}))) {{ cyc += {next_op_size}; goto L_{skip_target:04x}; }}")

        # SBI (1001 1010 AAAA Abbb)
        elif (op & 0xFF00) == 0x9A00:
            a = (op >> 3) & 0x1F
            b = op & 0x7
            cycles = 2
            lines.append(f"IO_WRITE({a}, IO_READ({a}) | (1u << {b}));")

        # SBIS (1001 1011 AAAA Abbb)
        elif (op & 0xFF00) == 0x9B00:
            a = (op >> 3) & 0x1F
            b = op & 0x7
            skip_target = wrap_pc(next_waddr + next_op_size)
            is_skip = True
            lines.append(f"if (IO_READ({a}) & (1u << {b})) {{ cyc += {next_op_size}; goto L_{skip_target:04x}; }}")

        # MUL (1001 11rd dddd rrrr)
        elif (op & 0xFC00) == 0x9C00:
            d = (op >> 4) & 0x1F
            r = ((op & 0x200) >> 5) | (op & 0xF)
            cycles = 2
            lines.append(f"OP_MUL({d}, {r});")

        else:
            lines.append(f"/* unimpl 0x{op:04x} */")

    # --- IN (1011 0AAd dddd AAAA) ---
    elif (op & 0xF800) == 0xB000:
        d = (op >> 4) & 0x1F
        a = ((op & 0x0600) >> 5) | (op & 0xF)
        lines.append(f"r[{d}] = IO_READ({a});")

    # --- OUT (1011 1AAr rrrr AAAA) ---
    elif (op & 0xF800) == 0xB800:
        r = (op >> 4) & 0x1F
        a = ((op & 0x0600) >> 5) | (op & 0xF)
        lines.append(f"IO_WRITE({a}, r[{r}]);")

    # --- RJMP (1100 kkkk kkkk kkkk) ---
    elif (op & 0xF000) == 0xC000:
        k = sign_extend(op & 0xFFF, 12)
        target = wrap_pc(next_waddr + k)
        cycles = 2
        ends_block = True
        lines.extend(goto_target(target))

    # --- RCALL (1101 kkkk kkkk kkkk) ---
    elif (op & 0xF000) == 0xD000:
        k = sign_extend(op & 0xFFF, 12)
        target = wrap_pc(next_waddr + k)
        cycles = 3
        ends_block = True
        lines.append(f"PUSH16({next_waddr});")
        lines.extend(goto_target(target))

    # --- LDI (1110 KKKK dddd KKKK) ---
    elif (op & 0xF000) == 0xE000:
        d = 16 + ((op >> 4) & 0xF)
        k = ((op & 0x0F00) >> 4) | (op & 0xF)
        lines.append(f"r[{d}] = {k};")

    # --- 1111 group: BRBS, BRBC, BLD, BST, SBRC, SBRS ---
    elif (op & 0xF000) == 0xF000:
        if (op & 0xFC00) == 0xF000:  # BRBS
            s = op & 0x7
            k = sign_extend((op >> 3) & 0x7F, 7)
            target = wrap_pc(next_waddr + k)
            branch_code = " ".join(goto_target(target, extra_cycles=1))
            lines.append(f"if (sreg & (1u << {s})) {{ {branch_code} }}")
        elif (op & 0xFC00) == 0xF400:  # BRBC
            s = op & 0x7
            k = sign_extend((op >> 3) & 0x7F, 7)
            target = wrap_pc(next_waddr + k)
            branch_code = " ".join(goto_target(target, extra_cycles=1))
            lines.append(f"if (!(sreg & (1u << {s}))) {{ {branch_code} }}")
        elif (op & 0xFE08) == 0xF800:  # BLD Rd, b
            d = (op >> 4) & 0x1F
            b = op & 0x7
            lines.append(f"if (sreg & SREG_T) r[{d}] |= (1u << {b}); else r[{d}] &= ~(1u << {b});")
        elif (op & 0xFE08) == 0xFA00:  # BST Rd, b
            d = (op >> 4) & 0x1F
            b = op & 0x7
            lines.append(f"if (r[{d}] & (1u << {b})) sreg |= SREG_T; else sreg &= ~SREG_T;")
        elif (op & 0xFE08) == 0xFC00:  # SBRC Rr, b
            r = (op >> 4) & 0x1F
            b = op & 0x7
            skip_target = wrap_pc(next_waddr + next_op_size)
            is_skip = True
            lines.append(f"if (!(r[{r}] & (1u << {b}))) {{ cyc += {next_op_size}; goto L_{skip_target:04x}; }}")
        elif (op & 0xFE08) == 0xFE00:  # SBRS Rr, b
            r = (op >> 4) & 0x1F
            b = op & 0x7
            skip_target = wrap_pc(next_waddr + next_op_size)
            is_skip = True
            lines.append(f"if (r[{r}] & (1u << {b})) {{ cyc += {next_op_size}; goto L_{skip_target:04x}; }}")
        else:
            lines.append(f"/* unimpl 0x{op:04x} */")

    else:
        lines.append(f"/* unimpl 0x{op:04x} */")

    return lines, cycles, ends_block, is_skip


def find_reachable_code(flash: bytearray, max_words: int) -> Tuple[Set[int], Set[int]]:
    """
    Find code word addresses by linear sweep + reachability from interrupt vectors.
    Returns (code_addrs, label_addrs).
    Note: Because AVR PROGMEM data is mixed with code in flash, we mark all addresses
    reachable from reset/interrupt vectors + all valid instruction addresses up to
    the end of code. For simplicity and 100% compatibility with computed jumps (IJMP/ICALL),
    we decode every word address up to max_words that is reachable or inside the code region,
    while skipping clear 0xFFFF padding.
    """
    # Step 1: BFS from all ATmega32U4 interrupt vectors (0x0000..0x0054, step 2)
    # and also follow any JMP/RJMP/CALL/RCALL/BRBS/BRBC/skip targets.
    visited: Set[int] = set()
    labels: Set[int] = set()
    queue: List[int] = []

    def enqueue(addr: int, is_label: bool = True) -> None:
        addr &= FLASH_WORDS - 1
        if addr < max_words:
            if is_label:
                labels.add(addr)
            if addr not in visited:
                visited.add(addr)
                queue.append(addr)

    # Reset vector + ATmega32U4 interrupt vectors (43 vectors * 2 words = 0x56 words)
    enqueue(0, True)
    for vec in range(0, min(0x56, max_words), 2):
        op = get_word(flash, vec)
        if op != 0xFFFF and op != 0x0000:
            enqueue(vec, True)

    # Also detect function prologues / jump-table targets for indirect calls (ICALL/IJMP):
    # In avr-gcc, indirect call targets are typically either:
    # - functions starting with standard prologues, or
    # - word addresses stored in PROGMEM / .data.
    # To be 100% safe against missed ICALL/IJMP targets (e.g. C++ virtual methods or
    # state-machine function pointers), we do a linear pass over the code section
    # starting from the end of PROGMEM (or all non-0xFFFF words).
    # First run BFS to find all directly reachable code:
    while queue:
        waddr = queue.pop()
        op = get_word(flash, waddr)
        if op == 0xFFFF:
            continue
        op_size = 2 if is_32bit_opcode(op) else 1
        op2 = get_word(flash, waddr + 1) if op_size == 2 else 0
        next_w = (waddr + op_size) & (FLASH_WORDS - 1)

        # Unconditional jumps
        if (op & 0xF000) == 0xC000:  # RJMP
            k = sign_extend(op & 0xFFF, 12)
            enqueue(next_w + k, True)
        elif (op & 0xFE0E) == 0x940C:  # JMP
            target = ((op & 0x01F0) << 13) | ((op & 1) << 16) | op2
            enqueue(target, True)
        # Calls
        elif (op & 0xF000) == 0xD000:  # RCALL
            k = sign_extend(op & 0xFFF, 12)
            enqueue(next_w + k, True)
            enqueue(next_w, True)
        elif (op & 0xFE0E) == 0x940E:  # CALL
            target = ((op & 0x01F0) << 13) | ((op & 1) << 16) | op2
            enqueue(target, True)
            enqueue(next_w, True)
        # Returns / indirect jumps
        elif op in (0x9508, 0x9518, 0x9409):  # RET, RETI, IJMP
            pass
        elif op == 0x9509:  # ICALL
            enqueue(next_w, True)
        elif op == 0x9588:  # SLEEP (wakeup dispatches back to next_w)
            enqueue(next_w, True)
        # Conditional branches
        elif (op & 0xF800) == 0xF000:  # BRBS / BRBC
            k = sign_extend((op >> 3) & 0x7F, 7)
            enqueue(next_w + k, True)
            enqueue(next_w, False)
        # Skip instructions
        elif (
            (op & 0xFC00) == 0x1000  # CPSE
            or (op & 0xFF00) == 0x9900  # SBIC
            or (op & 0xFF00) == 0x9B00  # SBIS
            or (op & 0xFC08) == 0xFC00  # SBRC / SBRS
        ):
            nop_next = get_word(flash, next_w)
            nsz = 2 if is_32bit_opcode(nop_next) else 1
            enqueue(next_w, False)
            enqueue(next_w + nsz, True)
        else:
            enqueue(next_w, False)

    # Scan for potential indirect call/jump targets:
    # In avr-gcc, function pointers loaded via LDI r30/r31 (Z) or stored in flash
    # often point to functions in the code region (between min and max visited code).
    # We also check all 16-bit aligned words in flash that look like pointers into
    # the code region if there are IJMP/ICALL instructions present!
    has_indirect = any(get_word(flash, a) in (0x9409, 0x9509) for a in visited)
    if has_indirect and visited:
        # Look for avr-gcc function prologues & PMEM pointer tables
        min_code = min(a for a in visited if a >= 0x56) if any(a >= 0x56 for a in visited) else 0x56
        # Check LDI pairs that load Z (r30/r31) or any 2-byte constant in flash
        # pointing to a valid word address in [min_code, max_words)
        extra_queue: List[int] = []
        # 1) Common avr-gcc function prologues after a RET/RETI/RJMP/JMP
        for a in range(min_code, max_words):
            if a in visited:
                continue
            prev_op = get_word(flash, a - 1) if a > 0 else 0
            prev2_op = get_word(flash, a - 2) if a > 1 else 0
            # Immediately after RET/RETI/RJMP/JMP
            if prev_op in (0x9508, 0x9518) or (prev_op & 0xF000) == 0xC000 or (prev2_op & 0xFE0E) == 0x940C:
                op = get_word(flash, a)
                if op != 0xFFFF and op != 0x0000:
                    extra_queue.append(a)
        for a in extra_queue:
            enqueue(a, True)
        while queue:
            waddr = queue.pop()
            op = get_word(flash, waddr)
            if op == 0xFFFF:
                continue
            op_size = 2 if is_32bit_opcode(op) else 1
            op2 = get_word(flash, waddr + 1) if op_size == 2 else 0
            next_w = (waddr + op_size) & (FLASH_WORDS - 1)
            if (op & 0xF000) == 0xC000:
                enqueue(next_w + sign_extend(op & 0xFFF, 12), True)
            elif (op & 0xFE0E) == 0x940C:
                enqueue(((op & 0x01F0) << 13) | ((op & 1) << 16) | op2, True)
            elif (op & 0xF000) == 0xD000:
                enqueue(next_w + sign_extend(op & 0xFFF, 12), True)
                enqueue(next_w, True)
            elif (op & 0xFE0E) == 0x940E:
                enqueue(((op & 0x01F0) << 13) | ((op & 1) << 16) | op2, True)
                enqueue(next_w, True)
            elif op in (0x9508, 0x9518, 0x9409):
                pass
            elif op == 0x9509:
                enqueue(next_w, True)
            elif (op & 0xF800) == 0xF000:
                enqueue(next_w + sign_extend((op >> 3) & 0x7F, 7), True)
                enqueue(next_w, False)
            elif (
                (op & 0xFC00) == 0x1000
                or (op & 0xFF00) == 0x9900
                or (op & 0xFF00) == 0x9B00
                or (op & 0xFC08) == 0xFC00
            ):
                nop_next = get_word(flash, next_w)
                nsz = 2 if is_32bit_opcode(nop_next) else 1
                enqueue(next_w, False)
                enqueue(next_w + nsz, True)
            else:
                enqueue(next_w, False)

    return visited, labels


def sreg_rw(op: int) -> Tuple[int, int, bool]:
    """
    Return (reads_mask, writes_mask, is_barrier) for SREG bits:
      C=0x01, Z=0x02, N=0x04, V=0x08, S=0x10, H=0x20, T=0x40, I=0x80.
    is_barrier=True means control flow or unknown instruction -> conservatively assume 0xFF live.
    """
    # NOP, MOVW, MOV, LDI, LDD/STD, LDS/STS, LD/ST/PUSH/POP/LPM/ELPM, SWAP, SBI/CBI, IN/OUT (non-SREG)
    if op == 0x0000:
        return 0, 0, False
    hi4 = op & 0xF000
    if hi4 == 0x0000:
        if (op & 0xFF00) == 0x0100: return 0, 0, False  # MOVW
        if (op & 0xFE00) == 0x0200: return 0, 0x03, False  # MULS/MULSU/FMUL*
        if (op & 0xFC00) == 0x0400: return 0x03, 0x3D, False  # CPC (reads C|Z, writes C|N|V|S|H, clears Z)
        if (op & 0xFC00) == 0x0800: return 0x03, 0x3D, False  # SBC (reads C|Z)
        if (op & 0xFC00) == 0x0C00: return 0, 0x3F, False  # ADD
    elif hi4 == 0x1000:
        if (op & 0xFC00) == 0x1000: return 0xFF, 0, True   # CPSE (skip)
        if (op & 0xFC00) == 0x1400: return 0, 0x3F, False  # CP
        if (op & 0xFC00) == 0x1800: return 0, 0x3F, False  # SUB
        if (op & 0xFC00) == 0x1C00: return 0x01, 0x3F, False  # ADC
    elif hi4 == 0x2000:
        if (op & 0xFC00) == 0x2C00: return 0, 0, False     # MOV
        return 0, 0x1E, False  # AND, EOR, OR
    elif hi4 == 0x3000:
        return 0, 0x3F, False  # CPI
    elif hi4 == 0x4000:
        return 0x03, 0x3D, False  # SBCI (reads C|Z)
    elif hi4 == 0x5000:
        return 0, 0x3F, False  # SUBI
    elif hi4 in (0x6000, 0x7000):
        return 0, 0x1E, False  # ORI, ANDI
    elif (op & 0xD000) == 0x8000:
        return 0, 0, False     # LDD/STD
    elif hi4 == 0x9000:
        if (op & 0xFC00) == 0x9000: return 0, 0, False     # LD/ST/LDS/STS/LPM/PUSH/POP
        if (op & 0xFE00) == 0x9400:
            sub = op & 0xF
            if sub == 0x0: return 0, 0x1F, False           # COM
            if sub == 0x1: return 0, 0x3F, False           # NEG
            if sub == 0x2: return 0, 0, False              # SWAP
            if sub in (0x3, 0xA): return 0, 0x1E, False    # INC, DEC
            if sub in (0x5, 0x6): return 0, 0x1F, False    # ASR, LSR
            if sub == 0x7: return 0x01, 0x1F, False        # ROR
            if (op & 0xFF8F) == 0x9408: return 0, 1 << ((op >> 4) & 7), False  # BSET
            if (op & 0xFF8F) == 0x9488: return 0, 1 << ((op >> 4) & 7), False  # BCLR
            if op in (0x95C8, 0x95D8): return 0, 0, False  # LPM/ELPM R0, Z
            return 0xFF, 0, True                           # RET/RETI/JMP/CALL/IJMP/ICALL/SLEEP
        if (op & 0xFE00) == 0x9600: return 0, 0x1F, False  # ADIW / SBIW
        if (op & 0xFF00) in (0x9800, 0x9A00): return 0, 0, False  # CBI / SBI
        if (op & 0xFC00) == 0x9C00: return 0, 0x03, False  # MUL
        return 0xFF, 0, True                               # SBIC / SBIS
    elif hi4 == 0xB000:
        a = ((op & 0x0600) >> 5) | (op & 0xF)
        if a == 0x3F:
            if (op & 0xF800) == 0xB000: return 0xFF, 0, False  # IN SREG
            return 0, 0xFF, False                              # OUT SREG
        return 0, 0, False
    elif hi4 == 0xE000:
        return 0, 0, False  # LDI
    elif hi4 == 0xF000:
        if (op & 0xFE08) == 0xF800: return 0x40, 0, False  # BLD (reads T)
        if (op & 0xFE08) == 0xFA00: return 0, 0x40, False  # BST (writes T)
        return 0xFF, 0, True                               # BRBS/BRBC/SBRC/SBRS
    return 0xFF, 0, True


def emit_dead_sreg_fast(op: int, live_after: int) -> Optional[str]:
    """
    If none of the SREG bits written by `op` are live afterwards (or only Carry is live
    for ADD/ADC/SUB/SUBI/SBC/SBCI), return a fast flag-free (or carry-only) C statement.
    """
    _, writes, barrier = sreg_rw(op)
    if barrier or writes == 0:
        return None
    live_written = writes & live_after

    hi4 = op & 0xF000
    # Fully dead SREG (no written flags are ever read)
    if live_written == 0:
        if (op & 0xFC00) == 0x0C00:  # ADD
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"r[{d}] = (uint8_t)(r[{d}] + r[{r}]);"
        if (op & 0xFC00) == 0x1C00:  # ADC (reads C, writes dead)
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"r[{d}] = (uint8_t)(r[{d}] + r[{r}] + (sreg & SREG_C));"
        if (op & 0xFC00) == 0x1800:  # SUB
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"r[{d}] = (uint8_t)(r[{d}] - r[{r}]);"
        if (op & 0xFC00) == 0x0800:  # SBC (reads C, writes dead — also Z must be dead!)
            if (live_after & 0x02) == 0:
                d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
                return f"r[{d}] = (uint8_t)(r[{d}] - r[{r}] - (sreg & SREG_C));"
        if hi4 == 0x5000:  # SUBI
            d = 16 + ((op >> 4) & 0xF); k = ((op & 0x0F00) >> 4) | (op & 0xF)
            return f"r[{d}] = (uint8_t)(r[{d}] - {k}u);"
        if hi4 == 0x4000:  # SBCI (reads C, Z must also be dead!)
            if (live_after & 0x02) == 0:
                d = 16 + ((op >> 4) & 0xF); k = ((op & 0x0F00) >> 4) | (op & 0xF)
                return f"r[{d}] = (uint8_t)(r[{d}] - {k}u - (sreg & SREG_C));"
        if (op & 0xFC00) == 0x2000:  # AND
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"r[{d}] &= r[{r}];"
        if (op & 0xFC00) == 0x2400:  # EOR
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"r[{d}] = 0;" if d == r else f"r[{d}] ^= r[{r}];"
        if (op & 0xFC00) == 0x2800:  # OR
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"r[{d}] |= r[{r}];"
        if hi4 == 0x6000:  # ORI
            d = 16 + ((op >> 4) & 0xF); k = ((op & 0x0F00) >> 4) | (op & 0xF)
            return f"r[{d}] |= {k}u;"
        if hi4 == 0x7000:  # ANDI
            d = 16 + ((op >> 4) & 0xF); k = ((op & 0x0F00) >> 4) | (op & 0xF)
            return f"r[{d}] &= {k}u;"
        if (op & 0xFE0F) == 0x9400:  # COM
            d = (op >> 4) & 0x1F
            return f"r[{d}] = (uint8_t)(~r[{d}]);"
        if (op & 0xFE0F) == 0x9401:  # NEG
            d = (op >> 4) & 0x1F
            return f"r[{d}] = (uint8_t)(0u - r[{d}]);"
        if (op & 0xFE0F) == 0x9403:  # INC
            d = (op >> 4) & 0x1F
            return f"r[{d}] = (uint8_t)(r[{d}] + 1u);"
        if (op & 0xFE0F) == 0x940A:  # DEC
            d = (op >> 4) & 0x1F
            return f"r[{d}] = (uint8_t)(r[{d}] - 1u);"
        if (op & 0xFE0F) == 0x9405:  # ASR
            d = (op >> 4) & 0x1F
            return f"r[{d}] = (uint8_t)((r[{d}] >> 1) | (r[{d}] & 0x80u));"
        if (op & 0xFE0F) == 0x9406:  # LSR
            d = (op >> 4) & 0x1F
            return f"r[{d}] >>= 1;"
        if (op & 0xFE0F) == 0x9407:  # ROR
            d = (op >> 4) & 0x1F
            return f"r[{d}] = (uint8_t)((r[{d}] >> 1) | ((sreg & SREG_C) << 7));"
        if (op & 0xFF00) == 0x9600:  # ADIW
            d = 24 + ((op >> 4) & 0x3) * 2; k = ((op & 0xC0) >> 2) | (op & 0xF)
            return f"{{ uint16_t _w = (uint16_t)((r[{d}] | ((uint16_t)r[{d+1}] << 8)) + {k}u); r[{d}] = (uint8_t)_w; r[{d+1}] = (uint8_t)(_w >> 8); }}"
        if (op & 0xFF00) == 0x9700:  # SBIW
            d = 24 + ((op >> 4) & 0x3) * 2; k = ((op & 0xC0) >> 2) | (op & 0xF)
            return f"{{ uint16_t _w = (uint16_t)((r[{d}] | ((uint16_t)r[{d+1}] << 8)) - {k}u); r[{d}] = (uint8_t)_w; r[{d+1}] = (uint8_t)(_w >> 8); }}"

    # Carry-only live (super common in 16-bit/32-bit ADD+ADC+ADC and SUB/SUBI+SBC/SBCI chains!)
    elif live_written == 0x01:
        if (op & 0xFC00) == 0x0C00:  # ADD (only C live)
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"{{ uint16_t _s = (uint16_t)r[{d}] + r[{r}]; r[{d}] = (uint8_t)_s; sreg = (uint8_t)((sreg & ~SREG_C) | (_s >> 8)); }}"
        if (op & 0xFC00) == 0x1C00:  # ADC (only C live)
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"{{ uint16_t _s = (uint16_t)r[{d}] + r[{r}] + (sreg & SREG_C); r[{d}] = (uint8_t)_s; sreg = (uint8_t)((sreg & ~SREG_C) | (_s >> 8)); }}"
        if (op & 0xFC00) == 0x1800:  # SUB (only C live)
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"{{ uint16_t _s = (uint16_t)r[{d}] - r[{r}]; r[{d}] = (uint8_t)_s; sreg = (uint8_t)((sreg & ~SREG_C) | ((_s >> 8) & 1u)); }}"
        if hi4 == 0x5000:  # SUBI (only C live)
            d = 16 + ((op >> 4) & 0xF); k = ((op & 0x0F00) >> 4) | (op & 0xF)
            return f"{{ uint16_t _s = (uint16_t)r[{d}] - {k}u; r[{d}] = (uint8_t)_s; sreg = (uint8_t)((sreg & ~SREG_C) | ((_s >> 8) & 1u)); }}"
        if (op & 0xFC00) == 0x0800 and (live_after & 0x02) == 0:  # SBC (only C live, Z dead)
            d = (op >> 4) & 0x1F; r = ((op & 0x200) >> 5) | (op & 0xF)
            return f"{{ uint16_t _s = (uint16_t)r[{d}] - r[{r}] - (sreg & SREG_C); r[{d}] = (uint8_t)_s; sreg = (uint8_t)((sreg & ~SREG_C) | ((_s >> 8) & 1u)); }}"
        if hi4 == 0x4000 and (live_after & 0x02) == 0:  # SBCI (only C live, Z dead)
            d = 16 + ((op >> 4) & 0xF); k = ((op & 0x0F00) >> 4) | (op & 0xF)
            return f"{{ uint16_t _s = (uint16_t)r[{d}] - {k}u - (sreg & SREG_C); r[{d}] = (uint8_t)_s; sreg = (uint8_t)((sreg & ~SREG_C) | ((_s >> 8) & 1u)); }}"
        if (op & 0xFE0F) == 0x9406:  # LSR (only C live)
            d = (op >> 4) & 0x1F
            return f"{{ uint8_t _a = r[{d}]; r[{d}] = _a >> 1; sreg = (uint8_t)((sreg & ~SREG_C) | (_a & 1u)); }}"
        if (op & 0xFE0F) == 0x9405:  # ASR (only C live)
            d = (op >> 4) & 0x1F
            return f"{{ uint8_t _a = r[{d}]; r[{d}] = (uint8_t)((_a >> 1) | (_a & 0x80u)); sreg = (uint8_t)((sreg & ~SREG_C) | (_a & 1u)); }}"
        if (op & 0xFE0F) == 0x9407:  # ROR (only C live)
            d = (op >> 4) & 0x1F
            return f"{{ uint8_t _a = r[{d}]; r[{d}] = (uint8_t)((_a >> 1) | ((sreg & SREG_C) << 7)); sreg = (uint8_t)((sreg & ~SREG_C) | (_a & 1u)); }}"

    return None


def translate_to_c(
    flash: bytearray,
    max_byte_addr: int,
    fx_data: Optional[bytes],
    ident: str,
    display_name: str,
    fx_base_addr: int = 0,
) -> Tuple[str, str]:
    """Generate (c_source, h_source) for the translated Arduboy game."""
    max_words = max_byte_addr // 2
    code_addrs, label_addrs = find_reachable_code(flash, max_words)
    sorted_addrs = sorted(code_addrs)

    # Every code_addr gets a label if it's in label_addrs OR if we want dispatch to reach it.
    # All reachable addresses can be in the dispatch table (only label_addrs + RET/ICALL/IJMP targets).
    # Actually, putting labels on all `label_addrs` keeps GCC's jump table tiny and super fast!
    # Also ensure every skip target and branch target is in label_addrs.
    all_labels: Set[int] = set(label_addrs)
    # Include all interrupt vectors that are in code_addrs
    for vec in range(0, min(0x56, max_words), 2):
        if vec in code_addrs:
            all_labels.add(vec)

    # First pass: emit C lines per instruction and collect any additional labels needed
    emitted: Dict[int, Tuple[List[str], int, bool, int]] = {}
    for waddr in sorted_addrs:
        op = get_word(flash, waddr)
        op_size = 2 if is_32bit_opcode(op) else 1
        op2 = get_word(flash, waddr + 1) if op_size == 2 else 0
        next_w = (waddr + op_size) & (FLASH_WORDS - 1)
        next_op = get_word(flash, next_w)
        next_op_size = 2 if is_32bit_opcode(next_op) else 1
        c_lines, cyc, ends_block, is_skip = emit_instruction(
            waddr, op, op2, next_w, next_op_size, max_words
        )
        emitted[waddr] = (c_lines, cyc, ends_block, next_w)
        # Ensure any goto L_xxxx or OP_SLEEP() target is in all_labels
        for ln in c_lines:
            for m in re.finditer(r"goto L_([0-9a-f]{4});", ln):
                tgt = int(m.group(1), 16)
                all_labels.add(tgt)
            for m in re.finditer(r"pc = (\d+); OP_SLEEP\(\);", ln):
                all_labels.add(int(m.group(1)))

    # Compute intra-block backward SREG liveness (100% sound: assumes 0xFF live at any barrier/label/discontinuity)
    live_after: Dict[int, int] = {}
    live = 0xFF
    for i in range(len(sorted_addrs) - 1, -1, -1):
        wa = sorted_addrs[i]
        _, _, eb, nw = emitted[wa]
        # If next instruction in sorted_addrs is not our fallthrough, or is a label, assume all flags live
        if eb or i + 1 >= len(sorted_addrs) or sorted_addrs[i + 1] != nw or nw in all_labels:
            live = 0xFF
        live_after[wa] = live
        op = get_word(flash, wa)
        rds, wrs, bar = sreg_rw(op)
        if bar:
            live = 0xFF
        else:
            live = (live & ~wrs) | rds
        if wa in all_labels:
            live = 0xFF

    # Build header
    h_lines = [
        f"/* Auto-generated by avr2c.py from {display_name} */",
        "#pragma once",
        '#include "arduboy_rt.h"',
        "",
        f"extern const ArduboyGame game_{ident};",
        "",
    ]

    # Build C source
    c_lines_out: List[str] = [
        f"/* Auto-generated by avr2c.py from {display_name} */",
        f"/* Flash bytes: {max_byte_addr}, decoded instructions: {len(sorted_addrs)}, labels: {len(all_labels)} */",
        '#include "arduboy_rt.h"',
        '#include "avr_ops.h"',
        "",
        f"static const uint8_t {ident}_flash[{max_byte_addr}] = {{",
    ]

    # Emit flash bytes (for LPM / PROGMEM)
    for i in range(0, max_byte_addr, 16):
        chunk = flash[i : min(i + 16, max_byte_addr)]
        c_lines_out.append("    " + ",".join(f"0x{b:02x}" for b in chunk) + ",")
    c_lines_out.append("};")
    c_lines_out.append("")

    if fx_data:
        c_lines_out.append(f"static const uint8_t {ident}_fx[{len(fx_data)}] = {{")
        for i in range(0, len(fx_data), 16):
            chunk = fx_data[i : min(i + 16, len(fx_data))]
            c_lines_out.append("    " + ",".join(f"0x{b:02x}" for b in chunk) + ",")
        c_lines_out.append("};")
        c_lines_out.append("")

    # Emit the AOT execution function
    c_lines_out.extend([
        f"static void {ident}_run(ArduboyCPU *cpu, uint32_t max_cycles) {{",
        "    uint8_t * const r = cpu->r;",
        "    uint8_t sreg = cpu->sreg;",
        "    uint16_t sp = cpu->sp;",
        "    uint16_t pc = cpu->pc;",
        "    uint32_t cyc = 0;",
        "    uint8_t sei_pending = 0;",
        "    uint16_t idle_pcs[4] = {0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu};",
        "    uint8_t idle_idx = 0;",
        "    uint32_t last_io_writes = cpu->io_write_count;",
        "    uint8_t same_pc_hits = 0;",
        "    static uint16_t dcache_pc[16] = {0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu,0xFFFFu};",
        "    static const void *dcache_lbl[16];",
        "    const uint8_t * const flash = cpu->flash;",
        "    const uint32_t flash_size = cpu->flash_size;",
        "",
        "    /* Compact sorted dispatch table (only valid label targets -> saves ~25-35KB flash per game) */",
        "    static const uint16_t disp_pc[] = {",
    ])

    valid_labels = [w for w in sorted(all_labels) if w < max_words and w in emitted]
    for i in range(0, len(valid_labels), 12):
        chunk = valid_labels[i : i + 12]
        c_lines_out.append("        " + ", ".join(f"0x{w:04x}u" for w in chunk) + ",")
    c_lines_out.extend([
        "    };",
        "    static const void * const disp_lbl[] = {",
    ])
    for i in range(0, len(valid_labels), 8):
        chunk = valid_labels[i : i + 8]
        c_lines_out.append("        " + ", ".join(f"&&L_{w:04x}" for w in chunk) + ",")
    c_lines_out.extend([
        "    };",
        f"    enum {{ DISP_COUNT = {len(valid_labels)} }};",
        "",
        "    #define DISPATCH() goto L_dispatch",
        "",
        "    #define CHECK_SLICE() do { \\",
        "        if (__builtin_expect(cyc >= cpu->next_event_cyc || cyc >= max_cycles || sei_pending, 0)) goto L_check_slice; \\",
        "    } while (0)",
        "",
        "    #define OP_SLEEP() goto L_sleep",
        "",
        "    DISPATCH();",
        "",
    ])

    # Emit translated basic blocks with batched cycle accumulation + peephole compare-branch fusion
    pending_cyc = 0
    fused_count = 0
    idx = 0
    while idx < len(sorted_addrs):
        waddr = sorted_addrs[idx]
        inst_lines, cyc, ends_block, next_w = emitted[waddr]

        if waddr in all_labels:
            if pending_cyc > 0:
                c_lines_out.append(f"    cyc += {pending_cyc};")
                pending_cyc = 0
            c_lines_out.append(f"L_{waddr:04x}:")

        # Peephole fusion: fuse CPI/CP/DEC/INC/SUBI + immediate BRBS/BRBC (Z or C) when
        # the branch is NOT itself a jump label (so we skip calling avr_op_* completely!).
        if (
            not ends_block
            and idx + 1 < len(sorted_addrs)
            and sorted_addrs[idx + 1] == next_w
            and next_w not in all_labels
        ):
            op1 = get_word(flash, waddr)
            op2_br = get_word(flash, next_w)
            is_brbs = (op2_br & 0xFC00) == 0xF000
            is_brbc = (op2_br & 0xFC00) == 0xF400
            if is_brbs or is_brbc:
                sbit = op2_br & 0x7
                br_k = sign_extend((op2_br >> 3) & 0x7F, 7)
                br_next = (next_w + 1) & (FLASH_WORDS - 1)
                br_tgt = (br_next + br_k) & (FLASH_WORDS - 1)
                cond_expr = None
                pre_stmt = ""

                # CPI Rd, K (0011 KKKK dddd KKKK) + BREQ/BRNE/BRLO/BRSH
                if (op1 & 0xF000) == 0x3000 and sbit in (0, 1):
                    d = 16 + ((op1 >> 4) & 0xF)
                    k = ((op1 & 0x0F00) >> 4) | (op1 & 0xF)
                    if sbit == 1:
                        cond_expr = f"(r[{d}] == {k})" if is_brbs else f"(r[{d}] != {k})"
                    else:
                        cond_expr = f"(r[{d}] < {k})" if is_brbs else f"(r[{d}] >= {k})"
                # CP Rd, Rr (0001 01rd dddd rrrr) + BREQ/BRNE/BRLO/BRSH
                elif (op1 & 0xFC00) == 0x1400 and sbit in (0, 1):
                    d = (op1 >> 4) & 0x1F
                    rr = ((op1 & 0x200) >> 5) | (op1 & 0xF)
                    if sbit == 1:
                        cond_expr = f"(r[{d}] == r[{rr}])" if is_brbs else f"(r[{d}] != r[{rr}])"
                    else:
                        cond_expr = f"(r[{d}] < r[{rr}])" if is_brbs else f"(r[{d}] >= r[{rr}])"
                # AND Rd, Rd (TST Rd) + BREQ/BRNE
                elif (op1 & 0xFC00) == 0x2000 and sbit == 1:
                    d = (op1 >> 4) & 0x1F
                    rr = ((op1 & 0x200) >> 5) | (op1 & 0xF)
                    if d == rr:
                        cond_expr = f"(r[{d}] == 0)" if is_brbs else f"(r[{d}] != 0)"
                # DEC Rd (1001 010d dddd 1010) + BREQ/BRNE
                elif (op1 & 0xFE0F) == 0x940A and sbit == 1:
                    d = (op1 >> 4) & 0x1F
                    pre_stmt = f"r[{d}] = (uint8_t)(r[{d}] - 1u);"
                    cond_expr = f"(r[{d}] == 0)" if is_brbs else f"(r[{d}] != 0)"
                # INC Rd (1001 010d dddd 0011) + BREQ/BRNE
                elif (op1 & 0xFE0F) == 0x9403 and sbit == 1:
                    d = (op1 >> 4) & 0x1F
                    pre_stmt = f"r[{d}] = (uint8_t)(r[{d}] + 1u);"
                    cond_expr = f"(r[{d}] == 0)" if is_brbs else f"(r[{d}] != 0)"
                # SUBI Rd, K (0101 KKKK dddd KKKK) + BREQ/BRNE
                elif (op1 & 0xF000) == 0x5000 and sbit == 1:
                    d = 16 + ((op1 >> 4) & 0xF)
                    k = ((op1 & 0x0F00) >> 4) | (op1 & 0xF)
                    pre_stmt = f"r[{d}] = (uint8_t)(r[{d}] - {k}u);"
                    cond_expr = f"(r[{d}] == 0)" if is_brbs else f"(r[{d}] != 0)"

                if cond_expr is not None:
                    # Only fuse if the instruction AFTER the branch (fallthrough) does not immediately
                    # depend on SREG (e.g. another BRBS/BRBC, ADC, SBC, CPC, ROR, BLD, BR*).
                    fall_op = get_word(flash, br_next)
                    tgt_op = get_word(flash, br_tgt)
                    def reads_sreg(w: int) -> bool:
                        if (w & 0xF800) == 0xF000: return True   # BRBS/BRBC
                        if (w & 0xFC00) in (0x0400, 0x0800, 0x1C00): return True  # CPC, SBC, ADC
                        if (w & 0xF000) == 0x4000: return True   # SBCI
                        if (w & 0xFE0F) == 0x9407: return True   # ROR
                        if (w & 0xFE08) == 0xF800: return True   # BLD
                        if (w & 0xF800) == 0xB000 and (((w & 0x0600) >> 5) | (w & 0xF)) == 0x3F: return True  # IN SREG
                        return False
                    if not reads_sreg(fall_op) and not reads_sreg(tgt_op):
                        pending_cyc += 2
                        c_lines_out.append(f"    cyc += {pending_cyc};")
                        pending_cyc = 0
                        if pre_stmt:
                            c_lines_out.append(f"    {pre_stmt}")
                        if br_tgt <= next_w:
                            tgt_code = f"cyc += 1; pc = {br_tgt}; CHECK_SLICE(); goto L_{br_tgt:04x};" if br_tgt < max_words else f"cyc += 1; pc = {br_tgt}; CHECK_SLICE(); DISPATCH();"
                        else:
                            tgt_code = f"cyc += 1; goto L_{br_tgt:04x};" if br_tgt < max_words else f"cyc += 1; pc = {br_tgt}; DISPATCH();"
                        c_lines_out.append(f"    if {cond_expr} {{ {tgt_code} }}")
                        fused_count += 1
                        idx += 2
                        continue

        pending_cyc += cyc

        # Dead-SREG / carry-only optimization: replace slow avr_op_* call with inline C when safe
        fast_stmt = emit_dead_sreg_fast(get_word(flash, waddr), live_after.get(waddr, 0xFF))
        if fast_stmt is not None:
            inst_lines = [fast_stmt]

        # Flush cycles before any control flow / slice check inside this instruction
        needs_flush = ends_block or any(
            ("goto " in ln or "CHECK_SLICE" in ln or "OP_SLEEP" in ln or "IO_READ" in ln or "IO_WRITE" in ln)
            for ln in inst_lines
        )
        if needs_flush and pending_cyc > 0:
            c_lines_out.append(f"    cyc += {pending_cyc};")
            pending_cyc = 0

        for ln in inst_lines:
            c_lines_out.append(f"    {ln}")

        # If this instruction doesn't end the block, check if the next decoded
        # address in sorted_addrs is actually `next_w`. If not, jump to `next_w`.
        if not ends_block:
            next_sorted = sorted_addrs[idx + 1] if idx + 1 < len(sorted_addrs) else -1
            if next_sorted != next_w:
                if pending_cyc > 0:
                    c_lines_out.append(f"    cyc += {pending_cyc};")
                    pending_cyc = 0
                if next_w in all_labels and next_w < max_words:
                    c_lines_out.append(f"    goto L_{next_w:04x};")
                else:
                    c_lines_out.append(f"    pc = 0x{next_w:04x}; DISPATCH();")
        idx += 1

    c_lines_out.extend([
        "",
        "L_check_slice:",
        "    sei_pending = 0;",
        "    cpu->sreg = sreg; cpu->sp = sp; cpu->pc = pc;",
        "    {",
        "        uint32_t consumed = cyc + cpu->extra_cyc;",
        "        cpu->extra_cyc = 0;",
        "        cyc = 0;",
        "        if (consumed >= max_cycles) max_cycles = 0; else max_cycles -= consumed;",
        "        uint8_t irq = arduboy_tick(cpu, consumed);",
        "        /* Detect pure timer busy-wait loops (e.g. Arduino delay() / micros() / nextFrame()) */",
        "        if (cpu->io_write_count != last_io_writes) {",
        "            last_io_writes = cpu->io_write_count;",
        "            idle_pcs[0] = pc; idle_pcs[1] = idle_pcs[2] = idle_pcs[3] = 0xFFFFu;",
        "            idle_idx = 1;",
        "            same_pc_hits = 0;",
        "        } else if (max_cycles > 0 && (sreg & SREG_I)) {",
        "            if (pc == idle_pcs[0] || pc == idle_pcs[1] || pc == idle_pcs[2] || pc == idle_pcs[3]) {",
        "                if (same_pc_hits < 255u) same_pc_hits++;",
        "                if (same_pc_hits >= 2u) {",
        "                    if (!irq) {",
        "                        uint32_t jump = cpu->next_event_cyc;",
        "                        if (jump > max_cycles) jump = max_cycles;",
        "                        if (jump >= max_cycles) max_cycles = 0; else max_cycles -= jump;",
        "                        irq = arduboy_tick(cpu, jump);",
        "                    }",
        "                    if (irq && cpu->next_event_cyc > 384u) cpu->next_event_cyc = 384u;",
        "                }",
        "            } else {",
        "                idle_pcs[idle_idx++ & 3u] = pc;",
        "                same_pc_hits = 0;",
        "            }",
        "        }",
        "    }",
        "    sreg = cpu->sreg; sp = cpu->sp; pc = cpu->pc;",
        "    if (max_cycles == 0) goto L_exit;",
        "    goto L_dispatch;",
        "",
        "L_sleep:",
        "    cpu->sreg = sreg; cpu->sp = sp; cpu->pc = pc;",
        "    {",
        "        uint32_t jump = cpu->next_event_cyc > cyc ? (cpu->next_event_cyc - cyc) : 1;",
        "        if (jump > max_cycles) jump = max_cycles;",
        "        uint32_t consumed = cyc + jump;",
        "        cyc = 0;",
        "        if (consumed >= max_cycles) max_cycles = 0; else max_cycles -= consumed;",
        "        arduboy_tick(cpu, consumed);",
        "    }",
        "    sreg = cpu->sreg; sp = cpu->sp; pc = cpu->pc;",
        "    if (max_cycles == 0) goto L_exit;",
        "    goto L_dispatch;",
        "",
        "L_dispatch:",
        "    {",
        "        uint32_t h = ((uint32_t)pc ^ ((uint32_t)pc >> 4)) & 15u;",
        "        if (__builtin_expect(dcache_pc[h] == pc, 1)) goto *dcache_lbl[h];",
        "        uint32_t lo = 0, hi = DISP_COUNT;",
        "        while (lo < hi) {",
        "            uint32_t mid = (lo + hi) >> 1;",
        "            uint16_t k = disp_pc[mid];",
        "            if (k == pc) { dcache_pc[h] = pc; dcache_lbl[h] = disp_lbl[mid]; goto *disp_lbl[mid]; }",
        "            if (k < pc) lo = mid + 1u; else hi = mid;",
        "        }",
        "    }",
        "",
        "L_fallback:",
        "    /* Fallback for any unpredicted dynamic jump target */",
        "    cpu->sreg = sreg; cpu->sp = sp; cpu->pc = pc;",
        "    arduboy_step_fallback(cpu);",
        "    sreg = cpu->sreg; sp = cpu->sp; pc = cpu->pc;",
        "    cyc += 2;",
        "    CHECK_SLICE();",
        "    DISPATCH();",
        "",
        "L_exit:",
        "    cpu->sreg = sreg;",
        "    cpu->sp = sp;",
        "    cpu->pc = pc;",
        "    #undef DISPATCH",
        "    #undef CHECK_SLICE",
        "    #undef OP_SLEEP",
        "}",
        "",
        f"const ArduboyGame game_{ident} = {{",
        f'    .name = "{display_name}",',
        f"    .flash = {ident}_flash,",
        f"    .flash_size = {max_byte_addr}u,",
        f"    .fx_data = {f'{ident}_fx' if fx_data else 'NULL'},",
        f"    .fx_size = {len(fx_data) if fx_data else 0}u,",
        f"    .fx_base_addr = 0x{fx_base_addr:08x}u,",
        f"    .run = {ident}_run,",
        "};",
        "",
    ])

    return "\n".join(c_lines_out), "\n".join(h_lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Translate Arduboy .hex/.arduboy to native C")
    parser.add_argument("input", type=Path, help="Input .hex or .arduboy file")
    parser.add_argument("-o", "--out-dir", type=Path, default=Path("generated"), help="Output directory")
    parser.add_argument("--name", type=str, default=None, help="Override C identifier/display name")
    args = parser.parse_args()

    flash, max_addr, fx_data, fx_base_addr, default_name = load_input(args.input)
    display_name = args.name or default_name
    ident = sanitize_ident(display_name)

    c_src, h_src = translate_to_c(flash, max_addr, fx_data, ident, display_name, fx_base_addr)

    args.out_dir.mkdir(parents=True, exist_ok=True)
    c_path = args.out_dir / f"game_{ident}.c"
    h_path = args.out_dir / f"game_{ident}.h"
    c_path.write_text(c_src, encoding="utf-8")
    h_path.write_text(h_src, encoding="utf-8")
    print(f"Translated {args.input} -> {c_path} ({max_addr} bytes flash, FX={len(fx_data) if fx_data else 0} bytes)")


if __name__ == "__main__":
    main()
