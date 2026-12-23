#!/usr/bin/env python3
"""
Generate a genuine ATmega32U4 Arduboy Intel .hex demo ROM:
- Initializes stack pointer, Port D (OLED CS/DC/RST), SPI, Timer0 (prescaler 64, OVF IRQ)
- Sends standard SSD1306 init sequence over SPI
- Runs a 60Hz-paced loop using Timer0 overflow counter
- Draws an animated bouncing sprite + border + button indicator to the 128x64 OLED
"""

from pathlib import Path
from typing import Dict, List, Tuple


class TinyAVRAsm:
    def __init__(self) -> None:
        self.words: List[int] = []
        self.labels: Dict[str, int] = {}
        self.fixups: List[Tuple[int, str, str]] = []  # (word_idx, kind, label)

    def pc(self) -> int:
        return len(self.words)

    def label(self, name: str) -> None:
        self.labels[name] = len(self.words)

    def emit(self, w: int) -> None:
        self.words.append(w & 0xFFFF)

    def nop(self) -> None:
        self.emit(0x0000)

    def ldi(self, rd: int, k: int) -> None:
        assert 16 <= rd <= 31
        k &= 0xFF
        self.emit(0xE000 | ((k & 0xF0) << 4) | ((rd - 16) << 4) | (k & 0x0F))

    def out(self, a: int, rr: int) -> None:
        assert 0 <= a <= 63
        self.emit(0xB800 | ((a & 0x30) << 5) | (rr << 4) | (a & 0x0F))

    def in_(self, rd: int, a: int) -> None:
        assert 0 <= a <= 63
        self.emit(0xB000 | ((a & 0x30) << 5) | (rd << 4) | (a & 0x0F))

    def sts(self, addr: int, rr: int) -> None:
        self.emit(0x9200 | (rr << 4))
        self.emit(addr & 0xFFFF)

    def lds(self, rd: int, addr: int) -> None:
        self.emit(0x9000 | (rd << 4))
        self.emit(addr & 0xFFFF)

    def sbi(self, a: int, b: int) -> None:
        self.emit(0x9A00 | (a << 3) | b)

    def cbi(self, a: int, b: int) -> None:
        self.emit(0x9800 | (a << 3) | b)

    def add(self, rd: int, rr: int) -> None:
        self.emit(0x0C00 | ((rr & 0x10) << 5) | (rd << 4) | (rr & 0x0F))

    def subi(self, rd: int, k: int) -> None:
        assert 16 <= rd <= 31
        k &= 0xFF
        self.emit(0x5000 | ((k & 0xF0) << 4) | ((rd - 16) << 4) | (k & 0x0F))

    def cpi(self, rd: int, k: int) -> None:
        assert 16 <= rd <= 31
        k &= 0xFF
        self.emit(0x3000 | ((k & 0xF0) << 4) | ((rd - 16) << 4) | (k & 0x0F))

    def cp(self, rd: int, rr: int) -> None:
        self.emit(0x1400 | ((rr & 0x10) << 5) | (rd << 4) | (rr & 0x0F))

    def eor(self, rd: int, rr: int) -> None:
        self.emit(0x2400 | ((rr & 0x10) << 5) | (rd << 4) | (rr & 0x0F))

    def ori(self, rd: int, k: int) -> None:
        assert 16 <= rd <= 31
        k &= 0xFF
        self.emit(0x6000 | ((k & 0xF0) << 4) | ((rd - 16) << 4) | (k & 0x0F))

    def andi(self, rd: int, k: int) -> None:
        assert 16 <= rd <= 31
        k &= 0xFF
        self.emit(0x7000 | ((k & 0xF0) << 4) | ((rd - 16) << 4) | (k & 0x0F))

    def inc(self, rd: int) -> None:
        self.emit(0x9403 | (rd << 4))

    def dec(self, rd: int) -> None:
        self.emit(0x940A | (rd << 4))

    def neg(self, rd: int) -> None:
        self.emit(0x9401 | (rd << 4))

    def push(self, rr: int) -> None:
        self.emit(0x920F | (rr << 4))

    def pop(self, rd: int) -> None:
        self.emit(0x900F | (rd << 4))

    def sei(self) -> None:
        self.emit(0x9478)

    def sleep(self) -> None:
        self.emit(0x9588)

    def ret(self) -> None:
        self.emit(0x9508)

    def reti(self) -> None:
        self.emit(0x9518)

    def rjmp(self, target: str) -> None:
        self.fixups.append((len(self.words), "rjmp", target))
        self.emit(0xC000)

    def rcall(self, target: str) -> None:
        self.fixups.append((len(self.words), "rcall", target))
        self.emit(0xD000)

    def brne(self, target: str) -> None:
        self.fixups.append((len(self.words), "brbc_1", target))
        self.emit(0xF401)

    def breq(self, target: str) -> None:
        self.fixups.append((len(self.words), "brbs_1", target))
        self.emit(0xF001)

    def brlo(self, target: str) -> None:
        self.fixups.append((len(self.words), "brbs_0", target))
        self.emit(0xF000)

    def brsh(self, target: str) -> None:
        self.fixups.append((len(self.words), "brbc_0", target))
        self.emit(0xF400)

    def jmp_abs(self, target: str) -> None:
        self.fixups.append((len(self.words), "jmp", target))
        self.emit(0x940C)
        self.emit(0x0000)

    def finalize(self) -> bytes:
        for idx, kind, lbl in self.fixups:
            tgt = self.labels[lbl]
            if kind == "rjmp":
                off = (tgt - (idx + 1)) & 0xFFF
                self.words[idx] = 0xC000 | off
            elif kind == "rcall":
                off = (tgt - (idx + 1)) & 0xFFF
                self.words[idx] = 0xD000 | off
            elif kind.startswith("br"):
                off = (tgt - (idx + 1)) & 0x7F
                bit = int(kind.split("_")[1])
                base = 0xF000 if kind.startswith("brbs") else 0xF400
                self.words[idx] = base | (off << 3) | bit
            elif kind == "jmp":
                self.words[idx] = 0x940C
                self.words[idx + 1] = tgt & 0xFFFF
        out = bytearray()
        for w in self.words:
            out.append(w & 0xFF)
            out.append((w >> 8) & 0xFF)
        return bytes(out)


def to_intel_hex(data: bytes) -> str:
    lines = []
    for addr in range(0, len(data), 16):
        chunk = data[addr : addr + 16]
        rec = bytearray([len(chunk), (addr >> 8) & 0xFF, addr & 0xFF, 0x00]) + chunk
        csum = (-sum(rec)) & 0xFF
        rec.append(csum)
        lines.append(":" + rec.hex().upper())
    lines.append(":00000001FF")
    return "\n".join(lines) + "\n"


def build_demo() -> bytes:
    a = TinyAVRAsm()

    # Vector table (ATmega32U4: 2 words per vector, Timer0 OVF = word 0x002E)
    a.jmp_abs("reset")
    while a.pc() < 0x002E:
        a.nop()
    a.jmp_abs("isr_t0_ovf")
    while a.pc() < 0x0056:
        a.nop()

    # SRAM variables
    VAR_TICKS = 0x0100
    VAR_BX = 0x0101
    VAR_BY = 0x0102
    VAR_VX = 0x0103
    VAR_VY = 0x0104

    # ISR: Timer0 overflow -> increment VAR_TICKS
    a.label("isr_t0_ovf")
    a.push(16)
    a.in_(16, 0x3F)
    a.push(16)
    a.lds(16, VAR_TICKS)
    a.inc(16)
    a.sts(VAR_TICKS, 16)
    a.pop(16)
    a.out(0x3F, 16)
    a.pop(16)
    a.reti()

    # Helper: spi_tx (sends r16 over SPI)
    a.label("spi_tx")
    a.out(0x2E, 16)  # SPDR
    a.ret()

    # Reset entry
    a.label("reset")
    # Set SP = 0x0AFF
    a.ldi(16, 0xFF)
    a.out(0x3D, 16)  # SPL
    a.ldi(16, 0x0A)
    a.out(0x3E, 16)  # SPH

    # Enable SPI master (SPCR = 0x50)
    a.ldi(16, 0x50)
    a.out(0x2C, 16)

    # PORTD: RST=1 (bit7), CS=0 (bit6), DC=0 (bit4) -> command mode
    a.ldi(16, 0x80)
    a.out(0x0B, 16)  # PORTD (IO 0x0B = data 0x2B)

    # SSD1306 init commands:
    # 0x20, 0x00 (horizontal addressing), 0x21, 0, 127, 0x22, 0, 7, 0xAF (display ON)
    for cmd in [0x20, 0x00, 0x21, 0x00, 0x7F, 0x22, 0x00, 0x07, 0xAF]:
        a.ldi(16, cmd)
        a.rcall("spi_tx")

    # Switch to data mode: RST=1, CS=0, DC=1 (0x90)
    a.ldi(16, 0x90)
    a.out(0x0B, 16)

    # Init bouncing ball state
    a.ldi(16, 20)
    a.sts(VAR_BX, 16)
    a.ldi(16, 2)
    a.sts(VAR_BY, 16)
    a.ldi(16, 2)
    a.sts(VAR_VX, 16)
    a.ldi(16, 1)
    a.sts(VAR_VY, 16)

    # Setup Timer0: prescaler 64 (TCCR0B = 0x03), enable TOIE0 (TIMSK0 = 0x01)
    a.ldi(16, 0x03)
    a.out(0x25, 16)  # TCCR0B
    a.ldi(16, 0x01)
    a.sts(0x006E, 16)  # TIMSK0
    a.sei()

    # Main loop
    a.label("main_loop")
    # Wait for ~16 timer0 ticks (~16ms = 60Hz)
    a.ldi(16, 0)
    a.sts(VAR_TICKS, 16)
    a.label("wait_frame")
    a.sleep()
    a.lds(16, VAR_TICKS)
    a.cpi(16, 16)
    a.brlo("wait_frame")

    # Update ball X (r18 = bx, r19 = vx)
    a.lds(18, VAR_BX)
    a.lds(19, VAR_VX)
    a.add(18, 19)
    a.cpi(18, 4)
    a.brsh("bx_ok_l")
    a.neg(19)
    a.label("bx_ok_l")
    a.cpi(18, 112)
    a.brlo("bx_ok_r")
    a.neg(19)
    a.label("bx_ok_r")
    a.sts(VAR_BX, 18)
    a.sts(VAR_VX, 19)

    # Read A button (PINE bit 6 active low): if pressed, move box faster
    a.in_(22, 0x0C)  # PINE (IO 0x0C = data 0x2C)

    # Render 8 pages x 128 cols directly to SSD1306
    a.ldi(20, 0)  # page = 0..7
    a.label("page_loop")
    a.ldi(21, 0)  # col = 0..127
    a.label("col_loop")

    # Compute pixel byte in r16:
    # Border on page 0 (top bit), page 7 (bottom bit), col 0, col 127
    a.ldi(16, 0x00)
    a.cpi(20, 0)
    a.brne("not_top")
    a.ori(16, 0x01)
    a.label("not_top")
    a.cpi(20, 7)
    a.brne("not_bot")
    a.ori(16, 0x80)
    a.label("not_bot")
    a.cpi(21, 0)
    a.breq("is_side")
    a.cpi(21, 127)
    a.brne("not_side")
    a.label("is_side")
    a.ldi(16, 0xFF)
    a.label("not_side")

    # Draw 12x16 solid box at x in [bx, bx+12), page in [2, 3]
    a.cpi(20, 2)
    a.breq("check_box_x")
    a.cpi(20, 3)
    a.brne("send_px")
    a.label("check_box_x")
    a.cp(21, 18)
    a.brlo("send_px")
    a.ldi(17, 12)
    a.add(17, 18)
    a.cp(21, 17)
    a.brsh("send_px")
    a.ldi(16, 0xFF)

    # If A button pressed (bit 6 == 0), invert the box!
    a.andi(22, 0x40)
    a.brne("send_px")
    a.ldi(16, 0xAA)

    a.label("send_px")
    a.rcall("spi_tx")

    a.inc(21)
    a.cpi(21, 128)
    a.brne("col_loop")

    a.inc(20)
    a.cpi(20, 8)
    a.brne("page_loop")

    a.rjmp("main_loop")

    return a.finalize()


if __name__ == "__main__":
    raw = build_demo()
    hex_str = to_intel_hex(raw)
    out = Path("roms/demo.hex")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(hex_str, encoding="utf-8")
    print(f"Generated {out} ({len(raw)} bytes AVR code)")
