#!/usr/bin/env python3
"""
fx_cart.py — List and extract games from an Arduboy FX flashcart .bin image
(e.g., FX-C-Multi.bin / Whole Enchilada.bin) into .hex or .arduboy packages.
"""

import argparse
import re
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional


@dataclass
class FXSlot:
    index: int
    page: int
    category: int
    next_page: int
    slot_pages: int
    prog_bytes: int
    prog_page: int
    data_page: int
    save_page: int
    title: str
    version: str
    developer: str
    info: str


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


def parse_fx_cart(cart_data: bytes) -> List[FXSlot]:
    slots: List[FXSlot] = []
    page = 0
    seen = set()
    idx = 0

    while page * 256 + 256 <= len(cart_data) and page not in seen:
        seen.add(page)
        h = cart_data[page * 256 : (page + 1) * 256]
        if h[0:7] != b"ARDUBOY":
            break
        cat = h[7]
        next_p = int.from_bytes(h[10:12], "big")
        slot_sz = int.from_bytes(h[12:14], "big")
        prog_sz = h[14] * 128
        prog_p = int.from_bytes(h[15:17], "big")
        data_p = int.from_bytes(h[17:19], "big")
        save_p = int.from_bytes(h[19:21], "big")

        # Title, version, developer, info start at offset 57 (after 32-byte SHA256 at 25..56)
        raw_strs = h[57:].split(b"\x00")
        def dec(i: int) -> str:
            if i < len(raw_strs):
                return raw_strs[i].decode("ascii", errors="replace").strip()
            return ""

        slots.append(FXSlot(
            index=idx,
            page=page,
            category=cat,
            next_page=next_p,
            slot_pages=slot_sz,
            prog_bytes=prog_sz,
            prog_page=prog_p,
            data_page=data_p,
            save_page=save_p,
            title=dec(0),
            version=dec(1),
            developer=dec(2),
            info=dec(3),
        ))
        idx += 1
        if next_p == 0xFFFF or next_p == 0:
            break
        page = next_p

    return slots


def sanitize_filename(name: str) -> str:
    s = re.sub(r"[^a-zA-Z0-9._-]+", "_", name).strip("_")
    return s or "game"


def extract_slot(cart_data: bytes, slot: FXSlot, out_dir: Path) -> Path:
    prog_start = slot.prog_page * 256
    prog_data = cart_data[prog_start : prog_start + slot.prog_bytes]
    hex_str = to_intel_hex(prog_data)

    fx_data: Optional[bytes] = None
    if slot.data_page != 0xFFFF:
        data_start = slot.data_page * 256
        end_page = slot.save_page if (slot.save_page != 0xFFFF and slot.save_page > slot.data_page) else (slot.page + slot.slot_pages)
        data_end = min(end_page * 256, len(cart_data))
        if data_end > data_start:
            fx_data = cart_data[data_start:data_end]

    out_dir.mkdir(parents=True, exist_ok=True)
    stem = sanitize_filename(slot.title)

    if fx_data:
        out_path = out_dir / f"{stem}.arduboy"
        with zipfile.ZipFile(out_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            zf.writestr(f"{stem}.hex", hex_str)
            zf.writestr("fxdata.bin", fx_data)
            zf.writestr("fx_base_page.txt", str(slot.data_page))
        return out_path
    else:
        out_path = out_dir / f"{stem}.hex"
        out_path.write_text(hex_str, encoding="utf-8")
        return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description="List or extract games from an Arduboy FX cart .bin")
    parser.add_argument("cart", type=Path, help="Path to FX flashcart .bin")
    parser.add_argument("--list", action="store_true", help="List all games in the cart")
    parser.add_argument("--search", type=str, default=None, help="Filter games by title substring")
    parser.add_argument("--extract", nargs="+", type=str, default=None, help="Extract games by index or title substring")
    parser.add_argument("-o", "--out-dir", type=Path, default=Path("roms"), help="Output directory")
    args = parser.parse_args()

    cart_data = args.cart.read_bytes()
    slots = parse_fx_cart(cart_data)
    games = [s for s in slots if s.prog_bytes > 0 and s.prog_page != 0xFFFF]

    if args.list or (not args.extract):
        q = args.search.lower() if args.search else None
        count = 0
        for s in games:
            if q and q not in s.title.lower():
                continue
            fx_kb = 0
            if s.data_page != 0xFFFF:
                end_p = s.save_page if (s.save_page != 0xFFFF and s.save_page > s.data_page) else (s.page + s.slot_pages)
                fx_kb = max(0, (end_p - s.data_page) * 256 // 1024)
            fx_tag = f" [FX {fx_kb}KB]" if fx_kb else ""
            print(f"[{s.index:3d}] {s.title:<28} ({s.prog_bytes:5d}B){fx_tag}  by {s.developer}")
            count += 1
        print(f"\nTotal matching games: {count} / {len(games)}")

    if args.extract:
        for spec in args.extract:
            matches = []
            if spec.isdigit():
                idx = int(spec)
                matches = [s for s in games if s.index == idx]
            else:
                low = spec.lower()
                exact = [s for s in games if s.title.lower() == low]
                matches = exact if exact else [s for s in games if low in s.title.lower()]
            if not matches:
                print(f"Warning: no game matched '{spec}'")
                continue
            s = matches[0]
            out = extract_slot(cart_data, s, args.out_dir)
            print(f"Extracted [{s.index}] {s.title} -> {out}")


if __name__ == "__main__":
    main()
