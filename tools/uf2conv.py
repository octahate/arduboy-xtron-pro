#!/usr/bin/env python3
"""
uf2conv.py — Minimal Python 3 binary-to-UF2 converter for STM32F4 / Xtron Pro.
UF2 specification: https://github.com/microsoft/uf2
"""

import argparse
import struct
from pathlib import Path

UF2_MAGIC_START0 = 0x0A324655  # "UF2\n"
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END    = 0x0AB16F30
UF2_FLAG_FAMILY  = 0x00002000
STM32F4_FAMILY_ID = 0x57755A57


def convert_to_uf2(bin_data: bytes, base_addr: int, family_id: int) -> bytes:
    chunk_size = 256
    num_blocks = (len(bin_data) + chunk_size - 1) // chunk_size
    out = bytearray()
    flags = UF2_FLAG_FAMILY if family_id else 0

    for block_no in range(num_blocks):
        chunk = bin_data[block_no * chunk_size : (block_no + 1) * chunk_size]
        padded = chunk + b"\x00" * (476 - len(chunk))
        header = struct.pack(
            "<IIIIIIII",
            UF2_MAGIC_START0,
            UF2_MAGIC_START1,
            flags,
            base_addr + block_no * chunk_size,
            chunk_size,
            block_no,
            num_blocks,
            family_id,
        )
        footer = struct.pack("<I", UF2_MAGIC_END)
        out.extend(header)
        out.extend(padded)
        out.extend(footer)

    return bytes(out)


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert .bin firmware to .uf2 for Xtron Pro")
    parser.add_argument("input", type=Path, help="Input .bin file")
    parser.add_argument("-o", "--output", type=Path, required=True, help="Output .uf2 file")
    parser.add_argument("-b", "--base", type=lambda x: int(x, 0), default=0x08010000, help="Base flash address")
    parser.add_argument("-f", "--family", type=lambda x: int(x, 0), default=STM32F4_FAMILY_ID, help="UF2 family ID")
    args = parser.parse_args()

    data = args.input.read_bytes()
    uf2 = convert_to_uf2(data, args.base, args.family)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(uf2)
    print(f"Wrote {args.output} ({len(uf2)} bytes, {len(uf2) // 512} UF2 blocks, base=0x{args.base:08x})")


if __name__ == "__main__":
    main()
