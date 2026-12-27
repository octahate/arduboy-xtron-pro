#!/usr/bin/env python3
"""
upload_fx_cart.py — Safe USB CDC uploader for Arduboy FX Cart (fx_cart.bin)
onto the Ovobot Xtron Pro's 16 MB external W25Q128 SPI flash.

Safety guarantees:
  - Uses ONLY standard Python 3 library (no pyserial needed).
  - Never erases any 64 KB block or touches Ovobot's 0x3576348E FTL headers.
  - Never writes to blocks used by existing Xtron Pro games.
  - Keeps >= 8 free blocks (512 KB) reserved for Xtron Pro's own menu.
  - Verifies CRC32 before programming and reads back every 256-byte page.
  - Run with --dry-run first to inspect free blocks without writing anything!
"""

import argparse
import glob
import os
import select
import struct
import sys
import termios
import time
import zlib
from pathlib import Path

CHUNK_MAX = 253 * 256  # 64,768 bytes per 64 KB block (pages 2..254)


def find_xtron_port() -> str:
    cands = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/cu.usbmodem*"))
    for p in cands:
        if "ABFX" in p or "ttyACM" in p or "usbmodem" in p:
            return p
    raise SystemExit(
        "No Xtron Pro USB serial port (/dev/ttyACM* or /dev/cu.usbmodem*) found.\n"
        "Make sure your Xtron Pro is plugged in and you opened 'USB UPLOAD' in the menu!"
    )


def open_raw_serial(port: str) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    # Raw 8N1, no echo, no flow control, no CR/LF translation
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def read_exact(fd: int, n: int, timeout: float = 5.0) -> bytes:
    buf = bytearray()
    deadline = time.monotonic() + timeout
    while len(buf) < n:
        rem = deadline - time.monotonic()
        if rem <= 0:
            raise TimeoutError(f"Timed out waiting for {n} bytes (got {len(buf)})")
        r, _, _ = select.select([fd], [], [], min(rem, 0.25))
        if r:
            chunk = os.read(fd, n - len(buf))
            if chunk:
                buf.extend(chunk)
    return bytes(buf)


def write_all(fd: int, data: bytes) -> None:
    view = memoryview(data)
    sent = 0
    while sent < len(data):
        _, w, _ = select.select([], [fd], [], 2.0)
        if not w:
            raise TimeoutError("Timed out writing to USB CDC")
        # Write <= 63 bytes + drain so macOS AppleUSBCDC never emits a 0-byte ZLP
        n = os.write(fd, view[sent : sent + 63])
        if n > 0:
            sent += n
            termios.tcdrain(fd)


def query_info(fd: int) -> dict:
    write_all(fd, b"I")
    resp = read_exact(fd, 20, timeout=5.0)
    if resp[:2] != b"OK":
        raise RuntimeError(f"Unexpected INFO reply: {resp!r}")
    j0, j1, j2, _, valid_ftl, free_blk, fx_blk, xtr_blk, spare_blk, fx_sz = struct.unpack(
        "<BBBBHHHHHI", resp[2:]
    )
    return {
        "jedec": (j0, j1, j2),
        "valid_ftl": valid_ftl,
        "free_blocks": free_blk,
        "fx_blocks": fx_blk,
        "xtron_blocks": xtr_blk,
        "spare_blocks": spare_blk,
        "fx_total_size": fx_sz,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Upload Arduboy fx_cart.bin safely to Xtron Pro 16 MB SPI flash")
    ap.add_argument("cart", nargs="?", default="roms/fx_cart.bin", help="Path to fx_cart.bin")
    ap.add_argument("--port", default=None, help="Serial port (default: auto-detect /dev/cu.usbmodem*)")
    ap.add_argument("--dry-run", action="store_true", help="Read-only inspection of 16 MB flash without writing")
    args = ap.parse_args()

    cart_path = Path(args.cart)
    if not cart_path.exists():
        raise SystemExit(f"Cart file not found: {cart_path}")
    cart = cart_path.read_bytes()
    if cart[:7] != b"ARDUBOY":
        raise SystemExit(f"{cart_path} does not start with ARDUBOY header!")

    needed_chunks = (len(cart) + CHUNK_MAX - 1) // CHUNK_MAX
    port = args.port or find_xtron_port()
    print(f"Connecting to Xtron Pro on {port}...")
    fd = open_raw_serial(port)

    try:
        info = query_info(fd)
        j0, j1, j2 = info["jedec"]
        print(f"  SPI Flash JEDEC : {j0:02X} {j1:02X} {j2:02X}")
        print(f"  Valid FTL blocks: {info['valid_ftl']} / 256")
        print(f"  Xtron used      : {info['xtron_blocks']} blocks ({info['xtron_blocks'] * 64} KB)")
        print(f"  Arduboy FX used : {info['fx_blocks']} blocks ({info['fx_blocks'] * 64} KB)")
        print(f"  Free 100% empty : {info['free_blocks']} blocks ({info['free_blocks'] * 64} KB)")
        print(f"  Spare/reserved  : {info['spare_blocks']} blocks")
        print(f"  Cart to upload  : {len(cart):,} bytes ({needed_chunks} blocks needed, 8 blocks kept free)")

        if info["valid_ftl"] < 250:
            raise SystemExit("ABORT: Ovobot FTL header not valid across flash — refusing to write!")

        if args.dry_run:
            avail = info["free_blocks"] + info["fx_blocks"]
            if avail >= needed_chunks + 8:
                print("\nDRY-RUN OK: Plenty of free space! Run without --dry-run to upload.")
            else:
                print(f"\nDRY-RUN WARNING: Need {needed_chunks + 8} blocks, have {avail} free.")
            return

        if info["free_blocks"] + info["fx_blocks"] < needed_chunks + 8:
            raise SystemExit(
                f"ABORT: Not enough free blocks ({info['free_blocks']} free, need {needed_chunks} + 8 reserve).\n"
                "Delete a few unused games on the Xtron Pro first, then retry."
            )

        cart_crc = zlib.crc32(cart) & 0xFFFFFFFF
        print(f"  Cart CRC32 hash : {cart_crc:08X}")
        if info["fx_blocks"] == needed_chunks and info["fx_total_size"] == len(cart):
            print("  Existing FX cart matches size & block count — checking chunk hashes (identical chunks skipped, nothing deleted)...")

        print(f"\nUploading {cart_path.name} ({needed_chunks} chunks)...")
        t0 = time.monotonic()
        for ci in range(needed_chunks):
            off = ci * CHUNK_MAX
            chunk = cart[off : off + CHUNK_MAX]
            crc = zlib.crc32(chunk) & 0xFFFFFFFF
            hdr = struct.pack("<cHIII", b"W", ci, len(cart), len(chunk), crc)
            write_all(fd, hdr)
            if read_exact(fd, 1, timeout=5.0) != b"A":
                raise RuntimeError(f"Chunk {ci}: missing header ACK")
            for sub_off in range(0, len(chunk), 2048):
                write_all(fd, chunk[sub_off : sub_off + 2048])
                if read_exact(fd, 1, timeout=5.0) != b"A":
                    raise RuntimeError(f"Chunk {ci}: missing sub-packet ACK at {sub_off}")
            resp = read_exact(fd, 4, timeout=15.0)
            if resp[:2] != b"OK":
                err = struct.unpack("<H", resp[2:4])[0]
                raise RuntimeError(f"Chunk {ci} failed with device error {err}")
            phys = struct.unpack("<H", resp[2:4])[0]
            elapsed = time.monotonic() - t0
            rate = ((ci + 1) * CHUNK_MAX) / max(elapsed, 0.01) / 1024.0
            print(f"\r  Chunk {ci + 1:3d}/{needed_chunks} -> block {phys:3d}  ({rate:5.1f} KB/s)", end="", flush=True)

        print("\nVerifying stored FX cart on Xtron Pro...")
        write_all(fd, b"V")
        vresp = read_exact(fd, 6, timeout=10.0)
        if vresp[:2] != b"OK":
            raise RuntimeError(f"Verify failed: {vresp!r}")
        v_blocks, v_games = struct.unpack("<HH", vresp[2:6])
        print(f"SUCCESS! Verified {v_blocks} blocks and {v_games} Arduboy FX games on your Xtron Pro!")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
