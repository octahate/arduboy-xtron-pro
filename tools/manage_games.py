#!/usr/bin/env python3
"""
manage_games.py — Per-game Arduboy FX manager for Ovobot Xtron Pro (W25Q128 16 MB).

Instead of storing the full 9.7 MB (157-block) fx_cart.bin on your Xtron Pro,
this tool installs/removes individual standalone games (ABFXGAME) while keeping
the authentic Arduboy FX category covers & 128x64 title cards!

Commands:
  python3 tools/manage_games.py list
  python3 tools/manage_games.py catalog [search]
  python3 tools/manage_games.py clear-cart
  python3 tools/manage_games.py install-top30 [--clear-cart]
  python3 tools/manage_games.py add "Prince of Arabia"
  python3 tools/manage_games.py add roms/Flappy_Ball.hex --cat 4
  python3 tools/manage_games.py delete "Flappy Ball"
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

CHUNK_MAX = 253 * 256  # 64,768 bytes per 64 KB Ovobot FTL block

TOP30_COMMUNITY = [
    "Prince of Arabia",
    "Catacombs Of The Damned",
    "Virus LQP-79",
    "Castle Boy",
    "Mystic Balloon",
    "Lode Runner",
    "Choplifter",
    "Manic Miner FX",
    "Hopper",
    "Space Cab",
    "Squario",
    "Shadow Runner",
    "Kong II",
    "MicroCity",
    "MicroTD",
    "Circuit Dude",
    "2048",
    "Curse of Astarok",
    "ArduRacer",
    "Arduventure",
    "Dark and Under",
    "1Bit Rogue",
    "Mini Rogue",
    "Evade 2",
    "Sirene",
    "MicroTank",
    "18-Hole Mini Golf",
    "ArduBreakout",
    "Flappy Ball",
    "Chrome Dino",
]

CAT_NAMES = {
    1: "Action", 2: "Adventure", 3: "Arcade", 4: "Runner", 5: "Game And Watch",
    6: "Platformer", 7: "Strategy", 8: "Puzzle", 9: "Skill", 10: "Tabletop",
    11: "Racing", 12: "RPG", 13: "Shooter", 14: "Sports", 15: "Multiplayer",
    16: "Memes", 17: "Music", 18: "Application", 19: "Tools",
}


def find_xtron_port() -> str:
    cands = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/cu.usbmodem*"))
    for p in cands:
        return p
    raise SystemExit(
        "No Xtron Pro USB serial port (/dev/ttyACM* or /dev/cu.usbmodem*) found.\n"
        "Plug in your Xtron Pro and open Settings -> USB UPLOAD!"
    )


def open_raw_serial(port: str) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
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


def read_exact(fd: int, n: int, timeout: float = 10.0) -> bytes:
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
        n = os.write(fd, view[sent : sent + 63])
        if n > 0:
            sent += n
            termios.tcdrain(fd)


def parse_intel_hex(path: Path) -> bytes:
    mem = bytearray([0xFF] * 32768)
    max_addr = 0
    for line in path.read_text(encoding="ascii", errors="ignore").splitlines():
        line = line.strip()
        if not line.startswith(":"):
            continue
        cnt = int(line[1:3], 16)
        addr = int(line[3:7], 16)
        rtype = int(line[7:9], 16)
        if rtype == 0:
            for i in range(cnt):
                if addr + i < len(mem):
                    mem[addr + i] = int(line[9 + i * 2 : 11 + i * 2], 16)
            if addr + cnt > max_addr:
                max_addr = addr + cnt
        elif rtype == 1:
            break
    size = ((max_addr + 127) // 128) * 128
    return bytes(mem[: min(size, 32768)])


def load_cart_catalog(cart_path: Path) -> list:
    cart = cart_path.read_bytes()
    page = 0
    seen = set()
    games = []
    while page not in seen and (page + 1) * 256 <= len(cart):
        seen.add(page)
        h = cart[page * 256 : page * 256 + 256]
        if h[:7] != b"ARDUBOY":
            break
        cat = h[7]
        next_p = struct.unpack_from(">H", h, 10)[0]
        prog_bytes = h[14] * 128
        prog_p = struct.unpack_from(">H", h, 15)[0]
        data_p = struct.unpack_from(">H", h, 17)[0]
        title = h[57:].split(b"\x00")[0].decode("ascii", "ignore").strip()
        if cat > 0 and prog_bytes > 0:
            card = cart[(page + 1) * 256 : (page + 1) * 256 + 1024]
            prog = cart[prog_p * 256 : prog_p * 256 + prog_bytes]
            data = b""
            fx_base = 0
            if data_p != 0xFFFF and next_p != 0xFFFF and next_p > data_p:
                data = cart[data_p * 256 : next_p * 256]
                fx_base = data_p * 256
            gid = zlib.crc32(title.encode("ascii", "ignore")) & 0xFFFFFFFF
            if gid == 0:
                gid = 1
            games.append({
                "game_id": gid,
                "category": cat,
                "title": title,
                "card": card,
                "prog": prog,
                "orig_prog_page": prog_p,
                "data": data,
                "fx_orig_base": fx_base,
            })
        if next_p == 0xFFFF or next_p == 0 or next_p == page:
            break
        page = next_p
    return games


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


def list_installed(fd: int) -> list:
    write_all(fd, b"L")
    hdr = read_exact(fd, 4, timeout=5.0)
    if hdr[:2] != b"OK":
        raise RuntimeError(f"Unexpected LIST reply: {hdr!r}")
    cnt = struct.unpack_from("<H", hdr, 2)[0]
    out = []
    for _ in range(cnt):
        rec = read_exact(fd, 32, timeout=5.0)
        gid, cat, parts, pb = struct.unpack_from("<IBBH", rec, 0)
        title = rec[8:32].split(b"\x00")[0].decode("ascii", "ignore")
        out.append({"game_id": gid, "category": cat, "parts": parts, "prog_bytes": pb, "title": title})
    return out


def clear_cart(fd: int) -> int:
    write_all(fd, b"C")
    resp = read_exact(fd, 4, timeout=60.0)
    if resp[:2] != b"OK":
        raise RuntimeError(f"CLEAR CART failed: {resp!r}")
    return struct.unpack_from("<H", resp, 2)[0]


def delete_game(fd: int, game_id: int) -> int:
    write_all(fd, b"D" + struct.pack("<I", game_id))
    resp = read_exact(fd, 4, timeout=30.0)
    if resp[:2] != b"OK":
        raise RuntimeError(f"DELETE failed: {resp!r}")
    return struct.unpack_from("<H", resp, 2)[0]


def upload_game(fd: int, g: dict) -> int:
    payload = g["card"] + g["prog"] + g["data"]
    part_cnt = (len(payload) + CHUNK_MAX - 1) // CHUNK_MAX
    title_b = g["title"].encode("ascii", "ignore")[:23]
    title_b = title_b + b"\x00" * (24 - len(title_b))

    for pi in range(part_cnt):
        part = payload[pi * CHUNK_MAX : (pi + 1) * CHUNK_MAX]
        crc = zlib.crc32(part) & 0xFFFFFFFF
        hdr = struct.pack(
            "<8sIBBBBHHIIII24s",
            b"ABFXGAME",
            g["game_id"],
            g["category"],
            pi,
            part_cnt,
            0,
            len(g["prog"]),
            g["orig_prog_page"],
            len(g["data"]),
            g["fx_orig_base"],
            len(part),
            crc,
            title_b,
        )
        assert len(hdr) == 60
        write_all(fd, b"G" + hdr)
        ack = read_exact(fd, 1, timeout=5.0)
        if ack != b"A":
            raise RuntimeError(f"Missing header ACK for {g['title']}: {ack!r}")
        for off in range(0, len(part), 2048):
            write_all(fd, part[off : off + 2048])
            sack = read_exact(fd, 1, timeout=5.0)
            if sack != b"A":
                raise RuntimeError(f"Missing sub-packet ACK at {off}: {sack!r}")
        resp = read_exact(fd, 4, timeout=15.0)
        if resp[:2] != b"OK":
            raise RuntimeError(f"Write failed for {g['title']} part {pi}: err={resp[2]}")
    return part_cnt


def main() -> None:
    ap = argparse.ArgumentParser(description="Per-game Arduboy manager for Ovobot Xtron Pro")
    ap.add_argument("--cart", default="roms/fx_cart.bin", help="Local fx_cart.bin source catalog")
    ap.add_argument("--port", default=None, help="Serial port override")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="List installed standalone games and free space on Xtron Pro")
    p_cat = sub.add_parser("catalog", help="Search games available in local roms/fx_cart.bin")
    p_cat.add_argument("query", nargs="?", default="", help="Optional title substring filter")

    sub.add_parser("clear-cart", help="Safely remove legacy 9.7 MB ABFXCART to reclaim ~10 MB")

    p_top = sub.add_parser("install-top30", help="Install the curated Top-30 community-rated Arduboy games (~2.5 MB)")
    p_top.add_argument("--clear-cart", action="store_true", help="Also reclaim old 9.7 MB ABFXCART first")

    p_add = sub.add_parser("add", help="Install one game by title from fx_cart.bin or from a .hex file")
    p_add.add_argument("target", help="Game title (from fx_cart.bin) or path to a .hex file")
    p_add.add_argument("--cat", type=int, default=1, help="Category ID (1..19) when adding a raw .hex")

    p_del = sub.add_parser("delete", help="Delete one installed game from Xtron Pro by title or ID")
    p_del.add_argument("target", help="Game title (substring) or hex game_id")

    args = ap.parse_args()

    if args.cmd == "catalog":
        games = load_cart_catalog(Path(args.cart))
        q = args.query.lower()
        shown = 0
        for g in games:
            if q and q not in g["title"].lower():
                continue
            blks = (len(g["card"]) + len(g["prog"]) + len(g["data"]) + CHUNK_MAX - 1) // CHUNK_MAX
            cname = CAT_NAMES.get(g["category"], str(g["category"]))
            print(f"  [{cname:14s}] {blks:2d} blk ({blks*64:4d} KB)  {g['title']}")
            shown += 1
        print(f"Matched {shown} / {len(games)} games in {args.cart}.")
        return

    port = args.port or find_xtron_port()
    print(f"Connecting to Xtron Pro on {port}...")
    fd = open_raw_serial(port)
    try:
        info = query_info(fd)
        if args.cmd == "list":
            installed = list_installed(fd)
            tot_blks = sum(g["parts"] for g in installed)
            print(f"Free blocks    : {info['free_blocks']} ({info['free_blocks']*64/1024:.2f} MB)")
            print(f"Legacy FX cart : {info['fx_blocks']} blocks ({info['fx_blocks']*64/1024:.2f} MB)")
            print(f"Xtron games    : {info['xtron_blocks']} blocks ({info['xtron_blocks']*64/1024:.2f} MB)")
            print(f"Standalone     : {len(installed)} games, {tot_blks} blocks ({tot_blks*64/1024:.2f} MB)")
            for g in installed:
                cname = CAT_NAMES.get(g["category"], str(g["category"]))
                print(f"  0x{g['game_id']:08X}  [{cname:14s}] {g['parts']:2d} blk  {g['title']}")
            return

        if args.cmd == "clear-cart":
            print(f"Clearing {info['fx_blocks']} legacy ABFXCART blocks (preserving Xtron games & saves)...")
            freed = clear_cart(fd)
            info2 = query_info(fd)
            print(f"Freed {freed} blocks ({freed*64/1024:.2f} MB)! Now {info2['free_blocks']} free blocks ({info2['free_blocks']*64/1024:.2f} MB).")
            return

        if args.cmd == "delete":
            installed = list_installed(fd)
            q = args.target.lower()
            matches = [g for g in installed if q in g["title"].lower() or f"{g['game_id']:08x}" == q.removeprefix("0x")]
            if not matches:
                raise SystemExit(f"No installed game matched '{args.target}'. Run 'list' to see installed games.")
            if len(matches) > 1:
                print("Multiple matches — be more specific:")
                for m in matches:
                    print(f"  0x{m['game_id']:08X}  {m['title']}")
                raise SystemExit(1)
            g = matches[0]
            freed = delete_game(fd, g["game_id"])
            print(f"Deleted '{g['title']}' — freed {freed} block(s) ({freed*64} KB)!")
            return

        if args.cmd == "add":
            p = Path(args.target)
            if p.exists() and p.suffix.lower() == ".hex":
                prog = parse_intel_hex(p)
                title = p.stem.replace("_", " ")[:23]
                gid = zlib.crc32(title.encode("ascii", "ignore")) & 0xFFFFFFFF or 1
                g = {
                    "game_id": gid, "category": args.cat, "title": title,
                    "card": bytes(1024), "prog": prog, "orig_prog_page": gid & 0xFFFF,
                    "data": b"", "fx_orig_base": 0,
                }
            else:
                catalog = load_cart_catalog(Path(args.cart))
                q = args.target.lower()
                exact = [x for x in catalog if x["title"].lower() == q]
                matches = exact or [x for x in catalog if q in x["title"].lower()]
                if not matches:
                    raise SystemExit(f"Game '{args.target}' not found in {args.cart}.")
                if len(matches) > 1:
                    print("Multiple matches — pass an exact title:")
                    for m in matches[:15]:
                        print(f"  {m['title']}")
                    raise SystemExit(1)
                g = matches[0]
            # Replace if already installed
            installed = {x["game_id"] for x in list_installed(fd)}
            if g["game_id"] in installed:
                delete_game(fd, g["game_id"])
            blks = upload_game(fd, g)
            print(f"Installed '{g['title']}' ({blks} block(s), {blks*64} KB)!")
            return

        if args.cmd == "install-top30":
            if args.clear_cart and info["fx_blocks"] > 0:
                print(f"Reclaiming {info['fx_blocks']} legacy ABFXCART blocks first...")
                freed = clear_cart(fd)
                print(f"Freed {freed} blocks ({freed*64/1024:.2f} MB)!")
            catalog = {g["title"]: g for g in load_cart_catalog(Path(args.cart))}
            installed = {x["game_id"] for x in list_installed(fd)}
            t0 = time.monotonic()
            done_blks = 0
            for idx, title in enumerate(TOP30_COMMUNITY, 1):
                g = catalog[title]
                if g["game_id"] in installed:
                    print(f"[{idx:2d}/30] Already installed: {title}")
                    continue
                blks = upload_game(fd, g)
                done_blks += blks
                print(f"[{idx:2d}/30] Installed {title:26s} ({blks:2d} blk, {blks*64:3d} KB)")
            write_all(fd, b"V")
            v = read_exact(fd, 6, timeout=10.0)
            info2 = query_info(fd)
            dt = time.monotonic() - t0
            print(f"\nDone in {dt:.1f}s! Installed {done_blks} new blocks. Free space remaining: {info2['free_blocks']} blocks ({info2['free_blocks']*64/1024:.2f} MB).")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
