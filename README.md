# Arduboy FX Emulator for Ovobot Xtron Pro

Native **Arduboy / Arduboy FX** emulator for the **Ovobot Xtron Pro** (STM32F412RE @ 84 MHz, 256 KB SRAM, 16 MB external W25Q128 SPI flash) powered by an on-device **AVR8 → ARM Cortex-M4 Thumb-2 JIT recompiler**, authentic graphical **381-game Arduboy FX launcher**, async DMA LCD blitting, PWM buzzer audio, and live screen brightness control.

## Highlights

- **On-Device AVR8 → ARM Thumb-2 JIT (`runtime/avr_jit.c`):**
  - Native Thumb-2 ALU & memory stubs, direct `B.W` forward/backward branch backpatching, 16-bit register-pair fusions (`ADD+ADC`, `SUB+SBC`, `SUBI+SBCI`, `CP+CPC+BR*`, `CPI+CPC+BR*`, `LDD`/`STD`, `LDS`/`STS`, `LDI`, `LSR+ROR`, `ASR+ROR`), shift-by-N fusion, signed/unsigned fused compare-branches, dead-SREG elision, and a fail-safe 2-register (`r0` + `r12`) write-through cache.
  - **100% unmodified Arduboy ROMs:** runs standard Arduboy & Arduboy FX binaries directly with zero ROM patching.
  - Runs standard 2D games at **50–60 FPS**, *Prince of Arabia* at **~36–40 FPS**, and *Catacombs of the Damned* (3D raycaster) at **30 FPS**.
- **Authentic Arduboy FX Graphical Launcher (`xtron/main.cpp`):**
  - Reads all **19 categories** and **381 games** directly from the Xtron Pro's 16 MB W25Q128 SPI flash with full 128×64 pixel-art category covers and game title cards.
  - Safe non-destructive storage (`xtron/fx_store.h`): stores the FX cart strictly in unused 64 KB blocks without touching your existing Xtron Pro MakeCode/Arcade games.
- **Display, Audio & Hardware Polish:**
  - Async **DMA2 Stream 3 (`SPI1_TX`)** LCD blitting for 1× pixel-perfect (`128×64`) mode + exact **4:5 sharp-area pixel-art scaling** (`160×80` `SCALE FULL`).
  - **42 MHz W25Q128 Fast Read (`0x0B`)** + 32-slot (8 KB) FX page cache.
  - Ultra-gentle narrow-pulse 4 MHz PWM audio (`OFF` / `LOW` / `MED` / `HIGH`), 5-level PWM screen brightness (`10`–`100%`), front LEDs off during gameplay (with automatic STM32 `VREFINT` low-battery red LED warning blink when `VDD < 3.22 V`), and toggleable A/B button swap.

## Quick Install (Pre-Built)

1. **Flash the emulator firmware:**
   - Connect your Xtron Pro via USB in bootloader mode (shows up as a USB drive).
   - Copy **`release/arduboy_xtron.uf2`** onto the Xtron Pro USB drive.
2. **Install games onto the Xtron Pro (choose either option):**
   - On the Xtron Pro, press **`III` (MENU)** → select **`USB UPLOAD`**.
   - **Recommended — Per-Game Manager & Curated Top-30 (~2.5 MB, saves ~7.3 MB of flash!):**
     ```bash
     # Install the Top-30 community-rated Arduboy classics (and reclaim old 9.7 MB cart if present):
     python3 tools/manage_games.py install-top30 --clear-cart

     # Manage individual games anytime:
     python3 tools/manage_games.py list
     python3 tools/manage_games.py catalog castle
     python3 tools/manage_games.py add "Castle Boy"
     python3 tools/manage_games.py delete "Chrome Dino"
     ```
     *(You can also delete a standalone game right on the Xtron Pro by long-pressing `<` on its game card!)*
   - **Or install the full 381-game Arduboy FX cart (~9.7 MB):**
     ```bash
     python3 tools/upload_fx_cart.py --dry-run
     python3 tools/upload_fx_cart.py
     ```
     *(On Linux, prefix with `sudo` if `/dev/ttyACM0` requires root permissions.)*
   - Press **`III` (MENU)** on the Xtron Pro when finished — your games appear immediately inside the authentic Arduboy FX category covers!

## Controls

- **Launcher:** `UP` / `DOWN` switch categories · `LEFT` / `RIGHT` browse games · `A` / `B` enter category or launch game · `<` return to category cover · `III` open Settings
- **In-Game:** `D-Pad` + `A` / `B` (default swapped to match physical Arduboy layout) · **Long-press (`~0.6s`) `<` or `III`** opens the Pause / Settings menu (`RESUME`, `VOLUME`, `BRIGHT`, `SCALE`, `SWAP AB`, `HUD`, `EXIT GAME`); short taps are ignored to prevent accidental touches
- **Settings Menu:** `UP` / `DOWN` cycle (wrap around) · `LEFT` / `RIGHT` or `A` / `B` adjust values · Settings and per-game 1 KB Arduboy EEPROM saves are automatically persisted to an unused SPI flash block (`ABFXSAVE`)

## Repository Layout

- `release/arduboy_xtron.uf2` — Pre-built Xtron Pro firmware ready to drag and drop
- `tools/upload_fx_cart.py` — Zero-dependency USB CDC uploader for `roms/fx_cart.bin` (macOS & Linux)
- `roms/` — Arduboy FX cart image (`fx_cart.bin`) and sample `.hex` ROMs
- `xtron_dump/` — Reference Xtron Pro stock dump (`CONFIG.BIN`, `CURRENT.UF2`, `INFO_UF2.TXT`)
- `runtime/` — ATmega32U4 + Arduboy hardware runtime (`arduboy_rt.{h,c}`), fallback interpreter (`avr_interp.{h,c}`), and Thumb-2 JIT (`avr_jit.{h,c}`)
- `xtron/` — Xtron Pro STM32F412 firmware (`main.cpp`, `fx_store.h`, `fat_ro.h`, `usb_cdc.h`, `xtron_cf2.h`, `stm32f412.ld`, `CMakeLists.txt`)
- `third_party/` — `codal-xtron`, `codal-stm32`, `codal-core`

## Building from Source

Requires the Arm GNU Toolchain (`arm-none-eabi-gcc` with `newlib`), `cmake`, `ninja`, and `python3`:

```bash
./build_xtron.sh
```

The built firmware is written to `release/arduboy_xtron.uf2` (and `build/xtron/arduboy_xtron.uf2`).
