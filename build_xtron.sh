#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

if [ ! -d third_party/codal-xtron/inc ]; then
    echo "==> Initializing CODAL submodules..."
    git submodule update --init --recursive
fi

# Apply GCC 15 compatibility patches to CODAL submodules if not yet applied
git -C third_party/codal-core apply --check "$PWD/xtron/patches/codal-core.patch" 2>/dev/null \
    && git -C third_party/codal-core apply "$PWD/xtron/patches/codal-core.patch" || true
git -C third_party/codal-stm32 apply --check "$PWD/xtron/patches/codal-stm32.patch" 2>/dev/null \
    && git -C third_party/codal-stm32 apply "$PWD/xtron/patches/codal-stm32.patch" || true

echo "==> Configuring CMake for Xtron Pro (STM32F412)..."
cmake -S xtron -B build/xtron -G Ninja -DCMAKE_TOOLCHAIN_FILE="$PWD/xtron/toolchain-arm.cmake"

echo "==> Building firmware & UF2..."
cmake --build build/xtron

mkdir -p release
cp build/xtron/arduboy_xtron.uf2 release/arduboy_xtron.uf2

echo ""
echo "Done! Drag and drop release/arduboy_xtron.uf2 onto your Xtron Pro USB drive."
