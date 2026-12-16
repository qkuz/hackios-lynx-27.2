#!/usr/bin/env bash
# Overlay hackios-lynx-27.2 drivers, Mali Metal backend, Mesa 26 Panfrost/AIR build scripts,
# userland shims, and upstream patch onto a fresh checkout of
# https://github.com/oosexgang/hakios-xnu-kernel (branch: common, base commit e72c3ed).
#
# Usage: ./scripts/apply-to-hakios.sh /path/to/hakios-xnu-kernel
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET="${1:?Usage: $0 /path/to/hakios-xnu-kernel}"

[ -d "$TARGET/drivers/board" ] || { echo "Not a hakios-xnu-kernel tree: $TARGET" >&2; exit 1; }

echo "Copying Pixel 7a (lynx) board DTS and kernel drivers..."
mkdir -p "$TARGET/arch/arm64/boot/dts/lynx"
cp -v "$HERE"/dts/lynx/* "$TARGET/arch/arm64/boot/dts/lynx/"
cp -v "$HERE"/drivers/board/lynx_*.c "$TARGET/drivers/board/"
cp -v "$HERE"/drivers/iokit/LynxGPU.cpp "$HERE"/drivers/iokit/LynxUSBMux.cpp "$TARGET/drivers/iokit/"

echo "Copying Mali-G710 v10 Metal backend and Mesa 26 Panfrost/AIR build files..."
mkdir -p "$TARGET/components/metal/plugin/src/mali" "$TARGET/components/metal/tools/mesa/air-mesa26"
cp -v "$HERE"/metal/mali/* "$TARGET/components/metal/plugin/src/mali/"
cp -v "$HERE"/metal/air-mesa26/* "$TARGET/components/metal/tools/mesa/air-mesa26/"
cp -v "$HERE"/metal/mk-pan-ios.sh "$TARGET/components/metal/plugin/tools/mk-pan-ios.sh"
cp -v "$HERE"/metal/patches/mesa26-bi-ra-uber-spill.patch "$TARGET/components/metal/plugin/tools/mesa26-bi-ra-uber-spill.patch"
chmod +x "$TARGET/components/metal/plugin/tools/mk-pan-ios.sh"

echo "Copying userland shims and Mali Metal plug-in builder..."
cp -v "$HERE"/userland/* "$TARGET/darwin/userland/"
chmod +x "$TARGET/darwin/userland/metal-mali.sh"

echo "Applying upstream patch (hakios-darwin27-lynx.patch)..."
git -C "$TARGET" apply --check "$HERE/patches/hakios-darwin27-lynx.patch"
git -C "$TARGET" apply "$HERE/patches/hakios-darwin27-lynx.patch"

echo "Done. Next steps:"
echo "  1. XNU_CLANG_DIR=/usr/lib/llvm-20/bin bash kernel/build.sh"
echo "  2. XNU_CLANG_DIR=/usr/lib/llvm-20/bin bash kernel/lx/build.sh && XNU_CLANG_DIR=/usr/lib/llvm-20/bin bash kernel/build.sh (links ath11k Wi-Fi)"
echo "  3. bash darwin/userland/metal.sh (builds Mesa 26.2.6 Panfrost/AIR + Mali HakiosMetal.bundle)"
echo "  4. lynxld/build.sh (packs the RAM-boot loader)"
