#!/usr/bin/env bash
# Overlay hackios-lynx-27.2 drivers, Mali Metal backend, and upstream patch onto a
# fresh checkout of https://github.com/oosexgang/hakios-xnu-kernel (branch: common, base commit e72c3ed).
#
# Usage: ./scripts/apply-to-hakios.sh /path/to/hakios-xnu-kernel
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET="${1:?Usage: $0 /path/to/hakios-xnu-kernel}"

[ -d "$TARGET/drivers/board" ] || { echo "Not a hakios-xnu-kernel tree: $TARGET" >&2; exit 1; }

echo "Copying Pixel 7a (lynx) kernel drivers..."
cp -v "$HERE"/drivers/board/lynx_*.c "$TARGET/drivers/board/"
cp -v "$HERE"/drivers/iokit/LynxGPU.cpp "$HERE"/drivers/iokit/LynxUSBMux.cpp "$TARGET/drivers/iokit/"

echo "Copying Mali-G710 v10 Metal backend..."
mkdir -p "$TARGET/components/metal/plugin/src/mali"
cp -v "$HERE"/metal/mali/* "$TARGET/components/metal/plugin/src/mali/"

echo "Copying userland shims (TrollStore iOS 27, Metal SIGSEGV guard, CB barrier)..."
cp -v "$HERE"/userland/* "$TARGET/darwin/userland/"

echo "Applying upstream patch (hakios-darwin27-lynx.patch)..."
git -C "$TARGET" apply --check "$HERE/patches/hakios-darwin27-lynx.patch"
git -C "$TARGET" apply "$HERE/patches/hakios-darwin27-lynx.patch"

echo "Done. Build the kernel with kernel/build.sh and pack lynxld with lynxld/build.sh."
