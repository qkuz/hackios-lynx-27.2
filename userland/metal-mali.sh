#!/bin/bash
# Build the Mali-G710 (lynx) Metal plug-in (HakiosMetal.bundle) for iOS 27 on Linux/macOS
# using xnu-clang + Mesa 26.2.6 Panfrost/Bifrost + AIR archives.
#
# Automatically builds Mesa 26.2.6 Panfrost/AIR via components/metal/plugin/tools/mk-pan-ios.sh
# into $XNUDEPS/build/mesa26 unless already built (or MALI_MESA_ROOT is pointed elsewhere).
# Supports both cctools ld64 (arm64e, DARWIN_LLD=0) and LLVM ld64.lld (arm64 + pac_strip, DARWIN_LLD=1).
set -euo pipefail

RN=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=env.sh
source "$RN/userland/env.sh"

M="$IOS_REPO/components/metal/plugin"
if [ "$DARWIN_LLD" = 0 ]; then
	MALI_ARCH=arm64e
	MALI_SFX=-arm64e
else
	MALI_ARCH=arm64
	MALI_SFX=-arm64
fi

MALI_MESA_ROOT="${MALI_MESA_ROOT:-$XNUDEPS/build/mesa26}"
MALI_MESA_OUT="${MALI_MESA_OUT:-$MALI_MESA_ROOT/out-ios$MALI_SFX}"

if [ ! -f "$MALI_MESA_OUT/cflags" ] || [ ! -f "$MALI_MESA_OUT/archives" ]; then
	echo "metal-mali.sh: Mesa 26 Panfrost/AIR archives not found in $MALI_MESA_OUT — running mk-pan-ios.sh..."
	ARCH="$MALI_ARCH" MALI_MESA_ROOT="$MALI_MESA_ROOT" "$M/tools/mk-pan-ios.sh"
fi

OUT_MALI="$M/out/ios-mali-$MALI_ARCH"
mkdir -p "$OUT_MALI/obj" "$OBJ"

MESA_CFLAGS=$(cat "$MALI_MESA_OUT/cflags")
mapfile -t MESA_ARCHIVES < "$MALI_MESA_OUT/archives"

for a in "${MESA_ARCHIVES[@]}"; do
	[ -f "$a" ] || { echo "metal-mali.sh: missing archive $a" >&2; exit 1; }
done

MALI_CACHE_BUILD=$(cat "$M/src/mali/compile_mali.c" "$M/src/mali/compile_mali.h" "$MALI_MESA_OUT/cflags" \
	"${MESA_ARCHIVES[@]}" | sha256sum | cut -c1-24)

echo "  compiling compile_mali.c ($MALI_ARCH, cache key $MALI_CACHE_BUILD)..."
eval xnu-clang "$MESA_CFLAGS" -UHAVE_ENDIAN_H -DAIR_MESA_NEW_NIR -Werror -Wno-unused-command-line-argument \
	-c "$M/src/mali/compile_mali.c" -o "$OUT_MALI/obj/compile_mali.o"

echo "  compiling c_api_mali.cpp ($MALI_ARCH)..."
xnu-clang++ -arch "$MALI_ARCH" -isysroot "$SDK" -miphoneos-version-min=16.0 \
	-std=c++17 -O2 -Wall -Wextra -Werror -I"$M/include" \
	-DHAKIOS_MALI_CACHE_BUILD="\"$MALI_CACHE_BUILD\"" \
	-c "$M/src/mali/c_api_mali.cpp" -o "$OUT_MALI/obj/c_api_mali.o"

echo "  compiling HakiosMetalCA.m and ca_paths.c ($MALI_ARCH)..."
xnu-clang -arch "$MALI_ARCH" -isysroot "$SDK" -O1 -mios-version-min=16.0 \
	-I"$M/include" -I"$M/plugin" -c "$M/plugin/HakiosMetalCA.m" -o "$OBJ/HakiosMetalCA.o"
xnu-clang -arch "$MALI_ARCH" -isysroot "$SDK" -O1 -mios-version-min=16.0 \
	-I"$M/include" -I"$M/plugin" -c "$M/plugin/ca_paths.c" -o "$OBJ/ca_paths.o"

M2V_LEFT=()
for f in open first_problem status formats variant_hook; do
	M2V_LEFT+=("-Wl,-U,_native_bridge_metal_$f")
done

echo "  linking HakiosMetal ($MALI_ARCH)..."
# shellcheck disable=SC2086
$DYN -bundle -framework Foundation -framework IOKit -framework IOSurface -framework Metal -lobjc \
	-o "$OBJ/HakiosMetal" \
	"$OBJ/HakiosMetalCA.o" "$OBJ/ca_paths.o" \
	"$OUT_MALI/obj/c_api_mali.o" "$OUT_MALI/obj/compile_mali.o" \
	"${MESA_ARCHIVES[@]}" -lc++ -lz "${M2V_LEFT[@]}"

pac_strip "$OBJ/HakiosMetal"
"$LDID" -S "$OBJ/HakiosMetal"
cp "$OUT_MALI/obj/compile_mali.o" "$OBJ/compile_mali.o"
cp "$OUT_MALI/obj/c_api_mali.o" "$OBJ/c_api_mali.o"

SIZE=$(stat -c %s "$OBJ/HakiosMetal" 2>/dev/null || stat -f %z "$OBJ/HakiosMetal")
echo "  HakiosMetal: $(file -b "$OBJ/HakiosMetal" | cut -c1-60), $SIZE bytes (cache $MALI_CACHE_BUILD)"
