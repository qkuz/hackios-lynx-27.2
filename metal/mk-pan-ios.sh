#!/bin/bash
# Cross-build Mesa 26.2.6's Panfrost/Bifrost/Valhall shader compiler + AIR frontend
# static archives for iOS (arm64e with cctools ld64, or arm64 with ld64.lld).
#
# Usage:
#   [ARCH=arm64e|arm64] [MALI_MESA_ROOT=DIR] [MALI_MESA_TARBALL=FILE] \
#       components/metal/plugin/tools/mk-pan-ios.sh
#
# Output:
#   $MALI_MESA_ROOT/out-ios-$ARCH/archives   (13 static .a archives)
#   $MALI_MESA_ROOT/out-ios-$ARCH/cflags     (compiler flags for compile_mali.c)
set -euo pipefail

IOS_REPO=$(cd "$(dirname "$(readlink -f "$0")")/../../../.." && pwd)
# shellcheck source=../../../../darwin/userland/env.sh
source "$IOS_REPO/darwin/userland/env.sh"

# Match metal-mali.sh / env.sh linker architecture unless explicitly overridden.
if [ -z "${ARCH:-}" ]; then
	if [ "${DARWIN_LLD:-0}" = 0 ]; then
		ARCH=arm64e
	else
		ARCH=arm64
	fi
fi
case "$ARCH" in
	arm64)  SFX=-arm64 ;;
	arm64e) SFX=-arm64e ;;
	*) echo "mk-pan-ios.sh: ARCH=$ARCH: expected arm64 or arm64e" >&2; exit 1 ;;
esac

VERSION=${MESA_VERSION:-26.2.6}
SHA256=b9436b3e1a8be76fbd4823dc884f90596ab7c6ac5e1867a305e66ffccfb31a92
B=${MALI_MESA_ROOT:-$XNUDEPS/build/mesa26}
CC=$XNUDEPS/host/bin/xnu-clang
CXX=$XNUDEPS/host/bin/xnu-clang++
AIR_SRC=${AIR_SRC:-$IOS_REPO/components/metal/tools/mesa/air-mesa26}
AIR_PATCH=$IOS_REPO/components/metal/tools/mesa/air-frontend.patch
BUILD=build-ios$SFX
OUT=out-ios$SFX
CROSS=cross-ios$SFX.ini

[ -d "$AIR_SRC" ] || { echo "mk-pan-ios.sh: missing AIR frontend at $AIR_SRC" >&2; exit 1; }
[ -f "$AIR_PATCH" ] || { echo "mk-pan-ios.sh: missing $AIR_PATCH" >&2; exit 1; }
[ -x "$CC" ] || { echo "mk-pan-ios.sh: missing $CC (run kernel/build.sh first)" >&2; exit 1; }

# Locate LLVM binutils (prefer PATH, fall back to XNU_CLANG_DIR / llvm-20 / llvm-18).
find_tool() {
	local t=$1
	if command -v "$t" >/dev/null 2>&1; then
		command -v "$t"
		return 0
	fi
	for d in "${XNU_CLANG_DIR:-}" /usr/lib/llvm-20/bin /usr/lib/llvm-19/bin /usr/lib/llvm-18/bin "$THEOS/toolchain/linux/iphone/bin"; do
		if [ -n "$d" ] && [ -x "$d/$t" ]; then
			echo "$d/$t"
			return 0
		fi
	done
	echo "mk-pan-ios.sh: required tool '$t' not found" >&2
	return 1
}

LLVM_AR=$(find_tool llvm-ar)
LLVM_RANLIB=$(find_tool llvm-ranlib)
LLVM_STRIP=$(find_tool llvm-strip)

mkdir -p "$B/$OUT"
cd "$B"

# Ensure meson >= 1.4.0, ninja, mako, pyyaml, packaging are available (private venv if missing/too old).
need_venv=0
for mod in mako yaml packaging; do
	python3 -c "import $mod" >/dev/null 2>&1 || need_venv=1
done
if ! command -v meson >/dev/null 2>&1 || ! python3 -c '
import subprocess, sys
v = tuple(int(x) for x in subprocess.check_output(["meson", "--version"], text=True).strip().split(".")[:2])
sys.exit(0 if v >= (1, 4) else 1)
' >/dev/null 2>&1; then
	need_venv=1
fi
command -v ninja >/dev/null 2>&1 || need_venv=1
if [ "$need_venv" = 1 ]; then
	if [ ! -x "$B/venv/bin/meson" ] || [ ! -x "$B/venv/bin/ninja" ]; then
		echo "mk-pan-ios.sh: creating private Python venv for meson >= 1.4 / ninja / mako..."
		if ! python3 -m venv "$B/venv"; then
			echo "mk-pan-ios.sh: failed to create Python venv (on Ubuntu/Debian: sudo apt install python3-venv)" >&2
			rm -rf "$B/venv"
			exit 1
		fi
		"$B/venv/bin/pip" -q install --upgrade pip
		"$B/venv/bin/pip" -q install "meson>=1.4.0" ninja mako pyyaml packaging
	fi
	export PATH="$B/venv/bin:$PATH"
fi

if [ ! -f "mesa-$VERSION.tar.xz" ]; then
	if [ -n "${MALI_MESA_TARBALL:-}" ] && [ -f "$MALI_MESA_TARBALL" ]; then
		cp "$MALI_MESA_TARBALL" "mesa-$VERSION.tar.xz"
	else
		echo "mk-pan-ios.sh: downloading mesa-$VERSION.tar.xz..."
		curl -sL --fail -o "mesa-$VERSION.tar.xz.part" "https://archive.mesa3d.org/mesa-$VERSION.tar.xz"
		mv "mesa-$VERSION.tar.xz.part" "mesa-$VERSION.tar.xz"
	fi
fi
if [ "$VERSION" = "26.2.6" ]; then
	echo "$SHA256  mesa-$VERSION.tar.xz" | sha256sum -c --quiet
fi
[ -d "mesa-$VERSION" ] || tar xJf "mesa-$VERSION.tar.xz"

# Panfrost's OpenCL precompiler (src/panfrost/clc) executes a host tool against panfrost's libraries,
# which does not apply to a cross-compiled shader-compiler-only build.
python3 - "mesa-$VERSION/src/panfrost/meson.build" <<'PY'
import sys
p = sys.argv[1]
s = open(p).read()
s = s.replace(
    "if with_gallium_panfrost or with_panfrost_vk or with_tools.contains('panfrost')\n  subdir('clc')",
    "if with_gallium_panfrost or with_panfrost_vk\n  subdir('clc')",
)
open(p, 'w').write(s)
PY

# Install the Mesa 26 AIR frontend (with air_stitch.c) into mesa-$VERSION/src/compiler/air.
rm -rf "mesa-$VERSION/src/compiler/air"
cp -r "$AIR_SRC" "mesa-$VERSION/src/compiler/air"
grep -q "subdir('air')" "mesa-$VERSION/src/compiler/meson.build" || \
	patch -s -d "mesa-$VERSION" -p1 < "$AIR_PATCH"

# Batch LCRA spilling for huge CoreAnimation uber shaders (>8192 SSA nodes):
# without this patch, bi_spill_ssa + 1-node-at-a-time LCRA stalls backboardd on A3Xghfc.
BI_RA_PATCH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/mesa26-bi-ra-uber-spill.patch"
if [ -f "$BI_RA_PATCH" ] && ! grep -q "bi_choose_spill_nodes" "mesa-$VERSION/src/panfrost/compiler/bifrost/bi_ra.c"; then
	echo "mk-pan-ios.sh: patching Bifrost bi_ra.c for huge uber shaders..."
	patch -s -d "mesa-$VERSION" -p1 < "$BI_RA_PATCH"
fi

cat > "$CROSS" <<INI
[binaries]
c = ['$CC', '-arch', '$ARCH', '-isysroot', '$SDK', '-miphoneos-version-min=16.0']
cpp = ['$CXX', '-arch', '$ARCH', '-isysroot', '$SDK', '-miphoneos-version-min=16.0', '-fuse-cxa-atexit']
objc = ['$CC', '-arch', '$ARCH', '-isysroot', '$SDK']
ar = '$LLVM_AR'
ranlib = '$LLVM_RANLIB'
strip = '$LLVM_STRIP'
pkg-config = 'false'

[host_machine]
system = 'darwin'
subsystem = 'ios'
cpu_family = 'aarch64'
cpu = 'arm64'
endian = 'little'

[properties]
needs_exe_wrapper = true
INI

if [ ! -f "$BUILD/build.ninja" ]; then
	echo "mk-pan-ios.sh: configuring Mesa $VERSION ($ARCH)..."
	meson setup "$BUILD" "mesa-$VERSION" --cross-file "$CROSS" --wrap-mode=nofallback \
		--buildtype=release -Db_ndebug=true -Dplatforms= -Dgallium-drivers=softpipe -Dvulkan-drivers= \
		-Dglx=disabled -Degl=disabled -Dgbm=disabled -Dllvm=disabled -Dopengl=true -Dgles1=disabled \
		-Dgles2=enabled -Dzstd=disabled -Dexpat=disabled -Dvalgrind=disabled -Dlibunwind=disabled \
		-Dglvnd=disabled -Dvideo-codecs= -Dlmsensors=disabled -Dbuild-tests=false -Dshader-cache=disabled \
		-Dxmlconfig=disabled -Dtools=panfrost > "meson-ios$SFX.log" 2>&1 || {
			tail -40 "meson-ios$SFX.log" >&2
			exit 1
		}
fi

LIBS=(
	src/compiler/air/libair.a
	src/panfrost/compiler/libpanfrost_compiler.a
	src/panfrost/compiler/bifrost/libpanfrost_bifrost.a
	src/panfrost/compiler/bifrost/libpanfrost_bifrost_disasm.a
	src/panfrost/compiler/bifrost/valhall/libpanfrost_valhall_disasm.a
	src/panfrost/compiler/midgard/libpanfrost_midgard.a
	src/panfrost/compiler/midgard/libpanfrost_midgard_disasm.a
	src/panfrost/model/libpanfrost_model_lib.a
	src/compiler/nir/libnir.a
	src/compiler/libcompiler.a
	src/util/libmesa_util.a
	src/util/blake3/libblake3.a
	src/c11/impl/libmesa_util_c11.a
)

echo "mk-pan-ios.sh: building ${#LIBS[@]} Panfrost/Bifrost/AIR archives for $ARCH..."
ninja -C "$BUILD" "${LIBS[@]}" > "ninja-ios$SFX.log" 2>&1 || {
	grep -A20 FAILED "ninja-ios$SFX.log" | head -40 >&2 || tail -40 "ninja-ios$SFX.log" >&2
	exit 1
}

: > "$OUT/archives"
for l in "${LIBS[@]}"; do
	echo "$B/$BUILD/$l" >> "$OUT/archives"
done

(cd "$BUILD" && python3 - <<'PY'
import json, os, shlex
for e in json.load(open('compile_commands.json')):
    if e['file'].endswith('compiler/pan_compiler.c'):
        a, out, skip = shlex.split(e['command']), [], False
        for x in a[1:]:
            if skip:
                skip = False
                continue
            if x in ('-o', '-MF', '-MQ'):
                skip = True
                continue
            if x == '-c' or x.endswith('.c') or x.startswith('-M'):
                continue
            if x.startswith('-I') and not x.startswith('-I/'):
                x = '-I' + os.path.abspath(x[2:])
            out.append(x)
        print(' '.join(shlex.quote(x) for x in out))
        break
PY
) > "$OUT/cflags"

echo "mk-pan-ios.sh: built $(wc -l < "$OUT/archives") archives for $ARCH in $B/$BUILD"
