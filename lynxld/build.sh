#!/bin/sh
# Build lynxld, the Pixel 7a loader, into lynxld/out/lynxld.bin.
# Needs clang, ld.lld, llvm-objcopy and llvm-nm (or LLVM_DIR=/usr/lib/llvm-20/bin).
#
#   HAKIOS=<the HakiOS tree>   default ../../.. (this repository cloned as <HakiOS>/devices/lynx)
#   IDENTITY=<identity.h>      generated from your iPhone12,1 IPSW DeviceTree via
#                              arch/arm64/boot/mkidentity.py (default: ./identity.h, then
#                              $HAKIOS/arch/arm64/boot/identity.h, then $HAKIOS/xnuloader/identity.h)
#   FW=<directory>             the phone's own firmware, default ../fw-lynx (see README.md). With hpbtfw21.tlv and
#                              hpnv21.bin in it the loader also starts Bluetooth; without, it is built without it
#   RETURN_AFTER=<seconds>     a test image: the kernel hands the phone back after that long and the bootloader's
#                              watchdog restarts it into Android, the kernel's log in ramoops. Default: never
set -e
cd "$(dirname "$0")"
HAKIOS=${HAKIOS:-../../..}
FW=${FW:-../fw-lynx}
OUT=out
mkdir -p "$OUT"
if [ -n "${LLVM_DIR:-}" ]; then
	PATH="$LLVM_DIR:$PATH"
elif ! command -v clang >/dev/null 2>&1; then
	for d in /usr/lib/llvm-20/bin /usr/lib/llvm-19/bin /usr/lib/llvm-18/bin; do
		if [ -x "$d/clang" ]; then
			PATH="$d:$PATH"
			break
		fi
	done
fi
IDENTITY_FILE=${IDENTITY:-}
if [ -z "$IDENTITY_FILE" ]; then
	for cand in ./identity.h "$HAKIOS/arch/arm64/boot/identity.h" "$HAKIOS/xnuloader/identity.h"; do
		if [ -f "$cand" ]; then
			IDENTITY_FILE=$cand
			break
		fi
	done
fi
if [ -z "$IDENTITY_FILE" ] || [ ! -f "$IDENTITY_FILE" ]; then
	echo "lynxld: no identity.h found (checked ./identity.h and \$HAKIOS/arch/arm64/boot/identity.h)" >&2
	echo "Generate it from your iPhone12,1 IPSW DeviceTree:" >&2
	echo "  python3 \"$HAKIOS/arch/arm64/boot/mkidentity.py\" DeviceTree.n104ap.im4p > lynxld/identity.h" >&2
	echo "(or pass --placeholder for a compile-only test without an IPSW)" >&2
	exit 1
fi
cp "$IDENTITY_FILE" "$OUT/identity.h"
F="--target=aarch64-none-elf -mcmodel=tiny -ffreestanding -fno-builtin -fno-stack-protector -mgeneral-regs-only -mstrict-align -Os -Wall -Wextra -I $OUT -I .. -I ."
[ "${1:-}" != "--usb2" ] && [ -z "${USB2:-}" ] || F="$F -DUSB_GADGET_HS_ONLY"
ACPM="-include acpm/acpm_lynx_cfg.h"
[ -z "$RETURN_AFTER" ] || F="$F -DRETURN_AFTER_SECONDS=$RETURN_AFTER"

BT=
if [ -s "$FW/hpbtfw21.tlv" ] && [ -s "$FW/hpnv21.bin" ]; then
	F="$F -DLYNX_BT"
	clang $F -c bt_up.c -o "$OUT/bt_up.o"
	clang --target=aarch64-none-elf -I "$FW" -c bt_fw.S -o "$OUT/bt_fw.o"
	BT="$OUT/bt_up.o $OUT/bt_fw.o"
else
	echo "lynxld: no hpbtfw21.tlv + hpnv21.bin in $FW: built without Bluetooth"
fi

clang --target=aarch64-none-elf -c start.S -o "$OUT/start.o"
clang $F -c log.c -o "$OUT/log.o"
clang $F -Wno-unused-const-variable -c lynxld.c -o "$OUT/lynxld.o"
clang $F $ACPM -c touch_up.c -o "$OUT/touch_up.o"
clang $F $ACPM -c acpm/acpm.c -o "$OUT/acpm.o"
clang $F -c ../gspe-plan.c -o "$OUT/gspe.o"
clang $F -c usb/usbgadget.c -o "$OUT/usbgadget.o"
clang $F -c usb/usbproto.c -o "$OUT/usbproto.o"

ld.lld -T lynxld.ld "$OUT/start.o" "$OUT/log.o" "$OUT/lynxld.o" "$OUT/touch_up.o" "$OUT/acpm.o" "$OUT/gspe.o" \
	"$OUT/usbgadget.o" "$OUT/usbproto.o" $BT -o "$OUT/lynxld.elf"
llvm-objcopy -O binary "$OUT/lynxld.elf" "$OUT/lynxld.bin"
if llvm-nm "$OUT/lynxld.elf" | grep -q " U "; then
	echo "lynxld: undefined symbols" >&2
	exit 1
fi
echo "lynxld: $(wc -c < "$OUT/lynxld.bin") bytes -> lynxld/$OUT/lynxld.bin"
