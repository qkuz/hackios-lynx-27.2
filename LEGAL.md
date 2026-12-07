# Legal

This is an independent hobby port. It is **not affiliated with, endorsed by, or connected to Apple Inc. or
Google LLC.** "iOS", "Darwin", "XNU", "Pixel", "Tensor" and other marks belong to their owners and are used
here only to describe what the code works with. This file describes what the repository holds; it is not legal
advice. HakiOS's own `LEGAL.md` applies to everything this repository is used with.

## What is in this repository

Source code only: a RAM boot loader (`lynxld/`), Pixel 7a kernel drivers (`drivers/`), Mali-G710 v10 Metal
backend (`metal/mali/`), a patch against upstream HakiOS (`patches/`), build scripts, and host tools.

## What is NOT in this repository (and must come from your own device / sources)

- **Apple's software.** No file from iOS, no IPSW, nothing extracted from an IPSW, and no `identity.h`.
  Upstream HakiOS tools lay out an IPSW you have obtained yourself; whether you may run that software on this
  hardware is your decision and responsibility.
- **The phone's firmware.** Pixel 7a firmware binaries (`mali_csffw-r54p3.bin`, `amss20.bin`, `bdwlan.elf`,
  `regdb.bin`, `m3.bin`, `aoc.bin`, `hpbtfw21.tlv`, `hpnv21.bin`) belong to Google / ARM / Qualcomm / Cirrus
  Logic and are pulled from your own phone (`fw-lynx/`, ignored by git). They are not redistributed here.
- **Android's boot image and kernel.** The `fastboot boot` RAM image is packed inside a copy of your own phone's
  `boot_a.img`. Neither that copy nor any built boot image is included in this repository.
- **Device-specific data.** No device trees, serial numbers, MAC addresses, or console logs containing device
  identifiers.

## Risk

Running this requires an unlocked bootloader and drives the phone's power controller, clocks, PMIC charger,
amplifiers, and radios directly. Every run is RAM-only (`fastboot boot`), so no partition on flash is modified,
and rebooting returns to Android — however, nothing is guaranteed. You run it entirely at your own risk.
