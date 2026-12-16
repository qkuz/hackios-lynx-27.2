# hackios-lynx-27.2

**Darwin 27 (`xnu-12377.121.6`) + iOS 27.2 (`24B119`, `iPhone12,1`)** device port for **Google Pixel 7a (`lynx`)** — Google Tensor G2 (**`gs201`**), ARM Mali-G710 v10, Qualcomm WCN6740 Wi-Fi/Bluetooth, AoC + dual Cirrus Logic CS35L41 stereo speakers, Exynos GS201 DSIM0 90 Hz OLED.

Built on top of [HakiOS](https://github.com/oosexgang/hakios-xnu-kernel) (`common` branch, base `e72c3ed`) and [hakios-devices-lynx](https://github.com/ArThirtyFour/hakios-devices-lynx) (which originally brought up iOS 16.5 on Pixel 7a).

> **RAM-boot only — nothing on the phone's flash is modified.** Every run uses `fastboot boot` into RAM and streams the APFS system image over USB (`tools/lynxrun_win.py` / `tools/lynxrun.c`). Rebooting returns straight back to Android.

## Hardware Status

| Subsystem | Driver / Component | Status |
| --- | --- | --- |
| **90 Hz OLED Display** | `lynxld` + `MiniIOMobileFramebuffer` (`fc5_90=1 fb_hz=90`) | Working (~90 fps) |
| **Hardware OLED Backlight & Slider** | `backlight.c` (Exynos GS201 DSIM0 `0x1c2c0000`, DCS `0x51`) + `inject_brightness.c` (`CBBrightnessControlAvailable` + `DisplayBrightness` dict) | Working (live Control Center slider) |
| **Mali-G710 v10 Metal GPU** | `drivers/board/lynx_mali.c`, `drivers/iokit/LynxGPU.cpp`, `metal/mali/`, `metal/air-mesa26/`, `metal/mk-pan-ios.sh`, `userland/metal-mali.sh` (+ 8 MB SLC `gpu_slc=1`) | Working |
| **Dynamic Thermal / DVFS & Cooling** | `lynx_mali.c` (ACPM CPU/GPU governor + TMU ch 9 throttling + big-core parking) + `lynx_battery.c` (MAX77759 thermal charger limit `467/200 mA`) | Working (batt ~30–35 °C, SoC ~62–68 °C) |
| **Touchscreen & Hardware Buttons** | `lynxld/touch_up.c`, `drivers/board/lynx_touch.c` (Goodix) | Working |
| **Battery & Charger Telemetry** | `drivers/board/lynx_battery.c` (MAX77759 fuel gauge & charger, I2C glitch filter, `t=2s` startup) | Working |
| **USB Gadget + Console + usbmux** | `drivers/board/lynx_usb.c`, `drivers/board/lynx_usbmux.c`, `drivers/iokit/LynxUSBMux.cpp` | Working |
| **Native Wi-Fi (WCN6740 PCIe)** | `drivers/board/lynx_wifi.c` + `ath11k` / `lx` / `apple80211` (MHI + QRTR, WPA2-PSK, 300 Mbps, DHCP, NTP) | Working |
| **Native Bluetooth (WCN6740 UART)** | `drivers/board/lynx_bt.c` (3.2 Mbps APM USI1 UART, `bt_qca_nvm_fit()` tag 2/17/27/161 coex fix, IBS, H4BC + Skywalk `bt_host`) | Working (runs simultaneously with Wi-Fi; headphones pair & connect) |
| **Stereo Speakers (Trusty + AoC + CS35L41)** | `drivers/board/lynx_trusty.c`, `drivers/board/lynx_aoc.c`, `drivers/board/lynx_amp.c` (48 kHz stereo TDM_0, 24.576 -> 24 MHz timebase emulation) | Working |
| **Power-Off / Reboot** | `drivers/board/lynx_power.c` (PSCI + S2MPG12 SMPL/WTSR disable) | Working |
| **Apple Services & Cellular Modem** | Planned | Next on roadmap |

## Repository Layout

- `dts/lynx/` — Pixel 7a (`lynx` / `gs201`) board & SoC device-tree descriptors copied into `arch/arm64/boot/dts/lynx/` (`tools/gen_headers.py` reads these to generate `board_table.h`, `platforms.h`, and `user_boards.h`).
- `drivers/board/` — Pixel 7a (`gs201` / `lynx`) Darwin 27 kernel drivers (`lynx_mali.c`, `lynx_wifi.c`, `lynx_bt.c`, `lynx_aoc.c`, `lynx_amp.c`, `lynx_trusty.c`, `lynx_touch.c`, `lynx_battery.c`, `lynx_usb.c`, `lynx_usbmux.c`, `lynx_power.c`, `lynx_blk.c`, `lynx_ptp.c`, `lynx_serial.c`).
- `drivers/iokit/` — IOKit shims (`LynxGPU.cpp`, `LynxUSBMux.cpp`).
- `metal/mali/` — ARM Mali-G710 v10 backend (`compile_mali.c`, `c_api_mali.cpp`, `mali_csf.h`, `hakios_mali_uapi.h`) for `HakiosMetal.bundle`.
- `metal/air-mesa26/` — Mesa 26.2.6 AIR-to-NIR frontend (MIT; includes `air_stitch.c` and threadgroup/imageblock helpers used by `compile_mali.c`).
- `metal/mk-pan-ios.sh` + `metal/patches/mesa26-bi-ra-uber-spill.patch` — Cross-builds Mesa 26.2.6 (`panfrost` / Bifrost + `air-mesa26`) for iOS (`arm64e` or `arm64`), including the Bifrost `bi_ra.c` batch-spilling patch required for CoreAnimation's huge uber shaders (`>8192` SSA nodes).
- `userland/` — iOS 27 userland shims (`cb_barrier.c`, `inject_troll.m`, `inject_metal_guard.m`, `lsreg.m`, `lsreg.entitlements`) and `metal-mali.sh` (builds Mali `HakiosMetal.bundle`).
- `lynxld/` — RAM-boot loader (`acpm/` and `usb/` from PixOS under MIT; stages WCN6740 BT firmware in RAM at `0xf1400000` so `lynx_wifi` cold-boots WCN6740 before `lynx_bt`).
- `patches/hakios-darwin27-lynx.patch` — Unified patch against upstream `oosexgang/hakios-xnu-kernel` (`common` @ `e72c3ed`).
- `configs/lynx-darwin27.args` — Verified RAM-boot kernel arguments.
- `scripts/apply-to-hakios.sh` — Copies `drivers/`, `metal/`, `userland/` and applies `patches/hakios-darwin27-lynx.patch` onto a `hakios-xnu-kernel` tree.
- `tools/` — Image packer (`mkimg-lynx.py`), USB RAM streamer (`lynxrun_win.py`, `lynxrun.c`), USB live console (`usb_console_win.py`), GSPE verifier (`check-gspe.py`), usbmux helpers.
- `gspe-plan.c`, `gspe-plan.h`, `mkpe-manifest.py` — GSPE kernel container builder/reader.

## Host Prerequisites (Linux / Ubuntu 24.04+)

> **Windows / WSL note:** Clone on a Linux filesystem with LF line endings (`git config --global core.autocrlf false`). `.gitattributes` in this repo enforces LF on `*.patch` and `*.sh`.

```bash
sudo apt install -y \
  clang-20 lld-20 llvm-20 clang lld llvm \
  gawk flex bison tcsh uuid-dev liblzfse1 libusb-1.0-0-dev lz4 \
  python3 python3-venv python3-mako python3-yaml python3-packaging \
  ninja-build meson curl git
```

- **LLVM 20 (`XNU_CLANG_DIR=/usr/lib/llvm-20/bin`)**: XNU `12377.121.6` requires Clang 20+ (Clang 18 fails on `__builtin_clzg`). Installing `uuid-dev` and unversioned `clang` also satisfies XNU's `exporthdrs` host tools.
- **Meson >= 1.4.0**: Ubuntu 24.04 ships Meson 1.3.2; `mk-pan-ios.sh` automatically checks the Meson version and creates a private venv with `meson >= 1.4.0` if needed (requires `python3-venv`).
- **iPhoneOS SDK**: Theos (`~/theos/sdks/iPhoneOS16.5.sdk`) or `DARWIN_SDK=/path/to/iPhoneOS16.5.sdk`. Both theos Linux cctools `ld64` (`arm64e`) and `ld64.lld` (`DARWIN_LLD=1`) are supported.

## Building & Booting

### 1. Clone upstream HakiOS (`e72c3ed`) and apply this device layer

```bash
git clone https://github.com/oosexgang/hakios-xnu-kernel.git
cd hakios-xnu-kernel
git checkout e72c3ed
cd ..

git clone https://github.com/qkuz/hackios-lynx-27.2.git
./hackios-lynx-27.2/scripts/apply-to-hakios.sh ./hakios-xnu-kernel
```

### 2. Extract your own Pixel 7a firmware blobs (never commit — see `LEGAL.md`)

Pull the firmware from your own Pixel 7a's `/vendor/firmware` into two places:
- **Small ramdisk firmware** (`hakios-xnu-kernel/firmware/lynx/fw/`):
  - `mali_csffw-r54p3.bin`
- **System APFS `/fw/` + Bluetooth loader blobs** (`fw-lynx/`):
  - Wi-Fi & Audio (copied into system APFS `/fw/` via `LYNX_FW`): `amss20.bin`, `bdwlan.elf`, `regdb.bin`, `m3.bin`, `aoc.bin`
  - Bluetooth (embedded into `lynxld` via `FW`): `hpbtfw21.tlv`, `hpnv21.bin`

Also unpack your own `iPhone12,1` iOS 27.2 (`24B119`) IPSW using upstream `darwin/tools/unpack.sh` into `../ios27` (or set `IOS=/path/to/ios27`).

### 3. Build the XNU kernel (+ `ath11k` Wi-Fi driver) and convert it to GSPE

```bash
cd hakios-xnu-kernel
# First pass: builds xnu-clang/ld64 host wrappers and XNU
XNU_CLANG_DIR=/usr/lib/llvm-20/bin bash kernel/build.sh

# Build Linux ath11k + FreeBSD LinuxKPI Wi-Fi driver ($XNUDEPS/build/ath11k/out/ath11k.o)
# Without this step, WCN6740 PCIe/MHI starts but hakios_lx_start() returns ENXIO (6) and Wi-Fi cannot scan.
XNU_CLANG_DIR=/usr/lib/llvm-20/bin bash kernel/lx/build.sh

# Relink XNU with ath11k.o (~5 seconds)
XNU_CLANG_DIR=/usr/lib/llvm-20/bin bash kernel/build.sh

python3 ../hackios-lynx-27.2/mkpe-manifest.py \
  < ../xnu-12377-hakios/BUILD/obj/mach.development.bcm2837 \
  > kernel.gspe
python3 ../hackios-lynx-27.2/tools/check-gspe.py kernel.gspe
```

### 4. Build Mali `HakiosMetal.bundle` (Mesa 26.2.6 Panfrost/Bifrost + AIR)

`darwin/userland/metal.sh` automatically dispatches to `darwin/userland/metal-mali.sh` (which downloads Mesa 26.2.6, runs `components/metal/plugin/tools/mk-pan-ios.sh`, and builds `$OBJ/HakiosMetal` via `make -C components/metal/plugin ios-mali`):

```bash
bash darwin/userland/metal.sh
```

> If you do not have theos Linux cctools `ld64`, `metal-mali.sh` automatically falls back to `ld64.lld` (`DARWIN_LLD=1`).

### 5. Build userland dylibs, small ramdisk (`root26-darwin.apfs`), and system APFS (`system27.apfs`)

```bash
bash darwin/userland/inj26.sh
BOARD=lynx bash darwin/userland/root26-darwin.sh

# Build the pruned RAM-boot system APFS image with Metal shaders (MPS + RenderBox + MediaCoreUI)
# and Pixel 7a Wi-Fi/Audio firmware in /fw/.
# Note: Do NOT pass --metal here (that is the ~6.9 GB flash-only image).
METAL=1 LAUNCHDAEMONS=../ios27/jobs26 LYNX_FW=../fw-lynx \
  python3 darwin/tools/mkimage26.py --prune system27.apfs
```

> `lynxrun` streams `system27.apfs` over a custom 8 MiB chunked USB protocol, so fastboot's 4 GiB single-download limit does not apply (`LYNX_FW` or `ALLOW_OVER_4G=1` lets `mkimage26.py` complete cleanly above 4 GiB).

### 6. Build `lynxld` and pack the RAM-boot image

First generate `identity.h` from your own `iPhone12,1` IPSW's `DeviceTree.n104ap.im4p` (never committed):

```bash
python3 hakios-xnu-kernel/arch/arm64/boot/mkidentity.py \
  ios27/DeviceTree.n104ap.im4p > hackios-lynx-27.2/lynxld/identity.h

HAKIOS="$PWD/hakios-xnu-kernel" FW="$PWD/fw-lynx" \
  sh hackios-lynx-27.2/lynxld/build.sh
```

Pack `lynx-darwin27.img` using the **stock `boot_a.img` matching the Android build currently installed on your Pixel 7a** (passing `-` automatically extracts the raw Linux `Image` from `boot_a.img`):

```bash
python3 hackios-lynx-27.2/tools/mkimg-lynx.py \
  boot_a.img \
  - \
  hackios-lynx-27.2/lynxld/out/lynxld.bin \
  lynx-darwin27.img \
  --gspe hakios-xnu-kernel/kernel.gspe \
  --rd ios27/root26-darwin.apfs \
  --cmd "$(cat hackios-lynx-27.2/configs/lynx-darwin27.args)"
```

### 7. RAM-boot without flashing

```bash
fastboot boot lynx-darwin27.img
# On Windows:
python hackios-lynx-27.2/tools/lynxrun_win.py system27.apfs
# Or on Linux (build once with: cc -O2 hackios-lynx-27.2/tools/lynxrun.c -o lynxrun -lusb-1.0):
sudo ./lynxrun system27.apfs
```

Optionally capture live kernel/userspace logs:

```bash
python hackios-lynx-27.2/tools/usb_console_win.py --seconds 150
```

## Known Issues & Roadmap

- **RAM pressure (Jetsam) in RAM-disk mode**: Because the ~4.3–4.6 GiB APFS system image resides inside the 5.75 GiB RAM window, heavy background daemons can trigger Jetsam OOM kills (`kbd`, `backboardd`).
- **Bluetooth A2DP audio routing**: Verify/wire `bluetoothaudiod` audio routing to BT headsets.
- **Apple Services & Cellular**: Enable Apple ID / App Store components and begin Tensor G2 (`g5300`) baseband bring-up.

## Credits & Licensing

- **HakiOS**: [oosexgang/hakios-xnu-kernel](https://github.com/oosexgang/hakios-xnu-kernel)
- **Original Pixel 7a iOS 16.5 device port**: [ArThirtyFour/hakios-devices-lynx](https://github.com/ArThirtyFour/hakios-devices-lynx)
- **ACPM & DWC3 USB gadget**: [PixOS-Project/pixelios-kernel](https://github.com/PixOS-Project/pixelios-kernel)
- **Mesa Panfrost / Bifrost / AIR frontend**: MIT (Mesa 26.2.6)

See [LICENSE](LICENSE) and [LEGAL.md](LEGAL.md).
