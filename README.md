# hackios-lynx-27.2

**Darwin 27 (`xnu-12377.121.6`) + iOS 27.2 (`24B119`, `iPhone12,1`)** device port for **Google Pixel 7a (`lynx`)** — Google Tensor G2 (**`gs201`**), ARM Mali-G710 v10, Qualcomm WCN6740 Wi-Fi/Bluetooth, AoC + dual Cirrus Logic CS35L41 stereo speakers, Exynos GS201 DSIM0 90 Hz OLED.

Built on top of [HakiOS](https://github.com/oosexgang/hakios-xnu-kernel) (`common` branch, base `e72c3ed`) and [hakios-devices-lynx](https://github.com/ArThirtyFour/hakios-devices-lynx) (which originally brought up iOS 16.5 on Pixel 7a).

> **RAM-boot only — nothing on the phone's flash is modified.** Every run uses `fastboot boot` into RAM and streams the APFS system image over USB (`tools/lynxrun_win.py` / `tools/lynxrun.c`). Rebooting returns straight back to Android.

## Hardware Status

| Subsystem | Driver / Component | Status |
| --- | --- | --- |
| **90 Hz OLED Display** | `lynxld` + `MiniIOMobileFramebuffer` (`fc5_90=1 fb_hz=90`) | Working (~90 fps) |
| **Hardware OLED Backlight & Slider** | `backlight.c` (Exynos GS201 DSIM0 `0x1c2c0000`, DCS `0x51`) + `inject_brightness.c` (`CBBrightnessControlAvailable` + `DisplayBrightness` dict) | Working (live Control Center slider) |
| **Mali-G710 v10 Metal GPU** | `drivers/board/lynx_mali.c`, `drivers/iokit/LynxGPU.cpp`, `metal/mali/` (+ 8 MB SLC `gpu_slc=1`) | Working |
| **Dynamic Thermal / DVFS & Cooling** | `lynx_mali.c` (ACPM CPU/GPU governor + TMU ch 9 throttling + big-core parking) + `lynx_battery.c` (MAX77759 thermal charger limit `467/200 mA`) | Working (batt ~30–35 °C, SoC ~62–68 °C) |
| **Touchscreen & Hardware Buttons** | `lynxld/touch_up.c`, `drivers/board/lynx_touch.c` (Goodix) | Working |
| **Battery & Charger Telemetry** | `drivers/board/lynx_battery.c` (MAX77759 fuel gauge & charger, I2C glitch filter, `t=2s` startup) | Working |
| **USB Gadget + Console + usbmux** | `drivers/board/lynx_usb.c`, `drivers/board/lynx_usbmux.c`, `drivers/iokit/LynxUSBMux.cpp` | Working |
| **Native Wi-Fi (WCN6740 PCIe)** | `drivers/board/lynx_wifi.c` + `ath11k` / `lx` / `apple80211` (MHI + QRTR, WPA2-PSK, 300 Mbps, DHCP, NTP) | Working |
| **Native Bluetooth (WCN6740 UART)** | `drivers/board/lynx_bt.c` (3.2 Mbps APM USI1 UART, `bt_qca_nvm_fit()` tag 2/17/27/161 coex fix, IBS, H4BC + Skywalk `bt_host`) | Working (runs simultaneously with Wi-Fi; headphones pair & connect) |
| **Stereo Speakers (Trusty + AoC + CS35L41)** | `drivers/board/lynx_trusty.c`, `drivers/board/lynx_aoc.c`, `drivers/board/lynx_amp.c` (48 kHz stereo TDM_0) | Hardware audio verified |
| **Power-Off / Reboot** | `drivers/board/lynx_power.c` (PSCI + S2MPG12 SMPL/WTSR disable) | Implemented |
| **Apple Services & Cellular Modem** | Planned | Next on roadmap |

## Repository Layout

- `drivers/board/` — Pixel 7a (`gs201` / `lynx`) Darwin 27 kernel drivers (`lynx_mali.c`, `lynx_wifi.c`, `lynx_bt.c`, `lynx_aoc.c`, `lynx_amp.c`, `lynx_trusty.c`, `lynx_touch.c`, `lynx_battery.c`, `lynx_usb.c`, `lynx_usbmux.c`, `lynx_power.c`, `lynx_blk.c`, `lynx_ptp.c`, `lynx_serial.c`).
- `drivers/iokit/` — IOKit shims (`LynxGPU.cpp`, `LynxUSBMux.cpp`).
- `metal/mali/` — ARM Mali-G710 v10 backend for `HakiosMetal.bundle`.
- `lynxld/` — RAM-boot loader (`acpm/` and `usb/` from PixOS under MIT; stages WCN6740 BT firmware in RAM at `0xf1400000` so `lynx_wifi` cold-boots WCN6740 before `lynx_bt`).
- `patches/hakios-darwin27-lynx.patch` — Unified patch against upstream `oosexgang/hakios-xnu-kernel` (`common` @ `e72c3ed`).
- `configs/lynx-darwin27.args` — Verified RAM-boot kernel arguments.
- `scripts/apply-to-hakios.sh` — Applies `drivers/`, `metal/mali/`, and `patches/` onto a `hakios-xnu-kernel` tree.
- `tools/` — Image packer (`mkimg-lynx.py`), USB RAM streamer (`lynxrun_win.py`, `lynxrun.c`), USB live console (`usb_console_win.py`), usbmux helpers.
- `gspe-plan.c`, `gspe-plan.h`, `mkpe-manifest.py` — GSPE kernel container builder/reader.

## Building & Booting (Summary)

1. Clone [oosexgang/hakios-xnu-kernel](https://github.com/oosexgang/hakios-xnu-kernel) (`common` branch, commit `e72c3ed`) and apply this device layer:
   ```bash
   ./scripts/apply-to-hakios.sh /path/to/hakios-xnu-kernel
   ```
2. Extract your own Pixel 7a firmware blobs into `fw-lynx/` (never commit them — see `LEGAL.md`):
   - GPU: `mali_csffw-r54p3.bin` (into the small ramdisk `/fw/`)
   - Wi-Fi & Audio: `amss20.bin`, `bdwlan.elf`, `regdb.bin`, `m3.bin`, `aoc.bin` (into system APFS `/fw/`)
   - Bluetooth: `hpbtfw21.tlv`, `hpnv21.bin` (passed to `lynxld/build.sh` via `FW=/path/to/fw-lynx`)
3. Build XNU (`kernel/build.sh`), `HakiosMetal.bundle` (with Mali backend), `libhakios-brightness.dylib`, `lynxld/build.sh`, and pack the RAM boot image with `tools/mkimg-lynx.py` using your own stock `boot_a.img` and `configs/lynx-darwin27.args`.
4. RAM-boot without flashing:
   ```bash
   fastboot boot lynx-darwin27.img
   python tools/lynxrun_win.py system27.apfs
   ```
   Optionally capture live kernel/userspace logs:
   ```bash
   python tools/usb_console_win.py --seconds 150
   ```

## Known Issues & Roadmap

- **RAM pressure (Jetsam) in RAM-disk mode**: Because the 4.3 GiB APFS system image currently resides inside the 5.75 GiB RAM window, heavy background daemons can trigger Jetsam OOM kills (`kbd`, `backboardd`). Next fix: expand available RAM / prune background daemons.
- **Bluetooth A2DP audio routing**: Verify/wire `bluetoothaudiod` audio routing to BT headsets.
- **Apple Services & Cellular**: Enable Apple ID / App Store components and begin Tensor G2 (`g5300`) baseband bring-up.

## Credits & Licensing

- **HakiOS**: [oosexgang/hakios-xnu-kernel](https://github.com/oosexgang/hakios-xnu-kernel)
- **Original Pixel 7a iOS 16.5 device port**: [ArThirtyFour/hakios-devices-lynx](https://github.com/ArThirtyFour/hakios-devices-lynx)
- **ACPM & DWC3 USB gadget**: [PixOS-Project/pixelios-kernel](https://github.com/PixOS-Project/pixelios-kernel)

See [LICENSE](LICENSE) and [LEGAL.md](LEGAL.md).
