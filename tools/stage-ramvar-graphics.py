"""Stage the default still and a captured Mali cache for the fullscreen RAM profile."""
import argparse
import os
import plistlib
import re
import struct
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ramdisk", type=Path, help="staged userland/root")
    parser.add_argument("big", type=Path, help="staged userland/big, mounted at /usr/local/akita")
    parser.add_argument("wallpaper", type=Path, help="output of mk-ios16-wallpaper.py")
    parser.add_argument("cache", type=Path, help="shader cache captured from this build on the host")
    parser.add_argument("--frame-logs", action="store_true", help="send logs to the USB host once per minute")
    args = parser.parse_args()

    seed = args.ramdisk / "share/hakios-metal-cache-mali"
    skeleton = args.ramdisk / "etc/var.skel"
    original = skeleton.read_bytes()
    example = next((p for p in seed.glob("*.prog") if not p.is_symlink()), None)
    if example is None:
        parser.error("expected a ramdisk with a Mali seed")
    expected_size = struct.unpack_from("<I", example.read_bytes(), 16)[0]
    still = args.wallpaper.read_bytes()
    if still[:16] != struct.pack("<4I", 0x57504B31, 750, 1624, 3000) or len(still) != 16 + 3000 * 1624:
        parser.error("invalid 750x1624 wallpaper seed")
    share = args.big / "share"
    shaders = share / "lynx-mali-seed"
    shaders.mkdir(parents=True, exist_ok=True)
    (share / "ios16-7400.raw").write_bytes(still)
    for source in sorted(args.cache.glob("*.prog")):
        name = source.name
        data = source.read_bytes()
        if not re.fullmatch(r"[0-9a-f]{16}\.prog", name) or len(data) < 20:
            parser.error(f"invalid shader record {name}")
        magic, key, size = struct.unpack_from("<8sQI", data)
        if magic != b"HKMALI01" or key != int(source.stem, 16) or size != expected_size:
            parser.error(f"incompatible shader record {name}")
        offset = 20
        for _ in range(2):
            if size < 16 or offset + size > len(data):
                parser.error(f"truncated shader header in {name}")
            code_size = struct.unpack_from("<Q", data, offset + 8)[0]
            if not 0 < code_size <= 16 << 20:
                parser.error(f"invalid shader size in {name}")
            offset += size + code_size
        if offset != len(data):
            parser.error(f"incomplete or oversized shader pair in {name}")
        link = seed / name
        target = f"/usr/local/akita/share/lynx-mali-seed/{name}"
        if link.is_file() and not link.is_symlink():
            continue
        if link.is_symlink() and os.readlink(link) != target:
            parser.error(f"unexpected existing link {link}")
        (shaders / name).write_bytes(data)
        if not link.is_symlink():
            link.symlink_to(target)
    entry = b"l\t/usr/local/akita/share/ios16-7400.raw\t/private/var/mobile/Library/hakios-wallpaper.raw"
    if entry not in original.splitlines():
        skeleton.write_bytes(original.rstrip(b"\n") + b"\n" + entry + b"\n")
    if args.frame_logs:
        label = "com.hakios.frame-logs"
        job = {"Label": label, "ProgramArguments": ["/akita/bin/cache_send", "--push", "10.0.2.2",
               "31415", "/private/var/mobile/Media/hakios-klog"], "StartInterval": 60}
        (args.ramdisk / "LaunchDaemons" / (label + ".plist")).write_bytes(plistlib.dumps(job))


if __name__ == "__main__":
    main()
