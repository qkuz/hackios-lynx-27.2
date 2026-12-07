#!/usr/bin/env python3
"""Live Windows CDC-ACM serial console reader for Pixel 7a Darwin 27 (usb_console=1)."""
import ctypes
from ctypes import wintypes
import re
import subprocess
import sys
import time

GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
SETDTR = 5
SETRTS = 3

kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
kernel32.CreateFileW.restype = wintypes.HANDLE

class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]

def find_com_port():
    ps = (
        "Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | "
        "Where-Object { ($_.InstanceId -like '*VID_1209&PID_484B*' -or $_.InstanceId -like '*VID_05AC&PID_12A8*') -and $_.Class -eq 'Ports' } | "
        "Select-Object -ExpandProperty FriendlyName"
    )
    out = subprocess.check_output(["powershell", "-NoProfile", "-Command", ps], text=True, errors="replace")
    for line in out.splitlines():
        m = re.search(r"\((COM\d+)\)", line)
        if m:
            return m.group(1)
    return None

def main():
    args = sys.argv[1:]
    max_seconds = 0
    if "--seconds" in args:
        idx = args.index("--seconds")
        max_seconds = float(args[idx + 1])
        del args[idx:idx + 2]
    out_path = args[0] if args else r"D:\ios\darwin27\live_console.log"
    print("[usb_console] waiting for 1209:484b COM port...", flush=True)
    port = None
    t_start = time.monotonic()
    while not port:
        port = find_com_port()
        if not port:
            if max_seconds > 0 and (time.monotonic() - t_start) >= max_seconds:
                print("[usb_console] timeout waiting for COM port", flush=True)
                return
            time.sleep(0.5)
    print(f"[usb_console] opening {port} -> {out_path}", flush=True)
    h = kernel32.CreateFileW(f"\\\\.\\{port}", GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
    if h == INVALID_HANDLE_VALUE:
        raise OSError(f"CreateFileW({port}) failed: {ctypes.get_last_error()}")
    try:
        to = COMMTIMEOUTS(50, 0, 200, 0, 500)
        kernel32.SetCommTimeouts(h, ctypes.byref(to))
        kernel32.EscapeCommFunction(h, SETDTR)
        kernel32.EscapeCommFunction(h, SETRTS)
        buf = ctypes.create_string_buffer(4096)
        read = wintypes.DWORD(0)
        t_open = time.monotonic()
        with open(out_path, "wb", buffering=0) as logf:
            while True:
                if max_seconds > 0 and (time.monotonic() - t_open) >= max_seconds:
                    print(f"\n[usb_console] reached {max_seconds:.0f}s limit, closing {port}", flush=True)
                    break
                ok = kernel32.ReadFile(h, buf, len(buf), ctypes.byref(read), None)
                if not ok:
                    err = ctypes.get_last_error()
                    print(f"\n[usb_console] ReadFile ended (err={err})", flush=True)
                    break
                if read.value > 0:
                    chunk = buf.raw[:read.value]
                    logf.write(chunk)
                    sys.stdout.buffer.write(chunk)
                    sys.stdout.buffer.flush()
    finally:
        kernel32.CloseHandle(h)

if __name__ == "__main__":
    main()
