#!/usr/bin/env python3
"""Windows native host-side transfer tool for lynxld (18d1:d00d CDC-ACM COM port)."""
import ctypes
from ctypes import wintypes
import os
import re
import struct
import subprocess
import sys
import time

GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
SETDTR = 5
CLRDTR = 6
PURGE_RXCLEAR = 0x0008
PURGE_TXCLEAR = 0x0004

kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fBitFields", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


def find_lynxld_com_port():
    ps = (
        "Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | "
        "Where-Object { $_.InstanceId -like '*VID_18D1&PID_D00D*' } | "
        "Select-Object -ExpandProperty FriendlyName"
    )
    out = subprocess.check_output(["powershell", "-NoProfile", "-Command", ps], text=True, errors="replace")
    for line in out.splitlines():
        m = re.search(r"\((COM\d+)\)", line)
        if m:
            return m.group(1)
    return None


def open_com(port):
    h = kernel32.CreateFileW(f"\\\\.\\{port}", GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
    if h == INVALID_HANDLE_VALUE:
        raise OSError(ctypes.get_last_error(), f"CreateFileW({port}) failed")
    dcb = DCB()
    dcb.DCBlength = ctypes.sizeof(DCB)
    if not kernel32.GetCommState(h, ctypes.byref(dcb)):
        kernel32.CloseHandle(h)
        raise OSError(ctypes.get_last_error(), "GetCommState failed")
    dcb.BaudRate = 115200
    dcb.ByteSize = 8
    dcb.Parity = 0
    dcb.StopBits = 0
    # fBinary=1 (bit 0), fDtrControl=1 (bit 4)
    dcb.fBitFields = (dcb.fBitFields & ~0x30) | 0x01 | 0x10
    kernel32.SetCommState(h, ctypes.byref(dcb))

    timeouts = COMMTIMEOUTS(50, 0, 1500, 0, 20000)
    kernel32.SetCommTimeouts(h, ctypes.byref(timeouts))
    kernel32.PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR)
    kernel32.EscapeCommFunction(h, SETDTR)
    return h


def read_chunk(h, size=4096):
    buf = ctypes.create_string_buffer(size)
    read = wintypes.DWORD(0)
    ok = kernel32.ReadFile(h, buf, size, ctypes.byref(read), None)
    if not ok:
        raise OSError(ctypes.get_last_error(), "ReadFile failed")
    return buf.raw[: read.value]


def write_all(h, data):
    view = memoryview(data)
    written = wintypes.DWORD(0)
    total = 0
    while total < len(view):
        chunk = bytes(view[total : total + 0x100000])
        ok = kernel32.WriteFile(h, chunk, len(chunk), ctypes.byref(written), None)
        if not ok or written.value == 0:
            raise OSError(ctypes.get_last_error(), f"WriteFile failed at {total}")
        total += written.value


def main():
    if len(sys.argv) < 2:
        print("usage: lynxrun_win.py SYSTEM.apfs [COMx]", file=sys.stderr)
        sys.exit(2)
    sys_path = sys.argv[1]
    explicit_port = sys.argv[2] if len(sys.argv) > 2 else None
    sys_size = os.path.getsize(sys_path)

    print("lynxrun_win: waiting for phone (18d1:d00d)...", flush=True)
    port = None
    for _ in range(240):
        port = explicit_port or find_lynxld_com_port()
        if port:
            break
        time.sleep(0.25)
    if not port:
        print("lynxrun_win: no phone (18d1:d00d COM port not found)", file=sys.stderr)
        sys.exit(1)

    print(f"lynxrun_win: opening {port}", flush=True)
    h = None
    for _ in range(20):
        try:
            h = open_com(port)
            break
        except OSError:
            time.sleep(0.25)
    if not h:
        print(f"lynxrun_win: failed to open {port}", file=sys.stderr)
        sys.exit(1)

    try:
        buf = b""
        ready = False
        for _ in range(45):
            kernel32.EscapeCommFunction(h, SETDTR)
            try:
                buf += read_chunk(h, 4096)
            except OSError:
                time.sleep(0.25)
                continue
            if b"READY" in buf:
                ready = True
                break
        if not ready:
            print(f"lynxrun_win: no READY (got {buf!r})", file=sys.stderr)
            sys.exit(1)
        print(f"phone: {buf.decode('utf-8', 'replace').strip()}", flush=True)

        hdr = bytearray(512)
        hdr[0:8] = b"LYNXDL01"
        struct.pack_into("<Q", hdr, 8, sys_size)
        write_all(h, hdr)

        chunk_size = 0x800000
        sent = 0
        t0 = time.monotonic()
        with open(sys_path, "rb") as fp:
            while sent < sys_size:
                raw = fp.read(chunk_size)
                if not raw:
                    break
                pad = (len(raw) + 1023) & ~1023
                if pad != len(raw):
                    raw = raw + b"\x00" * (pad - len(raw))
                write_all(h, raw)
                sent += len(raw) if len(raw) <= sys_size - (sent) else (sys_size - sent)
                if sent % (256 * 1024 * 1024) < chunk_size or sent >= sys_size:
                    dt = max(time.monotonic() - t0, 1e-6)
                    print(f"lynxrun_win: {sent >> 20}/{sys_size >> 20} MiB ({sent / dt / 1e6:.1f} MB/s)", flush=True)

        dt = max(time.monotonic() - t0, 1e-6)
        print(f"lynxrun_win: system image {sys_size} bytes in {dt:.1f} s ({sys_size / dt / 1e6:.1f} MB/s)", flush=True)

        tail = b""
        deadline = time.monotonic() + 180
        while time.monotonic() < deadline:
            try:
                d = read_chunk(h, 4096)
            except OSError:
                break
            if d:
                tail += d
                while b"\n" in tail:
                    line, tail = tail.split(b"\n", 1)
                    text = line.decode("utf-8", "replace").rstrip("\r")
                    print(f"phone: {text}", flush=True)
                    if "JUMP" in text:
                        print("lynxrun_win: kernel running!", flush=True)
                        return
    finally:
        kernel32.CloseHandle(h)


if __name__ == "__main__":
    main()
