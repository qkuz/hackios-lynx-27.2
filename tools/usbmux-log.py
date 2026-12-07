#!/usr/bin/env python3
"""Stream live HakiOS console/dmesg over USB usbmux (Windows 127.0.0.1:27015 or Linux /var/run/usbmuxd).

usage: usbmux-log.py [-k] [OUTPUT]
       -k: kernel message buffer (port 5) instead of console log (port 1)
"""
import os
import plistlib
import socket
import struct
import sys


def open_mux():
    if os.name == 'nt':
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.connect(('127.0.0.1', 27015))
        return s
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.connect('/var/run/usbmuxd')
    return s


def mux_recv(s):
    hdr = b''
    while len(hdr) < 16:
        p = s.recv(16 - len(hdr))
        if not p:
            raise EOFError('usbmuxd closed connection')
        hdr += p
    n = struct.unpack('<I', hdr[:4])[0]
    data = b''
    while len(data) < n - 16:
        data += s.recv(n - 16 - len(data))
    return plistlib.loads(data)


def mux_connect(port):
    s = open_mux()
    b = plistlib.dumps({'MessageType': 'ListDevices'})
    s.sendall(struct.pack('<IIII', 16 + len(b), 1, 8, 1) + b)
    devices = mux_recv(s).get('DeviceList', [])
    s.close()
    if not devices:
        sys.exit('usbmux-log: no device (is Apple Mobile Device Service / usbmuxd running?)')
    device = devices[0]['DeviceID']
    s = open_mux()
    body = plistlib.dumps({'MessageType': 'Connect', 'DeviceID': device, 'PortNumber': socket.htons(port)})
    s.sendall(struct.pack('<IIII', 16 + len(body), 1, 8, 2) + body)
    result = mux_recv(s)
    if result.get('Number') != 0:
        sys.exit(f'usbmux-log: phone refused port {port}: {result}')
    return s


args = sys.argv[1:]
port = 5 if args[:1] == ['-k'] else 1
args = args[1:] if port == 5 else args
out = open(args[0], 'ab') if args else None
s = mux_connect(port)
try:
    while data := s.recv(65536):
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()
        if out:
            out.write(data)
            out.flush()
except KeyboardInterrupt:
    pass
