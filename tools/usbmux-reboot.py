#!/usr/bin/env python3
"""Restart Pixel 7a over USB usbmux (Windows 127.0.0.1:27015 or Linux /var/run/usbmuxd).

usage: usbmux-reboot.py [bootloader | bootloader-cold]
"""
import os
import plistlib
import socket
import struct
import sys


def mux_request(message):
    if os.name == 'nt':
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.connect(('127.0.0.1', 27015))
    else:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.connect('/var/run/usbmuxd')
    body = plistlib.dumps(message)
    s.sendall(struct.pack('<IIII', 16 + len(body), 1, 8, 1) + body)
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
    return s, plistlib.loads(data)


_, listing = mux_request({'MessageType': 'ListDevices'})
devices = listing.get('DeviceList', [])
if not devices:
    sys.exit('usbmux-reboot: no device (is Apple Mobile Device Service / usbmuxd running?)')
port = {'bootloader': 2, 'bootloader-cold': 4}.get(sys.argv[1] if sys.argv[1:] else '', 3)
mux_request({'MessageType': 'Connect', 'DeviceID': devices[0]['DeviceID'], 'PortNumber': socket.htons(port)})
print('usbmux-reboot: asked for', {2: 'the bootloader', 4: 'the bootloader (cold reset)'}.get(port, 'a restart'))
