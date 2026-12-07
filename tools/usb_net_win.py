#!/usr/bin/env python3
"""Windows user-space SLIP Ethernet + NAT bridge over Apple 05ac:12a8 CDC-ACM COM port (usb_net=1)."""
import ctypes
from ctypes import wintypes
import os
import queue
import re
import select
import socket
import struct
import subprocess
import sys
import threading
import time

GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
FILE_FLAG_OVERLAPPED = 0x40000000
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
ERROR_IO_PENDING = 997
ERROR_OPERATION_ABORTED = 995
SETDTR = 5
CLRDTR = 6
SETRTS = 3
PURGE_RXCLEAR = 0x0008
PURGE_TXCLEAR = 0x0004

SLIP_END = 0xC0
SLIP_ESC = 0xDB
SLIP_ESC_END = 0xDC
SLIP_ESC_ESC = 0xDD

GW_MAC = b"\x02\x4c\x59\x4e\x00\x01"
GW_IP = socket.inet_aton("10.0.2.2")
DNS_IP = socket.inet_aton("10.0.2.3")
UPSTREAM_DNS = os.environ.get("HAKIOS_DNS", "1.1.1.1")
CLIENT_IP = socket.inet_aton("10.0.2.15")
SUBNET_MASK = socket.inet_aton("255.255.255.0")
CACHE_PORT = 31415
CACHE_OUT_DIR = os.environ.get("HAKIOS_CACHE_OUT", os.path.join(os.getcwd(), "metal-cache-mali"))
BLK_IMAGE_PATH = os.environ.get("HAKIOS_BLK_IMAGE", os.path.join(os.getcwd(), "var_data.hfs"))
HBLK_HDR_FMT = "<4sBBHIIQ"
HBLK_HDR_SIZE = struct.calcsize(HBLK_HDR_FMT)

kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
kernel32.CreateFileW.restype = wintypes.HANDLE
kernel32.CreateEventW.restype = wintypes.HANDLE


class OVERLAPPED(ctypes.Structure):
    _fields_ = [
        ("Internal", ctypes.c_size_t),
        ("InternalHigh", ctypes.c_size_t),
        ("Offset", wintypes.DWORD),
        ("OffsetHigh", wintypes.DWORD),
        ("hEvent", wintypes.HANDLE),
    ]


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


def find_iphone_com_port():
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


class COMSTAT(ctypes.Structure):
    _fields_ = [
        ("Flags", wintypes.DWORD),
        ("cbInQue", wintypes.DWORD),
        ("cbOutQue", wintypes.DWORD),
    ]


def open_com(port):
    h = kernel32.CreateFileW(
        f"\\\\.\\{port}",
        GENERIC_READ | GENERIC_WRITE,
        0,
        None,
        OPEN_EXISTING,
        FILE_FLAG_OVERLAPPED,
        None,
    )
    if h == INVALID_HANDLE_VALUE:
        raise OSError(ctypes.get_last_error(), f"CreateFileW({port}) failed")
    kernel32.SetupComm(h, 65536, 65536)
    dcb = DCB()
    dcb.DCBlength = ctypes.sizeof(DCB)
    if kernel32.GetCommState(h, ctypes.byref(dcb)):
        dcb.BaudRate = 115200
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        # fBinary=1, fDtrControl=0, fRtsControl=0, disable flow control/parity
        dcb.fBitFields = (dcb.fBitFields & ~0x3F33) | 0x00000001
        kernel32.SetCommState(h, ctypes.byref(dcb))
    timeouts = COMMTIMEOUTS(0xFFFFFFFF, 0xFFFFFFFF, 50, 0, 5000)
    kernel32.SetCommTimeouts(h, ctypes.byref(timeouts))
    kernel32.EscapeCommFunction(h, CLRDTR)
    time.sleep(0.3)
    kernel32.PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR)
    kernel32.EscapeCommFunction(h, SETDTR)
    kernel32.EscapeCommFunction(h, SETRTS)
    return h


def csum16(data):
    if len(data) & 1:
        data = data + b"\x00"
    s = sum(struct.unpack(f">{len(data)//2}H", data))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return (~s) & 0xFFFF


def transport_csum(proto, src_ip, dst_ip, payload):
    pseudo = src_ip + dst_ip + struct.pack("!BBH", 0, proto, len(payload))
    return csum16(pseudo + payload)


def slip_encode(frame):
    out = bytearray([SLIP_END])
    for b in frame:
        if b == SLIP_END:
            out.extend((SLIP_ESC, SLIP_ESC_END))
        elif b == SLIP_ESC:
            out.extend((SLIP_ESC, SLIP_ESC_ESC))
        else:
            out.append(b)
    out.append(SLIP_END)
    return bytes(out)


def seq_lt(a, b):
    return ((a - b) & 0xFFFFFFFF) > 0x80000000


def seq_le(a, b):
    return a == b or seq_lt(a, b)


class TcpSession:
    def __init__(self, key, client_mac, src_ip, src_port, dst_ip, dst_port, client_seq, client_win):
        self.key = key
        self.client_mac = client_mac
        self.src_ip = src_ip
        self.src_port = src_port
        self.dst_ip = dst_ip
        self.dst_port = dst_port
        self.rcv_nxt = (client_seq + 1) & 0xFFFFFFFF
        self.iss = int(time.monotonic() * 1000000) & 0xFFFFFFFF
        self.snd_una = self.iss
        self.snd_nxt = (self.iss + 1) & 0xFFFFFFFF
        self.client_win = max(client_win, 4096)
        self.state = "CONNECTING"
        self.sock = None
        self.is_cache_sink = (dst_ip == GW_IP and dst_port == CACHE_PORT)
        self.cache_buf = bytearray()
        self.out_buf = bytearray()  # phone -> host
        self.in_buf = bytearray()   # host -> phone
        self.unacked = []           # list of [seq, flags, payload, last_tx]
        self.ooo = {}
        self.client_fin = False
        self.host_eof = False
        self.sent_fin = False
        self.last_active = time.monotonic()

        if self.is_cache_sink:
            self.state = "ESTABLISHED"
            print(f"[usb_net] cache_push connected from phone!", flush=True)
        else:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setblocking(False)
            try:
                err = s.connect_ex((socket.inet_ntoa(dst_ip), dst_port))
            except OSError:
                s.close()
                raise
            self.sock = s
            if err == 0:
                self.state = "ESTABLISHED"


class UsbNetBridge:
    def __init__(self, com_handle):
        self.h = com_handle
        self.rx_q = queue.Queue()
        self.stop_rx = threading.Event()
        self.rx_event = kernel32.CreateEventW(None, True, False, None)
        self.tx_event = kernel32.CreateEventW(None, True, False, None)
        self.blk_tx_buf = bytearray()
        self.tx_buf = bytearray()
        self.partial_frame_buf = None
        self.slip = bytearray()
        self.slip_esc = False
        self.slip_drop = False
        self.client_mac = None
        self.tcp = {}
        self.udp = {}  # (src_ip, src_port, dst_ip, dst_port) -> (sock, orig_dst_ip, last_ts)
        self.rx_frames = 0
        self.tx_frames = 0
        self.blk_reads = 0
        self.blk_writes = 0
        self.last_blk_ts = 0.0
        self.blk_file = None
        self.blk_size = 0
        self.last_stat = time.monotonic()
        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()

    def _rx_loop(self):
        buf = ctypes.create_string_buffer(32768)
        while not self.stop_rx.is_set():
            kernel32.ResetEvent(self.rx_event)
            ov = OVERLAPPED()
            ov.hEvent = self.rx_event
            rd = wintypes.DWORD(0)
            ok = kernel32.ReadFile(self.h, buf, 32768, ctypes.byref(rd), ctypes.byref(ov))
            if not ok:
                err = ctypes.get_last_error()
                if err == ERROR_IO_PENDING:
                    if not kernel32.GetOverlappedResult(self.h, ctypes.byref(ov), ctypes.byref(rd), True):
                        err = ctypes.get_last_error()
                        if err == ERROR_OPERATION_ABORTED or self.stop_rx.is_set():
                            break
                        self.rx_q.put((None, OSError(err, "ReadFile overlapped failed")))
                        break
                elif err == ERROR_OPERATION_ABORTED or self.stop_rx.is_set():
                    break
                else:
                    self.rx_q.put((None, OSError(err, "ReadFile failed")))
                    break
            if rd.value:
                self.rx_q.put((buf.raw[: rd.value], None))

    def close_com_io(self):
        self.stop_rx.set()
        try:
            kernel32.CancelIoEx(self.h, None)
        except Exception:
            pass
        if self.rx_thread.is_alive():
            self.rx_thread.join(timeout=1.0)
        for ev in (self.rx_event, self.tx_event):
            if ev:
                kernel32.CloseHandle(ev)

    def _open_blk(self):
        if self.blk_file is not None:
            return True
        if not os.path.exists(BLK_IMAGE_PATH):
            print(f"[usb_net] usb_blk0 backing image missing: {BLK_IMAGE_PATH}", flush=True)
            return False
        self.blk_file = open(BLK_IMAGE_PATH, "r+b", buffering=0)
        self.blk_file.seek(0, os.SEEK_END)
        self.blk_size = self.blk_file.tell()
        print(f"[usb_net] usb_blk0 attached: {BLK_IMAGE_PATH} ({self.blk_size // (1024 * 1024)} MiB)", flush=True)
        return True

    def close_blk(self):
        if self.blk_file is not None:
            try:
                self.blk_file.flush()
                os.fsync(self.blk_file.fileno())
                self.blk_file.close()
            except OSError:
                pass
            self.blk_file = None

    def _send_blk_resp(self, op, status, seq, length, offset, data=b""):
        hdr = struct.pack(HBLK_HDR_FMT, b"HBLK", op | 0x80, status, 0, seq, length, offset)
        self.blk_tx_buf.extend(slip_encode(hdr + data))

    def handle_blk(self, frame):
        if len(frame) < HBLK_HDR_SIZE:
            return
        magic, op, _status, _flags, seq, length, offset = struct.unpack_from(HBLK_HDR_FMT, frame, 0)
        if magic != b"HBLK":
            return
        self.last_blk_ts = time.monotonic()
        if not self._open_blk():
            self._send_blk_resp(op, 2, seq, 0, 0)
            return
        try:
            if op == 1:  # INFO
                self._send_blk_resp(op, 0, seq, 512, self.blk_size)
            elif op == 2:  # READ
                if offset + length > self.blk_size or length > 16384:
                    self._send_blk_resp(op, 5, seq, 0, offset)
                    return
                self.blk_file.seek(offset)
                data = self.blk_file.read(length)
                if len(data) != length:
                    self._send_blk_resp(op, 5, seq, 0, offset)
                    return
                self.blk_reads += 1
                self._send_blk_resp(op, 0, seq, length, offset, data)
            elif op == 3:  # WRITE
                payload = frame[HBLK_HDR_SIZE:]
                if offset + length > self.blk_size or len(payload) != length or length > 16384:
                    self._send_blk_resp(op, 5, seq, 0, offset)
                    return
                self.blk_file.seek(offset)
                written = self.blk_file.write(payload)
                if written != length:
                    self._send_blk_resp(op, 5, seq, 0, offset)
                    return
                self.blk_writes += 1
                self._send_blk_resp(op, 0, seq, length, offset)
            elif op == 4:  # FLUSH
                self.blk_file.flush()
                os.fsync(self.blk_file.fileno())
                self._send_blk_resp(op, 0, seq, 0, 0)
            else:
                self._send_blk_resp(op, 22, seq, 0, 0)
        except OSError as exc:
            print(f"[usb_net] usb_blk0 I/O error (op={op} off={offset} len={length}): {exc}", flush=True)
            self._send_blk_resp(op, 5, seq, 0, offset)

    def _pump_com(self):
        did_io = False
        for _ in range(8):
            active_buf = self.partial_frame_buf
            if active_buf is None:
                active_buf = self.blk_tx_buf if self.blk_tx_buf else self.tx_buf
            if not active_buf:
                break
            written = wintypes.DWORD(0)
            count = min(len(active_buf), 3500)
            if self.partial_frame_buf is self.tx_buf and self.blk_tx_buf:
                end = active_buf.find(SLIP_END, 0, count)
                if end >= 0:
                    count = end + 1
            # End each USB transfer with a short packet without inserting bytes into SLIP.
            if count % 512 == 0:
                count -= 1
            chunk = bytes(active_buf[:count])
            kernel32.ResetEvent(self.tx_event)
            ov = OVERLAPPED()
            ov.hEvent = self.tx_event
            ok = kernel32.WriteFile(self.h, chunk, len(chunk), ctypes.byref(written), ctypes.byref(ov))
            if not ok:
                err = ctypes.get_last_error()
                if err == ERROR_IO_PENDING:
                    if not kernel32.GetOverlappedResult(self.h, ctypes.byref(ov), ctypes.byref(written), True):
                        raise OSError(ctypes.get_last_error(), "WriteFile overlapped failed")
                else:
                    raise OSError(err, "WriteFile failed")
            if written.value:
                self.partial_frame_buf = None if chunk[written.value - 1] == SLIP_END else active_buf
                del active_buf[:written.value]
                did_io = True
            else:
                break
        while True:
            try:
                raw, err = self.rx_q.get_nowait()
            except queue.Empty:
                break
            if err is not None:
                raise err
            did_io = True
            for b in raw:
                if b == SLIP_END:
                    if not self.slip_drop and len(self.slip) >= 14:
                        self.handle_frame(bytes(self.slip))
                    self.slip.clear()
                    self.slip_esc = False
                    self.slip_drop = False
                elif self.slip_drop:
                    continue
                elif self.slip_esc:
                    self.slip_esc = False
                    if b == SLIP_ESC_END:
                        self.slip.append(SLIP_END)
                    elif b == SLIP_ESC_ESC:
                        self.slip.append(SLIP_ESC)
                    else:
                        self.slip_drop = True
                elif b == SLIP_ESC:
                    self.slip_esc = True
                else:
                    if len(self.slip) < 20000:
                        self.slip.append(b)
                    else:
                        self.slip_drop = True
        return did_io

    def send_eth(self, dst_mac, ethertype, payload):
        frame = dst_mac + GW_MAC + struct.pack("!H", ethertype) + payload
        self.tx_buf.extend(slip_encode(frame))
        self.tx_frames += 1

    def send_ip(self, dst_mac, src_ip, dst_ip, proto, payload, ip_id=0):
        ihl_ver = 0x45
        total_len = 20 + len(payload)
        hdr = struct.pack("!BBHHHBBH4s4s", ihl_ver, 0, total_len, ip_id & 0xFFFF, 0x4000, 64, proto, 0, src_ip, dst_ip)
        hdr = hdr[:10] + struct.pack("!H", csum16(hdr)) + hdr[12:]
        self.send_eth(dst_mac, 0x0800, hdr + payload)

    def send_udp(self, dst_mac, src_ip, src_port, dst_ip, dst_port, data):
        uhdr = struct.pack("!HHHH", src_port, dst_port, 8 + len(data), 0)
        pkt = uhdr + data
        cs = transport_csum(17, src_ip, dst_ip, pkt)
        if cs == 0:
            cs = 0xFFFF
        pkt = pkt[:6] + struct.pack("!H", cs) + pkt[8:]
        self.send_ip(dst_mac, src_ip, dst_ip, 17, pkt)

    def send_tcp(self, sess, flags, seq, ack, data=b"", opts=b""):
        doff = (5 + len(opts) // 4) << 4
        hdr = struct.pack("!HHIIBBHHH", sess.dst_port, sess.src_port, seq & 0xFFFFFFFF, ack & 0xFFFFFFFF, doff, flags, 65535, 0, 0)
        seg = hdr + opts + data
        cs = transport_csum(6, sess.dst_ip, sess.src_ip, seg)
        seg = seg[:16] + struct.pack("!H", cs) + seg[18:]
        self.send_ip(sess.client_mac, sess.dst_ip, sess.src_ip, 6, seg)

    def send_tcp_rst(self, client_mac, src_ip, src_port, dst_ip, dst_port, ack):
        hdr = struct.pack("!HHIIBBHHH", dst_port, src_port, 0, ack & 0xFFFFFFFF, 0x50, 0x14, 0, 0, 0)
        cs = transport_csum(6, dst_ip, src_ip, hdr)
        hdr = hdr[:16] + struct.pack("!H", cs) + hdr[18:]
        self.send_ip(client_mac, dst_ip, src_ip, 6, hdr)

    def handle_arp(self, src_mac, payload):
        if len(payload) < 28:
            return
        htype, ptype, hlen, plen, op = struct.unpack("!HHBBH", payload[:8])
        sha, spa, tha, tpa = payload[8:14], payload[14:18], payload[18:24], payload[24:28]
        if op == 1 and htype == 1 and ptype == 0x0800 and tpa in (GW_IP, DNS_IP):
            reply = struct.pack("!HHBBH", 1, 0x0800, 6, 4, 2) + GW_MAC + tpa + sha + spa
            self.send_eth(src_mac, 0x0806, reply)

    def handle_dhcp(self, src_mac, payload):
        if len(payload) < 240:
            return
        op, htype, hlen, hops, xid, secs, flags = struct.unpack("!BBBBIHH", payload[:12])
        chaddr = payload[28:34]
        if op != 1 or payload[236:240] != b"\x63\x82\x53\x63":
            return
        opts = payload[240:]
        i = 0
        msg_type = None
        while i < len(opts):
            code = opts[i]
            i += 1
            if code == 255:
                break
            if code == 0:
                continue
            if i >= len(opts):
                break
            olen = opts[i]
            i += 1
            val = opts[i : i + olen]
            i += olen
            if code == 53 and olen >= 1:
                msg_type = val[0]
        if msg_type not in (1, 3):
            return
        reply_type = 2 if msg_type == 1 else 5
        bootp = bytearray(236)
        bootp[0:4] = b"\x02\x01\x06\x00"
        struct.pack_into("!I", bootp, 4, xid)
        struct.pack_into("!H", bootp, 10, flags)
        bootp[16:20] = CLIENT_IP
        bootp[20:24] = GW_IP
        bootp[28:34] = chaddr
        ropts = bytearray(b"\x63\x82\x53\x63")
        ropts.extend(bytes([53, 1, reply_type]))
        ropts.extend(bytes([54, 4]) + GW_IP)
        ropts.extend(bytes([51, 4]) + struct.pack("!I", 86400))
        ropts.extend(bytes([1, 4]) + SUBNET_MASK)
        ropts.extend(bytes([3, 4]) + GW_IP)
        ropts.extend(bytes([6, 4]) + DNS_IP)
        ropts.append(255)
        dst_ip = socket.inet_aton("255.255.255.255") if (flags & 0x8000) else CLIENT_IP
        dst_mac = b"\xff\xff\xff\xff\xff\xff" if (flags & 0x8000) else src_mac
        self.send_udp(dst_mac, GW_IP, 67, dst_ip, 68, bytes(bootp) + bytes(ropts))
        if reply_type == 2:
            print("[usb_net] DHCP OFFER -> 10.0.2.15", flush=True)
        elif reply_type == 5:
            print("[usb_net] DHCP ACK -> 10.0.2.15 (gw 10.0.2.2, dns 10.0.2.3)", flush=True)

    def handle_frame(self, frame):
        if frame[:4] == b"HBLK":
            self.handle_blk(frame)
            return
        self.rx_frames += 1
        src_mac = frame[6:12]
        ethertype = struct.unpack("!H", frame[12:14])[0]
        payload = frame[14:]
        self.client_mac = src_mac
        if ethertype == 0x0806:
            self.handle_arp(src_mac, payload)
            return
        if ethertype != 0x0800 or len(payload) < 20:
            return
        ihl = (payload[0] & 0x0F) * 4
        if ihl < 20 or len(payload) < ihl:
            return
        tot_len, _, _, _, proto, _ = struct.unpack("!HHHBBH", payload[2:12])
        src_ip, dst_ip = payload[12:16], payload[16:20]
        ip_data = payload[ihl : min(len(payload), tot_len)]

        if proto == 1 and len(ip_data) >= 8 and ip_data[0] == 8 and dst_ip in (GW_IP, DNS_IP):
            reply = b"\x00\x00\x00\x00" + ip_data[4:]
            reply = reply[:2] + struct.pack("!H", csum16(reply)) + reply[4:]
            self.send_ip(src_mac, dst_ip, src_ip, 1, reply)
        elif proto == 17 and len(ip_data) >= 8:
            sp, dp, ulen, _ = struct.unpack("!HHHH", ip_data[:8])
            udata = ip_data[8 : min(len(ip_data), ulen)]
            if sp == 68 and dp == 67:
                self.handle_dhcp(src_mac, udata)
                return
            key = (src_ip, sp, dst_ip, dp)
            entry = self.udp.get(key)
            if entry is None:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.setblocking(False)
                self.udp[key] = [s, dst_ip, time.monotonic()]
            else:
                entry[2] = time.monotonic()
                s = entry[0]
            real_dst = UPSTREAM_DNS if (dst_ip == DNS_IP and dp == 53) else socket.inet_ntoa(dst_ip)
            try:
                s.sendto(udata, (real_dst, dp))
            except OSError:
                pass
        elif proto == 6 and len(ip_data) >= 20:
            sp, dp, seq, ack, off_fl, win = struct.unpack("!HHIIHH", ip_data[:16])
            doff = (off_fl >> 12) * 4
            flags = off_fl & 0x3F
            if doff < 20 or len(ip_data) < doff:
                return
            tdata = ip_data[doff:]
            key = (src_ip, sp, dst_ip, dp)
            sess = self.tcp.get(key)

            if flags & 0x04:  # RST
                if sess:
                    self._close_tcp(key, sess)
                return

            if (flags & 0x02) and sess is None:  # SYN
                try:
                    sess = TcpSession(key, src_mac, src_ip, sp, dst_ip, dp, seq, win)
                except OSError:
                    self.send_tcp_rst(src_mac, src_ip, sp, dst_ip, dp, (seq + 1) & 0xFFFFFFFF)
                    return
                self.tcp[key] = sess
                if sess.state == "ESTABLISHED":
                    opts = struct.pack("!BBH", 2, 4, 1400)
                    self.send_tcp(sess, 0x12, sess.iss, sess.rcv_nxt, opts=opts)
                    sess.unacked.append([sess.iss, 0x12, opts, b"", time.monotonic()])
                return

            if sess is None:
                if not (flags & 0x04):
                    self.send_tcp_rst(src_mac, src_ip, sp, dst_ip, dp, seq + len(tdata))
                return

            sess.last_active = time.monotonic()
            sess.client_win = max(win, 1024)
            if flags & 0x10:  # ACK
                if seq_lt(sess.snd_una, ack) and seq_le(ack, sess.snd_nxt):
                    sess.snd_una = ack
                    while sess.unacked:
                        u = sess.unacked[0]
                        seg_end = (u[0] + len(u[3]) + (1 if (u[1] & 0x03) else 0)) & 0xFFFFFFFF
                        if seq_le(seg_end, sess.snd_una):
                            sess.unacked.pop(0)
                        else:
                            break
            if sess.state == "CONNECTING":
                return

            if tdata:
                if seq == sess.rcv_nxt:
                    self._deliver_to_host(sess, tdata)
                    sess.rcv_nxt = (sess.rcv_nxt + len(tdata)) & 0xFFFFFFFF
                    while sess.rcv_nxt in sess.ooo:
                        chunk = sess.ooo.pop(sess.rcv_nxt)
                        self._deliver_to_host(sess, chunk)
                        sess.rcv_nxt = (sess.rcv_nxt + len(chunk)) & 0xFFFFFFFF
                    self.send_tcp(sess, 0x10, sess.snd_nxt, sess.rcv_nxt)
                elif seq_lt(seq, sess.rcv_nxt):
                    self.send_tcp(sess, 0x10, sess.snd_nxt, sess.rcv_nxt)
                elif len(sess.ooo) < 32:
                    sess.ooo[seq] = tdata
                    self.send_tcp(sess, 0x10, sess.snd_nxt, sess.rcv_nxt)

            if (flags & 0x01) and seq == sess.rcv_nxt and not sess.client_fin:  # FIN
                sess.client_fin = True
                sess.rcv_nxt = (sess.rcv_nxt + 1) & 0xFFFFFFFF
                self.send_tcp(sess, 0x10, sess.snd_nxt, sess.rcv_nxt)
                if sess.is_cache_sink:
                    self._finish_cache_sink(sess)
                    self._close_tcp(key, sess)
                elif sess.sock and not sess.out_buf:
                    try:
                        sess.sock.shutdown(socket.SHUT_WR)
                    except OSError:
                        pass

    def _deliver_to_host(self, sess, data):
        if sess.is_cache_sink:
            sess.cache_buf.extend(data)
        else:
            sess.out_buf.extend(data)

    def _finish_cache_sink(self, sess):
        buf = bytes(sess.cache_buf)
        if not buf.startswith(b"HKMC0002"):
            print(f"[usb_net] cache_push bad magic ({len(buf)} bytes)", flush=True)
            return
        os.makedirs(CACHE_OUT_DIR, exist_ok=True)
        pos = 8
        count = 0
        while pos + 4 <= len(buf):
            (nlen,) = struct.unpack_from("<I", buf, pos)
            pos += 4
            if nlen == 0:
                break
            if pos + nlen + 16 > len(buf):
                break
            name = buf[pos : pos + nlen].decode("utf-8", "replace")
            pos += nlen
            size, _mtime = struct.unpack_from("<QQ", buf, pos)
            pos += 16
            data = buf[pos : pos + size]
            pos += size
            if "/" not in name and "\\" not in name and (name.endswith(".prog") or name.endswith(".log")):
                with open(os.path.join(CACHE_OUT_DIR, name), "wb") as f:
                    f.write(data)
                count += 1
        print(f"[usb_net] Saved {count} Mali cache files into {CACHE_OUT_DIR}!", flush=True)

    def _close_tcp(self, key, sess):
        if sess.sock:
            try:
                sess.sock.close()
            except OSError:
                pass
        self.tcp.pop(key, None)

    def poll_sockets(self, timeout=0.002):
        now = time.monotonic()
        rlist, wlist = [], []
        sock_to_udp = {}
        sock_to_tcp = {}

        for key, (s, orig_dst, ts) in list(self.udp.items()):
            if now - ts > 60:
                s.close()
                del self.udp[key]
                continue
            rlist.append(s)
            sock_to_udp[s] = (key, orig_dst)

        for key, sess in list(self.tcp.items()):
            if now - sess.last_active > 180 or (sess.client_fin and sess.sent_fin and not sess.unacked):
                self._close_tcp(key, sess)
                continue
            if sess.sock is None:
                continue
            sock_to_tcp[sess.sock] = (key, sess)
            if sess.state == "CONNECTING" or sess.out_buf:
                wlist.append(sess.sock)
            if sess.state == "ESTABLISHED" and not sess.host_eof and len(sess.in_buf) < 65536:
                rlist.append(sess.sock)

        if rlist or wlist:
            try:
                rr, ww, _ = select.select(rlist, wlist, [], timeout)
            except OSError:
                rr, ww = [], []
        else:
            if timeout > 0:
                time.sleep(timeout)
            rr, ww = [], []

        for s in rr:
            if s in sock_to_udp:
                key, orig_dst = sock_to_udp[s]
                src_ip, sp, _, dp = key
                try:
                    data, _ = s.recvfrom(4096)
                    if self.client_mac:
                        self.send_udp(self.client_mac, orig_dst, dp, src_ip, sp, data)
                except OSError:
                    pass
            elif s in sock_to_tcp:
                key, sess = sock_to_tcp[s]
                try:
                    data = s.recv(16384)
                except OSError:
                    self.send_tcp(sess, 0x14, sess.snd_nxt, sess.rcv_nxt)
                    self._close_tcp(key, sess)
                    continue
                if not data:
                    sess.host_eof = True
                else:
                    sess.in_buf.extend(data)
                    sess.last_active = now

        for s in ww:
            if s not in sock_to_tcp:
                continue
            key, sess = sock_to_tcp[s]
            if sess.state == "CONNECTING":
                err = s.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
                if err != 0:
                    self.send_tcp_rst(sess.client_mac, sess.src_ip, sess.src_port, sess.dst_ip, sess.dst_port, sess.rcv_nxt)
                    self._close_tcp(key, sess)
                else:
                    sess.state = "ESTABLISHED"
                    opts = struct.pack("!BBH", 2, 4, 1400)
                    self.send_tcp(sess, 0x12, sess.iss, sess.rcv_nxt, opts=opts)
                    sess.unacked.append([sess.iss, 0x12, opts, b"", now])
            elif sess.out_buf:
                try:
                    n = s.send(bytes(sess.out_buf))
                    del sess.out_buf[:n]
                    if sess.client_fin and not sess.out_buf:
                        s.shutdown(socket.SHUT_WR)
                except OSError:
                    self.send_tcp(sess, 0x14, sess.snd_nxt, sess.rcv_nxt)
                    self._close_tcp(key, sess)

        # Send pending TCP segments & handle retransmits (pace SLIP TX so HBLK stays responsive)
        for key, sess in list(self.tcp.items()):
            if sess.state != "ESTABLISHED":
                continue
            in_flight = (sess.snd_nxt - sess.snd_una) & 0xFFFFFFFF
            while sess.in_buf and in_flight < min(sess.client_win, 8192) and len(self.tx_buf) < 8192:
                chunk = bytes(sess.in_buf[:1400])
                del sess.in_buf[: len(chunk)]
                seq = sess.snd_nxt
                sess.snd_nxt = (sess.snd_nxt + len(chunk)) & 0xFFFFFFFF
                in_flight += len(chunk)
                self.send_tcp(sess, 0x18, seq, sess.rcv_nxt, data=chunk)
                sess.unacked.append([seq, 0x18, b"", chunk, now])
            if sess.host_eof and not sess.in_buf and not sess.sent_fin:
                sess.sent_fin = True
                seq = sess.snd_nxt
                sess.snd_nxt = (sess.snd_nxt + 1) & 0xFFFFFFFF
                self.send_tcp(sess, 0x11, seq, sess.rcv_nxt)
                sess.unacked.append([seq, 0x11, b"", b"", now])
            for u in sess.unacked[:2]:
                if now - u[4] > 0.4:
                    u[4] = now
                    self.send_tcp(sess, u[1], u[0], sess.rcv_nxt, data=u[3], opts=u[2])

    def run(self):
        print("[usb_net] SLIP NAT bridge active (gateway 10.0.2.2, phone 10.0.2.15, DNS 10.0.2.3 -> " + UPSTREAM_DNS + ")", flush=True)
        while True:
            did_io = self._pump_com()
            now = time.monotonic()
            if did_io or self.blk_tx_buf or self.tx_buf:
                wait_s = 0
            elif now - self.last_blk_ts < 0.05:
                wait_s = 0.0005
            else:
                wait_s = 0.002
            self.poll_sockets(wait_s)
            now = time.monotonic()
            if now - self.last_stat >= 5.0:
                self.last_stat = now
                if self.rx_frames or self.tx_frames or self.tcp or self.blk_reads or self.blk_writes:
                    print(
                        f"[usb_net] stats: rx={self.rx_frames} tx={self.tx_frames} tcp={len(self.tcp)} udp={len(self.udp)} "
                        f"blk_r={self.blk_reads} blk_w={self.blk_writes} q={len(self.blk_tx_buf) + len(self.tx_buf)}",
                        flush=True,
                    )
                    self.rx_frames = 0
                    self.tx_frames = 0
                    self.blk_reads = 0
                    self.blk_writes = 0


def main():
    try:
        ctypes.WinDLL("winmm").timeBeginPeriod(1)
    except OSError:
        pass
    fixed_port = sys.argv[1] if len(sys.argv) > 1 else None
    while True:
        port = fixed_port
        print("[usb_net] waiting for USB COM port...", flush=True)
        while not port:
            port = find_iphone_com_port()
            if port:
                break
            time.sleep(0.5)
        print(f"[usb_net] opening {port}", flush=True)
        h = None
        for _ in range(20):
            try:
                h = open_com(port)
                break
            except OSError:
                time.sleep(0.25)
        if not h:
            print(f"[usb_net] failed to open {port}, retrying...", flush=True)
            time.sleep(1.0)
            continue
        bridge = UsbNetBridge(h)
        try:
            bridge.run()
            break
        except KeyboardInterrupt:
            break
        except OSError as exc:
            print(f"[usb_net] COM error ({exc}), restarting USB link...", flush=True)
        finally:
            bridge.close_com_io()
            bridge.close_blk()
            for k in list(bridge.tcp.keys()):
                bridge._close_tcp(k, bridge.tcp[k])
            for s, _, _ in bridge.udp.values():
                try:
                    s.close()
                except OSError:
                    pass
            kernel32.CloseHandle(h)
        res = subprocess.run(
            ["pnputil", "/restart-device", r"USB\VID_1209&PID_484B\0000000000000000000000000000000000000000"],
            capture_output=True,
            text=True,
        )
        if res.returncode != 0:
            msg = (res.stdout + res.stderr).strip().replace("\r\n", " | ")
            print(f"[usb_net] pnputil restart returned {res.returncode}: {msg}", flush=True)
        time.sleep(1.0)


if __name__ == "__main__":
    main()
