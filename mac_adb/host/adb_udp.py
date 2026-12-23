#!/usr/bin/env python3
"""The Zynq's ADB adapter (mac_adb/fw/adb_zynq.c behind designs/hdmi_osrx) as if it were the Uno's serial port:
UdpPort has the write / read / close that adb_link.AdbLink uses, takes the same 5-byte frames and gives the same
"ST ..." line on a status frame. adb_link opens it for port names "fpga" and "udp:<address>".

UDP can lose packets and a lost key release is a stuck key, so every frame carries a sequence number and is sent
again until the adapter has answered it (the adapter carries a repeated frame out only once). write() returns when
all its frames are answered and raises OSError when the adapter stays silent for TRIES x TIMEOUT.
Part of the ACZ7015 repository, GPL-3.0."""
import random
import socket
import struct
import threading
import time

DEFAULT_IP = '192.168.1.50'
PORT = 5000
TIMEOUT = 0.03          # an answer takes well under 1 ms, up to about 8 ms while the adapter talks to the Mac
TRIES = 16
SEND = 16               # hdmi_eth.v's command for adb_bridge.v
HELLO, STATUS = 0, 5


def packet(cmd, a, b, session, seq):
    return b'ACZ1' + bytes([SEND, cmd, a, b, 0, session, seq])


def decode(raw):
    """The adapter's answer (adb_zynq.c), or None if the packet is something else."""
    if len(raw) < 60 or raw[:4] != b'ACZS' or raw[28:30] != b'\xad\xb1':
        return None
    e = raw[28:60]
    u16 = lambda i: struct.unpack_from('>H', e, i)[0]
    f = e[4]
    return {
        'session': e[2], 'seq': e[3], 'taken': bool(f & 1), 'say_hello': bool(f & 2),
        'up': u16(8), 'bus': f >> 2 & 1, 'last': '%02X' % e[6], 'cmd': u16(10), 'rst': e[28],
        'kb': '%d,%d,%d' % (e[12] >> 4, e[13], e[15] & 1), 'ms': '%d,%d,%d' % (e[12] & 15, e[14], e[15] >> 1 & 1),
        'led': e[5], 'caps': f >> 5 & 1, 'kq': e[7], 'kr': u16(16), 'mr': u16(18), 'srq': u16(20), 'col': u16(22),
        'late': e[24], 'lst': e[25], 'ovf': e[26], 'lost': 0, 'wd': e[27], 'psw': f >> 3 & 1, 'bad': e[29],
        'cut': f >> 4 & 1, 'gap': u16(30), 'hot': f >> 6 & 1,
    }


STATUS_KEYS = ('up', 'bus', 'last', 'cmd', 'rst', 'kb', 'ms', 'led', 'caps', 'kq', 'kr', 'mr', 'srq', 'col', 'late',
               'lst', 'ovf', 'lost', 'wd', 'psw', 'bad', 'cut', 'gap', 'hot')


class UdpPort:
    def __init__(self, ip=DEFAULT_IP, port=PORT):
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect(self.addr)            # answers from elsewhere are not taken
        self.lock = threading.Lock()
        self.lines = b''
        self.have = threading.Condition()
        self.closed = False
        self.resent = 0
        self.session = self.seq = 0
        try:
            self._hello()
        except OSError:
            self.sock.close()
            raise

    def _exchange(self, cmd, a, b):
        """One frame with the present sequence number, repeated until its answer comes."""
        data = packet(cmd, a, b, self.session, self.seq)
        for attempt in range(TRIES):
            if self.closed:
                raise OSError('closed')
            if attempt:
                self.resent += 1
            end = time.monotonic() + TIMEOUT
            try:
                self.sock.send(data)
                while True:
                    left = end - time.monotonic()
                    if left <= 0:
                        break
                    self.sock.settimeout(left)
                    ans = decode(self.sock.recv(2048))
                    if ans and ans['session'] == self.session and ans['seq'] == self.seq:
                        return ans
            except TimeoutError:
                pass
            except ConnectionError:             # an ICMP answer: nobody listens there (yet)
                time.sleep(max(0.0, end - time.monotonic()))
        raise OSError('no answer from the ADB adapter at %s:%d' % self.addr)

    def _hello(self):
        self.session, self.seq = random.randrange(256), random.randrange(256)
        if not self._exchange(HELLO, 0, 0)['taken']:
            raise OSError('the ADB adapter refused the session')

    def _frame(self, cmd, a, b):
        self.seq = (self.seq + 1) & 0xFF
        ans = self._exchange(cmd, a, b)
        if ans['say_hello']:                    # the adapter restarted, or four other programs came in meanwhile
            self._hello()
            self.seq = (self.seq + 1) & 0xFF
            ans = self._exchange(cmd, a, b)
            if ans['say_hello']:
                raise OSError('another program keeps taking the ADB adapter over')
        return ans

    # ---- what AdbLink uses ----
    def write(self, data):
        if len(data) % 5:
            raise ValueError('whole frames only')
        with self.lock:
            if self.closed:
                raise OSError('closed')
            for i in range(0, len(data), 5):
                _, cmd, a, b, _ = data[i:i + 5]
                ans = self._frame(cmd, a, b)
                if cmd == STATUS:
                    text = 'ST ' + ' '.join('%s=%s' % (k, ans[k]) for k in STATUS_KEYS) + '\n'
                    with self.have:
                        self.lines += text.encode()
                        self.have.notify_all()
        return len(data)

    def read(self, n):
        with self.have:
            if not self.lines and not self.closed:
                self.have.wait(0.05)
            if self.closed:
                raise OSError('closed')
            out, self.lines = self.lines[:n], self.lines[n:]
            return out

    def reset_input_buffer(self):
        with self.have:
            self.lines = b''

    def close(self):
        self.closed = True
        with self.have:
            self.have.notify_all()
        self.sock.close()
