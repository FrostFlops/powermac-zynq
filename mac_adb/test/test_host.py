#!/usr/bin/env python3
"""PC-side test of the ADB adapter software, without hardware: frame encoding, mouse splitting, the key table,
and hdmi_view.py's /input endpoint (with a fake serial port). Run by `python mac_adb/build.py test`.
Prints ACZ_ADB_HOST_PASS. Part of the ACZ7015 repository, GPL-3.0."""
import http.client
import json
import os
import socket
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, 'mac_adb', 'host'))
sys.path.insert(0, os.path.join(REPO, 'designs', 'hdmi_rx', 'host'))
import adb_link                      # noqa: E402
import hdmi_view                     # noqa: E402

fails = []


def check(name, cond, detail=''):
    if not cond:
        fails.append('%s %s' % (name, detail))


class FakeSerial:
    """Collects what is written; answers a status frame like the adapter."""

    def __init__(self):
        self.out = bytearray()
        self.pending = b''
        self.lock = threading.Lock()

    def write(self, data):
        with self.lock:
            self.out += data
            if bytes([0xA5, 5, 0, 0, 0x5F]) in data:
                self.pending += b'ST up=1 bus=1 cmd=12 kb=2,2,1 ms=3,1,1 led=7 lost=0\n'

    def read(self, n):
        time.sleep(0.005)
        with self.lock:
            d, self.pending = self.pending[:n], self.pending[n:]
        return d

    def close(self):
        pass

    def frames(self):
        with self.lock:
            b = bytes(self.out)
        out = []
        i = 0
        while i + 5 <= len(b):
            if b[i] != 0xA5:
                i += 1
                continue
            f = b[i:i + 5]
            check('checksum', (f[1] + f[2] + f[3] + 0x5A) & 0xFF == f[4], f.hex())
            out.append((f[1], f[2], f[3]))
            i += 5
        return [f for f in out if f != (2, 0, 0)]       # drop keep-alives

    def clear(self):
        with self.lock:
            self.out.clear()


def s8(v):
    return v - 256 if v > 127 else v


def test_link():
    fs = FakeSerial()
    link = adb_link.AdbLink(fs)
    try:
        check('frame', adb_link.frame(1, 0x80) == bytes([0xA5, 1, 0x80, 0, (1 + 0x80 + 0x5A) & 0xFF]))
        link.browser_key('KeyA', True)
        link.browser_key('KeyA', False)
        link.browser_key('AltLeft', True)        # Alt = Command by default
        link.browser_key('MetaLeft', True)       # Windows = Option
        link.browser_key('NoSuchKey', True)
        check('keys', fs.frames() == [(1, 0x00, 0), (1, 0x80, 0), (1, 0x37, 0), (1, 0x3A, 0)], str(fs.frames()))
        fs.clear()
        link.move(300, -200)
        mv = [(s8(a), s8(b)) for c, a, b in fs.frames() if c == 2]
        check('move split', sum(x for x, _ in mv) == 300 and sum(y for _, y in mv) == -200
              and all(-127 <= x <= 127 and -127 <= y <= 127 for x, y in mv), str(mv))
        fs.clear()
        link.mouse_scale = 0.5
        for _ in range(3):
            link.move(1, 1)                      # 1.5 counts in total: one sent, the half kept
        mv = [(s8(a), s8(b)) for c, a, b in fs.frames() if c == 2]
        check('fractional motion', sum(x for x, _ in mv) == 1 and sum(y for _, y in mv) == 1, str(mv))
        link.mouse_scale = 1.0
        fs.clear()
        link.power_pulse(500)
        check('power pulse', fs.frames() == [(4, 0, 50)], str(fs.frames()))
        st = link.status()
        check('status parsed', st is not None and st.get('kb') == '2,2,1', str(st))
        fs.clear()
        time.sleep(0.6)
        with fs.lock:
            raw = bytes(fs.out)
        check('keep-alive frames', bytes([0xA5, 2, 0, 0, 0x5C]) in raw, raw.hex())
        link2 = adb_link.AdbLink(FakeSerial(), alt_as='option')
        check('alt as option', adb_link.key_code('AltLeft', 'option') == 0x3A
              and adb_link.key_code('MetaLeft', 'option') == 0x37 and adb_link.key_code('AltRight', 'option') == 0x7C)
        link2.close()
    finally:
        link.close()


def test_table():
    t = adb_link.ADB_KEYS
    aliases = {('PrintScreen', 'F13'), ('ScrollLock', 'F14'), ('Pause', 'F15'), ('Insert', 'Help')}
    by_code = {}
    for k, v in t.items():
        by_code.setdefault(v, []).append(k)
    for v, ks in by_code.items():
        if len(ks) > 1:
            check('table duplicates', tuple(sorted(ks, key=lambda x: x != ks[0])) in aliases
                  or tuple(ks) in aliases or tuple(reversed(ks)) in aliases, '%02X %s' % (v, ks))
    # spot checks against Apple's Extended Keyboard codes (Guide, fig. 8-10; TMK and QuokkADB tables)
    want = {'KeyA': 0x00, 'KeyQ': 0x0C, 'Digit5': 0x17, 'Digit6': 0x16, 'Enter': 0x24, 'Escape': 0x35,
            'Backspace': 0x33, 'Delete': 0x75, 'F1': 0x7A, 'F12': 0x6F, 'ArrowUp': 0x3E, 'NumpadEnter': 0x4C,
            'Numpad8': 0x5B, 'NumpadEqual': 0x51, 'Power': 0x7F, 'Backquote': 0x32, 'IntlBackslash': 0x0A}
    for k, v in want.items():
        check('code %s' % k, t.get(k) == v, '%r' % t.get(k))
    for ch in 'Hello, World! 1+1=2 ~_|':
        code, _ = adb_link.char_key(ch)
        check('typeable %r' % ch, code in t)


class FakeVideo:
    median_n = 1


def test_http():
    fs = FakeSerial()
    adb = adb_link.AdbLink(fs, keepalive=False)
    srv = hdmi_view.ThreadingHTTPServer(('127.0.0.1', 0), hdmi_view.make_handler(FakeVideo(), False, adb))
    port = srv.server_port
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def req(method, path, body=None, headers=None):
        c = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
        h = {'Host': '127.0.0.1:%d' % port, 'Connection': 'close'}
        h.update(headers or {})
        c.request(method, path, body=body, headers=h)
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, data

    try:
        st, body = req('GET', '/config')
        check('config adb', st == 200 and json.loads(body)['adb'] is True, body)
        events = [['k', 'KeyB', 1], ['k', 'KeyB', 0], ['m', 5, -3], ['b', 0, 1], ['b', 0, 0],
                  ['b', 2, 1], ['b', 2, 0], ['p', 500], ['h'], ['r']]
        st, body = req('POST', '/input', json.dumps(events), {'Content-Type': 'application/json',
                                                             'Origin': 'http://127.0.0.1:%d' % port})
        check('post ok', st == 200, body)
        got = fs.frames()
        want = [(1, 0x0B, 0), (1, 0x8B, 0), (2, 5, 0xFD), (3, 1, 0), (3, 0, 0),
                (7, 1, 0), (7, 0, 0), (4, 0, 50), (6, 0, 0)]       # the heartbeat is a (2, 0, 0) keep-alive
        check('post events', got == want, '%s' % got)
        fs.clear()
        st, _ = req('POST', '/input', json.dumps([['k', 'KeyA', 1]]),
                    {'Content-Type': 'application/json', 'Origin': 'http://evil.example'})
        check('foreign origin refused', st == 403 and not fs.frames(), str(st))
        st, _ = req('POST', '/input', 'k=1', {'Content-Type': 'application/x-www-form-urlencoded'})
        check('form post refused', st == 415 and not fs.frames(), str(st))
        c = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
        c.request('POST', '/input', body='[]', headers={'Host': 'attacker.example', 'Content-Type': 'application/json',
                                                         'Connection': 'close'})
        check('foreign host refused', c.getresponse().status == 403)
        c.close()
        st, _ = req('GET', '/config')
        time.sleep(0.7)
        check('no keep-alive without the page', not fs.frames() and bytes([0xA5, 2, 0, 0, 0x5C]) not in bytes(fs.out),
              bytes(fs.out).hex())
        c = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
        c.request('GET', '/config', headers={'Host': '127.0.0.1:%d' % port, 'Connection': 'close'})
        r = c.getresponse()
        check('no framing', r.getheader('X-Frame-Options') == 'DENY', str(r.getheaders()))
        r.read()
        c.close()
        st, body = req('GET', '/adb')
        check('adb status', st == 200 and json.loads(body)['status']['kb'] == '2,2,1', body)
    finally:
        srv.shutdown()
        adb.close()


def test_reconnect():
    """A port that goes away and comes back: sends fail fast while it is gone, one reopen, no deadlock."""
    class Port(FakeSerial):
        dead = False

        def write(self, data):
            if Port.dead:
                raise OSError('gone')
            super().write(data)

        def read(self, n):
            if Port.dead:
                time.sleep(0.01)
                raise OSError('gone')
            return super().read(n)
    opened = []

    def fake_open(name):
        if Port.dead and opened:
            raise OSError('not there')
        q = Port()
        opened.append(q)
        return q
    real = adb_link.open_port
    adb_link.open_port = fake_open
    try:
        link = adb_link.AdbLink('COMTEST', keepalive=False)
        link.ping()
        Port.dead = True
        time.sleep(0.2)
        t = time.perf_counter()
        try:
            link.ping()
            check('send fails while unplugged', False)
        except OSError:
            pass
        check('fails fast', time.perf_counter() - t < 0.3, '%.2f s' % (time.perf_counter() - t))
        Port.dead = False
        end = time.time() + 3
        while link.reconnects < 1 and time.time() < end:
            time.sleep(0.05)
        time.sleep(0.2)
        check('one reopen', link.reconnects == 1, str(link.reconnects))
        link.ping()
        check('works again', bytes([0xA5, 2, 0, 0, 0x5C]) in bytes(opened[-1].out), '')
        Port.dead = True
        t = time.perf_counter()
        link.close()
        check('close does not hang while unplugged', time.perf_counter() - t < 1.0, '%.2f s' % (time.perf_counter() - t))
    finally:
        adb_link.open_port = real
        Port.dead = False


class FakeZynq:
    """The adapter's side of the UDP protocol (adb_zynq.c's frames()), on localhost, losing packets both ways."""

    def __init__(self, loss=0.0):
        import random
        import socket
        self.rng, self.loss = random.Random(3), loss
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(('127.0.0.1', 0))
        self.s.settimeout(0.05)
        self.port = self.s.getsockname()[1]
        self.done, self.on = [], True
        self.ses, self.held, self.wd, self.delay = {}, {}, 0, 0.0      # id -> [last number, time]; key -> session
        self.th = threading.Thread(target=self.serve, daemon=True)
        self.th.start()

    def serve(self):
        while self.on:
            for k, sess in list(self.held.items()):         # the watchdog: per session
                if time.monotonic() - self.ses[sess][1] > 1.5:
                    self.held.clear()
                    self.wd += 1
                    break
            try:
                d, who = self.s.recvfrom(2048)
            except (TimeoutError, ConnectionError):
                continue
            except OSError:
                return
            check('packet layout', len(d) == 11 and d[:5] == b'ACZ1\x10' and d[8] == 0, d.hex())
            if self.rng.random() < self.loss:
                continue
            cmd, a, b, sess, seq = d[5], d[6], d[7], d[9], d[10]
            flags = 1
            known = self.ses.get(sess)
            if cmd == 0:
                self.ses[sess] = [seq, time.monotonic()]
            elif known and seq == known[0]:
                known[1] = time.monotonic()
            elif known and seq == (known[0] + 1) & 255:
                known[:] = [seq, time.monotonic()]
                if (cmd, a, b) != (2, 0, 0):
                    self.done.append((cmd, a, b))
                if cmd == 1 and not a & 0x80:
                    self.held[a] = sess
                elif cmd == 1:
                    self.held.pop(a & 0x7F, None)
                elif cmd == 6:
                    self.held.clear()
            else:
                flags = 2
            if self.delay:
                time.sleep(self.delay * self.rng.random())
            if self.rng.random() < self.loss:
                continue
            e = bytearray(32)
            e[0:5] = bytes([0xAD, 0xB1, sess, seq, flags | 4 | 32])
            e[5], e[6], e[7] = 2, 0x3C, 1
            e[8:16] = bytes([0, 9, 0x12, 0x34, 0x83, 3, 1, 3])
            e[16:24] = bytes([0, 5, 0, 6, 0, 7, 0, 8])
            e[24:32] = bytes([1, 2, 3, 4, 5, 6, 0, 7])
            self.s.sendto(b'ACZS' + b'\xff' * 4 + bytes(20) + bytes(e) + bytes(4), who)

    def close(self):
        self.on = False
        self.th.join()
        self.s.close()


def test_udp():
    import adb_udp
    z = FakeZynq(loss=0.25)
    port = adb_udp.UdpPort('127.0.0.1', z.port)
    link = adb_link.AdbLink(port, keepalive=False)
    want = []
    try:
        for i in range(60):
            link.key(i, True)
            link.key(i, False)
            want += [(1, i, 0), (1, i | 0x80, 0)]
        link.move(200, -5)
        want += [(2, 127, 0xFB), (2, 73, 0)]
        check('every frame once and in order through 25 % loss', z.done == want, '%d of %d' % (len(z.done), len(want)))
        check('some were sent again', port.resent > 10, str(port.resent))
        z.loss = 0.0
        st = link.status()
        check('status line', st is not None and st['kb'] == '8,3,1' and st['ms'] == '3,1,1' and st['cmd'] == '4660'
              and st['led'] == '2' and st['caps'] == '1' and st['lost'] == '0' and st['gap'] == '7', str(st))
        # the adapter restarts: hello again, the frame is not lost
        z.ses.clear()
        z.done.clear()
        link.key(5, True)
        check('session again after a restart', z.done == [(1, 5, 0)], str(z.done))
        # two programs at once, from two threads, with loss and a slow adapter: every move exactly once, no error
        z.done.clear()
        z.loss, z.delay = 0.1, 0.003
        link2 = adb_link.AdbLink(adb_udp.UdpPort('127.0.0.1', z.port), keepalive=False)
        errors = []

        def burst(who, value):
            try:
                for _ in range(100):
                    who.move_raw(value, 0)
            except OSError as exc:
                errors.append(str(exc))
        both = [threading.Thread(target=burst, args=x) for x in ((link, 1), (link2, 2))]
        for x in both:
            x.start()
        for x in both:
            x.join()
        check('two programs, every frame once', not errors and z.done.count((2, 1, 0)) == 100
              and z.done.count((2, 2, 0)) == 100, '%s %d %d' % (errors, z.done.count((2, 1, 0)), z.done.count((2, 2, 0))))
        link2.close()
        z.delay = 0.0
        # gone: an error within about TRIES x TIMEOUT, not a hang
        z.loss = 1.0
        t = time.perf_counter()
        try:
            link.key(1, True)
            check('silence is an error', False)
        except OSError:
            pass
        check('and comes soon', time.perf_counter() - t < 1.0, '%.2f s' % (time.perf_counter() - t))
    finally:
        link.close()
        z.close()
    # the port name "udp:..." opens by itself again after the adapter was away
    z = FakeZynq()
    real, adb_udp.PORT = adb_udp.UdpPort, z.port
    adb_udp.UdpPort = lambda ip: real(ip, z.port)
    try:
        link = adb_link.AdbLink('udp:127.0.0.1', keepalive=False)
        z.loss = 1.0                    # (packets that are "lost" still arrive at the fake: it ignores them)
        try:
            link.key(1, True)
        except OSError:
            pass
        z.loss = 0.0
        end = time.time() + 4
        while not link.reconnects and time.time() < end:
            time.sleep(0.05)
        z.done.clear()
        link.key(7, True)
        check('opened again', link.reconnects == 1 and z.done == [(1, 7, 0)], '%d %s' % (link.reconnects, z.done))
        # a release that falls into an outage: after it nothing may stay held, although the heartbeat goes on
        z.loss = 1.0
        try:
            link.key(7, False)
        except OSError:
            pass
        z.loss = 0.0
        end = time.time() + 4
        while link.reconnects < 2 and time.time() < end:
            time.sleep(0.05)
        link.ping()
        check('release lost in an outage', link.reconnects == 2 and not z.held and z.wd == 0, '%s %d' % (z.held, z.wd))
        link.close()
    finally:
        adb_udp.UdpPort = real
        z.close()


def test_viewer_outage():
    """The board loses power under the viewer and comes back: the picture must go on by itself."""
    board = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    board.bind(('127.0.0.1', 0))
    board.settimeout(3)
    addr = board.getsockname()

    class NoRoute:                              # a socket whose sends fail as they do with the board off
        def __init__(self, sock):
            self.sock, self.failed = sock, 0

        def sendto(self, *a):
            self.failed += 1
            raise OSError(10065, 'no route to host')

        def __getattr__(self, name):
            return getattr(self.sock, name)

    def frame(host, number):                    # 4 x 2 pixels, the first packet of the next frame publishes it
        for line in range(2):
            board.sendto(bytes([number, 0x48, 0, line, 0, 0, 0, 8]) + bytes([number]) * 8, host)

    def command_5():
        try:
            while True:
                data, host = board.recvfrom(100)
                if data == hdmi_view.command(5, 1):
                    return host
        except OSError:
            return None

    link = hdmi_view.Link('127.0.0.1', 1)
    link.fpga = addr
    link.set_size(4, 2)
    link.video = True
    host = command_5()
    check('viewer: asks for video', host is not None)
    for n in (200, 201):
        frame(host, n)
    got = link.newest_frame(0, 1)
    check('viewer: a frame before the outage', got is not None and got[1] == bytes([200]) * 16)
    real, link.sock = link.sock, NoRoute(link.sock)
    link.stats['fps'] = 37.0
    time.sleep(1.2)
    check('viewer: keeps trying while the board is off', link.sock.failed >= 2)
    check('viewer: does not show an old frame rate', link.stats['fps'] == 0.0)
    check('viewer: status while the board is off', link.status(tries=1) is None)
    link.sock = real
    while True:                                 # what came before the outage
        board.settimeout(0.01)
        try:
            board.recvfrom(100)
        except OSError:
            break
    board.settimeout(3)
    host = command_5()
    check('viewer: asks for video again', host is not None)
    seen = link.frame_count
    if host:
        for n in (150, 151):                    # numbers "older" than 201
            frame(host, n)
    got = link.newest_frame(seen, 1)
    check('viewer: the picture goes on after the outage', got is not None and got[1] == bytes([150]) * 16)
    link.close()
    board.close()


def test_viewer_picture():
    """A short line makes a frame incomplete; /frame gives single frames, /snapshot.png the median asked for."""
    board = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    board.bind(('127.0.0.1', 0))
    link = hdmi_view.Link('127.0.0.1', 1)
    link.set_size(700, 2)                       # two packets per line: 648 and 52 pixels
    host = ('127.0.0.1', link.sock.getsockname()[1])

    def frame(number, add, short=()):
        for line in range(2):
            px = [(100 * line + x + add) & 0xFFFF for x in range(700)][1 if line in short else 0:]
            for at in (0, 648):
                part = px[at:at + 648]
                board.sendto(struct.pack('>BBHHH', number, 0x48, line, 2 * at, 2 * len(part)) +
                             struct.pack('<%dH' % len(part), *part), host)
    want = lambda add: struct.pack('<1400H', *[100 * line + x + add for line in range(2) for x in range(700)])
    seen = []
    for n, (add, short) in enumerate([(0, ()), (0, ()), (32, (0, 1)), (0, ()), (0, ())]):
        frame(n, add, short)
        if n:
            seen.append(link.newest_frame(n - 1, 1))
    missing = [f and f[5] for f in seen]
    check('viewer: missing bytes per frame', missing == [0, 0, 4, 0], '%r' % missing)
    check('viewer: complete frames', link.stats['complete_frames'] == 3, '%r' % link.stats)
    srv = hdmi_view.ThreadingHTTPServer(('127.0.0.1', 0), hdmi_view.make_handler(link))
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def get(path):
        c = http.client.HTTPConnection('127.0.0.1', srv.server_port, timeout=3)
        c.request('GET', path)
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, data
    st, body = get('/frame?after=0')
    check('viewer: /frame is the newest single frame', st == 200 and body[16:] == want(0))
    check('viewer: a bad median is refused', get('/snapshot.png?median=4')[0] == 400 and
          get('/snapshot.png?median=17')[0] == 400)
    with link.frame_lock:                       # five frames now, 0 0 32 0 32: single picture and median differ
        link.frame_count += 1
        link.frame = (link.frame_count, want(32), 700, 2, 4, 0)
        link.recent.append((link.frame_count, want(32), 700, 2))
    one, five = get('/snapshot.png'), get('/snapshot.png?median=5')
    check('viewer: snapshot single', one == (200, hdmi_view.rgb565_to_png(want(32), 700, 2)))
    check('viewer: snapshot median', five == (200, hdmi_view.rgb565_to_png(want(0), 700, 2)))
    srv.shutdown()
    srv.server_close()
    link.close()
    board.close()


def main():
    test_viewer_outage()
    test_viewer_picture()
    test_udp()
    test_reconnect()
    test_table()
    test_link()
    test_http()
    for f in fails:
        print('FAIL', f)
    print('%s: %d failed' % ('FAIL' if fails else 'ACZ_ADB_HOST_PASS', len(fails)))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
