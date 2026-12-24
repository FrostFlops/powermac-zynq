#!/usr/bin/env python3
"""Live view of the HDMI input on J7: receives the decoded frames (RGB565 over UDP from hdmi_eth.v, in the
hdmi_osrx design) and shows them in a browser.

    python hdmi_view.py [--every 2] [--port 8641] [--fpga 192.168.1.50]
    then open http://localhost:8641/

--every N asks the FPGA for one frame in N (1 = every frame; 1024x768 at 60 Hz in RGB565 is about 790 Mbit/s,
2 halves that). The frame size comes from the FPGA's own measurement of the picture (status packet).
Needs only the Python standard library; /snapshot.png also works without numpy.

HTTP endpoints, all on localhost only:
    /                 the viewer
    /frame?after=N    the newest frame: 16 header bytes (number, width, height, packets, missing bytes) + RGB565
    /stats            JSON: frame rate, packets, the FPGA's status (timing, lanes, errors)
    /snapshot.png     the newest frame as a PNG (?median=N: the median of the last N)
--check SECONDS runs without the web server and prints the statistics as JSON; --bars also checks every frame
against a colour-bar test pattern, --png FILE saves the last frame. --blue-from-green shows green in place of
blue, for a source whose blue lane (lane 0) cannot be decoded: right for grey pictures, wrong for colour.
--median N (odd, 3..15) shows the per-pixel median of the last N frames, for each colour on its own:
on a still picture it removes the word errors of a marginal link, which change from frame to frame (the
VGA-to-HDMI converter of 2026-12-18 through hdmi_osrx: about 11 % of the pixels per frame), at the price of
N frames of lag and smeared motion. The page computes it on the graphics card and has a menu for N (kept in the
browser; --median is what it starts with until something was chosen there). /frame always gives single frames;
/snapshot.png (or /snapshot.png?median=N) and --png give the median, computed here with numpy.
Requests whose Host header is not this server (DNS rebinding) are refused.
--adb [PORT] also opens the ADB adapter (an Arduino Uno with mac_adb/fw/main_uno.c on the Mac's ADB port, or with
"--adb fpga" the one in the Zynq that sends this picture; see mac_adb/README.md): click the picture and the PC's keyboard and mouse go to the Mac (pointer lock; Esc or
leaving the window ends it, "full screen" also captures Esc and the Windows keys). --adb-alt command (default)
makes the PC's Alt keys Command and the Windows keys Option; --adb-alt option the other way round. A right click
is sent as Control + click (contextual menus in Mac OS 8). The page's "mouse speed" slider scales the mouse motion
(default 1/8: PC mouse pixels on a 4K screen are many; kept in the browser), --mouse-scale multiplies it. The page sends
a heartbeat while it controls the Mac: when it is closed, the adapter releases any held key within 1.5 s.
POST /input takes the page's events, GET /adb the adapter's status.
Part of the ACZ7015 repository, GPL-3.0.
"""
import argparse
import collections
import json
import os
import socket
import struct
import sys
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
ADB_HOST = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'mac_adb', 'host'))
MAX_W, MAX_H = 2048, 1536
MAX_MEDIAN = 15


def command(code, arg=0, size=0):
    return b'ACZ1' + bytes([code]) + struct.pack('>IH', arg & 0xFFFFFFFF, size) + bytes(7)


def decode_status(raw):
    good, bad, udp, udp_bytes, seq_err = struct.unpack('>5I', raw[8:28])
    e = raw[28:60]
    u16 = lambda i: (e[i] << 8) | e[i + 1]
    pmeas = int.from_bytes(e[14:17], 'big')
    taps = u16(30)
    return {
        'good_frames': good, 'bad_frames': bad, 'udp_packets': udp,
        'width': u16(0), 'height': u16(2), 'line_clocks': u16(4), 'frame_clocks': int.from_bytes(e[6:10], 'big'),
        'frames': u16(10), 'dropped_segments': u16(12),
        'pixel_mhz': round(65536 * 125.0 / pmeas, 4) if 0 < pmeas < 0xFFFFFF else 0.0,
        'video_on': bool(e[17] & 1), 'lanes_aligned': (e[17] >> 1) & 7, 'rx_locked': bool(e[17] & 0x10),
        'every': e[18], 'realigns': e[19], 'video_packets': int.from_bytes(e[20:24], 'big'),
        'lane_errors': [u16(24), u16(26), u16(28)], 'taps': [taps & 31, (taps >> 5) & 31, (taps >> 10) & 31],
    }


class Link:
    """One UDP socket for everything: commands out, status and video packets in (the reply path is then already
    open in a stateful firewall)."""

    def __init__(self, fpga_ip, every, check_bars=False):
        self.fpga = (fpga_ip, 5000)
        self.every = every
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 64 << 20)
        self.sock.bind(('', 0))
        self.sock.settimeout(0.5)
        self.width, self.height = 0, 0
        self.work = bytearray(MAX_W * MAX_H * 2)
        self.frame_lock = threading.Condition()
        self.frame = None                   # (number, bytes, width, height, packets, missing)
        self.frame_count = 0
        self.status_cond = threading.Condition()
        self.status_raw, self.status_seq = None, 0
        self.check_bars = check_bars
        self.bar_words = None
        self.median_n = 1                   # of newest_view; the page has its own
        self.recent = collections.deque(maxlen=MAX_MEDIAN)  # (number, data, width, height) of the last frames
        self.stats = {'frames': 0, 'complete_frames': 0, 'incomplete_frames': 0, 'packets': 0, 'bad_packets': 0,
                      'late_packets': 0, 'fps': 0.0, 'mbit_s': 0.0,
                      'bar_frames_checked': 0, 'bar_wrong_pixels': 0}
        self.running = True
        self.video = False
        threading.Thread(target=self._receive, daemon=True).start()
        threading.Thread(target=self._keep_alive, daemon=True).start()

    def set_size(self, width, height):
        if 0 < width <= MAX_W and 0 < height <= MAX_H:
            self.width, self.height = width, height

    def _receive(self):
        buf = bytearray(2048)
        view = memoryview(buf)
        work = memoryview(self.work)
        current, packets, got_bytes = -1, 0, 0
        window_start, window_frames, window_bytes = time.perf_counter(), 0, 0
        recv_into = self.sock.recv_into
        while self.running:
            try:
                n = recv_into(buf)
            except OSError as e:
                if not self.running:
                    break
                # half a second of silence, or the network's complaint about a board that is off: the picture has
                # stopped, and after a power cycle the frame numbers start again
                self.stats['fps'] = self.stats['mbit_s'] = 0.0
                current, packets, got_bytes = -1, 0, 0
                window_start, window_frames, window_bytes = time.perf_counter(), 0, 0
                if not isinstance(e, socket.timeout):
                    time.sleep(0.05)
                continue
            if n > 8 and buf[1] == 0x48 and buf[0:4] != b'ACZS':
                frame_no = buf[0]
                line = (buf[2] << 8) | buf[3]
                offset = (buf[4] << 8) | buf[5]
                length = (buf[6] << 8) | buf[7]
                stride = self.width * 2
                start = line * stride + offset
                if not stride or length != n - 8 or offset + length > stride or line >= self.height:
                    self.stats['bad_packets'] += 1
                    continue
                if frame_no != current:
                    if current >= 0 and 1 <= ((current - frame_no) & 0xFF) <= 127:
                        self.stats['late_packets'] += 1
                        continue
                    if current >= 0:
                        self._publish(current, packets, got_bytes)
                        window_frames += 1
                    current, packets, got_bytes = frame_no, 0, 0
                work[start:start + length] = view[8:8 + length]
                packets += 1
                got_bytes += length
                window_bytes += n
                self.stats['packets'] += 1
                now = time.perf_counter()
                if now - window_start >= 1.0:
                    self.stats['fps'] = round(window_frames / (now - window_start), 2)
                    self.stats['mbit_s'] = round(window_bytes * 8 / (now - window_start) / 1e6, 1)
                    window_start, window_frames, window_bytes = now, 0, 0
            elif n >= 60 and buf[0:4] == b'ACZS':
                with self.status_cond:
                    self.status_raw = bytes(buf[:n])
                    self.status_seq += 1
                    self.status_cond.notify_all()

    def _publish(self, number, packets, got_bytes):
        total = self.width * self.height * 2
        data = bytes(self.work[:total])
        self.stats['frames'] += 1
        if got_bytes == total:
            self.stats['complete_frames'] += 1
            if self.check_bars:
                self._check_bars(data)
        else:
            self.stats['incomplete_frames'] += 1
        with self.frame_lock:
            self.frame_count += 1
            self.frame = (self.frame_count, data, self.width, self.height, packets, total - got_bytes)
            self.recent.append((self.frame_count, data, self.width, self.height))
            self.frame_lock.notify_all()

    def _check_bars(self, data):
        """the test pattern's bars: white, yellow, cyan, green, magenta, red, blue, black, 128 pixels each."""
        w = self.width
        if w != 1024:
            return
        if self.bar_words is None:
            colours = [(1, 1, 1), (1, 1, 0), (0, 1, 1), (0, 1, 0), (1, 0, 1), (1, 0, 0), (0, 0, 1), (0, 0, 0)]
            line = b''.join(struct.pack('<H', (r * 0x1F << 11) | (g * 0x3F << 5) | b * 0x1F) * 128
                            for r, g, b in colours)
            self.bar_words = line
        wrong = 0
        stride = 2 * w
        for y in range(self.height):
            row = data[y * stride:(y + 1) * stride]
            if row != self.bar_words:
                wrong += sum(1 for i in range(0, stride, 2) if row[i:i + 2] != self.bar_words[i:i + 2])
        self.stats['bar_frames_checked'] += 1
        self.stats['bar_wrong_pixels'] += wrong

    def _send(self, data):
        """An error must not end the caller: Windows reports 'no route to host' while the board is off."""
        try:
            self.sock.sendto(data, self.fpga)
        except OSError:
            pass

    def _keep_alive(self):
        while self.running:
            if self.video:
                self._send(command(5, self.every))
            time.sleep(0.4)

    def newest_frame(self, after, wait=1.0):
        with self.frame_lock:
            if after > self.frame_count:
                after = 0
            if self.frame is None or self.frame[0] <= after:
                self.frame_lock.wait(wait)
            return self.frame if self.frame and self.frame[0] > after else None

    def newest_view(self, after, wait=1.0, median=None):
        """newest_frame, or the per-pixel median of the last frames of the same size (default: --median)."""
        frame = self.newest_frame(after, wait)
        n = median or self.median_n
        if frame is None or n <= 1:
            return frame
        number, data, width, height, packets, missing = frame
        with self.frame_lock:
            group = [d for i, d, w, h in self.recent if w == width and h == height and i <= number][-n:]
        use = len(group) if len(group) % 2 else len(group) - 1         # an odd number: the median is a sample
        if use >= 3:
            data = median565(group[-use:])
        return (number, data, width, height, packets, missing)

    def status(self, tries=4):
        for _ in range(tries):
            with self.status_cond:
                seen = self.status_seq
                self._send(command(3))
                self.status_cond.wait_for(lambda: self.status_seq != seen, timeout=0.3)
                if self.status_seq != seen:
                    return decode_status(self.status_raw)
        return None

    def close(self):
        self.running = False
        self._send(command(6))
        self.sock.close()


def valid_median(n):
    return 1 <= n <= MAX_MEDIAN and n % 2 == 1


def median565(frames):
    """Per-pixel median of RGB565 frames (an odd number of equal size), each colour on its own."""
    import numpy as np
    a = np.stack([np.frombuffer(d, dtype='<u2') for d in frames])
    k = len(frames) // 2
    pick = lambda x: np.partition(x, k, axis=0)[k]
    r, g, b = pick(a >> 11), pick((a >> 5) & 63), pick(a & 31)
    return ((r << 11) | (g << 5) | b).astype('<u2').tobytes()


def rgb565_to_png(data, width, height, blue_from_green=False):
    try:
        import numpy as np
        px = np.frombuffer(data, dtype='<u2').reshape(height, width)
        green = ((px >> 5) & 63) * 255 // 63
        blue = green if blue_from_green else (px & 31) * 255 // 31
        rgb = np.dstack([((px >> 11) & 31) * 255 // 31, green, blue])
        rows = rgb.astype(np.uint8).reshape(height, width * 3)
        raw = b''.join(b'\x00' + rows[y].tobytes() for y in range(height))
    except ImportError:
        lut_r = [((v >> 11) & 31) * 255 // 31 for v in range(65536)]
        lut_g = [((v >> 5) & 63) * 255 // 63 for v in range(65536)]
        lut_b = lut_g if blue_from_green else [(v & 31) * 255 // 31 for v in range(65536)]
        words = struct.unpack('<%dH' % (width * height), data)
        out = bytearray()
        for y in range(height):
            out.append(0)
            for v in words[y * width:(y + 1) * width]:
                out += bytes((lut_r[v], lut_g[v], lut_b[v]))
        raw = bytes(out)

    def chunk(kind, body):
        return struct.pack('>I', len(body)) + kind + body + struct.pack('>I', zlib.crc32(kind + body) & 0xFFFFFFFF)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


CONTROL = 0x36


def apply_input(adb, events):
    """Events from the viewer page: ["k", code, down], ["m", dx, dy], ["b", button, down], ["r"], ["p", ms],
    ["h"] (heartbeat: the page is alive; without it the adapter releases held keys after 1.5 s). For scripts:
    ["M", dx, dy] exact counts, without --mouse-scale; ["K", adb_code, down] a raw ADB key code."""
    for ev in events:
        kind = ev[0]
        if kind == 'k':
            adb.browser_key(str(ev[1]), bool(ev[2]))
        elif kind == 'm':
            adb.move(float(ev[1]), float(ev[2]))
        elif kind == 'M':
            adb.move_raw(int(ev[1]), int(ev[2]))
        elif kind == 'K':
            adb.key(int(ev[1]) & 0x7F, bool(ev[2]))
        elif kind == 'b':
            button, down = int(ev[1]), bool(ev[2])
            if button == 0:
                adb.button(down)
            elif button == 2:                   # right button: Control + click, ordered by the adapter
                adb.right_button(down)
        elif kind == 'r':
            adb.release_all()
        elif kind == 'p':
            adb.power_pulse(max(100, min(6000, int(ev[1]))))
        elif kind == 'h':
            adb.ping()


class Server(ThreadingHTTPServer):
    # On Windows SO_REUSEADDR lets a second viewer bind the same port, and the browser then talks to whichever
    # one Windows picks (2026-12-19: an old viewer without --adb answered instead of the new one). Refuse instead.
    allow_reuse_address = os.name != 'nt'

    def handle_error(self, request, client_address):
        if isinstance(sys.exc_info()[1], (ConnectionError, TimeoutError)):
            return                               # a browser or script that went away: nothing to report
        super().handle_error(request, client_address)


def make_handler(link, blue_from_green=False, adb=None):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def reply(self, code, body, kind='application/json'):
            if isinstance(body, (dict, list)):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')             # no clickjacking of the control page
            self.send_header('Content-Security-Policy', "frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(body)

        def own_host(self):
            allowed = {'localhost:%d' % self.server.server_port, '127.0.0.1:%d' % self.server.server_port}
            if self.headers.get('Host', '') not in allowed:
                self.reply(403, {'error': 'unexpected Host header'})
                return False
            origin = self.headers.get('Origin')
            if origin is not None and origin.split('//', 1)[-1] not in allowed:
                self.reply(403, {'error': 'requests from other sites are refused'})
                return False
            return True

        def do_GET(self):
            if not self.own_host():
                return
            url = urlparse(self.path)
            query = parse_qs(url.query)
            try:
                if url.path == '/':
                    with open(os.path.join(HERE, 'hdmi_view.html'), 'rb') as handle:
                        self.reply(200, handle.read(), 'text/html; charset=utf-8')
                elif url.path == '/frame':
                    frame = link.newest_frame(int(query.get('after', ['0'])[0]))
                    if frame is None:
                        self.reply(204, b'')
                    else:
                        number, data, width, height, packets, missing = frame
                        head = struct.pack('<IHHII', number, width, height, packets, missing)
                        self.reply(200, head + data, 'application/octet-stream')
                elif url.path == '/config':
                    self.reply(200, {'blue_from_green': blue_from_green, 'median': link.median_n,
                                     'adb': adb is not None, 'raw_input': adb is not None})
                elif url.path == '/adb':
                    if adb is None:
                        self.reply(404, {'error': 'started without --adb'})
                    else:
                        self.reply(200, {'port': adb.port, 'reconnects': adb.reconnects,
                                         'status': adb.status(timeout=0.5)})
                elif url.path == '/stats':
                    self.reply(200, {'host': link.stats, 'fpga': link.status()})
                elif url.path == '/snapshot.png':
                    n = int(query.get('median', ['0'])[0])
                    if n and not valid_median(n):
                        self.reply(400, {'error': 'median takes 1 or an odd number up to %d' % MAX_MEDIAN})
                        return
                    frame = link.newest_view(0, wait=2.0, median=n)
                    if frame is None:
                        self.reply(503, {'error': 'no frame yet'})
                    else:
                        self.reply(200, rgb565_to_png(frame[1], frame[2], frame[3], blue_from_green), 'image/png')
                else:
                    self.reply(404, {'error': 'not found'})
            except (BrokenPipeError, ConnectionError):
                pass
            except Exception as exc:                # noqa: BLE001
                self.reply(500, {'error': '%s: %s' % (type(exc).__name__, exc)})

        def do_POST(self):
            try:
                length = int(self.headers.get('Content-Length', '0'))
            except ValueError:
                length = -1
            if not 0 <= length <= 65536:
                self.close_connection = True
                self.reply(413, {'error': 'bad length'})
                return
            body = self.rfile.read(length)              # read it first, so a refusal leaves the connection clean
            if not self.own_host():
                return
            try:
                if urlparse(self.path).path != '/input' or adb is None:
                    self.reply(404, {'error': 'not found'})
                    return
                if self.headers.get('Content-Type', '').split(';')[0].strip() != 'application/json':
                    self.reply(415, {'error': 'JSON only'})
                    return
                events = json.loads(body or b'[]')
                apply_input(adb, events if isinstance(events, list) else [])
                self.reply(200, {'ok': True})
            except (BrokenPipeError, ConnectionError):
                pass
            except Exception as exc:                # noqa: BLE001
                self.reply(400, {'error': '%s: %s' % (type(exc).__name__, exc)})
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--fpga', default='192.168.1.50')
    parser.add_argument('--port', type=int, default=8641)
    parser.add_argument('--every', type=int, default=2, help='one frame in N (1..15)')
    parser.add_argument('--check', type=float, metavar='SECONDS',
                        help='run for that long without the web server, print the statistics as JSON and exit')
    parser.add_argument('--bars', action='store_true', help="with --check: compare frames with the test pattern's bars")
    parser.add_argument('--png', help='with --check: save the last frame to this file')
    parser.add_argument('--blue-from-green', action='store_true',
                        help='show green in place of blue (a source whose lane 0 cannot be decoded)')
    parser.add_argument('--median', type=int, default=1, metavar='N',
                        help='show the per-pixel median of the last N frames (odd, 3..15): removes word errors that '
                             'change from frame to frame on a still picture; the page has a menu for it')
    parser.add_argument('--adb', nargs='?', const='auto', metavar='PORT',
                        help='open the ADB adapter (serial port; "fpga": the one in the Zynq; nothing: the Uno is '
                             'looked for) and let the page send the '
                             "PC's keyboard and mouse to the Mac")
    parser.add_argument('--adb-alt', choices=('command', 'option'), default='command',
                        help="what the PC's Alt keys are on the Mac (the Windows keys are the other one)")
    parser.add_argument('--mouse-scale', type=float, default=1.0, help='ADB counts per pixel of mouse motion')
    args = parser.parse_args()
    if not valid_median(args.median):
        parser.error('--median takes an odd number from 3 to %d' % MAX_MEDIAN)
    if args.median > 1 and args.png:
        try:
            import numpy  # noqa: F401
        except ImportError:
            parser.error('--median with --png needs numpy (pip install numpy)')
    adb = None
    if args.adb:
        if args.adb == 'fpga':
            args.adb = 'udp:' + args.fpga
        sys.path.insert(0, ADB_HOST)
        from adb_link import AdbLink
        adb = AdbLink(None if args.adb == 'auto' else args.adb, alt_as=args.adb_alt, keepalive=False)
        adb.mouse_scale = args.mouse_scale
        st = adb.status()
        print('ADB adapter on %s: %s' % (adb.port, 'keyboard %s, mouse %s (address,handler,SRQ)' % (
            st.get('kb'), st.get('ms')) if st else 'no status'), flush=True)
    link = Link(args.fpga, max(1, min(15, args.every)), check_bars=args.bars)
    link.median_n = args.median
    try:
        st = link.status()
        if st is None:
            raise SystemExit('the FPGA does not answer at %s: is the design loaded and the network cable in?'
                             % args.fpga)
        link.set_size(st['width'], st['height'])
        print('picture %dx%d, pixel clock %.3f MHz, lanes aligned %s'
              % (st['width'], st['height'], st['pixel_mhz'], format(st['lanes_aligned'], '03b')), flush=True)
        link.video = True

        def follow_size():
            while link.running:
                time.sleep(2.0)
                try:
                    s = link.status() if link.running else None
                except OSError:                     # the socket was closed on the way out
                    return
                if s:
                    link.set_size(s['width'], s['height'])
        threading.Thread(target=follow_size, daemon=True).start()
        if args.check:
            time.sleep(args.check)
            link.video = False
            out = {'host': link.stats, 'fpga': link.status(), 'median': args.median}
            if args.png:
                frame = link.newest_view(0, wait=1.0)
                if frame:
                    with open(args.png, 'wb') as handle:
                        handle.write(rgb565_to_png(frame[1], frame[2], frame[3], args.blue_from_green))
                    out['png'] = args.png
            print(json.dumps(out, indent=1))
            return
        try:
            server = Server(('127.0.0.1', args.port), make_handler(link, args.blue_from_green, adb))
        except OSError as exc:
            raise SystemExit('port %d is in use (another hdmi_view still running?): %s' % (args.port, exc))
        print('open http://localhost:%d/   (Ctrl+C to stop)' % args.port, flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
        if adb is not None:
            adb.close()


if __name__ == '__main__':
    main()
