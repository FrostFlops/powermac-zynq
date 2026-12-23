#!/usr/bin/env python3
"""PC side of the ADB adapter (an Arduino Uno running mac_adb/fw/main_uno.c): sends key and mouse events over
the Uno's USB serial port, and a small command line for the bench.

    python adb_link.py status                 the adapter's counters (addresses and handlers the Mac set, ...)
    python adb_link.py type "hello"           type text (US layout)
    python adb_link.py key Enter              tap one key (browser KeyboardEvent.code names: KeyA, Enter, F1 ...)
    python adb_link.py move 100 -20           move the mouse (ADB counts; y positive = down)
    python adb_link.py click                  click the mouse button
    python adb_link.py power-on [--ms 500]    pull PSW low for a while: switches the Mac on (needs PSW wired)
    python adb_link.py power-key              tap the Power key (0x7F 0x7F + PSW): shut-down dialog when running
    python adb_link.py monitor                print what the adapter reports until Ctrl+C
Option --port COMx; without it the only Uno-type port that answers like the adapter is used. --port fpga is the
adapter inside the Zynq next to the HDMI bridge (over the network, 192.168.1.50; udp:<address> for another one).

The serial port is opened with DTR off so that the Uno is not reset (it would drop off the bus for a second and
lose what the Mac set up). hdmi_view.py --adb uses this module for its capture mode.
Part of the ACZ7015 repository, GPL-3.0.
"""
import argparse
import sys
import threading
import time

# Browser KeyboardEvent.code -> ADB key code (Apple Extended Keyboard, ANSI). Right-hand modifiers use their
# handler-3 codes (7B/7C/7D); the adapter sends the left ones while the Mac keeps the keyboard at handler 2.
ADB_KEYS = {
    'KeyA': 0x00, 'KeyS': 0x01, 'KeyD': 0x02, 'KeyF': 0x03, 'KeyH': 0x04, 'KeyG': 0x05, 'KeyZ': 0x06,
    'KeyX': 0x07, 'KeyC': 0x08, 'KeyV': 0x09, 'IntlBackslash': 0x0A, 'KeyB': 0x0B, 'KeyQ': 0x0C, 'KeyW': 0x0D,
    'KeyE': 0x0E, 'KeyR': 0x0F, 'KeyY': 0x10, 'KeyT': 0x11, 'Digit1': 0x12, 'Digit2': 0x13, 'Digit3': 0x14,
    'Digit4': 0x15, 'Digit6': 0x16, 'Digit5': 0x17, 'Equal': 0x18, 'Digit9': 0x19, 'Digit7': 0x1A,
    'Minus': 0x1B, 'Digit8': 0x1C, 'Digit0': 0x1D, 'BracketRight': 0x1E, 'KeyO': 0x1F, 'KeyU': 0x20,
    'BracketLeft': 0x21, 'KeyI': 0x22, 'KeyP': 0x23, 'Enter': 0x24, 'KeyL': 0x25, 'KeyJ': 0x26,
    'Quote': 0x27, 'KeyK': 0x28, 'Semicolon': 0x29, 'Backslash': 0x2A, 'Comma': 0x2B, 'Slash': 0x2C,
    'KeyN': 0x2D, 'KeyM': 0x2E, 'Period': 0x2F, 'Tab': 0x30, 'Space': 0x31, 'Backquote': 0x32,
    'Backspace': 0x33, 'Escape': 0x35, 'ControlLeft': 0x36, 'ShiftLeft': 0x38, 'CapsLock': 0x39,
    'ArrowLeft': 0x3B, 'ArrowRight': 0x3C, 'ArrowDown': 0x3D, 'ArrowUp': 0x3E,
    'NumpadDecimal': 0x41, 'NumpadMultiply': 0x43, 'NumpadAdd': 0x45, 'NumLock': 0x47, 'NumpadDivide': 0x4B,
    'NumpadEnter': 0x4C, 'NumpadSubtract': 0x4E, 'NumpadEqual': 0x51, 'Numpad0': 0x52, 'Numpad1': 0x53,
    'Numpad2': 0x54, 'Numpad3': 0x55, 'Numpad4': 0x56, 'Numpad5': 0x57, 'Numpad6': 0x58, 'Numpad7': 0x59,
    'Numpad8': 0x5B, 'Numpad9': 0x5C,
    'F1': 0x7A, 'F2': 0x78, 'F3': 0x63, 'F4': 0x76, 'F5': 0x60, 'F6': 0x61, 'F7': 0x62, 'F8': 0x64,
    'F9': 0x65, 'F10': 0x6D, 'F11': 0x67, 'F12': 0x6F, 'F13': 0x69, 'F14': 0x6B, 'F15': 0x71,
    'PrintScreen': 0x69, 'ScrollLock': 0x6B, 'Pause': 0x71,
    'Insert': 0x72, 'Help': 0x72, 'Home': 0x73, 'PageUp': 0x74, 'Delete': 0x75, 'End': 0x77, 'PageDown': 0x79,
    'ShiftRight': 0x7B, 'ControlRight': 0x7D, 'Power': 0x7F,
}
COMMAND, OPTION, ROPTION = 0x37, 0x3A, 0x7C


def key_code(code, alt_as='command'):
    """ADB code for a browser KeyboardEvent.code, or None. alt_as='command': the PC's Alt keys are Command and
    the Windows keys Option (the key next to the space bar is Command, as on a Mac); 'option': Alt = Option,
    Windows = Command."""
    if code in ('AltLeft', 'AltRight'):
        if alt_as == 'command':
            return COMMAND
        return OPTION if code == 'AltLeft' else ROPTION
    if code in ('MetaLeft', 'MetaRight', 'OSLeft', 'OSRight'):
        if alt_as == 'command':
            return OPTION if code in ('MetaLeft', 'OSLeft') else ROPTION
        return COMMAND
    return ADB_KEYS.get(code)


# US layout: character -> (KeyboardEvent.code, shift)
_US_PLAIN = {' ': 'Space', '\n': 'Enter', '\t': 'Tab', '-': 'Minus', '=': 'Equal', '[': 'BracketLeft',
             ']': 'BracketRight', '\\': 'Backslash', ';': 'Semicolon', "'": 'Quote', ',': 'Comma',
             '.': 'Period', '/': 'Slash', '`': 'Backquote'}
_US_SHIFT = {'!': 'Digit1', '@': 'Digit2', '#': 'Digit3', '$': 'Digit4', '%': 'Digit5', '^': 'Digit6',
             '&': 'Digit7', '*': 'Digit8', '(': 'Digit9', ')': 'Digit0', '_': 'Minus', '+': 'Equal',
             '{': 'BracketLeft', '}': 'BracketRight', '|': 'Backslash', ':': 'Semicolon', '"': 'Quote',
             '<': 'Comma', '>': 'Period', '?': 'Slash', '~': 'Backquote'}


def char_key(ch):
    if 'a' <= ch <= 'z':
        return 'Key' + ch.upper(), False
    if 'A' <= ch <= 'Z':
        return 'Key' + ch, True
    if '0' <= ch <= '9':
        return 'Digit' + ch, False
    if ch in _US_PLAIN:
        return _US_PLAIN[ch], False
    if ch in _US_SHIFT:
        return _US_SHIFT[ch], True
    return None, False


# USB ids of Uno-type boards (genuine 16U2, CH340 and FTDI clones). 1A86:55D4 is the ACZ7015's own UART.
ARDUINO_IDS = {(0x2341, None), (0x2A03, None), (0x1A86, 0x7523), (0x0403, 0x6001)}


def candidate_ports():
    from serial.tools import list_ports
    out = []
    for p in list_ports.comports():
        if p.vid is not None and ((p.vid, p.pid) in ARDUINO_IDS or (p.vid, None) in ARDUINO_IDS):
            out.append(p.device)
    return out


def open_port(port):
    """A serial port (the Uno), or "fpga" / "udp:<address>": the Zynq's adapter over the network (adb_udp.py)."""
    if port == 'fpga' or port.startswith('udp:'):
        import adb_udp
        return adb_udp.UdpPort(port[4:] if port.startswith('udp:') else adb_udp.DEFAULT_IP)
    import serial
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = 0.05
    s.dtr = False             # no auto-reset of the Uno
    s.rts = False
    s.open()
    return s


def frame(cmd, a=0, b=0):
    a &= 0xFF
    b &= 0xFF
    return bytes([0xA5, cmd, a, b, (cmd + a + b + 0x5A) & 0xFF])


def parse_status(line):
    out = {}
    for tok in line.split()[1:]:
        if '=' in tok:
            k, v = tok.split('=', 1)
            out[k] = v
    return out


class AdbLink:
    """Serial link to the adapter. Thread-safe; keeps the adapter's watchdog fed while open."""

    def __init__(self, port=None, alt_as='command', log=None, keepalive=True):
        self.alt_as = alt_as
        self.log = log
        self.lock = threading.Lock()
        self.cond = threading.Condition()
        self.lines = []
        self.last_status = None
        self.last_event = None
        self.held = set()
        self.running = True
        self.mouse_scale = 1.0
        self.reconnects = 0
        self.port_down = False
        self._fx = self._fy = 0.0
        if port is None:
            port = self._find()
        if hasattr(port, 'write'):               # an open port object (tests)
            self.ser, self.port = port, getattr(port, 'port', None) or 'test'
        else:
            self.ser, self.port = open_port(port), port
        threading.Thread(target=self._reader, daemon=True).start()
        if keepalive:       # hdmi_view passes False: there the page's own heartbeat feeds the adapter's watchdog
            threading.Thread(target=self._keepalive, daemon=True).start()

    @staticmethod
    def _find():
        cands = candidate_ports()
        found = []
        for p in cands:
            try:
                s = open_port(p)
            except Exception:                   # noqa: BLE001 (busy or gone)
                continue
            try:
                s.reset_input_buffer()
                s.write(frame(5))
                end = time.time() + 0.6
                buf = b''
                while time.time() < end and b'ST ' not in buf:
                    buf += s.read(256)
                if b'ST ' in buf or b'ACZ_ADB_UNO' in buf:
                    found.append(p)
            finally:
                s.close()
        if len(found) != 1:
            raise SystemExit('ADB adapter: %s (Uno-type ports: %s); give --port'
                             % ('none answers' if not found else 'several answer: %s' % found, cands or 'none'))
        return found[0]

    def _port_lost(self, ser):
        """Mark the port as gone (once per port object); the reader thread opens it again."""
        with self.lock:
            if ser is self.ser and not self.port_down:
                self.port_down = True
                try:
                    ser.close()
                except Exception:               # noqa: BLE001
                    pass

    def _reopen(self):
        """The Uno went away (USB re-enumerated, cable moved): open the port again, with DTR off. Runs in the
        reader thread only and never holds the send lock while it waits."""
        if not isinstance(self.port, str):
            return False
        while self.running:
            try:
                ser = open_port(self.port)
            except Exception:                   # noqa: BLE001
                time.sleep(0.5)
                continue
            # Releases that fell into the gap are lost, and new frames keep the adapter's watchdog quiet: let go of
            # everything before anything else goes out.
            try:
                ser.write(frame(6))
            except Exception:                   # noqa: BLE001
                ser.close()
                time.sleep(0.5)
                continue
            with self.lock:
                self.held.clear()
                self.ser = ser
                self.port_down = False
                self.reconnects += 1
            if self.log:
                self.log('reopened %s' % self.port)
            return True
        return False

    def _reader(self):
        buf = b''
        while self.running:
            ser = self.ser
            try:
                data = ser.read(256)
            except Exception:                   # noqa: BLE001
                if not self.running:
                    break
                self._port_lost(ser)
                if not self._reopen():
                    time.sleep(1)
                buf = b''
                continue
            if not data:
                continue
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                text = line.decode('ascii', 'replace').strip()
                if not text:
                    continue
                with self.cond:
                    if text.startswith('ST '):
                        self.last_status = parse_status(text)
                    elif text.startswith('EV '):
                        self.last_event = parse_status(text)
                    self.lines.append(text)
                    del self.lines[:-200]
                    self.cond.notify_all()
                if self.log:
                    self.log(text)

    def _keepalive(self):
        while self.running:
            time.sleep(0.5)
            if self.running:
                try:
                    self._send(frame(2, 0, 0))
                except Exception:               # noqa: BLE001
                    pass

    def _send(self, data):
        with self.lock:
            if self.port_down:
                raise OSError('the ADB adapter on %s is not connected (reopening)' % self.port)
            ser = self.ser
            try:
                ser.write(data)
                return
            except Exception:                   # noqa: BLE001
                pass
        self._port_lost(ser)
        raise OSError('the ADB adapter on %s went away (reopening)' % self.port)

    # ---- events ----
    def key(self, adb_code, down):
        if adb_code is None:
            return
        adb_code &= 0x7F
        if down:
            self.held.add(adb_code)
        else:
            self.held.discard(adb_code)
        self._send(frame(1, adb_code | (0 if down else 0x80)))

    def browser_key(self, code, down):
        self.key(key_code(code, self.alt_as), down)

    def move(self, dx, dy):
        """Relative motion in ADB counts (floats allowed; the fraction is carried over)."""
        self._fx += dx * self.mouse_scale
        self._fy += dy * self.mouse_scale
        ix, iy = int(self._fx), int(self._fy)
        self._fx -= ix
        self._fy -= iy
        out = b''
        while ix or iy:
            sx = max(-127, min(127, ix))
            sy = max(-127, min(127, iy))
            out += frame(2, sx, sy)
            ix -= sx
            iy -= sy
        if out:
            self._send(out)

    def move_raw(self, dx, dy):
        """Exactly (dx, dy) counts (-127..127): no --mouse-scale, no carried fraction (scripts that dead-reckon)."""
        self._send(frame(2, max(-127, min(127, int(dx))), max(-127, min(127, int(dy)))))

    def button(self, down):
        self._send(frame(3, 1 if down else 0))

    def right_button(self, down):
        """Control + click; the adapter makes Control reach the Mac before the button, and go up after it."""
        self._send(frame(7, 1 if down else 0))

    def ping(self):
        """Feeds the adapter's watchdog (it releases everything 1.5 s after the last frame while a key is held)."""
        self._send(frame(2, 0, 0))

    def release_all(self):
        self.held.clear()
        self._send(frame(6))

    def power_pulse(self, ms=500):
        n = max(1, min(600, int(ms / 10)))
        self._send(frame(4, n >> 8, n))

    def tap(self, adb_code, hold=0.05):
        self.key(adb_code, True)
        time.sleep(hold)
        self.key(adb_code, False)

    def type_text(self, text, delay=0.03):
        shift = 0x38
        for ch in text:
            code, sh = char_key(ch)
            if code is None:
                continue
            if sh:
                self.key(shift, True)
            self.tap(ADB_KEYS[code], delay)
            if sh:
                self.key(shift, False)
            time.sleep(delay)

    def status(self, timeout=1.0):
        with self.cond:
            seen = len(self.lines)
            self.last_status = None
        self._send(frame(5))
        end = time.time() + timeout
        with self.cond:
            while self.last_status is None and time.time() < end:
                self.cond.wait(end - time.time())
            return self.last_status

    def close(self):
        if not self.running:
            return
        self.running = False                    # first: no reopening from here on
        try:
            if not self.port_down:
                self.release_all()
                time.sleep(0.05)
        except Exception:                       # noqa: BLE001
            pass
        try:
            self.ser.close()
        except Exception:                       # noqa: BLE001
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('status')
    t = sub.add_parser('type')
    t.add_argument('text')
    k = sub.add_parser('key')
    k.add_argument('name', help='KeyboardEvent.code, e.g. KeyA, Enter, F1, ArrowUp')
    m = sub.add_parser('move')
    m.add_argument('dx', type=int)
    m.add_argument('dy', type=int)
    sub.add_parser('click')
    p = sub.add_parser('power-on')
    p.add_argument('--ms', type=int, default=500)
    sub.add_parser('power-key')
    sub.add_parser('monitor')
    args = ap.parse_args()

    link = AdbLink(args.port, log=(lambda s: print(s, flush=True)) if args.cmd == 'monitor' else None)
    try:
        if args.cmd == 'status':
            st = link.status()
            if st is None:
                raise SystemExit('no status from the adapter on %s' % link.port)
            print(' '.join('%s=%s' % kv for kv in st.items()))
        elif args.cmd == 'type':
            link.type_text(args.text)
        elif args.cmd == 'key':
            code = key_code(args.name)
            if code is None:
                raise SystemExit('unknown key %r (use KeyboardEvent.code names)' % args.name)
            link.tap(code, 0.08)
        elif args.cmd == 'move':
            link.move(args.dx, args.dy)
        elif args.cmd == 'click':
            link.button(True)
            time.sleep(0.08)
            link.button(False)
        elif args.cmd == 'power-on':
            link.power_pulse(args.ms)
            time.sleep(args.ms / 1000 + 0.1)
        elif args.cmd == 'power-key':
            link.tap(0x7F, 0.3)
        elif args.cmd == 'monitor':
            link.status()
            while True:
                time.sleep(1)
        time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


if __name__ == '__main__':
    sys.exit(main())
