#!/usr/bin/env python3
"""Bench test of the ADB adapter without a Mac: a second Uno runs the host tester (fw/main_tester.c) and talks
to the adapter over a real ADB line, this script drives both and checks every answer.

    python adb_bench.py --adapter COM5 --tester COM6

Wiring: tester D8 - adapter D8, tester D4 - adapter D4, GND - GND (optional: 1 k from D8 to 5 V, like the
Mac's 470 ohm pull-up). Prints one JSON document; exit code 0 = all checks passed, 4 = a check failed.
Part of the ACZ7015 repository, GPL-3.0.
"""
import argparse
import json
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from adb_link import AdbLink, ADB_KEYS, open_port   # noqa: E402


class Tester:
    def __init__(self, port):
        self.ser = open_port(port)
        self.ser.timeout = 0.5
        self.ser.write(b'\n')            # end whatever half line the tester may hold
        time.sleep(0.3)
        self.ser.reset_input_buffer()

    def cmd(self, text, timeout=1.0):
        self.ser.write((text + '\n').encode())
        end = time.time() + timeout
        buf = b''
        while time.time() < end:
            buf += self.ser.read(128)
            if b'\n' in buf:
                for line in buf.decode('ascii', 'replace').splitlines():
                    if line.startswith(('OK', 'ERR')):
                        return parse(line)
        raise RuntimeError('tester: no answer to %r (got %r)' % (text, buf))


def parse(line):
    out = {'line': line, 'ok': line.startswith('OK')}
    for tok in line.split()[2:]:
        if '=' in tok:
            k, v = tok.split('=', 1)
            out[k] = v
        else:
            out[tok] = True
    return out


class Checks:
    def __init__(self):
        self.items = []

    def check(self, name, cond, detail=''):
        self.items.append({'check': name, 'ok': bool(cond), 'detail': detail})
        return cond


def timing_ok(r):
    """Device timing from the tester's measurement: Apple's windows (stop-to-start 140..260, '1' and '0' lows
    35/65 us with the device's +-30 %, and the low share within 5 % is not separately measured here)."""
    if 'd' not in r:
        return False
    tlt = int(r['tlt'])
    l1 = [int(x) for x in r['l1'].split('-')]
    l0 = [int(x) for x in r['l0'].split('-')]
    ok = 140 <= tlt <= 260
    if l1[1]:
        ok = ok and 28 <= l1[0] and l1[1] <= 42
    if l0[1]:
        ok = ok and 58 <= l0[0] and l0[1] <= 72
    return ok


def run(adapter, tester):
    c = Checks()
    t = tester
    a = adapter
    r = t.cmd('R')
    c.check('reset', r['ok'], r['line'])
    time.sleep(0.05)
    r = t.cmd('T 2 3')
    c.check('keyboard Talk R3: handler 2', r.get('d', '')[2:] == '02' and r['d'][0] == '6', r['line'])
    c.check('keyboard reply timing', timing_ok(r), r['line'])
    r = t.cmd('T 3 3')
    c.check('mouse Talk R3: handler 1', r.get('d', '')[2:] == '01', r['line'])
    c.check('mouse reply timing', timing_ok(r), r['line'])
    r = t.cmd('T 2 0')
    c.check('keyboard idle: no reply', 'none' in r, r['line'])

    a.tap(ADB_KEYS['KeyA'], 0.02)
    time.sleep(0.05)
    r = t.cmd('T 2 0')
    c.check('key A down+up in one reply', r.get('d') == '0080', r['line'])

    a.move(10, -5)
    time.sleep(0.05)
    r = t.cmd('T 3 0')
    c.check('mouse move 10,-5', r.get('d') == 'FB8A', r['line'])

    a.key(ADB_KEYS['KeyS'], True)
    time.sleep(0.05)
    r = t.cmd('T 3 0')
    c.check('SRQ from the keyboard while polling the mouse', 210 <= int(r.get('stop', 0)) <= 390, r['line'])
    r = t.cmd('T 2 0')
    c.check('keyboard answers after SRQ', r.get('d') == '01FF', r['line'])
    a.key(ADB_KEYS['KeyS'], False)
    time.sleep(0.05)
    t.cmd('T 2 0')

    r = t.cmd('L 2 3 6203')
    c.check('Listen sent', r['ok'] and 'lost' not in r, r['line'])
    r = t.cmd('T 2 3')
    c.check('Listen R3 handler 3 taken', r.get('d', '')[2:] == '03', r['line'])
    a.key(ADB_KEYS['ShiftRight'], True)
    a.key(ADB_KEYS['ShiftRight'], False)
    time.sleep(0.05)
    r = t.cmd('T 2 0')
    c.check('right shift 7B with handler 3', r.get('d') == '7BFB', r['line'])

    t.cmd('T 2 3')
    t.cmd('L 2 3 08FE')
    r = t.cmd('T 8 3')
    c.check('moved to address 8', 'd' in r, r['line'])
    r = t.cmd('T 2 3')
    c.check('address 2 now empty', 'none' in r, r['line'])
    t.cmd('L 8 2 FFFA')
    st = a.status()
    c.check('LEDs from Listen R2', st is not None and st.get('led') == '2', str(st))
    c.check('adapter reports the move', st is not None and st.get('kb', '').startswith('8,3'), str(st))

    # PSW
    a.power_pulse(400)
    time.sleep(0.15)
    r1 = t.cmd('P')
    time.sleep(0.5)
    r2 = t.cmd('P')
    c.check('PSW pulled during a power pulse, released after', r1.get('psw') == '1' and r2.get('psw') == '0',
            r1['line'] + ' / ' + r2['line'])

    # typing, polled like the Mac (Talk R0 to the keyboard after every few keys)
    t.cmd('R')
    time.sleep(0.05)
    codes = [ADB_KEYS[k] for k in ('KeyQ', 'KeyW', 'KeyE', 'KeyR', 'KeyT', 'KeyY', 'Digit1', 'Digit2', 'Space')]
    random.seed(7)
    sent, got = [], []
    for _ in range(20):
        for k in [random.choice(codes) for _ in range(3)]:
            a.key(k, True)
            a.key(k, False)
            sent += [k, k | 0x80]
        time.sleep(0.02)
        for _ in range(6):
            r = t.cmd('T 2 0')
            if 'd' not in r:
                break
            for i in (0, 2):
                v = int(r['d'][i:i + 2], 16)
                if v != 0xFF:
                    got.append(v)
    c.check('60 key taps arrive in order, none lost', got == sent, 'sent %d got %d' % (len(sent), len(got)))

    # right click: Control reaches the host before the button
    a.right_button(True)
    time.sleep(0.05)
    r1 = t.cmd('T 3 0')
    r2 = t.cmd('T 2 0')
    r3 = t.cmd('T 3 0')
    a.right_button(False)
    time.sleep(0.05)
    r4 = t.cmd('T 3 0')
    r5 = t.cmd('T 2 0')
    c.check('right click = Control, click, release, Control up',
            'none' in r1 and r2.get('d') == '36FF' and r3.get('d') == '0080' and r4.get('d') == '8080'
            and r5.get('d') == 'B6FF', ' / '.join(x['line'] for x in (r1, r2, r3, r4, r5)))

    # mouse: large move arrives whole
    a.move(500, 300)
    time.sleep(0.1)
    sx = sy = 0
    for _ in range(30):
        r = t.cmd('T 3 0')
        if 'd' not in r:
            break
        y = int(r['d'][0:2], 16) & 0x7F
        x = int(r['d'][2:4], 16) & 0x7F
        sy += y - 128 if y & 0x40 else y
        sx += x - 128 if x & 0x40 else x
    c.check('mouse 500,300 delivered whole', (sx, sy) == (500, 300), '%d,%d' % (sx, sy))

    st = a.status()
    c.check('no edges lost, no queue overflow', st is not None and st.get('lost') == '0' and st.get('ovf') == '0',
            str(st))
    return c


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--adapter', required=True)
    ap.add_argument('--tester', required=True)
    args = ap.parse_args()
    adapter = AdbLink(args.adapter)
    tester = Tester(args.tester)
    try:
        c = run(adapter, tester)
    finally:
        adapter.close()
        tester.ser.close()
    ok = all(i['ok'] for i in c.items)
    print(json.dumps({'ok': ok, 'passed': sum(i['ok'] for i in c.items), 'checks': c.items}, indent=1))
    return 0 if ok else 4


if __name__ == '__main__':
    sys.exit(main())
