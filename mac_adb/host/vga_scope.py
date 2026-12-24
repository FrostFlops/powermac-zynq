"""The Mac's VGA output in the browser through the DSCope M454 oscilloscope, for video modes that no converter takes
(2026-12-22: the card came up with 435 lines at 105 Hz). The scope records without gaps, vga_decode.py turns the samples
into pictures as they come in, and the page of hdmi_view.py shows them and passes the PC's keyboard and mouse on.

    python vga_scope.py                     then http://localhost:8642/    Ctrl+C stops it (or: python -m openm454 stop)
    python vga_scope.py --probe-only        only says what is connected

Wiring, any scope channel: horizontal sync (VGA pin 13) and vertical sync (14) on digital or analog inputs, the colours
(1 red, 2 green, 3 blue) on analog inputs in ascending order, or green alone (grey picture, twice the sample rate); grounds
to pins 5..8. Without the syncs it works too, as long as the right edge of the screen is not black. The program finds out by itself which is which from two short captures, and sets the ranges.

Keyboard and mouse go to the ADB adapter in the Zynq (--fpga address, --no-adb: picture only); hdmi_view.py may run
beside it. While this runs no other openm454 command works. Needs numpy and the openm454 project (--scope-dir).
This file is also the hook that `openm454 log --hook` loads (setup / process / finish at the end).
Part of the ACZ7015 repository, GPL-3.0."""
import argparse
import json
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
HDMI_HOST = os.path.join(HERE, '..', '..', 'designs', 'hdmi_rx', 'host')
STEPS = [m * 10 ** e for e in (-3, -2, -1, 0) for m in (1, 2, 5)]


# ---- the launcher ----
def scope(args, *cmd):
    r = subprocess.run([sys.executable, '-m', 'openm454', *cmd], cwd=args.scope_dir, capture_output=True, text=True)
    try:
        d = json.loads(r.stdout)
    except ValueError:
        raise SystemExit('the scope program answers nonsense: %s' % (r.stdout or r.stderr)[-400:])
    if not d.get('ok'):
        raise SystemExit('scope: %s' % json.dumps(d.get('error', d))[:400])
    return d


def find(args):
    """What hangs on which channel: {'h', 'v', 'video', 'range': {ch: (min, max)}, 'mid': {ch: volts}}"""
    got = {'video': [], 'range': {}, 'mid': {}}
    d = scope(args, 'capture', '-c', 'A0-A3,D0-D7', '--duration', '60ms', '--rate', '50M', '--vdiv', '1V', '--threshold', '2V',
              '--cal', '--no-save', '--no-plot')
    every = [(c, m, 'high') for c, m in d.get('digital', {}).items()] + [(c, m, 'duty') for c, m in d.get('analog', {}).items()]
    for c, m, kind in every:
        f, duty = m.get('freq_hz') or 0, m.get('duty_pct')
        if duty is None:
            duty = 100 * m.get('high_frac', 0.5)
        if kind == 'duty' and (m.get('vpp_v') or 0) < 1.5:
            continue                                # 5 V or 3.3 V syncs only: a colour has at most 1.4 V
        if 12e3 < f < 130e3 and (duty < 30 or duty > 70):
            got.setdefault('h', c)
        elif 35 < f < 250 and (duty < 10 or duty > 90):
            got.setdefault('v', c)
        if c in (got.get('h'), got.get('v')):
            got[c] = {'freq_hz': f, 'duty_pct': duty}
            if kind == 'duty':
                got['mid'][c] = 0.5 * (m['vmin_v'] * 0 + 0 + min(m['vmax_v'], 5.0))
                got['range'][c] = (-1.0, 5.0)
    free = [c for c in d.get('analog', {}) if c not in (got.get('h'), got.get('v'))]
    if free:
        # small signals (a 10:1 probe leaves 0.07 to 0.14 V of a colour) need a finer range to be told from noise
        small = scope(args, 'capture', '-c', ','.join(free), '--duration', '25ms', '--rate', '50M', '--vdiv', '100mV', '--cal',
                      '--no-save', '--no-plot')['analog']
        for c in free:
            a = d['analog'][c] if d['analog'][c]['vpp_v'] > 0.35 else small[c]
            if a['vpp_v'] > args.min_video:
                got['video'].append(c)
                got['range'][c] = (a['vmin_v'], a['vmax_v'])
    return got


def nice(span):
    return next((s for s in STEPS if s * 7.2 >= span), 5)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--port', type=int, default=8642)
    ap.add_argument('--fpga', default='192.168.1.50', help='address of the ADB adapter in the Zynq')
    ap.add_argument('--no-adb', action='store_true')
    ap.add_argument('--probe-only', action='store_true')
    ap.add_argument('--video', help='use these analog channels as red, green, blue (or one as grey), e.g. A2,A1,A0')
    ap.add_argument('--min-video', type=float, default=0.035, help='volts peak to peak from which a channel counts as a colour')
    ap.add_argument('--rate', help="sample rate, e.g. 50M (default: 100M for one colour with digital syncs, else 50M)")
    ap.add_argument('--seconds', default='forever', help='stop after this many seconds')
    ap.add_argument('--scope-dir', default=os.environ.get('OPENM454_DIR'),
                    help='folder of the openm454 project (https://github.com/FrostFlops/openm454), if it is not installed as a module')
    args = ap.parse_args()
    got = find(args)
    if args.video:
        got['video'] = args.video.split(',')
        for c in got['video']:
            got['range'].setdefault(c, (0.0, 0.7))
    print('found:', json.dumps(got), flush=True)
    if 'h' not in got or 'v' not in got:
        print('not both syncs (VGA pins 13, 14) found: the black gaps between lines and frames have to do', flush=True)
        for c in (got.pop('h', None), got.pop('v', None)):
            got['range'].pop(c, None)
            got['mid'].pop(c, None)
    if args.probe_only:
        return
    if not got['video']:
        raise SystemExit('no colour on any channel: is the Mac awake, and VGA pin 2 (green), or pins 1, 2, 3, on analog inputs?')
    if len(got['video']) == 2:
        raise SystemExit('two colour channels %s: connect all three, or green alone, or say which with --video' % got['video'])
    analog = sorted(c for c in got['range'])
    digital = [got[k] for k in ('h', 'v') if got.get(k, 'A')[0] == 'D']
    vdiv, offset = {}, {}
    for c in analog:
        lo, hi = got['range'][c]
        if c in got['video']:                       # overshoot of the unterminated line: may be cut off
            lo, hi = max(lo, -0.15 * hi), 0.9 * hi
        vdiv[c] = nice(1.05 * (hi - lo))
        offset[c] = round(0.5 * (lo + hi), 4)
    rate = args.rate or ('100M' if len(analog) == 1 else '50M')
    cfg = {'h': got.get('h'), 'v': got.get('v'), 'video': got['video'], 'mid': got['mid'], 'port': args.port,
           'adb': None if args.no_adb else 'udp:' + args.fpga}
    cmd = [sys.executable, '-m', 'openm454', 'log', '-c', ','.join(analog + digital), '--rate', rate, '--duration', args.seconds,
           '--every', '5s', '--storage', 'none', '--cal', '--threshold', '2V', '--vdiv', ','.join('%s=%gV' % i for i in vdiv.items()),
           '--offset=' + ','.join('%s=%gV' % i for i in offset.items()), '--hook', os.path.abspath(__file__)]
    print(' '.join(cmd[2:]), flush=True)
    p = subprocess.Popen(cmd, cwd=args.scope_dir, env=dict(os.environ, VGA_SCOPE=json.dumps(cfg)), stdout=subprocess.PIPE, text=True)
    try:
        for line in p.stdout:
            try:
                d = json.loads(line)
            except ValueError:
                print(line.rstrip(), flush=True)
                continue
            if 'event' in d and isinstance(d['event'], dict):
                print(json.dumps(d['event']), 'lag %s s' % d.get('lag_s'), flush=True)
            elif d.get('ok') is not None:
                print(json.dumps({k: d.get(k) for k in ('ok', 'error', 'hook', 'warnings') if d.get(k)} | {'acq': (d.get('acq') or {}).get('stop_reason')}), flush=True)
    except KeyboardInterrupt:
        # never kill the recorder: it has to leave the scope stopped
        subprocess.run([sys.executable, '-m', 'openm454', 'stop'], cwd=args.scope_dir, capture_output=True)
    sys.exit(p.wait())


# ---- the hook, inside `openm454 log` ----
class Source:
    """What hdmi_view.py's page and server need from its Link."""
    median_n = 1

    def __init__(self, dec):
        self.dec = dec

    @property
    def stats(self):
        return dict(self.dec.info, error=self.dec.error, source='oscilloscope')

    def status(self):
        i = self.dec.info
        return {'width': i.get('width', 0), 'height': i.get('height', 0), 'pixel_mhz': i.get('pixel_mhz') or 0.0}

    def newest_view(self, after, wait=1.0, median=None):     # single pictures only: the page has its own median
        return self.newest_frame(after, wait)

    def newest_frame(self, after, wait=1.0):
        end = time.time() + wait
        while True:
            v = self.dec.view
            if v is not None and v[0] != after:
                number, h, w, pic = v
                return number, vga_decode.rgb565(pic), w, h, 0, 0
            if time.time() > end:
                return None
            time.sleep(0.004)


state = {}


def setup(info):
    global vga_decode, np
    sys.path[:0] = [HERE, HDMI_HOST]
    import numpy as np
    import vga_decode
    import hdmi_view
    cfg = json.loads(os.environ['VGA_SCOPE'])
    dec = vga_decode.Vga(info['rate_hz'], cfg['video'], threaded=True)
    adb = None
    if cfg['adb']:
        try:
            from adb_link import AdbLink
            adb = AdbLink(cfg['adb'], keepalive=False)
        except (Exception, SystemExit) as exc:      # noqa: BLE001 - the picture is worth something without the keyboard
            print('no ADB adapter (%s): picture only' % exc, flush=True)
    server = hdmi_view.Server(('127.0.0.1', cfg['port']), hdmi_view.make_handler(Source(dec), adb=adb))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print('open http://localhost:%d/' % cfg['port'], flush=True)
    level = {}
    for c, volts in cfg['mid'].items():
        k = info['scale'][c]
        level[c] = int(np.clip(volts / (k['volts_per_code'] * k['probe']) + k['zero_code'], 1, 254))
    state.update(cfg=cfg, dec=dec, server=server, adb=adb, level=level, said=0.0, frames=0)


def high(block, c):
    return block.bits(c).astype(bool) if c[0] == 'D' else block.codes(c) > state['level'][c]


def process(block):
    s, cfg, dec = state, state['cfg'], state['dec']
    video = {c: block.codes(c) for c in cfg['video']}
    if cfg['h'] and cfg['v']:
        dec.feed(video, high(block, cfg['h']), high(block, cfg['v']))
    else:
        dec.feed(video)
    if block.t1_s - s['said'] >= 5:
        n, s['frames'] = dec.frames - s['frames'], dec.frames
        out = dict(dec.info, pictures_per_s=round(n / (block.t1_s - s['said']), 1), error=dec.error)
        s['said'] = block.t1_s
        return {k: (float(v) if isinstance(v, np.floating) else v) for k, v in out.items()}


def finish(summary):
    state['server'].shutdown()
    if state['adb'] is not None:
        state['adb'].close()


if __name__ == '__main__':
    main()
