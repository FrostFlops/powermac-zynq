"""Test of vga_decode.py on synthetic signals: a Mac-like screen (menu bar, windows, one-pixel text, colours) as 50 MSa/s
8-bit samples with a limited bandwidth, noise, ringing syncs and a scope clock that is not the Mac's. Three modes, the
one of 2026-12-22 among them; syncs as logic and as analog samples; grey and colour; a change of mode; a cursor that
moves. Run: python test_vga.py [--png]. Part of the ACZ7015 repository, GPL-3.0."""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'host'))
import vga_decode as V                                                      # noqa: E402

RATE = 50e6
# width, height, pixels per line, lines, first column / line, pixel MHz, sync pixels / lines
MODES = {'640x400 at 105 Hz': (640, 400, 832, 435, 160, 32, 45.6716e3 * 832 / 1e6, 96, 3),
         '640x480 at 60 Hz': (640, 480, 800, 525, 144, 35, 25.056, 96, 2),
         '800x600 at 74 Hz': (800, 600, 1040, 667, 184, 60, 51.456, 120, 6)}
fails = 0


def check(ok, text):
    global fails
    print(('ok   ' if ok else 'FAIL ') + text)
    fails += not ok


def screen(w, h, seed=3):
    rng = np.random.default_rng(seed)
    p = np.zeros((h, w, 3), np.float32) + (0.45, 0.45, 0.6)
    p[(np.indices((h, w)).sum(0) % 2) == 0] *= 0.75                         # the desktop's checked pattern
    p[:20] = 0.93
    p[19] = 0
    for k in range(6):
        x, y, ww, hh = rng.integers(10, w - 200), rng.integers(30, h - 120), rng.integers(120, 190), rng.integers(60, 110)
        p[y:y + hh, x:x + ww] = 0
        p[y + 1:y + hh - 1, x + 1:x + ww - 1] = (1, 1, 1) if k % 2 else rng.random(3)
        glyph = rng.random((hh - 20, ww - 20)) < 0.3
        glyph[:, ::6] = glyph[::9] = False
        p[y + 10:y + hh - 10, x + 10:x + ww - 10][glyph] = 0
    for y0 in (4, 6, 9, 12):
        x = np.flatnonzero(rng.random(w - 60) < 0.25) + 20
        p[y0:y0 + 1, x] = 0
    return p


def signal(mode, pic, t0, n, ppm=17.0, mono=False, cursor=None, rng=np.random.default_rng(1)):
    """n samples from sample number t0 on: (codes per channel, h bool, v bool)."""
    w, h, total, lines, x0, y0, mhz, hs, vs = MODES[mode]
    u = (np.arange(t0, t0 + n) + 0.37) * (mhz * 1e6 * (1 + ppm * 1e-6) / RATE)             # time in pixels
    full = np.zeros((lines, total + 1, 3), np.float32)
    full[y0:y0 + h, x0:x0 + w] = pic
    flat = full[:, :total].reshape(-1, 3)
    # each pixel's level is reached after a rise of about 0.45 pixel (scope and card together)
    m = np.floor(u).astype(np.int64)
    f = np.clip((u - m) / 0.45, 0, 1).astype(np.float32)
    f = f * f * (3 - 2 * f)
    now, before = flat[m % flat.shape[0]], flat[(m - 1) % flat.shape[0]]
    if cursor is not None:                                                   # white 12 x 16 box: (row, column) per frame
        fr = m // flat.shape[0]
        for q, dst in ((m, now), (m - 1, before)):
            y, x = (q % flat.shape[0]) // total - y0, q % total - x0
            cy, cx = cursor(fr)
            dst[(y >= cy) & (y < cy + 16) & (x >= cx) & (x < cx + 12)] = 1
    v = before + (now - before) * f[:, None]
    codes = {}
    for i, c in enumerate(('A1',) if mono else ('A0', 'A1', 'A2')):
        k = 1 if mono else i
        codes[c] = np.clip(60 + 3 * i + (130 + 9 * i) * v[:, k] + rng.normal(0, 1.5, n), 0, 255).astype(np.uint8)
    col, row = np.floor(u).astype(np.int64) % total, (np.floor(u).astype(np.int64) // total) % lines
    return codes, col < hs, row < vs


def run(dec, mode, pic, seconds, t0=0, analog=False, nosync=False, **kw):
    n = int(0.01 * RATE)
    busy = 0.0
    for b in range(int(round(seconds / 0.01))):
        codes, h, v = signal(mode, pic, t0, n, **kw)
        if analog:                                                           # as on 2026-12-22: 5 V with ringing
            ring = np.convolve(np.diff(h.astype(np.float32), prepend=0), [0.4, -0.35, 0.2, -0.1], 'full')[:n]
            h = (h * 5 + ring * 5 + np.random.default_rng(b).normal(0, .1, n)) > 2.5
        if nosync:
            h = v = None
        t = time.perf_counter()
        dec.feed(codes, h, v)
        busy += time.perf_counter() - t
        t0 += n
    return t0, busy / seconds


def compare(dec, pic, mono=False):
    n, h, w, got = dec.view
    if (h, w) != pic.shape[:2]:
        return None
    want = np.repeat(pic[:, :, 1:2], 3, 2) if mono else pic
    return float(np.abs(got / 255.0 - np.clip(want, 0, 1)).mean())


def main():
    png = '--png' in sys.argv
    for name, mode in MODES.items():
        pic = screen(mode[0], mode[1])
        dec = V.Vga(RATE, ('A0', 'A1', 'A2'))
        _, load = run(dec, name, pic, 0.8)
        i = dec.info
        check(i.get('pixels_per_line') == mode[2] and i['lines'] == mode[3], '%s: %s pixels per line, %s lines, %s MHz (score %s)'
              % (name, i.get('pixels_per_line'), i['lines'], i['pixel_mhz'], i['grid_score']))
        err = compare(dec, pic)
        check(err is not None and err < 0.05, '%s: picture %dx%d, mean error %s' % (name, i['width'], i['height'], err and round(err, 4)))
        cost = load * 0.8 / dec.frames
        check(cost < 0.045, '%s: %.0f ms per picture' % (name, 1e3 * cost))
        if png:
            from PIL import Image
            Image.fromarray(dec.view[3]).save(os.path.join(os.environ.get('TEMP', '.'), 'vga_%s.png' % name.split()[0]))
    name = '640x400 at 105 Hz'
    pic = screen(640, 400, 5)
    dec = V.Vga(RATE, ('A1',))
    t0, _ = run(dec, name, pic, 0.6, analog=True, mono=True)
    err = compare(dec, pic, mono=True)
    check(err is not None and err < 0.05, 'grey, analog syncs with ringing: mean error %s, %d bad frames' % (err and round(err, 4), dec.bad))
    # the Mac switches to 800x600
    name2 = '800x600 at 74 Hz'
    pic2 = screen(800, 600, 6)
    run(dec, name2, pic2, 0.7, mono=True)
    err = compare(dec, pic2, mono=True)
    check(err is not None and err < 0.05 and dec.modes in (2, 3), 'after a change of mode: %dx%d, mean error %s' % (dec.info['width'], dec.info['height'], err and round(err, 4)))
    # a moving cursor leaves no trail
    pic3 = np.zeros((400, 640, 3), np.float32) + screen(640, 400, 5) * 0.5
    pic3[:20] = 1                                                            # something white to measure the level on
    dec = V.Vga(RATE, ('A0', 'A1', 'A2'))
    run(dec, name, pic3, 0.6, cursor=lambda fr: (200, 100 + 4 * fr))
    n, h, w, got = dec.view
    lit = (got[200:216].min(-1) > 200).sum(0) if (h, w) == (400, 640) else np.zeros(1)
    run_ = np.flatnonzero(lit >= 12)
    check(10 <= run_.size <= 24, 'moving cursor (420 pixels per second): %d columns wide, 12 drawn' % run_.size)
    dec = V.Vga(RATE, ('A0', 'A1', 'A2'))
    run(dec, name, pic, 0.6, nosync=True)
    err = compare(dec, pic)
    check(err is not None and err < 0.05, 'without sync lines: %dx%d, mean error %s' % (dec.info['width'], dec.info['height'], err and round(err, 4)))
    # as in vga_scope.py: feed() may only take a fraction of the time, the pictures come from another thread
    dec = V.Vga(RATE, ('A0', 'A1', 'A2'), threaded=True)
    _, load = run(dec, name, pic, 0.8)
    time.sleep(0.1)
    err = compare(dec, pic) if dec.view else None
    check(err is not None and err < 0.05 and load < 0.3 and dec.error is None,
          'threaded: mean error %s, feed() busy %.0f %% of the time, error %s' % (err and round(err, 4), 100 * load, dec.error))
    # dark screen, and no signal at all
    dec = V.Vga(RATE, ('A1',))
    run(dec, name, np.zeros((400, 640, 3), np.float32), 0.1, mono=True)
    check(dec.view is not None and dec.info['lines'] == 435, 'black screen: still %s lines' % dec.info.get('lines'))
    dec = V.Vga(RATE, ('A1',))
    dec.feed({'A1': np.zeros(500000, np.uint8)}, np.zeros(500000, bool), np.zeros(500000, bool))
    check(dec.view is None, 'no signal: no picture, no exception')
    print('ACZ_VGA_TEST_%s: %d failed' % ('FAIL' if fails else 'PASS', fails))
    sys.exit(bool(fails))


if __name__ == '__main__':
    main()
