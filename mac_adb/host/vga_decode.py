"""Turns oscilloscope samples of a VGA signal into pictures, live. Pure numpy, knows nothing about the scope
(vga_scope.py feeds it) and nothing about the video mode: everything is measured from the signal.

  lines    the leading edges of the horizontal sync of a whole frame are fitted with a straight line, so a line's start
           is known to a few hundredths of a sample although a single edge is only known to one sample
  pixels   dark/bright steps of the picture sit on multiples of the pixel time; the number of pixels per line (with the
           blanking, a multiple of 8) is the one that explains the steps best, and their common phase is the pixel grid.
           The steps are measured on a finer time scale than the samples have: some lines of several frames laid over
           each other, because every frame is sampled at another phase
  density  50 MSa/s gives one or two samples per pixel. Every frame meets the grid at another phase, so frames are
           averaged, each sample weighted by how close it lies to the middle of its pixel; where the picture
           changes the average starts again
  levels   black is measured in every frame during the sync pulse, white is the level of the brightest areas, per colour
  window   the lit area since the mode began, taken as the common picture size it nearly has
  no sync  without the sync lines the gaps between lines and frames, black in all colours, take their place; that needs a
           picture that is not black along its right edge
Part of the ACZ7015 repository, GPL-3.0."""
import threading
from concurrent.futures import ThreadPoolExecutor

import numpy as np

SIZES_X = (512, 640, 800, 832, 1024, 1152, 1280)
SIZES_Y = (342, 384, 400, 480, 600, 624, 768, 870, 1024)
FINE = 4                    # time bins per sample while the pixel clock is searched
SUB = 16                    # steps between two samples in the tables of _add
KEEP = 0.82                 # what is left of the older frames when a new one comes in


def snap(lo, hi, sizes, limit):
    """The lit range lo .. hi-1 as (start, size): a common size if it is nearly one, else the next common one."""
    n = hi - lo
    for s in sizes:
        if -2 <= s - n <= 8 and s <= limit:
            return min(max(0, lo + (n - s + 1) // 2 if n > s else lo), limit - s), s
    for s in sizes:
        if s > n and s <= limit:
            return max(0, min(lo, limit - s)), s
    return 0, limit


class Vga:
    def __init__(self, rate_hz, channels, min_interval_s=1 / 40, threaded=False):
        """channels: the video channels in the order red, green, blue, or a single one (grey). threaded: feed() only
        stores the samples, the pictures are made in a thread of their own, which leaves out frames it has no time for."""
        self.rate, self.ch = float(rate_hz), list(channels)
        self.size = 1 << int(np.ceil(np.log2(self.rate * 0.16)))    # ring: at least 160 ms
        self.ring = {c: np.zeros(self.size, np.uint8) for c in self.ch}
        self.n = 0                                  # samples taken so far
        self.hs = np.zeros(0, np.int64)             # leading edges of the syncs, absolute sample numbers
        self.vs = np.zeros(0, np.int64)
        self.hs_len = None                          # length of the horizontal sync pulse, samples
        self.last = {}
        self.min_interval = int(min_interval_s * self.rate)
        self.next_at = 0
        self.frames = self.skipped = self.bad = self.modes = 0
        self.mode = None
        self.view = None                            # (number, height, width, uint8 picture (h, w, 3))
        self.info = {}
        self._reset()
        self.pool = ThreadPoolExecutor(len(self.ch))
        self.wake = threading.Condition() if threaded else None
        self.job = None
        self.error = None
        if threaded:
            threading.Thread(target=self._work, daemon=True).start()

    def _work(self):
        while True:
            with self.wake:
                while self.job is None:
                    self.wake.wait()
                job, self.job = self.job, None
            try:
                if self.n - job[0] < self.size * 0.8:            # still in the ring for long enough
                    self._frame(*job)
            except Exception as exc:                            # noqa: BLE001 - one odd frame must not end the show
                self.error = '%s: %s' % (type(exc).__name__, exc)
                self._reset()
                self.mode = None

    # ---- samples in ----
    def _edges(self, name, high):
        """Leading edges of a sync given as bool samples. The pulse is the level the signal has less of the time."""
        st = self.last.setdefault(name, {'prev': bool(high[0]), 'share': None, 'pend': None})
        share = float(np.count_nonzero(high)) / high.size
        if name == 'v' and st['share'] is not None:
            st['share'] = 0.9 * st['share'] + 0.1 * share           # a block can lie within one pulse or without any
        else:
            st['share'] = share
        x = np.concatenate(([st['prev']], high))
        st['prev'] = bool(high[-1])
        at = np.flatnonzero(x[1:] != x[:-1])
        up = high[at]
        lead = up if st['share'] < 0.5 else ~up
        at = at + self.n
        if name == 'h' and at.size > 4:             # the pulse length, from a leading edge to the next edge
            i = np.flatnonzero(lead[:-1])
            if i.size:
                self.hs_len = float(np.median(at[i + 1] - at[i]))
        return at[lead]

    def _gaps(self, video):
        """(starts of the gaps between lines, starts of the gaps between frames), from the colours alone."""
        s = video[self.ch[0]]
        for c in self.ch[1:]:
            s = np.maximum(s, video[c])
        st = self.last.setdefault('gap', {'lo': None, 'hi': None, 'open': None})
        lo, hi = np.percentile(s[::16], (2, 95))
        for k, v in (('lo', lo), ('hi', hi)):
            st[k] = v if st[k] is None else 0.9 * st[k] + 0.1 * v
        if st['hi'] - st['lo'] < 10:
            st['open'] = None
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        dark = s < st['lo'] + 0.2 * (st['hi'] - st['lo'])
        x = np.diff(np.concatenate(([st['open'] is not None], dark)).astype(np.int8))
        a, b = np.flatnonzero(x == 1) + self.n, np.flatnonzero(x == -1) + self.n
        if st['open'] is not None:
            a = np.concatenate(([st['open']], a))
        st['open'] = int(a[-1]) if a.size > b.size else None
        a = a[:b.size]
        n = b - a
        long = n > 150e-6 * self.rate               # five lines and more
        line = (n > 2e-6 * self.rate) & ~long
        if line.sum() > 8:
            self.hs_len = float(np.median(n[line]))
        return a[line], a[long]

    def feed(self, video, h_high=None, v_high=None):
        """The next samples, without gaps: {channel: uint8 codes}, and both syncs as bool arrays (None: not connected).
        -> True when a new picture is there."""
        m = video[self.ch[0]].size
        for c in self.ch:
            i, a = self.n & (self.size - 1), video[c]
            k = min(m, self.size - i)
            self.ring[c][i:i + k] = a[:k]
            if k < m:
                self.ring[c][:m - k] = a[k:]
        if h_high is None or v_high is None:
            h, v = self._gaps(video)
        else:
            h, v = self._edges('h', h_high), self._edges('v', v_high)
        self.n += m
        old = self.n - self.size + 4096
        self.hs = np.concatenate((self.hs[self.hs >= old], h))
        self.vs = np.concatenate((self.vs[self.vs >= old], v))
        done = False
        if v.size and self.vs.size >= 2 and self.hs.size > 20:
            a, b = self.vs[-2], self.vs[-1]
            if a >= self.next_at:
                self.next_at = a + self.min_interval
                if self.wake is None:
                    done = self._frame(int(a), int(b))
                else:
                    with self.wake:
                        self.skipped += self.job is not None
                        self.job = (int(a), int(b))
                        self.wake.notify()
            else:
                self.skipped += 1
        return done

    # ---- one frame ----
    def _reset(self):
        self.total = None                           # pixels per line
        self.phase = 0.0
        self.score = 0.0
        self.acc = self.weight = self.table = None
        self.white = None
        self.box = None                             # lit area (y0, y1, x0, x1) on the grid
        self.fine = None                            # [sum, count] of some lines on the fine time scale
        self.fine_n = 0
        self.fine_from = 0
        self.age = 0
        self.seen = 0

    def _lines(self, a, b):
        """(start of line 0, samples per line, lines) of the frame between two vertical syncs, or None."""
        e = self.hs[(self.hs > a - 6000) & (self.hs < b + 6000)]
        if e.size < 50:
            return None
        t = np.median(np.diff(e))
        i = np.rint((e - e[0]) / t)
        for _ in range(3):
            p = np.polyfit(i, e, 1)
            r = e - np.polyval(p, i)
            good = np.abs(r) < max(1.5, 3 * np.median(np.abs(r)))
            if good.sum() < 40:
                return None
            i, e = i[good], e[good]
        if r[good].std() > 1.2:
            return None
        per = p[0]
        first = np.ceil((a - 0.25 * per - p[1]) / per)
        return p[1] + first * per + 0.5, per, int(round((b - a) / per))      # an edge lies half a sample before its number

    def _frame(self, a, b):
        got = self._lines(a, b)
        if got is None:
            self.bad += 1
            return False
        start, per, rows = got
        if self.mode is None or abs(rows - self.mode[0]) > 1 or abs(per / self.mode[1] - 1) > 2e-3:
            self.mode = (rows, per)
            self.modes += 1
            self._reset()
        rows = self.mode[0]
        self.age += 1
        self._levels(start, per, rows)
        self._overlay(start, per, rows)
        self._add(start, per, rows)
        self._window()
        self._publish(rows, per)
        return True

    def _take(self, c, idx):
        return self.ring[c][idx & (self.size - 1)]

    def _levels(self, start, per, rows):
        w = min(self.hs_len or 0.08 * per, 0.2 * per)
        cols = np.linspace(0.3 * w, 0.8 * w, 8)
        idx = np.rint(start + per * np.arange(0, rows, 8)[:, None] + cols).astype(np.int64)
        self.black = np.array([np.median(self._take(c, idx)) for c in self.ch], np.float32)

    def _overlay(self, start, per, rows):
        """Lays lines of 14 frames over each other, then looks for the pixel clock. Again every second or two."""
        if self.age < self.fine_from:
            return
        if self.fine is None:
            self.pick = np.arange(1, rows - 1, max(1, rows // 200))
            self.fine = [np.zeros((self.pick.size, int(per * FINE) + 2), np.float32) for _ in range(2)]
            self.fine_n = 0
        base = start + per * self.pick
        first = np.ceil(base).astype(np.int64)
        k = np.arange(int(per))
        c = len(self.ch) // 2                       # green
        v = self._take(self.ch[c], first[:, None] + k).astype(np.float32) - self.black[c]
        at = np.floor((first - base)[:, None] * FINE + k * FINE).astype(np.int64)
        row = np.arange(self.pick.size)[:, None]
        self.fine[0][row, at] += v                  # the bins of one frame are all different
        self.fine[1][row, at] += 1
        self.fine_n += 1
        if self.fine_n >= 14:
            f, self.fine = self.fine, None
            self._pixel_clock(f, per)
            self.fine_from = self.age + (0 if self.total is None else 60)

    def _pixel_clock(self, fine, per):
        """Pixels per line from the steps in the picture."""
        val, cnt = fine
        n = val.shape[1]
        have = np.maximum.accumulate(np.where(cnt > 0, np.arange(n), 0), axis=1)            # empty bins: the one before
        v = np.take_along_axis(val / np.maximum(cnt, 1), have, 1)
        need = max(10, 0.3 * (self.white[len(self.ch) // 2] if self.white is not None else np.ptp(v[:, ::7])))
        w, g = 2 * FINE, 3                          # a step: level before and after it, over 3 bins each
        flat = (np.abs(v[:, g:n - w] - v[:, :n - w - g]) < 0.25 * need) & (np.abs(v[:, w + g:] - v[:, w:n - g]) < 0.25 * need)
        q = v[:, w:n - g] - v[:, g:n - w]
        mid = 0.5 * (v[:, w:n - g] + v[:, g:n - w])
        half = w // 2                               # centred: the middle bins straddle the mean of both levels
        a, b = v[:, g + half - 1:n - w + half - 1], v[:, g + half:n - w + half]
        r, x = np.nonzero(flat & (np.abs(q) > need) & ((a - mid) * (b - mid) <= 0) & (a != b)
                          & (cnt[:, g + half - 1:n - w + half - 1] > 0) & (cnt[:, g + half:n - w + half] > 0))
        if r.size < 60:
            return
        pos = x + g + half - 0.5 + (mid[r, x] - a[r, x]) / (b[r, x] - a[r, x])
        tau = pos / (per * FINE)
        if tau.size > 6000:
            tau = tau[np.random.default_rng(0).choice(tau.size, 6000, replace=False)]
        us = per / self.rate * 1e6
        cand = np.arange(max(400, int(us * 12)) // 8 * 8, int(us * 120), 8)
        z = np.array([np.exp(2j * np.pi * h * tau).mean() for h in cand])
        m = np.abs(z)
        top = m.max()
        if top < max(0.25, 5 / np.sqrt(tau.size)):
            return
        i = int(np.flatnonzero(m >= 0.8 * top)[0]) # 2x and 3x the true number explain the steps as well: the smallest
        i = max(range(max(0, i - 1), min(len(cand), i + 2)), key=lambda j: m[j])
        h, ph = int(cand[i]), float(np.angle(z[i]) / (2 * np.pi)) % 1
        if h != self.total:
            now = m[np.searchsorted(cand, self.total)] if self.total is not None else 0
            if self.total is not None and m[i] < 1.3 * now:
                h, i = self.total, int(np.searchsorted(cand, self.total))
                ph = float(np.angle(z[i]) / (2 * np.pi)) % 1
            else:
                self.acc = self.box = None
                self.seen = 0
        self.total, self.phase, self.score = h, ph, float(m[i])

    def _add(self, start, per, rows):
        total = self.total or int(round(per / self.rate * 1e6 * 38 / 8)) * 8    # not known yet: 38 MHz will show something
        if self.weight is None or self.acc is None or self.weight.shape != (rows, total):
            self.acc = np.zeros((len(self.ch), rows, total), np.float32)
            self.weight = np.zeros((rows, total), np.float32)
        y0, y1, x0, x1 = self._part(rows, total)
        spp = per / total
        # sample number and weight of every pixel, from tables for SUB places of a line's start between two samples
        key = (round(per, 3), total, round(self.phase, 3), x0, x1)
        if self.table is None or self.table[0] != key:
            pos = np.arange(SUB)[:, None] / SUB + (np.arange(x0, x1) + self.phase + 0.5) * spp
            idx = np.rint(pos)
            w = np.maximum(0.04, 1 - np.abs(pos - idx) / (0.5 * max(spp, 1.0)))
            self.table = (key, idx.astype(np.int32), w.astype(np.float32))
        line = start + per * np.arange(y0, y1)
        whole = np.floor(line).astype(np.int64)
        sub = np.minimum(((line - whole) * SUB).astype(np.int64), SUB - 1)
        idx = ((whole & (self.size - 1)).astype(np.int32)[:, None] + self.table[1][sub]) & (self.size - 1)
        w = self.table[2][sub]
        wt = self.weight[y0:y1, x0:x1]
        lim = 0.2 * (self.white.max() if self.white is not None else 60)
        good = (w > 0.35) & (wt > 0)

        def diff(c):
            d = self.ring[self.ch[c]].take(idx).astype(np.float32)
            d -= self.black[c]
            d -= self.acc[c, y0:y1, x0:x1]
            return d, np.abs(d) > lim

        got = list(self.pool.map(diff, range(len(self.ch))))
        jump = got[0][1]
        for g in got[1:]:
            jump = jump | g[1]
        jump &= good
        wt *= KEEP
        wt[jump] = 0
        wt += w
        w = w / wt

        def put(c):
            d = got[c][0]
            d *= w
            self.acc[c, y0:y1, x0:x1] += d

        list(self.pool.map(put, range(len(self.ch))))

    def _part(self, rows, total):
        """Once the window is known only it is computed, but every tenth frame all of it, in case it grows."""
        if self.box is None or self.age < 20 or self.age % 10 == 0:
            return 0, rows, 0, total
        (y, h), (x, w) = self.win
        return y, y + h, x, x + w

    def _window(self):
        rows, total = self.weight.shape
        full = self.box is None or self.age < 20 or self.age % 10 == 0
        if self.white is None or full:
            p = self._white()
            self.white = np.maximum(p, 8) if self.white is None else np.maximum(0.9 * self.white + 0.1 * p, 8)
        self.seen = self.seen + 1 if self.total else 0
        if full and self.seen > 6:                  # the grid is there and every pixel has had a good sample
            lit = (self.acc.max(0) > 0.3 * self.white.max()) & (self.weight > 1)
            r = np.flatnonzero(lit.mean(1) > 0.02)
            c = np.flatnonzero(lit.mean(0) > 0.02)
            if r.size > 8 and c.size > 8:
                box = (int(r[0]), int(r[-1]) + 1, int(c[0]), int(c[-1]) + 1)
                if self.box is not None:
                    o = self.box
                    box = (min(o[0], box[0]), max(o[1], box[1]), min(o[2], box[2]), max(o[3], box[3]))
                self.box = box
                self.win = (snap(box[0], box[1], SIZES_Y, rows), snap(box[2], box[3], SIZES_X, total))

    def _white(self):
        """The level of white per colour: of the brightest areas that have all colours. Single bright pixels do not count:
        behind an edge the line rings above white, and more in one colour than in another."""
        a = self.acc[:, ::2, ::2].reshape(len(self.ch), -1)
        p = np.percentile(a, 99.7, axis=1)
        sel = (a > 0.6 * p[:, None]).all(0)
        if sel.sum() < 50:
            return p
        b = a[:, sel]
        level = np.array([np.median(x[x >= np.percentile(x, 60)]) for x in b])
        return np.where(level > 0.5 * p, level, p)

    def _publish(self, rows, per):
        if self.box is None:
            (y, h), (x, w) = (0, self.acc.shape[1]), (0, self.acc.shape[2])
        else:
            (y, h), (x, w) = self.win
        gain = 255 / np.maximum(self.white, 0.6 * self.white.max())
        pic = np.empty((h, w, 3), np.uint8)
        for c in range(len(self.ch)):
            pic[:, :, c] = np.clip(self.acc[c, y:y + h, x:x + w] * np.float32(gain[c]), 0, 255)
        if len(self.ch) == 1:
            pic[:, :, 1] = pic[:, :, 2] = pic[:, :, 0]
        self.frames += 1
        self.view = (self.frames, h, w, pic)
        hz = self.rate / per
        self.info = {'h_khz': round(hz / 1e3, 3), 'v_hz': round(hz / rows, 2), 'lines': rows, 'pixels_per_line': self.total,
                     'pixel_mhz': round(hz * self.total / 1e6, 3) if self.total else None, 'grid_score': round(self.score, 2),
                     'width': w, 'height': h, 'samples_per_pixel': round(per / self.total, 2) if self.total else None,
                     'frames': self.frames, 'skipped': self.skipped, 'bad': self.bad, 'modes': self.modes}


def rgb565(pic):
    p = pic.astype(np.uint16)
    return ((p[:, :, 0] >> 3) << 11 | (p[:, :, 1] >> 2) << 5 | p[:, :, 2] >> 3).astype('<u2').tobytes()
