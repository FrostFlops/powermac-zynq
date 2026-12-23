"""Train the bit decisions of hdmi_osrx on raw ILA captures and write their tables, tmds_eq_tables.vh. This script is
also the bit-exact model of the three modules that take the echo of the HDMI cable out (each bit is
disturbed by the edges about 8, 16 and 25 bits before it):

  tmds_eq    every bit again from its 5-sample majority and certainty and the signs of 2 later and 31 earlier bits:
             a weighted sum, in tables, STAGES times in a row
  tmds_net   the PICK least certain bits of every word once more, by a small neural network that sees the 15 samples
             around the bit, where between two samples the bit's centre lies, and the signs of 3 later and 31 earlier
             bits
  tmds_list  whole words along a line: a DVI encoder keeps a running disparity, so a word that does not fit the
             disparity shows a wrong bit even where it is a valid code. Per word three candidates (as decided, or with
             one of its two least certain bits flipped), Viterbi over the 9 states of the disparity

The targets are the words that fit the encoder best over a whole line (`viterbi`, over all codes), found again from the
decisions of a network trained on the other half of the captures, ROUNDS times. The targets of the first round, from
the received bits, hold errors that a network trained on them would repeat. The blanking is trained too, on the
control tokens an HDMI source sends there: a cable of another length left the picture clean and destroyed all tokens of
one lane, and without them (and the preambles among them) the receiver finds neither the word boundary nor the picture.
Every number printed is from captures the weights were not trained on. The same weights serve all three lanes.

    python gen_tmds_eq.py [--write] capture.csv ...     captures: the ILA of hdmi_osrx, exported as CSV
Several minutes and about 6 GB of memory for 40 captures. Needs numpy. Part of the ACZ7015 repository, GPL-3.0.
"""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '6')
import argparse
import csv
import multiprocessing
import pathlib
import re
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
STAGES, HIST, SCALE = 2, 31, 6.0        # SCALE: table units per unit of log odds / 2
PASSES, PICK, NEURONS = 1, 2, 8         # a second pass gives 0.32 instead of 0.39 % wrong words, and 7800 LUT more
NEAR = (-3, 0, 3)                       # phases around the usual one to train on: the aligner chooses among them
ROUNDS = 10                             # short ones, on one phase, before the final training
MAG = 15                                # certainties behind tmds_eq: 0 .. 15, in 1/3 of log odds
PENALTY, CAP, DEPTH = 12, 63, 12        # tmds_list: cost of a word without a fitting candidate, largest cost, look-ahead
P2 = 1 << np.arange(10)
VALID = np.array([(int(re.search(r"1024'h([0-9a-f]+)", (HERE / 'tmds_tables.vh').read_text()).group(1), 16) >> c) & 1
                  for c in range(1024)], bool)
TOKENS = (0b1101010100, 0b0010101011, 0b0101010100, 0b1010101011)


# ---- the front end, tmds_osrx ----
def load(path):
    """Samples of the four pairs, oldest first."""
    with open(path, newline='') as f:
        rows = list(csv.reader(f))
    cols = [i for i, name in enumerate(rows[0]) if name.startswith('s_')]
    a = np.array([[int(r[i], 16) for i in cols] for r in rows[2:] if r], dtype=np.uint32)
    return ((a[:, :, None] >> np.arange(15, -1, -1)) & 1).astype(np.int8).transpose(1, 0, 2).reshape(4, -1)


def periods(s):
    """(start, length) of the clock periods in samples."""
    c = s[0]
    rises = np.flatnonzero((c[1:-4] == 1) & (c[:-5] == 0) & (c[2:-3] == 1) & (c[3:-2] == 1) & (c[4:-1] == 1)) + 1
    typical = np.median(np.diff(rises))
    edge = [rises[0]]
    for i in rises[1:]:
        if i - edge[-1] >= 0.875 * typical:
            edge.append(i)
    edge = np.array(edge)
    return edge[:-1][3:-3], np.diff(edge)[3:-3]


def period16(s):
    """The average clock period in 1/16 samples, as tmds_osrx reports it."""
    return 16 * periods(s)[1].mean()


def cut(s, lane, phase):
    """The bits of a lane as tmds_osrx reads them: z (the majority of 5 samples, +-1, 3, 5), the 15 samples around
    each (0 / 1, oldest first) and the position of the bit's centre between two samples (0 .. 7)."""
    start, period = periods(s)
    step = (period * 1638) >> 6
    a = ((phase * step) >> 5)[:, None] + np.arange(10) * step[:, None] + 128
    pos = (start[:, None] + (a >> 8)).reshape(-1)
    raw = np.stack([s[lane + 1][pos + d] for d in range(-7, 8)], 1)
    return 2 * raw[:, 5:10].sum(1).astype(int) - 5, raw, ((a & 255) >> 5).reshape(-1)


# ---- words and codes ----
def words(bits, off):
    return bits[off:][:(bits.size - off) // 10 * 10].reshape(-1, 10) @ P2


def invalid(bits):
    """(share of invalid words, bit offset) at the best word boundary."""
    return min(((~VALID[words(bits, o)]).mean(), o) for o in range(10))


def corrected(soft):
    """Bits after the flip of the least certain bit that makes an invalid word valid."""
    bits = (soft > 0).astype(int)
    off = invalid(bits)[1]
    w = words(bits, off)
    sure = np.abs(soft[off:off + 10 * w.size]).reshape(-1, 10)
    for a in np.flatnonzero(~VALID[w]):
        for k in np.argsort(sure[a], kind='stable'):
            if VALID[w[a] ^ (1 << int(k))]:
                bits[off + 10 * a + int(k)] ^= 1
                break
    return bits


def encoder():
    """The words a DVI encoder can send from each running disparity: (codes, groups), the codes sorted by
    (disparity before, disparity after) and one group (start in codes, before, after) for each pair."""
    todo, states, sent = [0], [0], []
    while todo:
        c = todo.pop()
        for d in range(256):
            b = [(d >> i) & 1 for i in range(8)]
            xnor = sum(b) > 4 or (sum(b) == 4 and not b[0])
            m = [b[0]]
            for i in range(1, 8):
                m.append(m[-1] ^ b[i] ^ int(xnor))
            m8, diff = int(not xnor), 2 * sum(m) - 8
            if c == 0 or diff == 0:
                flip, after = not m8, c + (diff if m8 else -diff)
            elif (c > 0) == (diff > 0):
                flip, after = True, c + 2 * m8 - diff
            else:
                flip, after = False, c - 2 * (1 - m8) + diff
            sent.append((c, after, sum((v ^ int(flip)) << i for i, v in enumerate(m)) + (m8 << 8) + (int(flip) << 9)))
            if after not in states:
                states.append(after)
                todo.append(after)
    states.sort()
    sent.sort()
    first = [i for i in range(len(sent)) if i == 0 or sent[i][:2] != sent[i - 1][:2]]
    return (np.array([s[2] for s in sent]), np.array(first), np.array([states.index(sent[i][0]) for i in first]),
            np.array([states.index(sent[i][1]) for i in first]), len(states))


ENC = encoder()
CODE_BITS = ((np.arange(1024)[:, None] >> np.arange(10)) & 1) * 2.0 - 1


def lines(s, centre):
    """Where a capture has blanking: [(start, end, what follows)] in bits from the first period, the same for all lanes
    (their skew is below a word); what follows is 'picture', 'island' (36 words with its guard bands) or None. From the lane that shows most control tokens, the ends of the gaps from all three: a cable can destroy the tokens of
    a lane, whose alternating bits suffer most from an echo, and leave its picture intact."""
    offs, token = [], []
    for l in range(3):
        bits = (cut(s, l, centre[l])[0] > 0).astype(int)
        offs.append(invalid(bits)[1])
        token.append(np.isin(words(bits, offs[l]), TOKENS))
    ref = max(range(3), key=lambda l: token[l].mean())
    if token[ref].mean() < 0.02:
        return []
    size = min(t.size for t in token)
    shift = [int(np.round((offs[ref] - o) / 10)) for o in offs]
    seen_by = np.stack([np.roll(t, -k)[:size] for t, k in zip(token, shift)]).any(0)
    at = np.flatnonzero(token[ref][:size])
    gap = np.flatnonzero(np.diff(at) > 20)                      # single wrong tokens leave shorter gaps
    ends = []
    for a, b in zip(at[gap], at[gap + 1]):
        while seen_by[a + 1:a + 8].any():                       # another lane still shows tokens
            a += 1 + int(np.flatnonzero(seen_by[a + 1:a + 8])[-1])
        while seen_by[b - 7:b].any():
            b -= 7 - int(np.flatnonzero(seen_by[b - 7:b])[0])
        ends.append((int(a) + 1, int(b)))
    first, last = [int(at[0])] + [b for a, b in ends], [a for a, b in ends] + [int(at[-1]) + 1]
    kind = ['picture' if b - a > 200 else 'island' if 35 <= b - a <= 37 else None for a, b in ends] + [None]
    return [(offs[ref] + 10 * a, offs[ref] + 10 * b, k) for a, b, k in zip(first, last, kind)]


def viterbi(args):
    """(bits, mask of the picture words, word offset, mask of the blanking words, mask of the preambles): the picture
    words replaced by the most likely sequence that a DVI encoder can have sent, the blanking words by control tokens,
    the others (data islands, borders) as `corrected`. Lanes 1 and 2 send token 0 in the blanking, but token 1 in the
    last 8 words before a data island, lane 1 also before the picture: tmds_core tells islands from pictures by them.
    Lane 0 carries the syncs: the likeliest token over three words."""
    soft, layout, lane = args
    codes, first, before, after, n = ENC
    hard = (soft > 0).astype(int)
    off = invalid(hard)[1]
    w = words(hard, off)
    s = soft[off:off + 10 * w.size].reshape(-1, 10)
    out = corrected(soft)
    mask, blank, pre = np.zeros((3, w.size), bool)
    layout = [(int(round((a - off) / 10)), int(round((b - off) / 10)), k) for a, b, k in layout]
    for a, b, follows in layout:
        a, b = max(a, 0), min(b, w.size)
        if b - a < 12:
            continue
        gain = s[a:b] @ CODE_BITS[list(TOKENS)].T
        gain = np.stack([np.convolve(g, np.ones(3), 'same') for g in gain.T], 1)
        t = np.array(TOKENS)[gain.argmax(1)]
        if lane:
            t[:] = TOKENS[0]
            if follows == 'island' or follows == 'picture' and lane == 1:
                t[-8:] = TOKENS[1]
                pre[b - 8:b] = True
            if follows is None:                                 # perhaps cut off within a preamble
                b -= 8
                t = t[:-8]
        out[off + 10 * a:off + 10 * b] = ((t[:, None] >> np.arange(10)) & 1).reshape(-1)
        blank[a + 1:b - 1] = True
    ends = [(0, layout[0][0], 'picture')] if layout else []     # the pictures: before the first blanking, between, after
    ends += [(p[1], q[0], p[2]) for p, q in zip(layout, layout[1:])] + [(p[1], w.size, 'picture') for p in layout[-1:]]
    for a, b in [(a + 4, b - 4) for a, b, k in ends if k == 'picture' and b - a > 200]:
        gain = (s[a:b] @ CODE_BITS.T)[:, codes]                 # likelihood of every word the encoder knows
        top = np.maximum.reduceat(gain, first, axis=1)
        step = np.full((b - a, n, n), -1e9)
        step[:, before, after] = top
        score = np.zeros(n)                                     # the disparity at the start is not used
        back = np.zeros((b - a, n), np.int8)
        for i in range(b - a):
            t = score[:, None] + step[i]
            back[i] = t.argmax(0)
            score = t.max(0)
        state = int(score.argmax())
        ends = np.append(first[1:], codes.size)
        pair = {(int(p), int(q)): k for k, (p, q) in enumerate(zip(before, after))}
        for i in range(b - a - 1, -1, -1):
            p = int(back[i, state])
            k = pair[p, state]
            c = codes[first[k] + int(gain[i, first[k]:ends[k]].argmax())]
            out[off + 10 * (a + i):off + 10 * (a + i) + 10] = (c >> np.arange(10)) & 1
            state = p
        mask[a:b] = True
    return out, mask, off, blank, pre


# ---- tmds_eq ----
def address0(z, sign):
    """Address of table 0. Bit 0 first: the received bit, its certainty (2 bits), the bit 2 later, 1 later, 1 earlier."""
    s1 = (sign > 0).astype(int)
    return ((z > 0) + 2 * ((np.abs(z).astype(int) - 1) // 2) + 8 * np.roll(s1, -2) + 16 * np.roll(s1, -1)
            + 32 * np.roll(s1, 1))


def inputs(z, sign):
    """Columns: z (+-1, 3, 5), signs of the bits 2 and 1 later, 1 .. HIST earlier; then one per entry of table 0."""
    near = np.zeros((z.size, 64), np.float32)
    near[np.arange(z.size), address0(z, sign)] = 0.7
    return np.concatenate([np.stack([z] + [np.roll(sign, j) for j in (-2, -1)]
                                    + [np.roll(sign, j) for j in range(1, HIST + 1)], 1).astype(np.float32), near], 1)


def fit(parts, ridge=20.0):
    """Logistic regression; parts: list of functions that give (inputs, targets +-1)."""
    w = None
    for _ in range(6):
        for n, part in enumerate(parts):
            c, y = part()
            if w is None:
                w = np.zeros(c.shape[1])
            if n == 0:
                a, b = ridge * np.eye(w.size), -ridge * w
            p = np.tanh(np.clip(c @ w, -6, 6)).astype(np.float32)
            a += (c * (1 - p * p)[:, None]).T @ c
            b += c.T @ (y - p)
        w = w + np.linalg.solve(a, b)
    return w


def tables(w):
    """Six tables of 64 signed integers. Table 0 (address0) is free, so that the certainty and the direct neighbours
    can act together; table g is a weighted sum of the bits 6g-4 .. 6g+1 earlier, address bit 0 first. (All six
    free fitted the training data only.)"""
    t = np.zeros((6, 64))
    for a in range(64):
        b = [(a >> i) & 1 for i in range(6)]
        z = (1 if b[0] else -1) * (2 * min(b[1] + 2 * b[2], 2) + 1)
        t[0, a] = w[0] * z + sum(w[1 + i] * (2 * b[3 + i] - 1) for i in range(3)) + 0.7 * w[3 + HIST + a]
        for g in range(1, 6):
            t[g, a] = sum(w[6 * g - 2 + i] * (2 * b[i] - 1) for i in range(6))
    return np.clip(np.round(t * SCALE), -128, 127).astype(int)


def apply_tables(t, z, sign):
    """The integer sum of one stage, as tmds_eq computes it."""
    s1 = (sign > 0).astype(int)
    y = t[0][address0(z, sign)]
    for g in range(1, 6):
        y = y + t[g][sum(np.roll(s1, 6 * g - 4 + i) << i for i in range(6))]
    return y


def decide(y, sign):
    """A sum of 0 keeps the bit."""
    return np.where(y == 0, sign, np.where(y > 0, 1, -1))


# ---- tmds_net ----
def pick(mag, n):
    """Indices of the n least certain bits of every word (the first of equals)."""
    m = mag[:mag.size // 10 * 10].reshape(-1, 10)
    return np.sort((np.argsort(m, 1, kind='stable')[:, :n] + 10 * np.arange(len(m))[:, None]).reshape(-1))


def seen(raw, frac, sign, at):
    """Inputs of the network for the bits `at`, as +-1 / 0: the 15 samples for each position, the position, the 15
    samples, the signs of 3, 2, 1 bits later and 1 .. HIST earlier."""
    r = (2 * raw[at] - 1).astype(np.int8)
    hot = np.zeros((at.size, 8), np.int8)
    hot[np.arange(at.size), frac[at]] = 1
    n = sign.size
    h = np.stack([sign[(at - j) % n] for j in (-3, -2, -1)] + [sign[(at - j) % n] for j in range(1, HIST + 1)], 1)
    return np.concatenate([(r[:, :, None] * hot[:, None, :]).reshape(at.size, -1), hot, r, h.astype(np.int8)], 1)


def learn(x, y, seed, epochs, rate=4e-3, batch=4096):
    """One layer of NEURONS rectified sums and a weighted sum of them (Adam on the logistic loss)."""
    rng = np.random.default_rng(seed)
    n, d = x.shape
    par = [rng.normal(0, d ** -0.5, (d, NEURONS)).astype(np.float32), np.zeros(NEURONS, np.float32),
           rng.normal(0, NEURONS ** -0.5, (NEURONS, 1)).astype(np.float32), np.zeros(1, np.float32)]
    m, v, k, total = [0 * p for p in par], [0 * p for p in par], 0, epochs * (n // batch)
    for _ in range(epochs):
        order = rng.permutation(n)
        for i in range(0, n - batch + 1, batch):
            j = order[i:i + batch]
            a = x[j].astype(np.float32)
            h = np.maximum(a @ par[0] + par[1], 0)
            o = (h @ par[2] + par[3])[:, 0]
            r = ((1 / (1 + np.exp(-np.clip(o, -30, 30))) - y[j]) / batch).astype(np.float32)[:, None]
            q = (r @ par[2].T) * (h > 0)
            k += 1
            lr = rate * min(1, k / 50) * (1 - 0.95 * k / total)
            for w, g in enumerate((a.T @ q + 1e-6 * par[0], q.sum(0), h.T @ r + 1e-6 * par[2], r.sum(0))):
                m[w] = 0.9 * m[w] + 0.1 * g
                v[w] = 0.999 * v[w] + 0.001 * g * g
                par[w] = par[w] - lr * (m[w] / (1 - 0.9 ** k)) / (np.sqrt(v[w] / (1 - 0.999 ** k)) + 1e-8)
    return par


def integer(par, x):
    """The network in tables: t1[neuron][11][64] of 6 bits (5 tables of 3 samples and the position, 6 of 6 signs, the
    last with 4), a right shift per neuron to an activation of 0 .. 15, t2[neuron][16] of 8 bits, a constant."""
    w1, b1, w2, b2 = par
    top = np.array([np.percentile(c[c > 0], 99) if (c > 0).any() else 1.0
                    for c in (x[:200000].astype(np.float32) @ w1 + b1).T])
    t = np.zeros((NEURONS, 11, 64))
    for a in range(64):
        f = a >> 3
        for g in range(5):
            t[:, g, a] = w1[120 + f] / 5 + sum(((a >> i & 1) * 2 - 1) * (w1[8 * (3 * g + i) + f] + w1[128 + 3 * g + i])
                                               for i in range(3))
        for g in range(6):
            t[:, 5 + g, a] = sum(((a >> i & 1) * 2 - 1) * w1[143 + 6 * g + i] for i in range(6) if 6 * g + i < 3 + HIST)
    t += b1[:, None, None] / 11
    span = np.abs(t).max((1, 2)) / 31
    shift = np.maximum(np.round(np.log2(top / 16 / np.maximum(top / 128, span))), 0).astype(int)
    unit = np.maximum(top / 16 / 2.0 ** shift, span)
    act = np.arange(16) + 0.5 * (np.arange(16) > 0)
    return (np.round(t / unit[:, None, None]).astype(int), shift,
            np.clip(np.round(act * (unit * 2.0 ** shift * w2[:, 0])[:, None] * 3), -128, 127).astype(int),
            int(np.clip(round(float(b2[0]) * 3), -128, 127)))


def apply_net(net, raw, frac, sign, at):
    """The integer output of one pass for the bits `at`, as tmds_net computes it."""
    t1, shift, t2, const = net
    n = sign.size
    r, s1 = raw[at].astype(int), (sign > 0).astype(int)
    late = [s1[(at - j) % n] for j in [-3, -2, -1] + list(range(1, HIST + 1))]
    adr = [r[:, 3 * g] + 2 * r[:, 3 * g + 1] + 4 * r[:, 3 * g + 2] + 8 * frac[at] for g in range(5)]
    adr += [sum(late[6 * g + i] << i for i in range(6) if 6 * g + i < len(late)) for g in range(6)]
    y = np.full(at.size, const)
    for j in range(NEURONS):
        y += t2[j][np.clip(sum(t1[j][g][adr[g]] for g in range(11)) >> shift[j], 0, 15)]
    return y


def run(model, d):
    """All of tmds_eq and tmds_net: (sign, certainty) of every bit."""
    tabs, nets = model
    z, raw, frac = d
    sign = np.where(z > 0, 1, -1)
    for t in tabs:
        y = apply_tables(t, z, sign)
        sign = decide(y, sign)
    mag = np.minimum(np.abs(y), MAG)
    for net in nets:
        at = pick(mag, PICK)
        y = apply_net(net, raw, frac, sign, at)
        new, mag = sign.copy(), mag.copy()
        new[at] = decide(y, sign[at])
        mag[at] = np.minimum(np.abs(y), MAG)
        sign = new
    return sign, mag


# ---- tmds_list ----
def classes():
    """For every word: (is a token, allowed from a negative, zero, positive disparity, its own disparity / 2)."""
    w = np.arange(1024)
    m8, inv = (w >> 8) & 1, (w >> 9) & 1
    ones = np.array([bin(v).count('1') for v in w])
    n1 = np.array([bin(v & 255).count('1') for v in w])
    n1 = np.where(inv == 1, 8 - n1, n1)                         # of the encoder's word before the inversion
    token = np.isin(w, TOKENS)
    good = VALID & ~token
    even = inv != m8
    return token, good & np.where(n1 == 4, even, (n1 < 4) == inv), good & even, \
        good & np.where(n1 == 4, even, (n1 > 4) == inv), ones - 5


CLS = classes()
for _b, _a, _i in zip(ENC[2], np.append(ENC[1][1:], ENC[0].size), range(len(ENC[1]))):     # the rule is the encoder's
    for _c in ENC[0][ENC[1][_i]:_a]:
        assert CLS[1 if _b < 4 else 2 if _b == 4 else 3][_c] and ENC[3][_i] - _b == CLS[4][_c]


def list_decode(w, mag):
    """Words after tmds_list, for several lanes at once: w (lanes, words), mag (lanes, words, 10)."""
    token, neg, zero, pos, delta = CLS
    lanes, n, _ = mag.shape
    o = np.argsort(mag, 2, kind='stable')
    ma, mb = np.take_along_axis(mag, o[:, :, :1], 2)[:, :, 0], np.take_along_axis(mag, o[:, :, 1:2], 2)[:, :, 0]
    wa, wb = w ^ (1 << o[:, :, 0]), w ^ (1 << o[:, :, 1])
    tok = token[w]
    # a word next to a token that is one uncertain bit away from a token is one
    beside = np.zeros_like(tok)
    beside[:, 1:] |= tok[:, :-1]
    beside[:, :-1] |= tok[:, 1:]
    mend = beside & ~VALID[w] & (token[wa] | token[wb])
    w0 = np.where(mend, np.where(token[wa], wa, wb), w)
    tok = token[w0]
    allow = np.stack([neg] * 4 + [zero] + [pos] * 4, 1)         # (word, state)
    state, r = np.arange(9)[None], np.arange(lanes)[:, None]
    fresh = np.where(state == 4, 0, PENALTY)                    # after a token: disparity 0
    cost, down = np.repeat(fresh, lanes, 0), np.zeros((lanes, 1), bool)
    prev, choice, last = np.zeros((lanes, n, 9), int), np.zeros((lanes, n, 9), int), np.zeros((lanes, n), int)
    for i in range(n):
        old = cost - 32 * down
        down = (cost >= 32).all(1)[:, None] & ~down & ~tok[:, i][:, None]        # for the next word
        best = cost.argmin(1)[:, None]
        val, src = [], []
        for c, m in ((w0[:, i], 0), (wa[:, i], ma[:, i]), (wb[:, i], mb[:, i])):
            p = state - delta[c][:, None]
            ok = (p >= 0) & (p < 9)
            p = np.clip(p, 0, 8)
            val.append(np.where(ok & allow[c[:, None], p], old[r, p] + np.reshape(m, (-1, 1)), 127))
            src.append(p)
        stay = old + PENALTY
        first = val[0] <= stay
        v0, s0 = np.where(first, val[0], stay), np.where(first, src[0], state)
        second = val[2] < val[1]
        v1, s1, c1 = np.where(second, val[2], val[1]), np.where(second, src[2], src[1]), np.where(second, 2, 1)
        flip = v1 < v0
        t = tok[:, i][:, None]
        cost = np.where(t, fresh, np.minimum(np.where(flip, v1, v0), CAP))
        last[:, i] = cost.argmin(1)
        # a token ends the line: whatever comes after it leads back to the cheapest state (the first of equals)
        prev[:, i] = np.where(t, best, np.where(flip, s1, s0))
        choice[:, i] = np.where(t, 0, np.where(flip, c1, 0))
    out = np.zeros((lanes, n), int)
    pick3 = np.stack([w0, wa, wb], 2)
    for i in range(n - DEPTH):                                  # from the cheapest state DEPTH words later
        q = last[:, i + DEPTH]
        for j in range(i + DEPTH, i, -1):
            q = prev[r[:, 0], j, q]
        out[:, i] = pick3[r[:, 0], i, choice[r[:, 0], i, q]]
    return out


# ---- training ----
def train(args):
    """data: per lane of a capture one (z, raw, frac) for each phase of NEAR; target: its bits. Returns (tables, nets)."""
    data, target, use, seed, final = args
    sets = [(d, target[i]) for i in use for d in (data[i] if final else data[i][NEAR.index(0):][:1])]
    sign = [np.where(d[0] > 0, 1, -1) for d, _ in sets]
    tabs, nets = [], []
    for _ in range(STAGES):
        w = fit([lambda d=d, t=t, s=s: (inputs(d[0], s)[80:-80], (2.0 * t - 1)[80:-80]) for (d, t), s in
                 list(zip(sets, sign))[::2 if final else 1]])
        tabs.append(tables(w))
        y = [apply_tables(tabs[-1], d[0], s) for (d, _), s in zip(sets, sign)]
        sign = [decide(a, s) for a, s in zip(y, sign)]
    mag = [np.minimum(np.abs(a), MAG) for a in y]
    for p in range(PASSES):
        at = [pick(m, PICK) for m in mag]
        at = [a[(a >= 80) & (a < m.size - 80)] for a, m in zip(at, mag)]
        x = np.concatenate([seen(d[1], d[2], s, a) for (d, _), s, a in zip(sets, sign, at)])
        net = integer(learn(x, np.concatenate([t[a] for (_, t), a in zip(sets, at)]).astype(np.float32), 10 * seed + p,
                            8 if final else 5), x)
        nets.append(net)
        for i, (d, _) in enumerate(sets):
            a = pick(mag[i], PICK)
            y = apply_net(net, d[1], d[2], sign[i], a)
            sign[i], mag[i] = sign[i].copy(), mag[i].copy()
            sign[i][a], mag[i][a] = decide(y, sign[i][a]), np.minimum(np.abs(y), MAG)
    return tabs, nets


def soft(model, d):
    sign, mag = run(model, d)
    return sign * np.maximum(mag, 0.5)


def score(args):
    """Wrong picture words of one lane: received, after tmds_eq, tmds_net and tmds_list; and the words."""
    d, model, target, mask, off, blank, pre = args
    z = d[0]
    stages = [z.astype(float), soft((model[0], []), d), soft(model, d)]
    t = words(target, off)
    m = mask.copy()
    m[:40] = m[-40:] = False
    res = [m.sum()] + [(words((s > 0).astype(int), off) != t)[m].sum() for s in stages]
    res.append((words(corrected(stages[2]), off) != t)[m].sum())
    sign, mag = run(model, d)
    w = words((sign > 0).astype(int), off)
    out = list_decode(w[None], mag[off:off + 10 * w.size].reshape(1, -1, 10))[0]
    k = blank.copy()
    k[:40] = k[-40:] = False
    res += [(out != t)[m].sum(), k.sum()] + [(words((s > 0).astype(int), off) != t)[k].sum() for s in stages]
    k &= pre
    res += [k.sum(), (words((stages[2] > 0).astype(int), off) != t)[k].sum()]
    return np.array(res)


def read(path):
    s = load(path)
    if ((s[0][1:] == 1) & (s[0][:-1] == 0)).sum() < 1000:         # no signal on J7
        return None
    return s, [[invalid((cut(s, l, p)[0] > 0).astype(int))[0] for p in range(32)] for l in range(3)], period16(s)


def slices(args):
    s, lane, centre = args
    return [cut(s, lane, centre + d) for d in NEAR]


# ---- files ----
def packed(values, bits):
    return "%d'h%s" % (bits * len(values), '%x' % sum((int(v) & ((1 << bits) - 1)) << (bits * i)
                                                      for i, v in enumerate(values)))


def disturbed(model, s, centre):
    """How far tmds_eq_auto is from its limit for switching the canceller on, in the lane with the least reason to: bad
    words received - 2 * bad words decided, bad as it counts them. The vectors need a capture where every lane has a
    clear reason. A large negative number for the vertical blanking, which has no picture words to test."""
    least = []
    for l in range(3):
        d = cut(s, l, centre[l])
        bits = (run(model, d)[0] > 0).astype(int)
        off = invalid(bits)[1]
        w, r = words(bits, off), words((d[0] > 0).astype(int), off)
        tw, tr = np.isin(w, TOKENS), np.isin(r, TOKENS)
        if tw.mean() > 0.5:
            return -10 ** 6
        least.append(int((~VALID[r] | tw & ~tr)[60:].sum() - 2 * (~VALID[w] | tr & ~tw)[60:].sum()))
    return min(least)


def write(model, p16, captures, caps, centre):
    tabs, nets = model
    lines = ['// Generated by gen_tmds_eq.py, do not edit. Weights of tmds_eq.v and tmds_net.v, trained on %d captures.'
             % captures,
             '// EQ_TAB[8 * (64 * (6 * stage + table) + address) +: 8], signed.']

    def put(name, values, bits):
        lines.append('localparam [%d:0] %s = %s;' % (bits * len(values) - 1, name, packed(values, bits)))

    put('EQ_TAB', np.concatenate([t.reshape(-1) for t in tabs]), 8)
    lines.append('// tmds_net: NET_T1[6 * (64 * (11 * (%d * pass + neuron) + table) + address) +: 6], signed;' % NEURONS)
    lines.append('// NET_SH[4 * (%d * pass + neuron) +: 4]; NET_T2[8 * (16 * (%d * pass + neuron) + activation) +: 8], signed;'
                 % (NEURONS, NEURONS))
    lines.append('// NET_C[8 * pass +: 8], signed.')
    lines.append('localparam integer NET_N = %d;' % NEURONS)
    put('NET_T1', np.concatenate([n[0].reshape(-1) for n in nets]), 6)
    put('NET_SH', np.concatenate([n[1] for n in nets]), 4)
    put('NET_T2', np.concatenate([n[2].reshape(-1) for n in nets]), 8)
    put('NET_C', [n[3] for n in nets], 8)
    lines.append('localparam integer EQ_PERIOD16 = %d;    // the clock period of the captures, 1/16 samples' % round(p16))
    (HERE / 'tmds_eq_tables.vh').write_text('\n'.join(lines) + '\n', newline='\n')
    print('tables written; now run ../sim/gen_samples.py: it makes the test vectors for them, from a synthetic signal')


def read_tables():
    """The model back from tmds_eq_tables.vh."""
    text = (HERE / 'tmds_eq_tables.vh').read_text()

    def get(name, bits, count):
        v = int(re.search(name + r" = \d+'h([0-9a-f]+)", text).group(1), 16)
        a = np.array([(v >> (bits * i)) & ((1 << bits) - 1) for i in range(count)])
        return a

    def signed(a, bits):
        return np.where(a >= 1 << (bits - 1), a - (1 << bits), a)

    tabs = list(signed(get('EQ_TAB', 8, STAGES * 384), 8).reshape(STAGES, 6, 64))
    n = PASSES * NEURONS
    t1 = signed(get('NET_T1', 6, n * 704), 6).reshape(PASSES, NEURONS, 11, 64)
    shift = get('NET_SH', 4, n).reshape(PASSES, NEURONS)
    t2 = signed(get('NET_T2', 8, n * 16), 8).reshape(PASSES, NEURONS, 16)
    const = signed(get('NET_C', 8, PASSES), 8)
    return tabs, [(t1[p], shift[p], t2[p], int(const[p])) for p in range(PASSES)]


def write_vectors(model, caps, centre):
    """Test vectors for tb_tmds_eq: samples of a capture, and what the modules must make of them."""
    n = 1600                                                    # sampler words of 16 samples
    s = max(caps, key=lambda c: disturbed(model, c[:, :16 * n], centre))
    q = [''.join('%04x' % (s[c][16 * i:16 * i + 16] @ (1 << np.arange(15, -1, -1))) for c in (0, 1, 2, 3)) for i in range(n)]
    (HERE.parent / 'sim' / 'tmds_eq_samples.mem').write_text('\n'.join(q) + '\n', newline='\n')
    start = periods(s)[0]
    count = int(np.searchsorted(start, 16 * n - 200))
    lane = [run(model, cut(s, l, centre[l])) for l in range(3)]
    out = []
    for i in range(count):
        v = int(start[i]) & 0xFFF
        for sign, mag in lane:
            v = (v << 10) | int((sign[10 * i:10 * i + 10] > 0) @ P2)
            for k in range(9, -1, -1):
                v = (v << 4) | int(mag[10 * i + k])
        out.append('%041x' % v)
    (HERE.parent / 'sim' / 'tmds_eq_vec.mem').write_text('\n'.join(out) + '\n', newline='\n')
    # tmds_list alone: 1500 aligned words of a lane with their certainties, and its output
    sign, mag = lane[1]
    off = invalid((sign > 0).astype(int))[1]
    w = words((sign > 0).astype(int), off)[:1500]
    m = mag[off:off + 10 * w.size].reshape(-1, 10)
    done = list_decode(w[None], m[None])[0]
    print('vectors: %d words, phases %s; tmds_list changes %d of %d words' % (count, centre, (done != w)[:-DEPTH].sum(), w.size))
    (HERE.parent / 'sim' / 'tmds_list_vec.mem').write_text('\n'.join(
        '%015x' % ((int(done[i]) << 50) | (sum(int(m[i, k]) << (4 * k) for k in range(10)) << 10) | int(w[i]))
        for i in range(w.size)) + '\n', newline='\n')
    (HERE.parent / 'sim' / 'tmds_eq_vec.vh').write_text(
        '// Generated by gen_tmds_eq.py: sizes and phases of the vectors in tmds_eq_samples.mem, tmds_eq_vec.mem, tmds_list_vec.mem.\n'
        'localparam integer VEC_Q = %d, VEC_N = %d, VEC_L = %d;\nlocalparam [14:0] VEC_PHASE = {5\'d%d, 5\'d%d, 5\'d%d};\n'
        % (n, count, w.size, centre[2], centre[1], centre[0]), newline='\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('captures', nargs='+')
    ap.add_argument('--write', action='store_true', help='write tmds_eq_tables.vh (then run ../sim/gen_samples.py)')
    ap.add_argument('--rounds', type=int, default=ROUNDS)
    args = ap.parse_args()
    t0 = time.time()
    with multiprocessing.Pool(min(12, os.cpu_count() or 4)) as pool:
        got = pool.map(read, args.captures, 1)
        dead = [p for p, g in zip(args.captures, got) if not g]
        got = [g for g in got if g]
        if dead:
            print('no signal, left out:', ' '.join(dead))
        if len(got) < 2:
            ap.error('needs at least 2 captures with a signal')
        caps, p16 = [g[0] for g in got], float(np.mean([g[2] for g in got]))
        bad = np.mean([g[1] for g in got], 0)                   # invalid words by lane and phase
        smooth = [np.convolve(b, np.ones(5) / 5, 'valid') for b in bad]
        centre = [int(np.argmin(b[3:23])) + 5 for b in smooth]
        print('%d captures, period %.2f samples, phases %s' % (len(caps), p16 / 16, centre), flush=True)
        data = pool.map(slices, [(s, l, centre[l]) for s in caps for l in range(3)], 2)
        fold = [(i // 3) % 2 for i in range(len(data))]
        mid = NEAR.index(0)
        layout = pool.starmap(lines, [(s, centre) for s in caps])
        label = pool.map(viterbi, [(d[mid][0].astype(float), layout[i // 3], i % 3) for i, d in enumerate(data)], 1)
    for rnd in range(args.rounds + 1):
        final = rnd == args.rounds
        jobs = [(data, [t[0] for t in label], [i for i in range(len(data)) if fold[i] != f], rnd,
                 final) for f in (0, 1)]
        if final and args.write:
            jobs.append((data, [t[0] for t in label], list(range(len(data))), rnd, True))
        with multiprocessing.Pool(len(jobs)) as pool:
            models = pool.map(train, jobs, 1)
        with multiprocessing.Pool(min(12, os.cpu_count() or 4)) as pool:
            if final:
                res = np.array(pool.map(score, [(d[n], models[fold[i]], *label[i]) for i, d in enumerate(data)
                                                for n in range(len(NEAR))], 4)).reshape(len(data), len(NEAR), -1)
                print('%.0f s; held-out captures, wrong picture words %%: received / after tmds_eq / tmds_net / tmds_net and '
                      'one-bit correction / tmds_net and tmds_list' % (time.time() - t0))
                for n, d in enumerate(NEAR):
                    r = res[:, n].sum(0)
                    print('  phase %+d: %s | blanking words: received / tmds_eq / tmds_net %s, preambles %.2f' % (
                        d, ' / '.join('%.2f' % v for v in 100 * r[1:6] / r[0]),
                        ' / '.join('%.2f' % v for v in 100 * r[7:10] / r[6]), 100 * r[11] / r[10]), flush=True)
            else:
                new = pool.map(viterbi, [(soft(models[fold[i]], d[mid]), layout[i // 3], i % 3) for i, d in enumerate(data)], 1)
                print('round %d, %.0f s: %.2f %% of the target words changed' % (rnd, time.time() - t0, 100 * np.mean([
                    (a[0][:a[0].size // 10 * 10].reshape(-1, 10) != b[0][:b[0].size // 10 * 10].reshape(-1, 10)).any(1).mean()
                    for a, b in zip(label, new)])), flush=True)
                label = new
    r = res[:, mid].reshape(-1, 3, res.shape[2]).sum(0)
    for l in range(3):
        print('lane %d: %s | blanking words %s, preambles %.2f' % (l, ' / '.join('%.2f' % v for v in 100 * r[l, 1:6] / r[l, 0]),
                                               ' / '.join('%.2f' % v for v in 100 * r[l, 7:10] / r[l, 6]),
                                                              100 * r[l, 11] / max(1, r[l, 10])))
    if args.write:
        write(models[2], p16, len(caps), caps, centre)


if __name__ == '__main__':
    main()
