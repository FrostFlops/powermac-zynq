"""A synthetic capture for tb_tmds_eq, and the test vectors made from it with the tables in the repository: an HDMI source
(three DVI encoders, blanking with preambles, data islands) behind a cable whose echo comes 11.7 ns after every edge. The
picture is a gradient with bars. No recording of a real screen is needed or contained.

    python gen_samples.py           writes tmds_eq_samples.mem, tmds_eq_vec.mem, tmds_eq_vec.vh, tmds_list_vec.mem
Needs numpy. Part of the ACZ7015 repository, GPL-3.0."""
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / 'rtl'))
import gen_tmds_eq as G                             # noqa: E402

PERIOD, FINE = 48.966, 8                            # samples per clock period (2.4 GS/s); time steps per sample
T0, T1 = G.TOKENS[0], G.TOKENS[1]
GUARD = (0b1011001100, 0b0100110011, 0b1011001100)
ISLAND = (0b1010011100, 0b1001100011, 0b1011100100, 0b1011100010, 0b0101110001, 0b0100011110, 0b0110001110, 0b0100111100)


def encode(data):
    """DVI encoder, from disparity 0: one 10-bit word per byte, bit 0 first on the wire."""
    out, c = [], 0
    for d in data:
        b = [(int(d) >> i) & 1 for i in range(8)]
        xnor = sum(b) > 4 or (sum(b) == 4 and not b[0])
        m = [b[0]]
        for i in range(1, 8):
            m.append(m[-1] ^ b[i] ^ int(xnor))
        m8, diff = int(not xnor), 2 * sum(m) - 8
        if c == 0 or diff == 0:
            flip = not m8
            c += diff if m8 else -diff
        elif (c > 0) == (diff > 0):
            flip = True
            c += 2 * m8 - diff
        else:
            flip = False
            c += diff - 2 * (1 - m8)
        out.append(sum((v ^ int(flip)) << i for i, v in enumerate(m)) | (m8 << 8) | (int(flip) << 9))
    return out


def line(lane, y, rng):
    """1056 words: picture 800, blanking 188 with hsync, data island 36, blanking 28, guard band 2 + preambles."""
    x = np.arange(800)
    data = (x // 4 + 40 * lane + 3 * y) % 256
    data[(x // 50 + lane) % 4 == 0] = 230 - 60 * lane
    pre_island = [T1] * 8 if lane else [T0] * 8
    pre_video = [T1] * 8 if lane == 1 else [T0] * 8
    blank = [T0] * 16 + [T1 if lane == 0 else T0] * 80 + [T0] * 84 + pre_island
    island = [GUARD[1]] * 2 + [ISLAND[i] for i in rng.integers(0, 8, 32)] + [GUARD[1]] * 2
    return encode(data) + blank + island + [T0] * 20 + pre_video + [GUARD[lane]] * 2


def capture(words=2700, first=500, echo=0.60, echo2=0.15, slow=0.60, noise=0.05, seed=1, phases=(23, 24, 24)):
    """Samples of the clock and the three data pairs, as gen_tmds_eq.load returns them."""
    rng = np.random.default_rng(seed)
    bit = PERIOD * FINE / 10
    n = int(words * PERIOD)
    t = np.arange(n * FINE)
    out = [((t / (PERIOD * FINE)) % 1 < 0.5)[::FINE]]
    for lane in range(3):
        w = sum((line(lane, y, rng) for y in range(2 + (first + words) // 1056)), [])[first:first + words + 2]
        level = np.array([(v >> k) & 1 for v in w for k in range(10)]) * 2.0 - 1
        at = np.floor(t / bit - (phases[lane] / 32 - 0.5)).astype(int)
        sent = level[np.clip(at, 0, level.size - 1)]
        k = np.exp(-np.arange(int(6 * slow * bit)) / (slow * bit))                          # rise time
        wave = np.convolve(sent, k / k.sum())[:sent.size]
        got = wave.copy()
        for gain, delay in ((echo, 11.7), (echo2, 23.4)):
            d = int(round(delay * 2.4 * FINE))
            got[d:] += gain * wave[:-d]
        out.append((got + rng.normal(0, noise, got.size))[::FINE] > 0)
    return np.array(out).astype(np.int8)


def main():
    G.write_vectors(G.read_tables(), [capture()], [23, 24, 24])


if __name__ == '__main__':
    main()
