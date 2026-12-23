/* PC test of the ADB device firmware's protocol part (adb_dec.c + adb_dev.c): a simulated bus with a host (the
 * Mac), our two devices, and optionally a competing device. Each transaction is built as low intervals of the
 * wired-AND line; our device decides service requests and replies exactly as main_uno.c does (same constants),
 * and a second decoder watches the whole line as the host would, which checks what went out on the wire.
 * Build and run: python mac_adb/build.py test. Part of the ACZ7015 repository, GPL-3.0. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../fw/adb_cfg.h"
#include "../fw/adb_dec.h"
#include "../fw/adb_dev.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---- platform mocks ---- */
static unsigned rng = 12345;
static int rand_fixed = -1;                 /* >= 0: plat_rand4 returns this */
uint8_t plat_rand4(void) { rng = rng * 1103515245u + 12345u; return rand_fixed >= 0 ? (uint8_t)rand_fixed : (uint8_t)((rng >> 16) & 15); }
static int psw;
void plat_psw(uint8_t p) { psw = p; }

/* ---- the bus ---- */
typedef struct { uint32_t a, b; } iv_t;
static uint32_t T;                          /* absolute time, ticks */
static adb_dec_t ddec, mdec;                /* device's decoder, monitor (host's view) */

typedef struct {
    int got_cmd, srq, done, listen_n;
    uint32_t t_end;
    uint8_t cmd;
} devstate_t;
static devstate_t ds;

typedef struct {
    int cmd_done, stop_len_us, data, nodata, n, bad, tlt_us;
    uint8_t d[8];
    int low1_min, low1_max, low0_min, low0_max;
} mon_t;
static mon_t mon;

static void dev_ev(const adb_ev_t *ev)
{
    switch (ev->type) {
    case EV_RESET: dev_bus_reset(); break;
    case EV_CMD:                            /* as the capture ISR: SRQ from the mask, never for SendReset */
        ds.got_cmd = 1; ds.cmd = ev->cmd;
        ds.srq = (ev->cmd & 0x0F) && ((dev_srq_mask() >> (ev->cmd >> 4)) & 1);
        CHECK(ds.srq == dev_srq(ev->cmd), "SRQ mask agrees with dev_srq for %02X", ev->cmd);
        break;
    case EV_CMD_DONE: ds.done = 1; ds.t_end = T; dev_command(ev->cmd); break;
    case EV_DATA:
        if ((ev->cmd & 0x0C) == 0x08 && !ev->bad) { dev_listen(ev->cmd, ev->data, ev->n); ds.listen_n = ev->n; }
        break;
    }
}

static void mon_ev(const adb_ev_t *ev)
{
    switch (ev->type) {
    case EV_CMD_DONE: mon.cmd_done = 1; mon.stop_len_us = ev->len / ADB_TPU; break;
    case EV_DATA:
        mon.data = 1; mon.n = ev->n; mon.bad = ev->bad; mon.tlt_us = ev->tlt / ADB_TPU;
        memcpy(mon.d, ev->data, 8);
        mon.low1_min = ev->low1_min / ADB_TPU; mon.low1_max = ev->low1_max / ADB_TPU;
        mon.low0_min = ev->low0_min / ADB_TPU; mon.low0_max = ev->low0_max / ADB_TPU;
        break;
    case EV_NODATA: mon.nodata = 1; break;
    }
}

static int dev_feed = 1;                    /* 0 while our device is sending: its decoder is off then */

static void poll_both(uint32_t t)
{
    adb_ev_t ev;
    T = t;
    if (dev_feed && adb_dec_poll(&ddec, (uint16_t)t, &ev)) dev_ev(&ev);
    if (adb_dec_poll(&mdec, (uint16_t)t, &ev)) mon_ev(&ev);
}

static void edge_both(uint32_t t, int level)
{
    adb_ev_t ev;
    poll_both(t);
    T = t;
    if (dev_feed && adb_dec_edge(&ddec, (uint16_t)t, (uint8_t)level, &ev)) dev_ev(&ev);
    if (adb_dec_edge(&mdec, (uint16_t)t, (uint8_t)level, &ev)) mon_ev(&ev);
}

static int cmp_iv(const void *x, const void *y)
{
    const iv_t *a = x, *b = y;
    return a->a < b->a ? -1 : a->a > b->a;
}

/* Feed the union of low intervals (all must start after the last edge fed). Polls every 20 us in between, as
 * the main loop would. */
static void feed(iv_t *iv, int n)
{
    int i = 0;
    qsort(iv, (size_t)n, sizeof *iv, cmp_iv);
    while (i < n) {
        uint32_t a = iv[i].a, b = iv[i].b, t;
        i++;
        while (i < n && iv[i].a <= b) { if (iv[i].b > b) b = iv[i].b; i++; }
        for (t = T + US(20); t < a; t += US(20)) poll_both(t);
        edge_both(a, 0);
        for (t = a + US(20); t < b; t += US(20)) poll_both(t);
        edge_both(b, 1);
    }
}

static void idle_until(uint32_t t)
{
    uint32_t x;
    for (x = T + US(20); x < t; x += US(20)) poll_both(x);
    T = t;
}

/* Host timing scale in percent (100 = nominal) to try the decoder's tolerance. */
static int host_pct = 100;
static uint32_t H(uint32_t us) { return (uint32_t)US(us) * (uint32_t)host_pct / 100u; }

static int add_bits(iv_t *iv, int n, uint32_t *t, const uint8_t *data, int nbits, int lead_one)
{
    int i;
    for (i = -lead_one; i < nbits; i++) {
        int bit = i < 0 ? 1 : (data[i >> 3] >> (7 - (i & 7))) & 1;
        iv[n].a = *t; iv[n].b = *t + (bit ? H(35) : H(65)); n++;
        *t += H(100);
    }
    return n;
}

/* A competing device's reply: start (absolute) and bytes. */
typedef struct { int on; uint32_t tlt_us; uint8_t d[8]; int n; int srq; } comp_t;
static comp_t comp;

/* Our device's sending, as send_packet() in main_uno.c does it, against the competitor's low intervals. */
static int dev_send(uint32_t t, const uint8_t *d, int n, iv_t *civ, int cn, iv_t *out, int *on)
{
    int nbits = 1 + 8 * n, i, k;
    *on = 0;
    for (k = 0; k < cn; k++) if (civ[k].a < t) return 0;          /* line went low before we started */
    for (i = 0; i < nbits; i++) {
        int bit = i == 0 ? 1 : (d[(i - 1) >> 3] >> (7 - ((i - 1) & 7))) & 1;
        uint32_t low = bit ? TX_ONE_LOW : TX_ZERO_LOW;
        out[*on].a = t; out[*on].b = t + low; (*on)++;
        for (k = 0; k < cn; k++)
            if (civ[k].a < t + TX_CELL && civ[k].b > t + low + TX_SETTLE) return 0;   /* collision */
        t += TX_CELL;
    }
    out[*on].a = t; out[*on].b = t + TX_STOP_LOW; (*on)++;
    return 1;
}

/* One transaction. listen: bytes for a Listen (NULL = none sent). Returns after the bus is idle again. */
static int last_ok;
static int listen_stop_us;                  /* > 0: the Listen data's stop bit is stretched (another device's SRQ) */
static void txn(uint8_t cmd, const uint8_t *listen, int ln)
{
    iv_t iv[200];
    int n = 0;
    uint32_t t, stop;
    memset(&ds, 0, sizeof ds);
    memset(&mon, 0, sizeof mon);
    last_ok = -1;
    t = T + US(1000);
    iv[n].a = t; iv[n].b = t + H(800); n++;
    t += H(800) + H(65);
    n = add_bits(iv, n, &t, &cmd, 8, 0);
    feed(iv, n);
    /* EV_CMD has been seen at the rising edge of bit 8: the device decides SRQ before the stop bit */
    poll_both(T);
    CHECK(ds.got_cmd && ds.cmd == cmd, "device saw command %02X (got %d, %02X)", cmd, ds.got_cmd, ds.cmd);
    stop = t;
    n = 0;
    iv[n].a = stop; iv[n].b = stop + H(70); n++;
    if (ds.srq) { iv[n].a = stop; iv[n].b = stop + TX_SRQ_LOW; n++; }
    if (comp.on && comp.srq) { iv[n].a = stop; iv[n].b = stop + US(300); n++; }
    feed(iv, n);
    dev_service();
    poll_both(T);
    CHECK(ds.done, "device saw the end of command %02X", cmd);
    if ((cmd & 0x0C) == 0x0C) {
        uint8_t buf[8];
        int rn = dev_talk(cmd, buf), cn = 0, on = 0, ok = 0;
        uint32_t t0 = ds.t_end + TX_TLT_MIN + US(plat_rand4() * 5u);    /* as send_packet() */
        iv_t civ[80], oiv[80], all[160];
        /* the other device starts unless it sees our start bit first */
        if (comp.on && comp.n && !(rn && ds.t_end + US(comp.tlt_us) > t0)) {
            uint32_t ct = ds.t_end + US(comp.tlt_us);
            cn = add_bits(civ, 0, &ct, comp.d, 8 * comp.n, 1);
            civ[cn].a = ct; civ[cn].b = ct + H(70); cn++;
        }
        if (rn) {
            ok = dev_send(t0, buf, rn, civ, cn, oiv, &on);
            dev_talk_result((uint8_t)ok);
            last_ok = ok;
            dev_feed = 0;
        }
        memcpy(all, civ, sizeof(iv_t) * (size_t)cn);
        memcpy(all + cn, oiv, sizeof(iv_t) * (size_t)on);
        feed(all, cn + on);
        if (rn) { dev_feed = 1; adb_dec_init(&ddec, 1, (uint16_t)T); }
    } else if ((cmd & 0x0C) == 0x08 && listen) {
        uint32_t lt = ds.t_end + H(200);
        n = add_bits(iv, 0, &lt, listen, 8 * ln, 1);
        iv[n].a = lt; iv[n].b = lt + (listen_stop_us ? US(listen_stop_us) : H(70)); n++;
        feed(iv, n);
    }
    dev_service();
    idle_until(T + US(1500));
}

static void global_reset(void)
{
    iv_t iv = { T + US(1000), T + US(1000) + US(4000) };
    feed(&iv, 1);
    idle_until(T + US(2000));
}

#define TALK(a, r) ((uint8_t)(((a) << 4) | 0x0C | (r)))
#define LISTEN(a, r) ((uint8_t)(((a) << 4) | 0x08 | (r)))

static void expect_reply(uint8_t cmd, int n, uint8_t b0, uint8_t b1, const char *what)
{
    txn(cmd, NULL, 0);
    CHECK(mon.data && !mon.bad && mon.n == n && mon.d[0] == b0 && mon.d[1] == b1,
          "%s: Talk %02X -> want %02X %02X, got data=%d bad=%d n=%d %02X %02X", what, cmd, b0, b1,
          mon.data, mon.bad, mon.n, mon.d[0], mon.d[1]);
}

static void expect_silent(uint8_t cmd, const char *what)
{
    txn(cmd, NULL, 0);
    CHECK(!mon.data && mon.nodata, "%s: Talk %02X should get no reply (data=%d n=%d %02X %02X)", what, cmd,
          mon.data, mon.n, mon.d[0], mon.d[1]);
}

static void listen(uint8_t cmd, uint8_t b0, uint8_t b1)
{
    uint8_t d[2] = { b0, b1 };
    txn(cmd, d, 2);
}

static void start(void)
{
    T = 0;
    memset(&comp, 0, sizeof comp);
    rand_fixed = -1;
    host_pct = 100;
    dev_init();
    adb_dec_init(&ddec, 1, 0);
    adb_dec_init(&mdec, 1, 0);
    global_reset();
}

static void test_defaults_and_timing(void)
{
    start();
    txn(TALK(2, 3), NULL, 0);
    CHECK(mon.data && mon.n == 2 && (mon.d[0] & 0xF0) == 0x60 && mon.d[1] == 2,
          "keyboard R3: %02X %02X", mon.d[0], mon.d[1]);
    CHECK(mon.tlt_us >= 140 && mon.tlt_us <= 260, "stop-to-start %d us", mon.tlt_us);
    CHECK(mon.low1_min >= 30 && mon.low1_max <= 40 && mon.low0_min >= 60 && mon.low0_max <= 70,
          "bit lows 1: %d..%d 0: %d..%d", mon.low1_min, mon.low1_max, mon.low0_min, mon.low0_max);
    txn(TALK(3, 3), NULL, 0);
    CHECK(mon.data && (mon.d[0] & 0xF0) == 0x60 && mon.d[1] == 1, "mouse R3: %02X %02X", mon.d[0], mon.d[1]);
    expect_silent(TALK(2, 0), "keyboard idle");
    expect_silent(TALK(3, 0), "mouse idle");
    expect_silent(TALK(2, 1), "keyboard R1");
    expect_silent(TALK(5, 3), "empty address");
    expect_reply(TALK(2, 2), 2, 0xFF, 0xFF, "keyboard R2 at rest");
    /* the random address nibble changes */
    {
        int seen = 0, i;
        for (i = 0; i < 8; i++) { txn(TALK(2, 3), NULL, 0); seen |= 1 << (mon.d[0] & 15); }
        CHECK(seen != (seen & -seen), "Talk R3 address nibble is random (mask %04X)", seen);
    }
}

static void test_host_tolerance(void)
{
    int pct;
    for (pct = 97; pct <= 103; pct += 3) {
        start();
        host_pct = pct;
        dev_key(0x00, 0);
        expect_reply(TALK(2, 0), 2, 0x00, 0xFF, pct == 97 ? "host 3% fast" : (pct == 100 ? "host nominal" : "host 3% slow"));
        listen(LISTEN(2, 3), 0x62, 0x03);
        CHECK(dev.kbd.handler == 3, "Listen R3 at %d%%: handler %d", pct, dev.kbd.handler);
    }
}

static void test_keys(void)
{
    start();
    dev_key(0x00, 0);                                   /* A down */
    expect_reply(TALK(2, 0), 2, 0x00, 0xFF, "A down");
    dev_key(0x00, 1);
    expect_reply(TALK(2, 0), 2, 0x80, 0xFF, "A up");
    dev_key(0x01, 0); dev_key(0x02, 0); dev_key(0x03, 0);
    expect_reply(TALK(2, 0), 2, 0x01, 0x02, "two keys in one reply");
    expect_reply(TALK(2, 0), 2, 0x03, 0xFF, "third key");
    expect_silent(TALK(2, 0), "queue empty");
    dev_key(0x01, 0);                                   /* repeat: ignored */
    expect_silent(TALK(2, 0), "repeat ignored");
    dev_key(0x09, 1);                                   /* release of a key not held: ignored */
    expect_silent(TALK(2, 0), "stray release ignored");
    dev_key(0x01, 1); dev_key(0x02, 1); dev_key(0x03, 1);
    expect_reply(TALK(2, 0), 2, 0x81, 0x82, "releases");
    expect_reply(TALK(2, 0), 2, 0x83, 0xFF, "release 3");
    /* power key: alone, both bytes, and PSW */
    dev_key(0x00, 0); dev_key(0x7F, 0);
    CHECK(psw == 1, "power key presses PSW");
    expect_reply(TALK(2, 0), 2, 0x00, 0xFF, "key before power goes alone");
    expect_reply(TALK(2, 0), 2, 0x7F, 0x7F, "power down 7F7F");
    expect_reply(TALK(2, 2), 2, 0xEF, 0xFF, "R2 with power held");
    dev_key(0x7F, 1);
    CHECK(psw == 0, "power key release lets PSW go");
    expect_reply(TALK(2, 0), 2, 0xFF, 0xFF, "power up FFFF");
    dev_key(0x00, 1);
    expect_reply(TALK(2, 0), 2, 0x80, 0xFF, "A up after power");
    /* caps lock is a locking key */
    dev_key(0x39, 0); dev_key(0x39, 1);
    expect_reply(TALK(2, 0), 2, 0x39, 0xFF, "caps lock on");
    expect_reply(TALK(2, 2), 2, 0xDF, 0xFF, "R2 caps");
    dev_key(0x39, 0); dev_key(0x39, 1);
    expect_reply(TALK(2, 0), 2, 0xB9, 0xFF, "caps lock off");
    /* modifiers in register 2, LEDs by Listen R2 */
    dev_key(0x38, 0); dev_key(0x37, 0);
    txn(TALK(2, 0), NULL, 0);
    expect_reply(TALK(2, 2), 2, 0xFA, 0xFF, "R2 shift+command");
    listen(LISTEN(2, 2), 0xFF, 0xFA);
    CHECK(dev.leds == 2, "LEDs from Listen R2: %d", dev.leds);
    expect_reply(TALK(2, 2), 2, 0xFA, 0xFA, "R2 with LEDs");
    dev_release_all();
    expect_reply(TALK(2, 0), 2, 0xB7, 0xB8, "release all");
    CHECK(!dev_anything_held(), "nothing held after release all");
}

static void test_handlers(void)
{
    start();
    dev_key(0x7B, 0);                                   /* right shift with handler 2 -> left shift */
    expect_reply(TALK(2, 0), 2, 0x38, 0xFF, "right shift as 38 on handler 2");
    dev_key(0x38, 0);                                   /* left shift too: no second 38 */
    dev_key(0x7B, 1);                                   /* right up while left held: nothing */
    expect_silent(TALK(2, 0), "twin shift");
    dev_key(0x38, 1);
    expect_reply(TALK(2, 0), 2, 0xB8, 0xFF, "last shift up");
    listen(LISTEN(2, 3), 0x62, 0x03);
    CHECK(dev.kbd.handler == 3, "keyboard handler 3: %d", dev.kbd.handler);
    txn(TALK(2, 3), NULL, 0);
    CHECK(mon.d[1] == 3, "R3 shows handler 3: %02X", mon.d[1]);
    dev_key(0x7B, 0);
    expect_reply(TALK(2, 0), 2, 0x7B, 0xFF, "right shift 7B on handler 3");
    listen(LISTEN(2, 3), 0x62, 0x05);
    CHECK(dev.kbd.handler == 3, "unsupported handler 5 ignored: %d", dev.kbd.handler);
    listen(LISTEN(3, 3), 0x63, 0x04);
    CHECK(dev.mouse.handler == 1, "mouse handler 4 refused: %d", dev.mouse.handler);
    listen(LISTEN(3, 3), 0x63, 0x02);
    CHECK(dev.mouse.handler == 2, "mouse handler 2: %d", dev.mouse.handler);
    listen(LISTEN(3, 3), 0x63, 0xFF);
    CHECK(dev.mouse.handler == 2 && dev.mouse.addr == 3, "self-test code changes nothing");
    /* SendReset command byte */
    txn(0x00, NULL, 0);
    CHECK(dev.kbd.handler == 2 && dev.mouse.handler == 1, "SendReset: handlers %d %d", dev.kbd.handler, dev.mouse.handler);
    /* global reset pulse */
    listen(LISTEN(2, 3), 0x62, 0x03);
    dev_key(0x00, 0);
    global_reset();
    CHECK(dev.kbd.handler == 2 && dev.q_n == 0, "global reset: handler %d queue %d", dev.kbd.handler, dev.q_n);
}

static void test_address_resolution(void)
{
    start();
    txn(TALK(2, 3), NULL, 0);
    listen(LISTEN(2, 3), 0x08, 0xFE);
    CHECK(dev.kbd.addr == 8, "keyboard moved to 8: %d", dev.kbd.addr);
    expect_silent(TALK(2, 3), "nothing left at 2");
    dev_key(0x00, 0);
    expect_reply(TALK(8, 0), 2, 0x00, 0xFF, "keyboard at 8");
    listen(LISTEN(8, 3), 0x00, 0xFE);
    CHECK(dev.kbd.addr == 8, "a move to address 0 is refused");
    /* $00: address and SRQ enable */
    listen(LISTEN(8, 3), 0x09, 0x00);
    CHECK(dev.kbd.addr == 9 && dev.kbd.srq_en == 0, "$00: addr %d srq_en %d", dev.kbd.addr, dev.kbd.srq_en);
    dev_key(0x01, 0);
    txn(TALK(3, 0), NULL, 0);
    CHECK(mon.stop_len_us < 120, "no SRQ with SRQ disabled: stop %d us", mon.stop_len_us);
    txn(TALK(9, 3), NULL, 0);
    CHECK(mon.data && (mon.d[0] & 0x20) == 0, "R3 shows SRQ disabled: %02X", mon.d[0]);

    /* a real keyboard also at address 2 answers Talk R3 first: ours sees the collision and stays */
    start();
    comp.on = 1; comp.tlt_us = 150; comp.d[0] = 0x6A; comp.d[1] = 0x02; comp.n = 2;
    rand_fixed = 15;                                    /* ours would start at 235 us: well after it */
    txn(TALK(2, 3), NULL, 0);
    CHECK(last_ok == 0, "our R3 reply did not go out (line busy)");
    CHECK(mon.data && mon.d[0] == 0x6A, "host received the other keyboard's R3: %02X", mon.d[0]);
    comp.on = 0;
    listen(LISTEN(2, 3), 0x0A, 0xFE);
    CHECK(dev.kbd.addr == 2, "after a collision $FE does not move us: %d", dev.kbd.addr);
    /* next round we win (start first): we move */
    comp.on = 1; comp.tlt_us = 250; rand_fixed = 0;
    txn(TALK(2, 3), NULL, 0);
    CHECK(last_ok == 1, "our R3 went out first");
    comp.on = 0;
    listen(LISTEN(2, 3), 0x0B, 0xFE);
    CHECK(dev.kbd.addr == 11, "moved after a clean R3: %d", dev.kbd.addr);

    /* bit-level collision: same start time, the other device sends a 0 where we send a 1 */
    start();
    rand_fixed = 0;                                     /* we start at 160 us */
    comp.on = 1; comp.tlt_us = 160; comp.d[0] = 0x60; comp.d[1] = 0x02; comp.n = 2;
    txn(TALK(2, 3), NULL, 0);                           /* ours: 0x60 (rand 0) 0x02: identical -> no collision */
    CHECK(last_ok == 1, "identical replies cannot be told apart");
    comp.d[0] = 0x40;                                   /* theirs has bit 13 = 0: a '0' where we send '1' */
    txn(TALK(2, 3), NULL, 0);
    CHECK(last_ok == 0, "collision seen in a bit cell");
    comp.on = 0;
}

static void test_srq(void)
{
    start();
    dev_key(0x00, 0);
    txn(TALK(3, 0), NULL, 0);                           /* host polls the mouse; keyboard has data */
    CHECK(mon.stop_len_us >= 210 && mon.stop_len_us <= 390, "SRQ length %d us", mon.stop_len_us);
    CHECK(!mon.data, "mouse silent (no motion)");
    expect_reply(TALK(2, 0), 2, 0x00, 0xFF, "keyboard after SRQ");
    txn(TALK(3, 0), NULL, 0);
    CHECK(mon.stop_len_us < 120, "no SRQ when nothing waits: %d", mon.stop_len_us);
    /* both have data, host polls the mouse: SRQ for the keyboard, and the mouse still answers */
    dev_key(0x01, 0);
    dev_move(5, 0);
    txn(TALK(3, 0), NULL, 0);
    CHECK(mon.stop_len_us >= 210, "SRQ while mouse answers: %d", mon.stop_len_us);
    CHECK(mon.data && mon.n == 2 && mon.d[1] == 0x85, "mouse reply after SRQ: %02X %02X", mon.d[0], mon.d[1]);
    CHECK(mon.tlt_us >= 140 && mon.tlt_us <= 260, "stop-to-start after SRQ %d", mon.tlt_us);
    /* addressed device with data does not SRQ for itself */
    txn(TALK(2, 0), NULL, 0);
    CHECK(mon.stop_len_us < 120 && mon.data, "no SRQ for the addressed device: %d", mon.stop_len_us);
    /* another device's SRQ stretches the stop bit; we still answer after it */
    comp.on = 1; comp.srq = 1; comp.n = 0;
    dev_move(1, 1);
    txn(TALK(3, 0), NULL, 0);
    CHECK(mon.stop_len_us >= 290 && mon.data && mon.tlt_us >= 140 && mon.tlt_us <= 260,
          "answer after a foreign SRQ: stop %d data %d tlt %d", mon.stop_len_us, mon.data, mon.tlt_us);
    comp.on = 0; comp.srq = 0;
    /* a Flush of the keyboard empties its queue */
    dev_key(0x02, 0);
    txn((uint8_t)((2 << 4) | 1), NULL, 0);
    expect_silent(TALK(2, 0), "after Flush");
}

static void test_mouse(void)
{
    int sx = 0, sy = 0, i;
    start();
    dev_move(200, -10);
    for (i = 0; i < 6; i++) {
        int8_t y, x;
        txn(TALK(3, 0), NULL, 0);
        if (!mon.data) break;
        y = (int8_t)(mon.d[0] << 1) >> 1;
        x = (int8_t)(mon.d[1] << 1) >> 1;
        CHECK(x >= -64 && x <= 63, "x in range");
        sx += x; sy += y;
    }
    CHECK(sx == 200 && sy == -10, "all motion delivered: %d %d", sx, sy);
    expect_silent(TALK(3, 0), "mouse done");
    /* a click shorter than one poll gives a down and an up */
    dev_button(1); dev_button(0);
    expect_reply(TALK(3, 0), 2, 0x00, 0x80, "button down");
    expect_reply(TALK(3, 0), 2, 0x80, 0x80, "button up");
    expect_silent(TALK(3, 0), "click done");
    dev_button(1);
    dev_move(-3, 4);
    expect_reply(TALK(3, 0), 2, 0x04, 0xFD, "drag: button down, motion");
    dev_move(1, 0);
    expect_reply(TALK(3, 0), 2, 0x00, 0x81, "still down");
    dev_release_all();
    expect_reply(TALK(3, 0), 2, 0x80, 0x80, "release all lets the button go");
}

static void test_listen_without_data(void)
{
    start();
    txn(LISTEN(2, 2), NULL, 0);                         /* host sends no data packet */
    dev_key(0x00, 0);
    expect_reply(TALK(2, 0), 2, 0x00, 0xFF, "next command after an empty Listen");
}

static void test_review_cases(void)
{
    int i;
    start();
    /* a full queue refuses presses whole and never loses a release */
    for (i = 0; i < 40; i++) dev_key((uint8_t)i, 0);
    CHECK(dev.q_n == KQ_SIZE - KQ_RESERVE && dev.overflow == 40 - (KQ_SIZE - KQ_RESERVE),
          "queue %d overflow %d", dev.q_n, dev.overflow);
    for (i = 0; i < 40; i++) dev_key((uint8_t)i, 1);
    {
        int downs = 0, ups = 0, rounds;
        for (rounds = 0; rounds < 40; rounds++) {
            txn(TALK(2, 0), NULL, 0);
            if (!mon.data) break;
            downs += !(mon.d[0] & 0x80) + (mon.d[1] != 0xFF && !(mon.d[1] & 0x80));
            ups += (mon.d[0] & 0x80) != 0 && mon.d[0] != 0xFF;
            ups += (mon.d[1] & 0x80) != 0 && mon.d[1] != 0xFF;
        }
        CHECK(downs == KQ_SIZE - KQ_RESERVE && ups == downs, "every press released: %d down %d up", downs, ups);
        CHECK(!dev_anything_held(), "nothing held");
    }
    /* Flush of the mouse drops queued clicks too */
    start();
    dev_button(1); dev_button(0); dev_move(3, 3);
    txn((uint8_t)((3 << 4) | 1), NULL, 0);
    expect_silent(TALK(3, 0), "mouse after Flush");
    /* right click: Control reaches the Mac before the button, and goes up after it */
    start();
    dev_move(2, 0);
    dev_rbutton(1);
    txn(TALK(3, 0), NULL, 0);                           /* the host polls the mouse first */
    CHECK(!mon.data, "mouse waits while Control is queued: data=%d %02X %02X", mon.data, mon.d[0], mon.d[1]);
    CHECK(mon.stop_len_us >= 210, "keyboard asks for service: stop %d", mon.stop_len_us);
    expect_reply(TALK(2, 0), 2, 0x36, 0xFF, "Control down first");
    expect_reply(TALK(3, 0), 2, 0x00, 0x82, "then button down");
    dev_rbutton(0);
    expect_reply(TALK(3, 0), 2, 0x80, 0x80, "button up");
    expect_reply(TALK(2, 0), 2, 0xB6, 0xFF, "then Control up");
    /* with Control already held by the user, a right click adds nothing */
    dev_key(0x36, 0);
    txn(TALK(2, 0), NULL, 0);
    dev_rbutton(1); dev_rbutton(0);
    expect_reply(TALK(3, 0), 2, 0x00, 0x80, "click with user's Control");
    expect_reply(TALK(3, 0), 2, 0x80, 0x80, "release");
    expect_silent(TALK(2, 0), "user's Control stays down");
    dev_key(0x36, 1);
    expect_reply(TALK(2, 0), 2, 0xB6, 0xFF, "user releases Control");
    /* a Listen whose stop bit is stretched by another device's SRQ still counts */
    start();
    listen_stop_us = 300;
    listen(LISTEN(2, 3), 0x62, 0x03);
    listen_stop_us = 0;
    CHECK(dev.kbd.handler == 3, "Listen with a stretched stop bit: handler %d", dev.kbd.handler);
}

int main(void)
{
    test_defaults_and_timing();
    test_host_tolerance();
    test_keys();
    test_handlers();
    test_address_resolution();
    test_srq();
    test_mouse();
    test_listen_without_data();
    test_review_cases();
    printf("%s: %d checks, %d failed\n", fails ? "FAIL" : "ACZ_ADB_TEST_PASS", checks, fails);
    return fails ? 1 : 0;
}
