/* PC test of the Zynq's ADB program: the real adb_zynq.c (with adb_dec.c and adb_dev.c) runs in simulated time
 * against a simulated ADB host, an optional second device, and a model of adb_bridge.v's PS side. Every hardware
 * access takes time (register reads 150 ns, with some 1.5 us stalls), and the line the host sees is recorded and
 * decoded by a second decoder: so the reply edges, the service request and the collision checks measured here are
 * the program's own. Build and run: python mac_adb/build.py test. Part of the ACZ7015 repository, GPL-3.0. */
#include <stdio.h>
#include <string.h>
#include "../fw/adb_cfg.h"
#include "../fw/adb_dec.h"
#include "../fw/adb_dev.h"
#include "../fw/adb_hw.h"
#include "../fw/adb_zynq.h"
#include "../../designs/osrx_boot/src/temp_guard.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---- time: global timer ticks, starting 20 ms before the count times 2,000,000 passes 2^64 (7.7 hours after
 * power-up): arithmetic that multiplies the timer itself breaks during the first transactions ---- */
#define TPUS 333.333343
static uint64_t T;
static uint64_t us(double x) { return (uint64_t)(x * TPUS); }

/* ---- the line ---- */
typedef struct { uint64_t a, b; } iv_t;
static iv_t lows[64];                       /* scheduled lows of the host and of the other device */
static int n_lows;
static int dev_low, psw_low, dev_pulls;
static int raw = 1, filt = 1;
static uint64_t raw_since;
typedef struct { uint64_t t; int level; } edge_t;
static edge_t log_[4000];
static int n_log;
static uint32_t noise = 1;

static void line_update(void)
{
    int i, l = !dev_low;
    for (i = 0; i < n_lows; i++) if (T >= lows[i].a && T < lows[i].b) l = 0;
    if (l != raw) {
        raw = l;
        raw_since = T;
        if (n_log < 4000) { log_[n_log].t = T; log_[n_log].level = l; n_log++; }
    }
    if (filt != raw && T - raw_since >= us(0.32)) filt = raw;       /* adb_bridge.v's filter */
}
static void pass(double t_us)
{
    uint64_t end = T + us(t_us);
    if (!n_lows && filt == raw && raw == !dev_low) { T = end; return; }     /* nothing can change */
    while (T < end) { T += us(0.05); line_update(); }
}

/* ---- the other device, and stalls of the program ---- */
static struct { int on; double tlt; uint8_t d[8]; int n; double srq; int follow; } comp;
static uint64_t add_bits(uint64_t t, const uint8_t *d, int nbits, int lead);
static int stall_calls;                     /* > 0: the program stalls 300 us in this call of hw_ticks, counted down */
static uint64_t stall_from;                 /* ... counting from the first look that shows the line high after this */
static int rise_seen;

/* ---- adb_bridge.v, PS side ---- */
static uint32_t o2, o3;
static uint32_t fr_arg[64], fr_size[64];
static int fr_w, fr_r;
static uint32_t head_arg, head_size;
static int head_tog, present = 1;
static uint8_t chip_temp, chip_snap;         /* the sensor, and what the PL holds while its bits are read */
static uint32_t ext[8], last_ans[8];
static int n_ans, ans_drop;
static void bridge(void)
{
    if (((o3 >> 5) & 1) == (uint32_t)head_tog && fr_r != fr_w) {
        head_arg = fr_arg[fr_r % 64]; head_size = fr_size[fr_r % 64]; fr_r++;
        head_tog ^= 1;
    }
}
uint32_t hw_in2(void) { pass(0.15); return head_arg; }
uint32_t hw_in3(void)
{
    uint32_t v;
    noise = noise * 1103515245u + 12345u;
    pass(((noise >> 16) & 255) == 0 ? 1.5 : 0.15);
    bridge();
    if (((o3 >> 9) & 7) == 0) chip_snap = chip_temp;
    if (filt && T >= stall_from) rise_seen = 1;
    v = head_size | (uint32_t)head_tog << 16 | (filt ? 1u << 17 : 0) | 1u << 18 | ((o3 >> 3) & 1) << 20
        | ((o3 >> 4) & 1) << 21 | (uint32_t)((chip_snap >> ((o3 >> 9) & 7)) & 1) << 22 | (present ? 0xA1000000u : 0);
    return v;
}
void hw_out2(uint32_t v) { pass(0.1); o2 = v; }
void hw_out3(uint32_t v)
{
    uint32_t old = o3;
    int key = (v >> 16) == 0xADB1;
    pass(0.1);
    if ((v ^ old) & 8) ext[v & 7] = o2;
    if ((v ^ old) & 16) { memcpy(last_ans, ext, sizeof ext); n_ans++; }
    o3 = v;
    if (key && (v & 64) && !dev_low) dev_pulls++;
    dev_low = key && ((v >> 6) & 1);
    if (comp.follow == 1 && dev_low) {      /* the other device starts its packet 2 us after ours */
        comp.follow = 2;
        add_bits(T + us(2), comp.d, 8 * comp.n, 1);
    }
    psw_low = key && ((v >> 7) & 1);
    line_update();
}
void hw_init(void) { hw_out2(0); hw_out3(0); }
uint64_t hw_ticks(void)
{
    pass(0.05);
    if (stall_calls && rise_seen && --stall_calls == 0) pass(300);
    return T;
}

/* ---- running ---- */
static void turn(void) { adb_zynq_poll(); temp_guard_poll(); }          /* as the main loop in osrx_boot */
static void run_us(double t) { uint64_t end = T + us(t); while (T < end) turn(); }

static uint8_t sess = 0x31, seq_ = 0xFD;    /* the sequence number wraps early */
static void push(uint8_t cmd, uint8_t a, uint8_t b, uint8_t s, uint8_t q)
{
    fr_arg[fr_w % 64] = (uint32_t)cmd << 24 | (uint32_t)a << 16 | (uint32_t)b << 8;
    fr_size[fr_w % 64] = (uint32_t)s << 8 | q;
    fr_w++;
}
/* a frame with the next sequence number, answered at once */
static void pc(uint8_t cmd, uint8_t a, uint8_t b)
{
    int before = n_ans;
    seq_++;
    push(cmd, a, b, sess, seq_);
    run_us(30);
    CHECK(n_ans == before + 1 && last_ans[0] == (0xADB10000u | (uint32_t)sess << 8 | seq_) && (last_ans[1] >> 24 & 3) == 1,
          "frame %d answered: n=%d %08X %08X", cmd, n_ans - before, last_ans[0], last_ans[1]);
}

/* ---- the host ---- */
typedef struct {
    int stop_us, data, n, bad, tlt_us, l1min, l1max, l0min, l0max;
    uint8_t d[8];
    int cell_err;
} mon_t;
static mon_t mon;

static uint64_t add_bits(uint64_t t, const uint8_t *d, int nbits, int lead)
{
    int i;
    for (i = -lead; i < nbits; i++) {
        int bit = i < 0 ? 1 : (d[i >> 3] >> (7 - (i & 7))) & 1;
        lows[n_lows].a = t; lows[n_lows].b = t + us(bit ? 35 : 65); n_lows++;
        t += us(100);
    }
    lows[n_lows].a = t; lows[n_lows].b = t + us(70); n_lows++;
    return t;                                   /* start of the stop bit */
}

static void txn(uint8_t cmd, const uint8_t *listen, int ln)
{
    static adb_dec_t md;
    adb_ev_t ev;
    uint64_t t, stop, rise = 0;
    int i;
    n_lows = 0; n_log = 0;
    memset(&mon, 0, sizeof mon);
    t = T + us(500);
    lows[n_lows].a = t; lows[n_lows].b = t + us(800); n_lows++;
    stop = add_bits(t + us(865), &cmd, 8, 0);
    if (comp.on && comp.srq > 0) { lows[n_lows].a = stop; lows[n_lows].b = stop + us(comp.srq); n_lows++; }
    comp.follow = 0;
    stall_from = stop + us(60);
    rise_seen = 0;
    while (T < stop + us(40)) turn();
    CHECK(!raw, "stop bit is low");
    if (comp.on && comp.n && comp.tlt > 0) add_bits(stop + us(70) + us(comp.tlt), comp.d, 8 * comp.n, 1);
    while (T < stop + us(5) || !raw) {          /* the host waits for the rise (possibly a service request) */
        if (T > stop + us(1000)) break;
        turn();
    }
    for (i = 0; i < n_log; i++) if (log_[i].level && log_[i].t > stop + us(60)) { rise = log_[i].t; break; }
    if (comp.on && comp.n && comp.tlt == 0) comp.follow = 1;    /* armed only now: a service request is not a start */
    if (listen) add_bits(rise + us(200), listen, 8 * ln, 1);
    run_us(4000);
    /* decode the whole line as the host would */
    adb_dec_init(&md, 1, 0);
    for (i = 0; i < n_log; i++) {
        uint16_t tk = (uint16_t)(uint64_t)((double)(log_[i].t - t) / TPUS * 2 + 100);
        int k;
        for (k = 0; k < 2; k++) {
            if (!(k ? adb_dec_edge(&md, tk, (uint8_t)log_[i].level, &ev) : adb_dec_poll(&md, tk, &ev))) continue;
            if (ev.type == EV_CMD_DONE) mon.stop_us = ev.len / 2;
        }
    }
    if (adb_dec_poll(&md, (uint16_t)((double)(T - t) / TPUS * 2 + 100), &ev) && ev.type == EV_DATA) {
        mon.data = 1; mon.n = ev.n; mon.bad = ev.bad; mon.tlt_us = ev.tlt / 2;
        memcpy(mon.d, ev.data, 8);
        mon.l1min = ev.low1_min / 2; mon.l1max = ev.low1_max / 2;
        mon.l0min = ev.low0_min / 2; mon.l0max = ev.low0_max / 2;
    }
}

#define TALK(a, r) ((uint8_t)(((a) << 4) | 0x0C | (r)))
#define LISTEN(a, r) ((uint8_t)(((a) << 4) | 0x08 | (r)))
static void want(uint8_t cmd, uint8_t b0, uint8_t b1, const char *what)
{
    txn(cmd, NULL, 0);
    CHECK(mon.data && !mon.bad && mon.n == 2 && mon.d[0] == b0 && mon.d[1] == b1,
          "%s: want %02X %02X, got data=%d bad=%d n=%d %02X %02X", what, b0, b1, mon.data, mon.bad, mon.n, mon.d[0], mon.d[1]);
    CHECK(mon.tlt_us >= 140 && mon.tlt_us <= 260, "%s: stop-to-start %d us", what, mon.tlt_us);
    CHECK((!mon.l1max || (mon.l1min >= 33 && mon.l1max <= 38)) && (!mon.l0max || (mon.l0min >= 63 && mon.l0max <= 73)),
          "%s: lows %d-%d / %d-%d", what, mon.l1min, mon.l1max, mon.l0min, mon.l0max);
}
static void silent(uint8_t cmd, const char *what)
{
    txn(cmd, NULL, 0);
    CHECK(!mon.data, "%s: no reply expected, got %02X %02X", what, mon.d[0], mon.d[1]);
}
static void listen2(uint8_t cmd, uint8_t b0, uint8_t b1) { uint8_t d[2] = { b0, b1 }; txn(cmd, d, 2); }
static void reset_line(void)
{
    n_lows = 0;
    lows[0].a = T + us(100); lows[0].b = T + us(4100); n_lows = 1;
    run_us(6000);
    n_lows = 0;
}

int main(void)
{
    int i, before;
    T = 9223372036854ull - us(20000);
    /* without the bridge in the PL nothing is driven */
    present = 0;
    CHECK(adb_zynq_init() == 0, "refuses a PL without adb_bridge");
    CHECK(o3 == 0, "nothing driven without it: %08X", o3);
    present = 1;
    /* frames that were waiting before the start are dropped */
    push(1, 0x00, 0, 9, 1); push(1, 0x01, 0, 9, 2);
    CHECK(adb_zynq_init() == 1, "starts");
    run_us(100);
    CHECK(fr_r == fr_w && !dev_kbd_pending() && n_ans == 0, "old frames dropped: q=%d answers=%d", dev.q_n, n_ans);

    /* sessions and sequence numbers */
    push(1, 0x00, 0, sess, 5); run_us(30);
    CHECK(n_ans == 1 && (last_ans[1] >> 24 & 3) == 2 && !dev_kbd_pending(), "a frame before hello is refused: %08X", last_ans[1]);
    push(0, 0, 0, sess, seq_); run_us(30);
    CHECK(n_ans == 2 && (last_ans[1] >> 24 & 3) == 1, "hello taken");
    pc(1, 0x00, 0);                                                     /* A down */
    CHECK(dev.q_n == 1, "key queued");
    push(1, 0x00, 0, sess, seq_); run_us(30);
    CHECK(n_ans == 4 && (last_ans[1] >> 24 & 3) == 1 && dev.q_n == 1, "a repeat is answered, not carried out: q=%d", dev.q_n);
    push(1, 0x01, 0, sess, (uint8_t)(seq_ + 2)); run_us(30);
    CHECK((last_ans[1] >> 24 & 3) == 2 && dev.q_n == 1, "a gap in the numbers is refused");
    push(1, 0x01, 0, 0x77, (uint8_t)(seq_ + 1)); run_us(30);
    CHECK((last_ans[1] >> 24 & 3) == 2 && dev.q_n == 1, "an unknown session is refused");
    /* a second program comes in: the first one's repeat is still known as a repeat, both go on */
    push(0, 0, 0, 0x77, 10); push(1, 0x00, 0, sess, seq_); push(2, 0, 0, 0x77, 11); run_us(60);
    CHECK((last_ans[1] >> 24 & 3) == 1 && dev.q_n == 1, "two sessions side by side: q=%d", dev.q_n);
    want(TALK(2, 0), 0x00, 0xFF, "A down");
    pc(1, 0x80, 0);
    want(TALK(2, 0), 0x80, 0xFF, "A up (sequence number wrapped)");

    /* register 3, timing, empty address */
    reset_line();
    CHECK(adb_stat.reset == 1, "reset seen: %d", adb_stat.reset);
    txn(TALK(2, 3), NULL, 0);
    CHECK(mon.data && (mon.d[0] & 0xF0) == 0x60 && mon.d[1] == 2, "keyboard R3 %02X %02X", mon.d[0], mon.d[1]);
    txn(TALK(3, 3), NULL, 0);
    CHECK(mon.data && (mon.d[0] & 0xF0) == 0x60 && mon.d[1] == 1, "mouse R3 %02X %02X", mon.d[0], mon.d[1]);
    silent(TALK(5, 3), "empty address");
    silent(TALK(2, 0), "nothing to say");
    listen2(LISTEN(2, 3), 0x62, 0x03);
    CHECK(dev.kbd.handler == 3, "handler 3 by Listen: %d", dev.kbd.handler);
    listen2(LISTEN(2, 2), 0xFF, 0xFA);
    CHECK(dev.leds == 2, "LEDs by Listen: %d", dev.leds);

    /* service request, on a command that ends in a 0 bit (35 us of warning), 40 times */
    before = adb_stat.srq;
    pc(1, 0x02, 0);
    for (i = 0; i < 40; i++) {
        txn(TALK(3, 0), NULL, 0);
        CHECK(mon.stop_us >= 210 && mon.stop_us <= 300 && !mon.data, "service request %d: stop %d us", i, mon.stop_us);
    }
    CHECK(adb_stat.srq == before + 40, "all counted: %d", adb_stat.srq - before);
    pc(2, 5, (uint8_t)-3);
    txn(TALK(3, 0), NULL, 0);
    CHECK(mon.stop_us >= 210 && mon.data && mon.d[0] == 0xFD && mon.d[1] == 0x85, "the mouse answers after it: %02X %02X", mon.d[0], mon.d[1]);
    CHECK(mon.tlt_us >= 140 && mon.tlt_us <= 260, "stop-to-start after a service request %d", mon.tlt_us);
    want(TALK(2, 0), 0x02, 0xFF, "keyboard polled");
    txn(TALK(3, 0), NULL, 0);
    CHECK(mon.stop_us < 90, "no request without data: %d", mon.stop_us);

    /* another device: starts first, starts together and differs, stretches the stop bit */
    memset(&comp, 0, sizeof comp);
    comp.on = 1; comp.n = 2; comp.tlt = 145; comp.d[0] = 0x6A; comp.d[1] = 0x02;
    for (i = 0; i < 12; i++) {
        int pulls = dev_pulls;
        before = adb_stat.coll;
        txn(TALK(2, 3), NULL, 0);
        CHECK(adb_stat.coll == before + 1 && dev.kbd.collided && mon.data && mon.d[0] == 0x6A && mon.d[1] == 2,
              "the other one was first: collisions %d, host got %02X %02X", adb_stat.coll - before, mon.d[0], mon.d[1]);
        CHECK(dev_pulls == pulls, "and we did not touch the line: %d pulls", dev_pulls - pulls);
    }
    comp.on = 0;
    listen2(LISTEN(2, 3), 0x08, 0xFE);
    CHECK(dev.kbd.addr == 2, "so $FE does not move us");
    comp.on = 1; comp.d[0] = 0x00; comp.d[1] = 0x00;                    /* all zeros wins every bit */
    for (i = 0; i < 16; i++) {
        comp.tlt = 160 + 5 * i;
        before = adb_stat.coll;
        txn(TALK(2, 3), NULL, 0);
        if (adb_stat.coll == before)            /* only possible when our start bit came first by a cell part */
            CHECK(!dev.kbd.collided, "no collision counted, none flagged");
        else CHECK(dev.kbd.collided, "collision flagged");
        CHECK(!dev_low, "line let go after a collision");
    }
    /* starts with us and differs in one late bit, where it is low and we are not: only the check inside the cell can
     * see that. The host must get the other device's packet whole. (Register 2 is FF FA here: LEDs = 2.) */
    memset(&comp, 0, sizeof comp);
    txn(TALK(2, 2), NULL, 0);
    CHECK(mon.d[0] == 0xFF && mon.d[1] == 0xFA, "register 2: %02X %02X", mon.d[0], mon.d[1]);
    comp.on = 1; comp.n = 2; comp.tlt = 0; comp.d[0] = 0xFF; comp.d[1] = 0xF8;
    before = adb_stat.coll;
    txn(TALK(2, 2), NULL, 0);
    CHECK(adb_stat.coll == before + 1, "collision in the 15th bit: %d counted", adb_stat.coll - before);
    CHECK(mon.data && !mon.bad && mon.d[0] == 0xFF && mon.d[1] == 0xF8, "the other packet survives: %02X %02X", mon.d[0], mon.d[1]);
    comp.d[0] = 0x00; comp.d[1] = 0x02;                 /* register 3: ours starts 01 */
    before = adb_stat.coll;
    txn(TALK(2, 3), NULL, 0);
    CHECK(adb_stat.coll == before + 1 && dev.kbd.collided && mon.d[0] == 0 && mon.d[1] == 2,
          "collision in register 3: %d, host got %02X %02X", adb_stat.coll - before, mon.d[0], mon.d[1]);
    /* a reply that would come too late is not sent */
    memset(&comp, 0, sizeof comp);
    stall_calls = 2;                                    /* the first call after the rise takes its time stamp */
    silent(TALK(2, 3), "300 us late");
    CHECK(adb_stat.late == 1 && dev.kbd.collided, "counted as late: %d", adb_stat.late);
    memset(&comp, 0, sizeof comp);
    comp.on = 1; comp.srq = 300;
    pc(2, 1, 1);
    txn(TALK(3, 0), NULL, 0);
    CHECK(mon.stop_us >= 290 && mon.data && mon.d[1] == 0x81, "answer after a foreign service request");
    comp.on = 0;
    txn(TALK(2, 3), NULL, 0);
    listen2(LISTEN(2, 3), 0x08, 0xFE);
    CHECK(dev.kbd.addr == 8, "moved after a clean R3: %d", dev.kbd.addr);

    /* frames that arrive while the Mac is being answered, and in the middle of commands: 60 keys, none lost */
    {
        int got = 0, sent = 0, round;
        uint8_t exp[200], g[200];
        for (round = 0; round < 30; round++) {
            for (i = 0; i < 2; i++) {
                uint8_t k = (uint8_t)(0x0C + (round + i) % 8);
                push(1, k, 0, sess, ++seq_); push(1, k | 0x80, 0, sess, ++seq_);
                exp[sent++] = k; exp[sent++] = k | 0x80;
            }
            txn(TALK(8, 0), NULL, 0);
            if (mon.data) { g[got++] = mon.d[0]; if (mon.d[1] != 0xFF) g[got++] = mon.d[1]; }
            txn(TALK(8, 0), NULL, 0);
            if (mon.data) { g[got++] = mon.d[0]; if (mon.d[1] != 0xFF) g[got++] = mon.d[1]; }
        }
        for (i = 0; i < 6; i++) { txn(TALK(8, 0), NULL, 0); if (mon.data) { g[got++] = mon.d[0]; if (mon.d[1] != 0xFF) g[got++] = mon.d[1]; } }
        CHECK(got == sent && !memcmp(exp, g, (size_t)sent), "typing under load: sent %d got %d", sent, got);
    }

    /* PSW, watchdog */
    pc(4, 0, 40);
    CHECK(psw_low, "PSW pulse on");
    run_us(380000); CHECK(psw_low, "still on after 380 ms");
    run_us(50000);  CHECK(!psw_low, "off after 430 ms");
    pc(1, 0x05, 0); pc(3, 1, 0);
    run_us(1400000); CHECK(dev_anything_held(), "held before the watchdog");
    run_us(200000);  CHECK(!dev_anything_held() && adb_stat.wd == 1, "released by the watchdog: %d", adb_stat.wd);

    /* a repeated frame moves the mouse once */
    pc(2, 9, 0);
    push(2, 9, 0, sess, seq_); push(2, 9, 0, sess, seq_); run_us(60);
    CHECK(dev.dx == 9, "motion of a repeated frame: %d", dev.dx);
    /* the watchdog looks at the session that pressed: another program's heartbeat does not help it */
    pc(1, 0x05, 0);
    push(0, 0, 0, 0x78, 0); run_us(30);
    for (i = 1; i <= 4; i++) { run_us(400000); push(2, 0, 0, 0x78, (uint8_t)i); run_us(30); }
    CHECK(!dev_anything_held() && adb_stat.wd == 2, "released although another session talks: %d", adb_stat.wd);
    /* the power key is let go after 6 s even if the PC keeps holding it */
    pc(1, 0x7F, 0);
    for (i = 0; i < 14; i++) { run_us(400000); pc(2, 0, 0); }
    CHECK(psw_low, "power key held for 5.6 s");
    run_us(500000);
    CHECK(!psw_low, "let go after 6 s");
    pc(6, 0, 0);
    CHECK(!dev_anything_held(), "release all");

    /* the overheating guard: three readings above 100 in a row, back on below 85 */
    CHECK(temp_guard.now == 0 && !temp_guard.hot, "no sensor, no guard: %d", temp_guard.now);
    chip_temp = 92; run_us(1500000);
    CHECK(temp_guard.now == 92 && temp_guard.max == 92 && !temp_guard.hot, "reads 92: %d", temp_guard.now);
    chip_temp = 100; run_us(5000000);
    CHECK(temp_guard.now == 100 && !temp_guard.hot && !(o3 & 256), "100 is allowed");
    chip_temp = 101; run_us(2000000); chip_temp = 99; run_us(1100000);
    CHECK(!temp_guard.hot, "two readings above are not enough");
    chip_temp = 103; run_us(4100000);
    CHECK(temp_guard.hot && (o3 & 256) && temp_guard.trips == 1 && temp_guard.max == 103, "receiver off at 103");
    CHECK((o3 >> 16) == 0xADB1, "key kept: %08X", o3);
    pc(5, 0, 0);
    CHECK(last_ans[1] >> 24 & 64, "the PC is told: %08X", last_ans[1]);
    chip_temp = 85; run_us(3000000);
    CHECK(temp_guard.hot, "still off at 85");
    chip_temp = 84; run_us(1100000);
    CHECK(!temp_guard.hot && !(o3 & 256), "on again at 84");
    pc(5, 0, 0);
    CHECK(!(last_ans[1] >> 24 & 64), "the PC is told that too");

    CHECK(adb_stat.late == 1, "no other late reply: %d", adb_stat.late);
    CHECK(adb_stat.gap_us <= 10, "longest gap between two looks: %d us", adb_stat.gap_us);
    CHECK((last_ans[3] >> 28) == 8 && (last_ans[3] >> 24 & 15) == 3, "addresses in the answer %08X", last_ans[3]);
    printf("%s: %d checks, %d failed (longest gap %d us)\n", fails ? "FAIL" : "ACZ_ADB_ZYNQ_PASS", checks, fails, adb_stat.gap_us);
    return fails ? 1 : 0;
}
