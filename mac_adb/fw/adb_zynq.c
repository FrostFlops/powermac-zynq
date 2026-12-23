/* adb_zynq: the Zynq's PS poses as an Apple ADB keyboard and mouse, next to the HDMI bridge that runs in the PL
 * (designs/hdmi_osrx). Same protocol code as the Arduino adapter (adb_dec.c, adb_dev.c); this file is its platform
 * part, as main_uno.c is the Uno's. No interrupts: one loop polls the line, which adb_bridge.v has filtered.
 *
 * The PC sends the Uno's frames as UDP command 16 to 192.168.1.50:5000 (adb_link.py, port "fpga"):
 *   argument = cmd << 24 | a << 16 | b << 8        size field = session << 8 | sequence number
 * cmd 1..7 as in main_uno.c; 5 (status) does nothing here, because every frame is answered with the status.
 * UDP can lose packets, and a lost key release is a stuck key, so the PC repeats a frame until it is answered:
 *   cmd 0 (hello) opens a session: session and sequence number are taken over as they are;
 *   a frame with the session's next number is carried out, one with its last number again is only answered;
 *   anything else is answered with "say hello" and not carried out.
 * SESSIONS programs can be in at the same time (the viewer and a script); one more replaces the longest silent one.
 * Answer, 32 bytes, big-endian:
 *   0-1 ADB1   2 session   3 sequence number   4 flags: 0 taken, 1 say hello, 2 line high, 3 PSW pressed,
 *   4 a low was cut short by the PL's guard, 5 caps lock, 6 chip too hot, receiver off   5 LEDs   6 last ADB command   7 keys queued
 *   8-9 seconds   10-11 ADB commands   12 keyboard / mouse address (4 bits each)   13 / 14 their handlers
 *   15 SRQ enable (bit 0 keyboard, 1 mouse)   16-17 / 18-19 keyboard / mouse replies   20-21 service requests
 *   22-23 collisions   24 late   25 listens   26 overflows   27 watchdog   28 resets   29 bad packets
 *   30-31 longest gap between two looks at the line, us
 * Watchdog as on the Uno, but per session: when a session that pressed something is silent for 1.5 s, everything is
 * released, whatever other sessions send.
 * Part of the ACZ7015 repository, GPL-3.0. */
#include "adb_zynq.h"
#include "adb_cfg.h"
#include "adb_dec.h"
#include "adb_dev.h"
#include "adb_hw.h"

#define WATCHDOG_MS 1500
#define PSW_MAX_MS 6000

/* emio_i[63:32] */
#define I3_HEAD   (1u << 16)
#define I3_ADB    (1u << 17)
#define I3_CUT    (1u << 19)
#define I3_STORED (1u << 20)
#define I3_SENT   (1u << 21)
#define I3_EXTRA  (1u << 22)
/* emio_o[63:32] */
#define O3_KEY    0xADB10000u
#define O3_STORE  (1u << 3)
#define O3_SEND   (1u << 4)
#define O3_TAKEN  (1u << 5)
#define O3_ADB    (1u << 6)
#define O3_PSW    (1u << 7)
#define O3_COOL   (1u << 8)       /* the receiver in the PL is off (temp_guard.c) */
#define O3_EXTRA  (15u << 8)

adb_zynq_stat_t adb_stat;

static uint32_t out3;
static adb_dec_t dec;
static uint8_t running;
static uint8_t level;                       /* the line at the last look */
static uint8_t srq_armed, srq_held;
static uint16_t srq_until;
static uint16_t t_look;                     /* when the line was last looked at (for gap_us) */
static uint32_t ms, seconds, psw_since, psw_until;
static uint8_t psw_on, psw_pulse;

#define SESSIONS 4
static struct {
    uint8_t used, id, last_seq;
    uint8_t pressed;                        /* it pressed something, and something is still held */
    uint32_t last_ms;
} ses[SESSIONS];

/* ---- lines ---- */
static void drive(uint32_t bit, uint8_t on)
{
    if (on) out3 |= bit; else out3 &= ~bit;
    hw_out3(out3);
}
static uint8_t adb_in(void) { return (hw_in3() & I3_ADB) ? 1 : 0; }

void plat_psw(uint8_t pressed)
{
    drive(O3_PSW, pressed);
    if (pressed && !psw_on) psw_since = ms;
    psw_on = pressed ? 1 : 0;
}

/* ---- time: adb_cfg.h's ticks (2 per us, 16 bits). Counted up from the last call: multiplying the 64-bit timer
 * itself would overflow after hours. ---- */
static uint16_t tnow(void)
{
    static uint64_t last, rest;
    static uint16_t ticks;
    static uint8_t started;
    uint64_t now = hw_ticks();
    if (!started) { started = 1; last = now; }
    rest += (now - last) * (ADB_TPU * 1000000u);
    last = now;
    if (rest >= HW_TICKS_PER_SECOND) {
        ticks = (uint16_t)(ticks + rest / HW_TICKS_PER_SECOND);
        rest %= HW_TICKS_PER_SECOND;
    }
    return ticks;
}

static int16_t since(uint16_t t) { return (int16_t)(uint16_t)(tnow() - t); }

uint8_t plat_rand4(void)
{
    static uint16_t lfsr = 0xACE1;
    uint8_t i;
    lfsr ^= (uint16_t)hw_ticks();
    for (i = 0; i < 4; i++) lfsr = (uint16_t)((lfsr >> 1) ^ ((lfsr & 1) ? 0xB400u : 0));
    if (!lfsr) lfsr = 0xACE1;
    return (uint8_t)(lfsr & 0x0F);
}

/* ---- answering the Mac ---- */
static void edge_at(uint16_t t, uint8_t low)
{
    while (since(t) < 0) ;
    drive(O3_ADB, low);
}

/* 1 if the packet went out whole without a collision. t_end = end of the command's stop bit. */
static uint8_t send_packet(uint16_t t_end, const uint8_t *d, uint8_t n)
{
    uint16_t t = (uint16_t)(t_end + TX_TLT_MIN + US(plat_rand4() * 5u));
    uint8_t i, nbits = (uint8_t)(1 + 8 * n), ok = 1;
    if (since((uint16_t)(t_end + TX_TLT_LATEST)) > 0) { adb_stat.late++; return 0; }
    if (since(t) > 0) t = tnow();
    while (since(t) < 0)
        if (!adb_in()) { ok = 0; goto done; }           /* another device has started first */
    for (i = 0; i < nbits; i++) {
        uint8_t bit = i == 0 ? 1 : (d[(i - 1) >> 3] >> (7 - ((i - 1) & 7))) & 1;
        uint16_t low = bit ? TX_ONE_LOW : TX_ZERO_LOW;
        edge_at(t, 1);
        edge_at((uint16_t)(t + low), 0);
        while (since((uint16_t)(t + low + TX_SETTLE)) < 0) ;
        while (since((uint16_t)(t + TX_CELL - US(1))) < 0)
            if (!adb_in()) { ok = 0; goto done; }       /* someone else holds the line: collision */
        t = (uint16_t)(t + TX_CELL);
    }
    edge_at(t, 1);                                       /* stop bit */
    edge_at((uint16_t)(t + TX_STOP_LOW), 0);
    while (since((uint16_t)(t + TX_STOP_LOW + TX_SETTLE)) < 0) ;
done:
    drive(O3_ADB, 0);
    if (!ok) adb_stat.coll++;
    return ok;
}

static void on_event(const adb_ev_t *ev)
{
    uint8_t buf[8], n;
    switch (ev->type) {
    case EV_RESET:
        dev_bus_reset();
        adb_stat.reset++;
        break;
    case EV_CMD:                                         /* 8 bits in; the next falling edge is the stop bit */
        adb_stat.cmd++;
        adb_stat.last_cmd = ev->cmd;
        srq_armed = dev_srq(ev->cmd);
        break;
    case EV_CMD_DONE:
        srq_armed = 0;
        dev_command(ev->cmd);
        if ((ev->cmd & 0x0F) == 0) adb_stat.reset++;
        if ((ev->cmd & 0x0C) == 0x0C && (n = dev_talk(ev->cmd, buf)) != 0) {
            uint8_t mouse = (ev->cmd >> 4) == dev.mouse.addr && dev.kbd.addr != dev.mouse.addr;
            uint8_t ok = send_packet(ev->t, buf, n);
            dev_talk_result(ok);
            if (ok && (ev->cmd & 3) == 0) { if (mouse) adb_stat.mreply++; else adb_stat.kreply++; }
            level = adb_in();
            t_look = tnow();
            adb_dec_init(&dec, level, t_look);
        }
        break;
    case EV_DATA:
        if (ev->bad) adb_stat.bad++;
        else if ((ev->cmd & 0x0C) == 0x08) {
            dev_listen(ev->cmd, ev->data, ev->n);
            adb_stat.listen++;
        }
        break;
    default:
        break;
    }
}

/* ---- the PC ---- */
static uint8_t sat8(uint16_t v) { return v > 255 ? 255 : (uint8_t)v; }

/* Flip a bit of emio_o[63:32] and wait until the PL has seen it (a few 50 MHz clocks). */
static void flip(uint32_t bit, uint32_t echo)
{
    uint16_t guard;
    out3 ^= bit;
    hw_out3(out3);
    for (guard = 0; guard < 200; guard++)
        if (((hw_in3() & echo) != 0) == ((out3 & bit) != 0)) return;
}

static void answer(uint8_t sess, uint8_t seq, uint8_t flags, uint32_t in3)
{
    uint32_t w[8];
    uint8_t i;
    if (in3 & I3_ADB) flags |= 4;
    if (psw_on) flags |= 8;
    if (in3 & I3_CUT) flags |= 16;
    if (dev.caps) flags |= 32;
    if (out3 & O3_COOL) flags |= 64;
    w[0] = 0xADB10000u | (uint32_t)sess << 8 | seq;
    w[1] = (uint32_t)flags << 24 | (uint32_t)dev.leds << 16 | (uint32_t)adb_stat.last_cmd << 8 | dev.q_n;
    w[2] = (uint32_t)(uint16_t)seconds << 16 | adb_stat.cmd;
    w[3] = (uint32_t)(dev.kbd.addr << 4 | dev.mouse.addr) << 24 | (uint32_t)dev.kbd.handler << 16
           | (uint32_t)dev.mouse.handler << 8 | (dev.kbd.srq_en ? 1u : 0u) | (dev.mouse.srq_en ? 2u : 0u);
    w[4] = (uint32_t)adb_stat.kreply << 16 | adb_stat.mreply;
    w[5] = (uint32_t)adb_stat.srq << 16 | adb_stat.coll;
    w[6] = (uint32_t)sat8(adb_stat.late) << 24 | (uint32_t)sat8(adb_stat.listen) << 16
           | (uint32_t)sat8(dev.overflow) << 8 | sat8(adb_stat.wd);
    w[7] = (uint32_t)sat8(adb_stat.reset) << 24 | (uint32_t)sat8(adb_stat.bad) << 16 | adb_stat.gap_us;
    for (i = 0; i < 8; i++) {
        hw_out2(w[i]);
        out3 = (out3 & ~7u) | i;
        hw_out3(out3);
        flip(O3_STORE, I3_STORED);
    }
    flip(O3_SEND, I3_SENT);
}

static void carry_out(uint8_t cmd, uint8_t a, uint8_t b)
{
    switch (cmd) {
    case 1: dev_key(a & 0x7F, (a & 0x80) ? 1 : 0); break;
    case 2: dev_move((int8_t)a, (int8_t)b); break;
    case 3: dev_button(a); break;
    case 4: {
        uint32_t d = ((uint32_t)a << 8 | b) * 10u;
        if (d > PSW_MAX_MS) d = PSW_MAX_MS;
        plat_psw(0);
        plat_psw(1);
        psw_pulse = 1;
        psw_until = ms + d;
        break;
    }
    case 7: dev_rbutton(a); break;
    default: break;
    }
}

static void release_all(void)
{
    uint8_t i;
    dev_release_all();
    psw_pulse = 0;
    for (i = 0; i < SESSIONS; i++) ses[i].pressed = 0;
}

static void hello(uint8_t id, uint8_t seq)
{
    uint8_t i, k = 0;
    for (i = 0; i < SESSIONS; i++) {
        if (ses[i].used && ses[i].id == id) { k = i; break; }
        if (!ses[k].used) continue;
        if (!ses[i].used || (int32_t)(ses[i].last_ms - ses[k].last_ms) < 0) k = i;
    }
    if (ses[k].pressed && ses[k].id != id) release_all();    /* nobody is left to let go of its keys */
    ses[k].used = 1;
    ses[k].id = id;
    ses[k].last_seq = seq;
    ses[k].last_ms = ms;
}

static void frames(uint32_t in3)
{
    uint32_t arg;
    uint8_t id, seq, cmd, a, i, flags = 2;
    if (((in3 & I3_HEAD) != 0) == ((out3 & O3_TAKEN) != 0)) return;
    arg = hw_in2();
    id = (uint8_t)(in3 >> 8);
    seq = (uint8_t)in3;
    cmd = (uint8_t)(arg >> 24);
    a = (uint8_t)(arg >> 16);
    if (cmd == 0) {
        hello(id, seq);
        flags = 1;
    } else for (i = 0; i < SESSIONS; i++) {
        if (!ses[i].used || ses[i].id != id) continue;
        if (seq == ses[i].last_seq) flags = 1;           /* our answer got lost: only answer again */
        else if (seq == (uint8_t)(ses[i].last_seq + 1)) {
            flags = 1;
            ses[i].last_seq = seq;
            if (cmd == 6) release_all();
            else carry_out(cmd, a, (uint8_t)(arg >> 8));
            if ((cmd == 1 && !(a & 0x80)) || ((cmd == 3 || cmd == 7) && a)) ses[i].pressed = 1;
        }
        if (flags == 1) ses[i].last_ms = ms;
        break;
    }
    answer(id, seq, flags, in3);
    drive(O3_TAKEN, (in3 & I3_HEAD) != 0);               /* last: the PL then moves on to the next sender */
}

static void watchdog(void)
{
    uint8_t i, held = dev_anything_held() || (psw_on && !psw_pulse);
    for (i = 0; i < SESSIONS; i++) {
        if (!held) ses[i].pressed = 0;
        else if (ses[i].pressed && (int32_t)(ms - ses[i].last_ms) > WATCHDOG_MS) {
            release_all();
            adb_stat.wd++;
            return;
        }
    }
}

/* ---- */
int adb_zynq_init(void)
{
    uint16_t t;
    hw_init();
    if ((hw_in3() >> 24) != 0xA1u) return 0;
    /* frames that arrived before this program: drop them, until none has come up for 200 us (the PL shows the next
     * one 44 us after the last was taken) */
    out3 = O3_KEY;
    hw_out3(out3);
    t = tnow();
    while (since(t) < (int16_t)US(200)) {
        uint32_t in3 = hw_in3();
        if (((in3 & I3_HEAD) != 0) != ((out3 & O3_TAKEN) != 0)) {
            drive(O3_TAKEN, (in3 & I3_HEAD) != 0);
            t = tnow();
        }
    }
    dev_init();
    level = adb_in();
    adb_dec_init(&dec, level, tnow());
    return 1;
}

uint32_t adb_zynq_seconds(void) { return seconds; }      /* of its own: ms wraps after 49.7 days */
int adb_zynq_extra(uint32_t bits)
{
    int back = (hw_in3() & I3_EXTRA) != 0;
    out3 = (out3 & ~O3_EXTRA) | (bits << 8 & O3_EXTRA);
    hw_out3(out3);
    return back;
}
int adb_zynq_idle(void) { return adb_dec_idle(&dec) && !srq_held; }

void adb_zynq_poll(void)
{
    static uint16_t t_ms, t_rise;
    adb_ev_t ev;
    uint32_t in3 = hw_in3();
    uint16_t now = tnow(), gap = (uint16_t)(now - t_look);
    uint8_t l = (in3 & I3_ADB) ? 1 : 0;

    if (!running) {                         /* the caller may have printed since adb_zynq_init: start from here */
        running = 1;
        level = l;
        adb_dec_init(&dec, l, now);
        t_look = t_ms = now;
        gap = 0;
    }

    if (!adb_dec_idle(&dec) && gap / ADB_TPU > adb_stat.gap_us) adb_stat.gap_us = gap / ADB_TPU;
    t_look = now;
    if (l != level) {
        level = l;
        if (!l && srq_armed && (uint16_t)(now - t_rise) <= RX_HIGH_MAX) {   /* the stop bit has begun: stretch it */
            drive(O3_ADB, 1);
            srq_held = 1;
            srq_until = (uint16_t)(now + TX_SRQ_LOW);
            adb_stat.srq++;
        }
        srq_armed = 0;
        if (l) t_rise = now;
        if (adb_dec_edge(&dec, now, l, &ev)) on_event(&ev);
    } else if (adb_dec_poll(&dec, now, &ev))
        on_event(&ev);
    if (srq_held && since(srq_until) >= 0) { srq_held = 0; drive(O3_ADB, 0); }

    now = tnow();
    while ((uint16_t)(now - t_ms) >= US(1000)) {
        static uint16_t sub;
        t_ms = (uint16_t)(t_ms + US(1000));
        ms++;
        if (++sub == 1000) { sub = 0; seconds++; }
    }

    frames(hw_in3());
    dev_service();
    if (psw_pulse && (int32_t)(ms - psw_until) >= 0) { psw_pulse = 0; plat_psw(0); }
    if (psw_on && (int32_t)(ms - psw_since) > PSW_MAX_MS) { psw_pulse = 0; plat_psw(0); }
    watchdog();
}
