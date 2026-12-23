/* adb_uno: an Arduino Uno (ATmega328P, 16 MHz, 5 V) poses as an Apple ADB keyboard and mouse. The PC sends key
 * and mouse events over the Uno's USB serial port (115200 8N1, frames below); adb_link.py does that.
 *
 * Wiring (see mac_adb/README.md):  ADB pin 1 (data)  -> D8 (PB0, ICP1: edges are time-stamped by Timer1)
 *                                  ADB pin 2 (PSW)   -> D4 (PD4), optional
 *                                  ADB pin 4 (GND)   -> GND        ADB pin 3 (+5 V) is not connected.
 * Both lines are only ever pulled low (output low) or let go (input): the port bit is 0 whenever the pin is an
 * output, so the Uno never drives them high. The Mac's 470 ohm pull-up makes the high level; the weak internal
 * pull-up on D8 only keeps an unplugged input from floating.
 *
 * Serial frames PC -> Uno, 5 bytes: A5 cmd a b sum, sum = (cmd + a + b + 0x5A) & 0xFF
 *   01 key      a = ADB key code, bit 7 set = released
 *   02 move     a = dx, b = dy (signed bytes; y positive = down)
 *   03 button   a = 1 down, 0 up
 *   04 power    PSW pulse of (a << 8 | b) x 10 ms (at most 6 s)
 *   05 status   the Uno answers with an "ST ..." line
 *   06 release  every key and the button up, PSW released
 *   07 right    a = 1 down, 0 up: Control + click (Control reaches the Mac before the button)
 * Any valid frame also feeds the watchdog: with nothing for 1.5 s while a key or the button is held, everything
 * is released. The Uno sends text lines: "ACZ_ADB_UNO 1" after reset, "ST ..." on request, "EV ..." on changes.
 * Part of the ACZ7015 repository, GPL-3.0. */
#include <avr/io.h>
#include <avr/interrupt.h>
#include "adb_cfg.h"
#include "adb_dec.h"
#include "adb_dev.h"

#define BAUD_UBRR 16            /* 115200 with U2X at 16 MHz (+2.1 %, as the Arduino core does) */
#define WATCHDOG_MS 1500
#define PSW_MAX_MS 6000

/* ---- pins: sbi/cbi on PORTB/DDRB/PORTD/DDRD are atomic, so ISRs and the main loop can both touch them ---- */
#define INLINE static inline __attribute__((always_inline))
INLINE void adb_low(void) { PORTB &= (uint8_t)~_BV(0); DDRB |= _BV(0); }
INLINE void adb_release(void) { DDRB &= (uint8_t)~_BV(0); PORTB |= _BV(0); }
static inline uint8_t adb_in(void) { return PINB & 1; }
static inline void led(uint8_t on) { if (on) PORTB |= _BV(5); else PORTB &= (uint8_t)~_BV(5); }

static uint8_t psw_on;
static uint32_t ms, psw_since;
void plat_psw(uint8_t pressed)
{
    PORTD &= (uint8_t)~_BV(4);
    if (pressed) DDRD |= _BV(4); else DDRD &= (uint8_t)~_BV(4);
    if (pressed && !psw_on) psw_since = ms;
    psw_on = pressed ? 1 : 0;
}

/* ---- time ---- */
static inline uint16_t tnow(void)
{
    uint8_t s = SREG;
    uint16_t t;
    cli();
    t = TCNT1;
    SREG = s;
    return t;
}

static uint16_t lfsr = 0xACE1;
uint8_t plat_rand4(void)
{
    uint8_t i;
    lfsr ^= tnow();
    for (i = 0; i < 4; i++) lfsr = (uint16_t)((lfsr >> 1) ^ (-(int16_t)(lfsr & 1) & 0xB400u));
    if (!lfsr) lfsr = 0xACE1;
    return (uint8_t)(lfsr & 0x0F);
}

/* ---- edges from the input capture unit ---- */
#define EQ_SIZE 32
static volatile uint16_t eq_t[EQ_SIZE];
static volatile uint8_t eq_l[EQ_SIZE];
static volatile uint8_t eq_w, eq_r;
static volatile uint16_t srq_mask;      /* from the main loop: bit a = ask for service on a command to address a */
static volatile uint16_t srq_count, eq_lost, n_synth;
static uint16_t isr_fall;               /* the ISR follows each command itself, to stretch its stop bit in time */
static uint8_t isr_nb = 0xFF, isr_cmd;  /* command bits so far; 0xFF = not inside a command */

static void eq_push(uint16_t t, uint8_t l)
{
    uint8_t w = eq_w, nw = (uint8_t)((w + 1) % EQ_SIZE);
    if (nw == eq_r) { eq_lost++; return; }
    eq_t[w] = t;
    eq_l[w] = l;
    eq_w = nw;
}

ISR(TIMER1_CAPT_vect)
{
    uint16_t t = ICR1;
    uint8_t rising = (TCCR1B & _BV(ICES1)) ? 1 : 0, now;
    if (rising) {
        uint16_t low = (uint16_t)(t - isr_fall);
        if (low >= RX_ATTN_MIN && low <= RX_ATTN_MAX) { isr_nb = 0; isr_cmd = 0; }
        else if (isr_nb < 8 && low >= RX_GLITCH && low <= RX_BIT_LOW_MAX) {
            isr_cmd = (uint8_t)((isr_cmd << 1) | (low < RX_BIT_SPLIT));
            isr_nb++;
        } else isr_nb = 0xFF;
    } else {
        isr_fall = t;
        if (isr_nb == 8) {                  /* the stop bit has begun */
            isr_nb = 0xFF;
            if ((isr_cmd & 0x0F) && ((srq_mask >> (isr_cmd >> 4)) & 1)) {   /* service request: stretch it */
                adb_low();
                OCR1B = (uint16_t)(t + TX_SRQ_LOW);
                TIFR1 = _BV(OCF1B);
                TIMSK1 |= _BV(OCIE1B);
                srq_count++;
            }
        }
    }
    eq_push(t, rising);
    now = adb_in();
    /* capture the next edge away from the level the line has now (normally the opposite of this edge) */
    if (now) TCCR1B &= (uint8_t)~_BV(ICES1); else TCCR1B |= _BV(ICES1);
    TIFR1 = _BV(ICF1);
    if (now != rising) {                    /* an edge came and went before we got here */
        uint16_t tn = TCNT1;
        eq_push(tn, now);
        n_synth++;
        isr_nb = 0xFF;
        if (!now) isr_fall = tn;
    }
}

ISR(TIMER1_COMPB_vect)
{
    adb_release();
    TIMSK1 &= (uint8_t)~_BV(OCIE1B);
}

static uint8_t eq_pop(uint16_t *t, uint8_t *l)
{
    uint8_t r;
    cli();
    r = eq_r;
    if (r == eq_w) { sei(); return 0; }
    *t = eq_t[r];
    *l = eq_l[r];
    eq_r = (uint8_t)((r + 1) % EQ_SIZE);
    sei();
    return 1;
}

/* Restart edge capture from the line's present level (after sending, we ignore our own edges). */
static void capture_restart(void)
{
    cli();
    eq_r = eq_w;
    isr_nb = 0xFF;
    if (adb_in()) TCCR1B &= (uint8_t)~_BV(ICES1); else TCCR1B |= _BV(ICES1);
    TIFR1 = _BV(ICF1);
    TIMSK1 |= _BV(ICIE1);
    sei();
}

/* ---- serial ---- */
#define RXQ 64
#define TXQ 256
static volatile uint8_t rxb[RXQ], rx_w, rx_r;
static volatile uint8_t txb[TXQ], tx_w, tx_r;

ISR(USART_RX_vect)
{
    uint8_t c = UDR0, nw = (uint8_t)((rx_w + 1) % RXQ);
    if (nw != rx_r) { rxb[rx_w] = c; rx_w = nw; }
}

ISR(USART_UDRE_vect)
{
    if (tx_r == tx_w) { UCSR0B &= (uint8_t)~_BV(UDRIE0); return; }
    UDR0 = txb[tx_r];
    tx_r = (uint8_t)((tx_r + 1) % TXQ);
}

static uint16_t tx_free(void) { return (uint16_t)((tx_r + TXQ - tx_w - 1) % TXQ); }
static void putc_(char c)
{
    uint8_t nw = (uint8_t)((tx_w + 1) % TXQ);
    if (nw == tx_r) return;             /* full: drop (status output is best effort) */
    txb[tx_w] = (uint8_t)c;
    tx_w = nw;
    UCSR0B |= _BV(UDRIE0);
}
static void puts_(const char *s) { while (*s) putc_(*s++); }
static void putu(uint16_t v)
{
    char b[6];
    uint8_t i = 0;
    do { b[i++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (i) putc_(b[--i]);
}
static void puti(int16_t v) { if (v < 0) { putc_('-'); v = (int16_t)-v; } putu((uint16_t)v); }
static void putx(uint8_t v)
{
    const char *h = "0123456789ABCDEF";
    putc_(h[v >> 4]);
    putc_(h[v & 15]);
}

static int rx_get(void)
{
    int c;
    if (rx_r == rx_w) return -1;
    c = rxb[rx_r];
    rx_r = (uint8_t)((rx_r + 1) % RXQ);
    return c;
}

/* ---- statistics ---- */
static uint16_t n_cmd, n_reset, n_kreply, n_mreply, n_coll, n_late, n_listen, n_wd;
static uint16_t n_done, n_data, n_bad, n_nodata;
static uint8_t last_cmd;
static uint32_t last_frame_ms, last_cmd_ms, psw_until;
static uint8_t psw_pulse, want_status, want_event, stat_i;
static const char *stat_tag;

/* The status line goes out one field per main-loop pass (number formatting is slow on the AVR, and a Talk
 * must be answered within 250 us). Returns 1 when the line is complete. */
static uint8_t status_step(uint8_t i, const char *tag)
{
    uint16_t v;
    switch (i) {
    case 0: puts_(tag); puts_(" up="); putu((uint16_t)(ms / 1000)); return 0;
    case 1: puts_(" bus="); putu(adb_in()); puts_(" last="); putx(last_cmd); return 0;
    case 2: puts_(" cmd="); putu(n_cmd); return 0;
    case 3: puts_(" rst="); putu(n_reset); return 0;
    case 4: puts_(" kb="); putu(dev.kbd.addr); putc_(','); putu(dev.kbd.handler); putc_(','); putu(dev.kbd.srq_en); return 0;
    case 5: puts_(" ms="); putu(dev.mouse.addr); putc_(','); putu(dev.mouse.handler); putc_(','); putu(dev.mouse.srq_en); return 0;
    case 6: puts_(" led="); putu(dev.leds); puts_(" caps="); putu(dev.caps); puts_(" kq="); putu(dev.q_n); return 0;
    case 7: puts_(" mo="); puti(dev.dx); putc_(','); puti(dev.dy); return 0;
    case 8: puts_(" kr="); putu(n_kreply); return 0;
    case 9: puts_(" mr="); putu(n_mreply); return 0;
    case 10: cli(); v = srq_count; sei(); puts_(" srq="); putu(v); return 0;
    case 11: puts_(" col="); putu(n_coll); puts_(" late="); putu(n_late); return 0;
    case 12: puts_(" lst="); putu(n_listen); puts_(" ovf="); putu(dev.overflow); return 0;
    case 13: cli(); v = eq_lost; sei(); puts_(" lost="); putu(v); puts_(" wd="); putu(n_wd); return 0;
    case 14: puts_(" psw="); putu(psw_on); puts_(" done="); putu(n_done); return 0;
    case 15: puts_(" data="); putu(n_data); puts_(" bad="); putu(n_bad); return 0;
    case 16: cli(); v = n_synth; sei(); puts_(" nodata="); putu(n_nodata); puts_(" syn="); putu(v); return 0;
    default: puts_("\n"); return 1;
    }
}

static void handle_frame(const uint8_t *f)
{
    last_frame_ms = ms;
    switch (f[1]) {
    case 1: dev_key(f[2] & 0x7F, (f[2] & 0x80) ? 1 : 0); break;
    case 2: dev_move((int8_t)f[2], (int8_t)f[3]); break;
    case 3: dev_button(f[2]); break;
    case 4: {
        uint32_t d = ((uint32_t)f[2] << 8 | f[3]) * 10u;
        if (d > PSW_MAX_MS) d = PSW_MAX_MS;
        plat_psw(0);
        plat_psw(1);
        psw_pulse = 1;
        psw_until = ms + d;
        break;
    }
    case 5: want_status = 1; break;
    case 6: dev_release_all(); psw_pulse = 0; break;
    case 7: dev_rbutton(f[2]); break;
    default: break;
    }
}

static void serial_poll(void)
{
    static uint8_t f[5], n;
    int c;
    while ((c = rx_get()) >= 0) {
        if (n == 0 && c != 0xA5) continue;
        f[n++] = (uint8_t)c;
        if (n == 5) {
            if ((uint8_t)(f[1] + f[2] + f[3] + 0x5A) == f[4]) {
                handle_frame(f);
                n = 0;
            } else {                         /* resynchronise on the next A5 */
                uint8_t i, j = 0;
                for (i = 1; i < 5; i++) if (f[i] == 0xA5) break;
                for (; i < 5; i++) f[j++] = f[i];
                n = j;
            }
        }
    }
}

/* ---- sending a reply ---- */
#define EARLY US(14)        /* stop busy loops this long before an edge, so edge_at() can place it exactly */

static void edge_at(uint16_t t, uint8_t low)
{
    while ((int16_t)(tnow() - (uint16_t)(t - US(10))) < 0) ;
    cli();
    while ((int16_t)(TCNT1 - t) < 0) ;
    if (low) adb_low(); else adb_release();
    sei();
}

/* 1 if the packet went out whole without a collision. t_end = end of the command's stop bit. */
static uint8_t send_packet(uint16_t t_end, const uint8_t *d, uint8_t n)
{
    uint16_t t = (uint16_t)(t_end + TX_TLT_MIN + US(plat_rand4() * 5u));
    uint8_t i, nbits = (uint8_t)(1 + 8 * n), ok = 1, busy;
    if ((int16_t)(tnow() - (uint16_t)(t_end + TX_TLT_LATEST)) > 0) { n_late++; return 0; }
    if ((int16_t)(tnow() - (uint16_t)(t - EARLY)) > 0) t = (uint16_t)(tnow() + EARLY);
    cli();
    busy = eq_r != eq_w || !adb_in();           /* an edge since the stop bit: another device has started */
    TIMSK1 &= (uint8_t)~_BV(ICIE1);              /* our own edges are not wanted */
    sei();
    if (busy) { ok = 0; goto done; }
    while ((int16_t)(tnow() - (uint16_t)(t - EARLY)) < 0)
        if (!adb_in()) { ok = 0; goto done; }
    for (i = 0; i < nbits; i++) {
        uint8_t bit = i == 0 ? 1 : (d[(i - 1) >> 3] >> (7 - ((i - 1) & 7))) & 1;
        uint16_t low = bit ? TX_ONE_LOW : TX_ZERO_LOW;
        edge_at(t, 1);
        edge_at((uint16_t)(t + low), 0);
        while ((int16_t)(tnow() - (uint16_t)(t + low + TX_SETTLE)) < 0) ;
        while ((int16_t)(tnow() - (uint16_t)(t + TX_CELL - EARLY)) < 0)
            if (!adb_in()) { ok = 0; goto done; }   /* someone else holds the line: collision */
        t = (uint16_t)(t + TX_CELL);
    }
    edge_at(t, 1);                               /* stop bit */
    edge_at((uint16_t)(t + TX_STOP_LOW), 0);
done:
    adb_release();
    if (!ok) n_coll++;
    capture_restart();
    return ok;
}

/* ---- bus events ---- */
static adb_dec_t dec;

static void on_event(const adb_ev_t *ev)
{
    uint8_t buf[8], n;
    switch (ev->type) {
    case EV_RESET:
        dev_bus_reset();
        n_reset++;
        want_event = 1;
        break;
    case EV_CMD:
        n_cmd++;
        last_cmd = ev->cmd;
        last_cmd_ms = ms;
        break;
    case EV_CMD_DONE:
        n_done++;
        dev_command(ev->cmd);
        if ((ev->cmd & 0x0F) == 0) { n_reset++; want_event = 1; }
        if ((ev->cmd & 0x0C) == 0x0C) {
            n = dev_talk(ev->cmd, buf);
            if (n) {
                uint8_t ok = send_packet(ev->t, buf, n), mouse = dev.pend_dev == 2;
                dev_talk_result(ok);
                if (ok && (ev->cmd & 3) == 0) { if (mouse) n_mreply++; else n_kreply++; }
                adb_dec_init(&dec, adb_in(), tnow());
            }
        }
        break;
    case EV_NODATA:
        n_nodata++;
        break;
    case EV_DATA:
        n_data++;
        if (ev->bad) n_bad++;
        if ((ev->cmd & 0x0C) == 0x08 && !ev->bad) {
            dev_listen(ev->cmd, ev->data, ev->n);
            n_listen++;
        }
        break;
    default:
        break;
    }
    if (dev.changed) { dev.changed = 0; want_event = 1; }
}

int main(void)
{
    uint16_t t_last;
    uint32_t acc = 0;
    adb_ev_t ev;

    /* pins: D8 input with pull-up, D4 input (PSW released), D13 LED output */
    adb_release();
    plat_psw(0);
    DDRB |= _BV(5);

    /* Timer1: normal mode, clk/8, input capture with noise canceller, falling edge first */
    TCCR1A = 0;
    TCCR1B = _BV(ICNC1) | _BV(CS11);
    TIFR1 = 0xFF;
    TIMSK1 = _BV(ICIE1);
    if (adb_in()) TCCR1B &= (uint8_t)~_BV(ICES1); else TCCR1B |= _BV(ICES1);

    UCSR0A = _BV(U2X0);
    UBRR0 = BAUD_UBRR;
    UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);

    dev_init();
    adb_dec_init(&dec, adb_in(), tnow());
    t_last = tnow();
    sei();
    puts_("ACZ_ADB_UNO 1\n");

    for (;;) {
        uint16_t et, now, mask;
        uint8_t el, quiet;
        while (eq_pop(&et, &el))
            if (adb_dec_edge(&dec, et, el, &ev)) on_event(&ev);
        cli();                                   /* "now" only counts if no edge is waiting */
        quiet = eq_r == eq_w;
        now = TCNT1;
        sei();
        if (quiet && adb_dec_poll(&dec, now, &ev)) on_event(&ev);

        acc += (uint16_t)(now - t_last);
        t_last = now;
        while (acc >= 2000u) { acc -= 2000u; ms++; }

        serial_poll();
        dev_service();
        mask = dev_srq_mask();
        cli();
        srq_mask = mask;
        sei();

        if (psw_pulse && (int32_t)(ms - psw_until) >= 0) { psw_pulse = 0; plat_psw(0); }
        if (psw_on && (int32_t)(ms - psw_since) > PSW_MAX_MS) { psw_pulse = 0; plat_psw(0); }
        if ((dev_anything_held() || (psw_on && !psw_pulse)) && (int32_t)(ms - last_frame_ms) > WATCHDOG_MS) {
            dev_release_all();
            n_wd++;
            want_event = 1;
        }
        led((int32_t)(ms - last_cmd_ms) < 200);

        /* text output: one field per pass, only between transactions and when it fits */
        if (stat_i || ((want_status || want_event) && adb_dec_idle(&dec))) {
            if (!stat_i) { stat_tag = want_status ? "ST" : "EV"; if (want_status) want_status = 0; else want_event = 0; }
            if (adb_dec_idle(&dec) && tx_free() > 40) {
                if (status_step(stat_i, stat_tag)) stat_i = 0; else stat_i++;
            }
        }
    }
}
