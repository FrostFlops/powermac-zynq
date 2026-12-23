/* adb_tester: a second Arduino Uno acting as the ADB host (the Mac's side), to test adb_uno on the bench
 * without a Mac. Wiring on an Uno: D8 to the adapter's D8 (the ADB line), D4 to the adapter's D4 (PSW), GND to
 * GND. On a Mega 2560 (build target adb_tester_mega): D48 to the adapter's D8, D22 to its D4, GND to GND.
 * The tester's internal pull-up holds the line high; for Apple's 470 ohm put a 1 k resistor from D8 to 5 V.
 *
 * Text commands over USB serial (115200), one per line, answered with one "OK ..." or "ERR ..." line:
 *   R              global reset (line low 4 ms)
 *   T a r          Talk register r of address a (decimal)
 *   L a r HEX      Listen register r of address a with the bytes HEX (e.g. "L 2 3 6203")
 *   F a            Flush address a
 *   X              SendReset command byte (0x00)
 *   P              read the PSW line (psw=1: pulled low by the adapter)
 * A command answer: OK T a r stop=<us> [n=<bytes> d=<hex> tlt=<us> l1=<min>-<max> l0=<min>-<max> | none]
 * stop = low time of the command's stop bit (70 us; longer when a device asked for service).
 * Part of the ACZ7015 repository, GPL-3.0. */
#include <avr/io.h>
#include <avr/interrupt.h>
#include "adb_cfg.h"
#include "adb_dec.h"

#if defined(__AVR_ATmega2560__)
/* Arduino Mega 2560: Timer1's capture pin is not on a header, so Timer5: ICP5 = PL1 = D48. PSW sense on D22 (PA0). */
#define A_PIN PINL
#define A_PORT PORTL
#define A_DDR DDRL
#define A_BIT 1
#define P_PIN PINA
#define P_PORT PORTA
#define P_DDR DDRA
#define P_BIT 0
#define T_TCCRA TCCR5A
#define T_TCCRB TCCR5B
#define T_TCNT TCNT5
#define T_ICR ICR5
#define T_TIFR TIFR5
#define T_TIMSK TIMSK5
#define T_ICES ICES5
#define T_ICNC ICNC5
#define T_ICF ICF5
#define T_ICIE ICIE5
#define T_CS CS51
#define T_CAPT_vect TIMER5_CAPT_vect
#define U_RX_vect USART0_RX_vect
#define U_UDRE_vect USART0_UDRE_vect
#else
/* Arduino Uno: ICP1 = PB0 = D8. PSW sense on D4 (PD4). */
#define A_PIN PINB
#define A_PORT PORTB
#define A_DDR DDRB
#define A_BIT 0
#define P_PIN PIND
#define P_PORT PORTD
#define P_DDR DDRD
#define P_BIT 4
#define T_TCCRA TCCR1A
#define T_TCCRB TCCR1B
#define T_TCNT TCNT1
#define T_ICR ICR1
#define T_TIFR TIFR1
#define T_TIMSK TIMSK1
#define T_ICES ICES1
#define T_ICNC ICNC1
#define T_ICF ICF1
#define T_ICIE ICIE1
#define T_CS CS11
#define T_CAPT_vect TIMER1_CAPT_vect
#define U_RX_vect USART_RX_vect
#define U_UDRE_vect USART_UDRE_vect
#endif

static inline void adb_low(void) { A_PORT &= (uint8_t)~_BV(A_BIT); A_DDR |= _BV(A_BIT); }
static inline void adb_release(void) { A_DDR &= (uint8_t)~_BV(A_BIT); A_PORT |= _BV(A_BIT); }
static inline uint8_t adb_in(void) { return (A_PIN >> A_BIT) & 1; }

static inline uint16_t tnow(void)
{
    uint8_t s = SREG;
    uint16_t t;
    cli();
    t = T_TCNT;
    SREG = s;
    return t;
}

/* ---- edge capture ---- */
#define EQ_SIZE 128
static volatile uint16_t eq_t[EQ_SIZE];
static volatile uint8_t eq_l[EQ_SIZE];
static volatile uint8_t eq_w, eq_r, eq_lost;

static void eq_push(uint16_t t, uint8_t l)
{
    uint8_t nw = (uint8_t)((eq_w + 1) % EQ_SIZE);
    if (nw == eq_r) { eq_lost = 1; return; }
    eq_t[eq_w] = t;
    eq_l[eq_w] = l;
    eq_w = nw;
}

ISR(T_CAPT_vect)
{
    uint16_t t = T_ICR;
    uint8_t rising = (T_TCCRB & _BV(T_ICES)) ? 1 : 0, now;
    eq_push(t, rising);
    now = adb_in();
    if (now) T_TCCRB &= (uint8_t)~_BV(T_ICES); else T_TCCRB |= _BV(T_ICES);
    T_TIFR = _BV(T_ICF);
    if (now != rising) eq_push(T_TCNT, (uint8_t)(now | 0x80));   /* 0x80: made up, the real edge was missed */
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

/* ---- serial ---- */
#define RXQ 64
#define TXQ 128
static volatile uint8_t rxb[RXQ], rx_w, rx_r;
static volatile uint8_t txb[TXQ], tx_w, tx_r;

ISR(U_RX_vect)
{
    uint8_t c = UDR0, nw = (uint8_t)((rx_w + 1) % RXQ);
    if (nw != rx_r) { rxb[rx_w] = c; rx_w = nw; }
}

ISR(U_UDRE_vect)
{
    if (tx_r == tx_w) { UCSR0B &= (uint8_t)~_BV(UDRIE0); return; }
    UDR0 = txb[tx_r];
    tx_r = (uint8_t)((tx_r + 1) % TXQ);
}

static void putc_(char c)
{
    uint8_t nw = (uint8_t)((tx_w + 1) % TXQ);
    while (nw == tx_r) ;                 /* wait for room: the tester is not time-critical between commands */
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
static void putx(uint8_t v)
{
    const char *h = "0123456789ABCDEF";
    putc_(h[v >> 4]);
    putc_(h[v & 15]);
}

/* ---- driving the line ---- */
static void edge_at(uint16_t t, uint8_t low)
{
    while ((int16_t)(tnow() - (uint16_t)(t - US(10))) < 0) ;
    cli();
    while ((int16_t)(T_TCNT - t) < 0) ;
    if (low) adb_low(); else adb_release();
    sei();
}

/* bits MSB first; lead: a '1' start bit first; then a stop bit. Returns the time after the stop bit's low. */
static uint16_t send_bits(uint16_t t, const uint8_t *d, uint8_t nbits, uint8_t lead)
{
    uint8_t i;
    for (i = 0; i < nbits + lead; i++) {
        uint8_t k = (uint8_t)(i - lead);
        uint8_t bit = (lead && i == 0) ? 1 : (d[k >> 3] >> (7 - (k & 7))) & 1;
        edge_at(t, 1);
        edge_at((uint16_t)(t + (bit ? TX_ONE_LOW : TX_ZERO_LOW)), 0);
        t = (uint16_t)(t + TX_CELL);
    }
    edge_at(t, 1);
    edge_at((uint16_t)(t + TX_STOP_LOW), 0);
    return (uint16_t)(t + TX_STOP_LOW);
}

static adb_dec_t dec;

/* raw edges of the last transaction, for the D command */
#define RAW_N 200
static uint16_t raw_t[RAW_N];
static uint8_t raw_l[RAW_N];
static uint8_t raw_n;

static void raw_add(uint16_t t, uint8_t l)
{
    if (raw_n < RAW_N) { raw_t[raw_n] = t; raw_l[raw_n] = l; raw_n++; }
}

/* One host transaction. Prints the answer line. */
static void transaction(char kind, uint8_t cmd, const uint8_t *ld, uint8_t ln)
{
    adb_ev_t ev;
    uint16_t t, et, start, t_stop, t_rise = 0;
    uint8_t el, done = 0, have_stop = 0;
    uint16_t stop_len = 0;

    if (!adb_in()) { puts_("ERR line low\n"); return; }
    cli(); eq_r = eq_w; eq_lost = 0; sei();
    raw_n = 0;
    start = t = (uint16_t)(tnow() + US(30));
    edge_at(t, 1);                                   /* attention */
    edge_at((uint16_t)(t + H_ATTN), 0);
    t = (uint16_t)(t + H_ATTN + H_SYNC);
    t_stop = (uint16_t)(send_bits(t, &cmd, 8, 0) - TX_STOP_LOW);

    /* the stop bit ends when the line rises: at once, or later if a device asks for service */
    while (!adb_in() && (uint16_t)(tnow() - t_stop) < US(1500)) ;
    while (eq_pop(&et, &el)) {
        raw_add(et, el);
        if ((el & 1) && (int16_t)(et - t_stop) > 0) { t_rise = et; have_stop = 1; }
    }
    if (have_stop) stop_len = (uint16_t)(t_rise - t_stop);

    if (have_stop && kind == 'L' && ln) {
        send_bits((uint16_t)(t_rise + H_TLT), ld, (uint8_t)(8 * ln), 1);
        while ((uint16_t)(tnow() - t_rise) < US(3000)) ;
        while (eq_pop(&et, &el)) raw_add(et, el);
    } else if (have_stop && kind == 'T') {
        adb_dec_expect_packet(&dec, cmd, t_rise);
        while (!done) {
            if ((uint16_t)(tnow() - start) > US(9000)) break;
            while (!done && eq_pop(&et, &el)) {
                raw_add(et, el);
                if (adb_dec_edge(&dec, et, el & 1, &ev) && ev.type == EV_DATA) done = 3;
            }
            if (!done && adb_dec_poll(&dec, tnow(), &ev)) {
                if (ev.type == EV_DATA) done = 3;
                else if (ev.type == EV_NODATA) done = 1;
            }
        }
    }
    puts_("OK ");
    putc_(kind);
    puts_(" "); putu(cmd >> 4);
    puts_(" "); putu(cmd & 3);
    puts_(" stop="); putu((uint16_t)(stop_len / ADB_TPU));
    if (!have_stop) puts_(" nostop");
    if (kind == 'T') {
        if (done == 3) {
            uint8_t i;
            puts_(" n="); putu(ev.n);
            puts_(" d=");
            for (i = 0; i < ev.n; i++) putx(ev.data[i]);
            puts_(" tlt="); putu((uint16_t)(ev.tlt / ADB_TPU));
            puts_(" l1="); putu((uint16_t)(ev.low1_min / ADB_TPU)); putc_('-'); putu((uint16_t)(ev.low1_max / ADB_TPU));
            puts_(" l0="); putu((uint16_t)(ev.low0_min / ADB_TPU)); putc_('-'); putu((uint16_t)(ev.low0_max / ADB_TPU));
            if (ev.bad) puts_(" bad");
        } else {
            puts_(" none");
        }
    }
    if (eq_lost) puts_(" lost");
    puts_("\n");
}

static void bus_reset(void)
{
    uint16_t t = (uint16_t)(tnow() + US(30));
    edge_at(t, 1);
    edge_at((uint16_t)(t + H_RESET), 0);
    while ((int16_t)(tnow() - (uint16_t)(t + H_RESET + US(1000))) < 0) ;
    puts_("OK R\n");
}

/* ---- command line ---- */
static char line[48];
static uint8_t line_n;

static const char *skip(const char *p) { while (*p == ' ') p++; return p; }
static const char *num(const char *p, uint8_t *v)
{
    uint8_t x = 0;
    p = skip(p);
    while (*p >= '0' && *p <= '9') x = (uint8_t)(x * 10 + (*p++ - '0'));
    *v = x;
    return p;
}
static int hexv(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static void execute(void)
{
    const char *p = skip(line);
    uint8_t a = 0, r = 0, d[8], n = 0;
    char k = *p;
    if (k >= 'a' && k <= 'z') k = (char)(k - 32);
    if (k) p++;
    switch (k) {
    case 'R': bus_reset(); return;
    case 'X': transaction('X', 0x00, 0, 0); return;
    case 'F': num(p, &a); transaction('F', (uint8_t)((a & 15) << 4 | 1), 0, 0); return;
    case 'T': p = num(p, &a); num(p, &r); transaction('T', (uint8_t)((a & 15) << 4 | 0x0C | (r & 3)), 0, 0); return;
    case 'L':
        p = num(p, &a); p = num(p, &r); p = skip(p);
        while (n < 8 && hexv(p[0]) >= 0 && hexv(p[1]) >= 0) {
            d[n++] = (uint8_t)(hexv(p[0]) << 4 | hexv(p[1]));
            p += 2;
        }
        transaction('L', (uint8_t)((a & 15) << 4 | 0x08 | (r & 3)), d, n);
        return;
    case 'D': {                                      /* durations between the edges of the last transaction */
        uint8_t i;
        puts_("OK D n="); putu(raw_n);
        for (i = 1; i < raw_n; i++) {
            putc_(' ');
            putc_((raw_l[i - 1] & 1) ? 'H' : 'L');
            putu((uint16_t)((uint16_t)(raw_t[i] - raw_t[i - 1]) / ADB_TPU));
            if (raw_l[i] & 0x80) putc_('*');
        }
        puts_("\n");
        return;
    }
    case 'P':
        puts_("OK P psw="); putu((P_PIN & _BV(P_BIT)) ? 0 : 1); puts_("\n");
        return;
    case 0: return;
    default: puts_("ERR unknown command\n"); return;
    }
}

int main(void)
{
    adb_release();
    P_DDR &= (uint8_t)~_BV(P_BIT);
    P_PORT |= _BV(P_BIT);                            /* PSW input with pull-up */

    T_TCCRA = 0;
    T_TCCRB = _BV(T_ICNC) | _BV(T_CS);
    T_TIFR = 0xFF;
    T_TIMSK = _BV(T_ICIE);

    UCSR0A = _BV(U2X0);
    UBRR0 = 16;
    UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
    sei();
    puts_("ACZ_ADB_TESTER 1\n");

    for (;;) {
        if (rx_r != rx_w) {
            char c = (char)rxb[rx_r];
            rx_r = (uint8_t)((rx_r + 1) % RXQ);
            if (c == '\n' || c == '\r') {
                line[line_n] = 0;
                if (line_n) execute();
                line_n = 0;
            } else if (line_n < sizeof line - 1) {
                line[line_n++] = c;
            }
        }
    }
}
