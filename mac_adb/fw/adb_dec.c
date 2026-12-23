/* ADB bus decoder, see adb_dec.h. Part of the ACZ7015 repository, GPL-3.0. */
#include "adb_dec.h"
#include "adb_cfg.h"

enum {
    D_IDLE,       /* line high, nothing going on */
    D_LOW,        /* line went low from idle: attention, reset or something we do not follow */
    D_CMD_HI,     /* inside a command: high part (sync or the end of a bit cell) */
    D_CMD_LO,     /* inside a command: low part of a bit */
    D_STOP_HI,    /* 8 bits in, waiting for the stop bit */
    D_STOP_LO,    /* in the stop bit (possibly stretched by a service request) */
    D_PKT_WAIT,   /* after a Talk/Listen: waiting for a start bit */
    D_PKT_LO,
    D_PKT_HI
};

#define IS_TALK_OR_LISTEN(c) (((c) & 0x08) != 0)    /* 10RR Listen, 11RR Talk */

static void pkt_start(adb_dec_t *d);

static void clear_ev(adb_ev_t *ev, uint8_t type, uint8_t cmd, uint16_t t)
{
    uint8_t i;
    ev->type = type; ev->cmd = cmd; ev->t = t; ev->len = 0; ev->tlt = 0; ev->n = 0; ev->bad = 0;
    ev->low1_min = ev->low1_max = ev->low0_min = ev->low0_max = 0;
    for (i = 0; i < 8; i++) ev->data[i] = 0;
}

void adb_dec_init(adb_dec_t *d, uint8_t level, uint16_t now)
{
    d->state = level ? D_IDLE : D_LOW;
    d->level = level ? 1 : 0;
    d->reset_sent = 0;
    d->cmd = 0;
    d->nbits = 0;
    d->t_edge = now;
    d->t_cmd_end = now;
}

uint8_t adb_dec_idle(const adb_dec_t *d)
{
    return d->state == D_IDLE || (d->level == 0 && d->reset_sent);
}

void adb_dec_expect_packet(adb_dec_t *d, uint8_t cmd, uint16_t t_end)
{
    d->cmd = cmd;
    d->level = 1;
    d->reset_sent = 0;
    d->t_edge = t_end;
    d->t_cmd_end = t_end;
    d->state = D_PKT_WAIT;
    pkt_start(d);
}

static void pkt_start(adb_dec_t *d)
{
    uint8_t i;
    d->nbits = 0;
    for (i = 0; i < sizeof d->bits; i++) d->bits[i] = 0;
    d->l1min = d->l0min = 0xFFFF;
    d->l1max = d->l0max = 0;
}

static void pkt_bit(adb_dec_t *d, uint16_t low)
{
    uint8_t bit = low < RX_BIT_SPLIT;
    if (bit) {
        if (low < d->l1min) d->l1min = low;
        if (low > d->l1max) d->l1max = low;
    } else {
        if (low < d->l0min) d->l0min = low;
        if (low > d->l0max) d->l0max = low;
    }
    if (d->nbits < 72) {
        if (bit) d->bits[d->nbits >> 3] |= (uint8_t)(0x80u >> (d->nbits & 7));
        d->nbits++;
    }
}

static uint8_t get_bit(const adb_dec_t *d, uint8_t i)
{
    return (d->bits[i >> 3] >> (7 - (i & 7))) & 1;
}

/* The packet has ended (line high for RX_PACKET_END after its last rising edge). */
static void pkt_finish(adb_dec_t *d, adb_ev_t *ev)
{
    uint8_t nd, i;
    clear_ev(ev, EV_DATA, d->cmd, d->t_edge);
    ev->tlt = d->tlt;
    ev->low1_min = d->l1min == 0xFFFF ? 0 : d->l1min; ev->low1_max = d->l1max;
    ev->low0_min = d->l0min == 0xFFFF ? 0 : d->l0min; ev->low0_max = d->l0max;
    /* bit 0 = start bit (1), last = stop bit (0), data in between */
    if (d->nbits < 2 || !get_bit(d, 0) || get_bit(d, (uint8_t)(d->nbits - 1))) {
        ev->bad = 1;
        return;
    }
    nd = (uint8_t)(d->nbits - 2);
    if (nd == 0 || (nd & 7) != 0 || nd > 64) {
        ev->bad = 1;
        nd = (uint8_t)(nd & ~7u);
        if (nd > 64) nd = 64;
    }
    ev->n = (uint8_t)(nd >> 3);
    for (i = 0; i < nd; i++)
        if (get_bit(d, (uint8_t)(i + 1))) ev->data[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
}

static uint8_t is_attn(uint16_t low) { return low >= RX_ATTN_MIN && low <= RX_ATTN_MAX; }

/* A low has ended that does not fit where we are: decide what it was. */
static uint8_t odd_low(adb_dec_t *d, uint16_t low, adb_ev_t *ev, uint16_t t)
{
    if (d->reset_sent || low >= RX_RESET_MIN) {
        uint8_t was = d->reset_sent;
        d->reset_sent = 0;
        d->state = D_IDLE;
        if (!was) { clear_ev(ev, EV_RESET, 0, t); return 1; }
        return 0;
    }
    if (is_attn(low)) {
        d->state = D_CMD_HI;
        d->nbits = 0;
        d->cmd = 0;
        return 0;
    }
    d->state = D_IDLE;
    return 0;
}

uint8_t adb_dec_edge(adb_dec_t *d, uint16_t t, uint8_t level, adb_ev_t *ev)
{
    uint16_t dt = (uint16_t)(t - d->t_edge);
    level = level ? 1 : 0;
    if (level == d->level) {
        /* An edge was missed (two in a row the same way): start over from here. */
        d->t_edge = t;
        d->state = level ? D_IDLE : D_LOW;
        return 0;
    }
    d->level = level;
    d->t_edge = t;

    switch (d->state) {
    case D_IDLE:
        if (!level) d->state = D_LOW;
        return 0;

    case D_LOW:                              /* rising edge */
        return odd_low(d, dt, ev, t);

    case D_CMD_HI:                           /* falling edge: a bit starts */
        if (dt > RX_HIGH_MAX) { d->state = D_LOW; return 0; }
        d->state = D_CMD_LO;
        return 0;

    case D_CMD_LO:                           /* rising edge: a bit ends */
        if (dt >= RX_GLITCH && dt <= RX_BIT_LOW_MAX) {
            d->cmd = (uint8_t)((d->cmd << 1) | (dt < RX_BIT_SPLIT));
            if (++d->nbits == 8) {
                d->state = D_STOP_HI;
                clear_ev(ev, EV_CMD, d->cmd, t);
                return 1;
            }
            d->state = D_CMD_HI;
            return 0;
        }
        return odd_low(d, dt, ev, t);

    case D_STOP_HI:                          /* falling edge: the stop bit */
        if (dt > RX_HIGH_MAX) { d->state = D_LOW; return 0; }
        d->state = D_STOP_LO;
        return 0;

    case D_STOP_LO:                          /* rising edge: the command is complete */
        if (dt >= RX_GLITCH && dt <= RX_STOP_LOW_MAX && !d->reset_sent) {
            clear_ev(ev, EV_CMD_DONE, d->cmd, t);
            ev->len = dt;
            d->t_cmd_end = t;
            if (IS_TALK_OR_LISTEN(d->cmd)) {
                d->state = D_PKT_WAIT;
                pkt_start(d);
            } else {
                d->state = D_IDLE;
            }
            return 1;
        }
        return odd_low(d, dt, ev, t);

    case D_PKT_WAIT:                         /* falling edge: a start bit, or something else */
        if (dt > RX_REPLY_WAIT) { d->state = D_LOW; return 0; }
        d->tlt = dt;
        d->state = D_PKT_LO;
        return 0;

    case D_PKT_LO:                           /* rising edge */
        if (dt >= RX_GLITCH && dt <= RX_BIT_LOW_MAX) {
            pkt_bit(d, dt);
            d->state = D_PKT_HI;
            return 0;
        }
        if (dt > RX_BIT_LOW_MAX && dt <= RX_STOP_LOW_MAX && d->nbits >= 9) {
            /* a stop bit stretched by a device's service request: the packet is complete */
            pkt_bit(d, RX_BIT_LOW_MAX);
            pkt_finish(d, ev);
            d->state = D_IDLE;
            return 1;
        }
        return odd_low(d, dt, ev, t);        /* e.g. an attention: a Listen with no data, next command */

    case D_PKT_HI:                           /* falling edge: next bit */
        if (dt > RX_PACKET_END) {            /* poll() was late: the packet had ended */
            pkt_finish(d, ev);
            d->state = D_LOW;
            return 1;
        }
        d->state = D_PKT_LO;
        return 0;
    }
    d->state = level ? D_IDLE : D_LOW;
    return 0;
}

uint8_t adb_dec_poll(adb_dec_t *d, uint16_t now, adb_ev_t *ev)
{
    uint16_t dt = (uint16_t)(now - d->t_edge);
    if (!d->level) {
        if (!d->reset_sent && dt >= RX_RESET_MIN) {
            d->reset_sent = 1;
            d->state = D_LOW;
            clear_ev(ev, EV_RESET, 0, now);
            return 1;
        }
        return 0;
    }
    switch (d->state) {
    case D_CMD_HI:
    case D_STOP_HI:
        if (dt > RX_HIGH_MAX) d->state = D_IDLE;
        return 0;
    case D_PKT_WAIT:
        if (dt > RX_REPLY_WAIT) {
            d->state = D_IDLE;
            clear_ev(ev, EV_NODATA, d->cmd, now);
            return 1;
        }
        return 0;
    case D_PKT_HI:
        if (dt > RX_PACKET_END) {
            pkt_finish(d, ev);
            d->state = D_IDLE;
            return 1;
        }
        return 0;
    default:
        return 0;
    }
}
