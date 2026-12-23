/* ADB bus decoder: turns the edges of the ADB line (time stamps in ticks, see adb_cfg.h) into events.
 * It knows nothing about devices: it decodes every command and every data packet that follows a Talk or Listen,
 * whoever sends it. The device firmware, the host tester and the PC tests all use it.
 * Part of the ACZ7015 repository, GPL-3.0. */
#ifndef ADB_DEC_H
#define ADB_DEC_H

#include <stdint.h>

enum {
    EV_NONE = 0,
    EV_RESET,       /* the line has been low for RX_RESET_MIN (reported once per low) */
    EV_CMD,         /* the 8 command bits are in (t = rising edge ending bit 8); the stop bit comes next */
    EV_CMD_DONE,    /* the stop bit has ended (t = its rising edge, len = its low time, long with an SRQ) */
    EV_DATA,        /* a data packet after a Talk or Listen (n bytes; bad != 0 if it was not whole bytes) */
    EV_NODATA       /* nothing came within RX_REPLY_WAIT after a Talk or Listen */
};

typedef struct {
    uint8_t type;
    uint8_t cmd;        /* the command this event belongs to */
    uint16_t t;
    uint16_t len;
    uint16_t tlt;       /* EV_DATA: stop-to-start time before the packet, ticks */
    uint16_t low1_min, low1_max, low0_min, low0_max;   /* EV_DATA: low times of '1' and '0' cells, ticks */
    uint8_t n;
    uint8_t bad;
    uint8_t data[8];
} adb_ev_t;

typedef struct {
    uint8_t state;
    uint8_t level;
    uint8_t reset_sent;
    uint8_t cmd;
    uint8_t nbits;
    uint16_t t_edge;
    uint16_t t_cmd_end;
    uint16_t tlt;
    uint16_t l1min, l1max, l0min, l0max;
    uint8_t bits[9];    /* start bit + up to 64 data bits + stop bit */
} adb_dec_t;

void adb_dec_init(adb_dec_t *d, uint8_t level, uint16_t now);
/* An edge: the line is now at `level` (0 low, 1 high) since time t. Returns 1 and fills *ev if an event results. */
uint8_t adb_dec_edge(adb_dec_t *d, uint16_t t, uint8_t level, adb_ev_t *ev);
/* Call often (at least every few ms): time-outs (reset, end of a packet, no reply). */
uint8_t adb_dec_poll(adb_dec_t *d, uint16_t now, adb_ev_t *ev);
/* 1 while the decoder is between transactions (nothing half received), or the line has been low for a reset
 * (Mac switched off). */
uint8_t adb_dec_idle(const adb_dec_t *d);
/* The command `cmd` ended (its stop bit rose) at t_end; decode the data packet that follows (host tester). */
void adb_dec_expect_packet(adb_dec_t *d, uint8_t cmd, uint16_t t_end);

#endif
