/* The ADB keyboard and mouse on the Zynq's PS, see adb_zynq.c. Part of the ACZ7015 repository, GPL-3.0. */
#ifndef ADB_ZYNQ_H
#define ADB_ZYNQ_H

#include <stdint.h>

/* 1: the PL holds a design with adb_bridge.v and the program is ready; 0: it does not, nothing is driven. */
int adb_zynq_init(void);
/* One pass of the main loop. Call it in a tight loop: the bus is polled, and edges get the time at which they are
 * seen. A '1' is low for 35 us and a '0' for 65 us, told apart at 50: a look that comes 15 us late misreads a bit, so
 * keep passes under 10 us (adb_stat.gap_us shows the longest). It blocks for up to 7 ms while it answers the Mac. */
void adb_zynq_poll(void);
int adb_zynq_idle(void);        /* 1: no command under way, a longer job (some 100 us) can go in now */
uint32_t adb_zynq_seconds(void);
/* Four spare lines to the PL beside the ADB ones, emio_o[43:40], and one back, emio_i[54] (returned as it was before the
 * new value went out). Bit 0 = receiver off, bits 3:1 = number of the temperature bit wanted; see adb_bridge.v. */
int adb_zynq_extra(uint32_t bits);

/* counters (also in every answer to the PC) */
typedef struct {
    uint16_t cmd, reset, kreply, mreply, srq, coll, late, listen, wd, bad;
    uint16_t gap_us;            /* longest time between two looks at the line (outside sending) while it was busy */
    uint8_t last_cmd;
} adb_zynq_stat_t;
extern adb_zynq_stat_t adb_stat;

#endif
