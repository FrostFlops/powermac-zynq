/* ADB timing, shared by the device firmware (adb_uno), the host tester (adb_tester) and the PC tests.
 * Times are in timer ticks: Timer1 of the ATmega328P at 16 MHz / 8 = 2 ticks per microsecond, 16 bits wide
 * (wraps every 32.768 ms). Differences of two tick values are taken as uint16_t, which is right for anything
 * shorter than the wrap.
 *
 * Numbers from Apple, "Guide to the Macintosh Family Hardware" 2nd ed., table 8-14 (bit cell 100 us, '0' = 65 us
 * low, '1' = 35 us low, attention 800 us, sync 65 us, stop bit 70 us low, stop-to-start 140..260 us, service
 * request 300 us nominal, reset >= 3 ms) and Technical Note HW01. Part of the ACZ7015 repository, GPL-3.0. */
#ifndef ADB_CFG_H
#define ADB_CFG_H

#include <stdint.h>

#define ADB_TPU 2u                          /* ticks per microsecond */
#define US(x) ((uint16_t)((x) * ADB_TPU))

/* Receiving (generous, like Apple's IIgs device windows and MAME's adbhle) */
#define RX_GLITCH        US(12)             /* a low shorter than this is noise */
#define RX_BIT_SPLIT     US(50)             /* low < 50 us: '1', else '0' */
#define RX_BIT_LOW_MAX   US(120)            /* a bit or stop low longer than this is not a bit */
#define RX_HIGH_MAX      US(160)            /* the high part of a cell, or the sync, longer than this: give up */
#define RX_ATTN_MIN      US(560)
#define RX_ATTN_MAX      US(1040)
#define RX_RESET_MIN     US(2800)           /* low this long = global reset */
#define RX_STOP_LOW_MAX  US(1000)           /* stop bit including another device's service request */
#define RX_REPLY_WAIT    US(400)            /* after a Talk/Listen: how long to wait for a data packet */
#define RX_PACKET_END    US(160)            /* high this long after a bit: the packet has ended */

/* Sending (device side) */
#define TX_ONE_LOW       US(35)
#define TX_ZERO_LOW      US(65)
#define TX_CELL          US(100)
#define TX_STOP_LOW      US(70)
#define TX_TLT_MIN       US(160)            /* stop-to-start: 160..239 us, random (Apple: 140..260, aim for 200) */
#define TX_TLT_SPAN      80u                /* microseconds of randomness */
#define TX_TLT_LATEST    US(250)            /* if we are later than this, do not answer at all */
#define TX_SRQ_LOW       US(260)            /* service request: stop bit held low this long from its falling edge */
#define TX_SETTLE        US(4)              /* after releasing the line: time it may take to rise */

/* Host side (tester) */
#define H_ATTN           US(800)
#define H_SYNC           US(65)
#define H_RESET          US(4000)
#define H_TLT            US(200)

#endif
