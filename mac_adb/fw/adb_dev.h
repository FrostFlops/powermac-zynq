/* The two ADB devices the adapter poses as: an Apple Extended Keyboard (address 2, handler 2; 3 on request)
 * and a classic Apple mouse (address 3, handler 1; 2 on request). Pure C, no hardware access: the platform
 * (main_uno.c, or the PC tests) supplies plat_rand4() and plat_psw().
 *
 * Behaviour, after Apple's Guide to the Macintosh Family Hardware (ch. 8) and Technical Note HW01:
 *  - Talk R0 is answered only when there is something new; Talk R2 (keyboard) and Talk R3 always.
 *  - Talk R3 reports a random address nibble; Listen R3 handler $FE moves the device only if its last Talk R3
 *    reply went out without a collision; $00 sets address and SRQ enable; $FD and $FF are ignored; any other
 *    handler is taken if the device supports it. A move to address 0 is refused.
 *  - A device with data asks for service (SRQ) during any command not addressed to it, if its SRQ enable is set.
 *  - Keyboard: transitions are queued; Talk R0 carries two of them; the Power key (0x7F) goes out alone as
 *    7F7F / FFFF and also presses the PSW line. Caps Lock is a locking key on ADB: each press of the PC's Caps
 *    Lock toggles it. With handler 2 the right-hand modifiers are sent as the left ones.
 *  - Mouse: motion is accumulated, sent clamped to -64..63 per poll, the rest kept for the next poll; button
 *    changes are queued so that a short click is never lost.
 *  - A full key queue refuses new presses (never half a key); releases always get in (or wait in up_later).
 *  - After a bus reset held keys and the Caps Lock latch stay as they are (a real keyboard's locked Caps Lock
 *    stays down too): register 2 still shows them.
 * Part of the ACZ7015 repository, GPL-3.0. */
#ifndef ADB_DEV_H
#define ADB_DEV_H

#include <stdint.h>

#define KBD_DEFAULT_ADDR 2
#define KBD_DEFAULT_HANDLER 2
#define MOUSE_DEFAULT_ADDR 3
#define MOUSE_DEFAULT_HANDLER 1
#define KQ_SIZE 32
#define KQ_RESERVE 8              /* queue entries kept free for releases */
#define BQ_SIZE 8

typedef struct {
    uint8_t addr, handler, srq_en, collided;
} adb_id_t;

typedef struct {
    adb_id_t kbd, mouse;
    /* keyboard */
    uint8_t q[KQ_SIZE];
    uint8_t q_head, q_n;
    uint8_t down[16];            /* keys held on the PC side, by the code the PC sent (0x00..0x7F) */
    uint8_t up_later[16];        /* releases that did not fit into the queue yet (dev_service sends them) */
    uint8_t caps;                /* Caps Lock latched */
    uint8_t leds;                /* register 2 bits 2..0 as last written by the host (active low) */
    /* mouse */
    int16_t dx, dy;
    uint8_t bq[BQ_SIZE];
    uint8_t bq_head, bq_n;
    uint8_t btn_sent;            /* button state the host last received (1 = down) */
    uint8_t btn_live;            /* button state on the PC side */
    uint8_t mouse_hold;          /* right click: the mouse waits until the keyboard queue is empty */
    uint8_t ctrl_added;          /* right click pressed Control itself */
    uint8_t ctrl_up_after;       /* release that Control once the button-up has gone out */
    /* the reply being sent */
    uint8_t pend_dev, pend_reg, pend_cnt;
    int8_t pend_cx, pend_cy;
    /* counters */
    uint16_t overflow;           /* key transitions dropped because the queue was full */
    uint8_t changed;             /* set when address, handler, SRQ enable or LEDs change (cleared by the caller) */
} adb_dev_t;

extern adb_dev_t dev;

/* platform */
uint8_t plat_rand4(void);        /* a random number 0..15 */
void plat_psw(uint8_t pressed);  /* drive the PSW (power key) line */

void dev_init(void);
void dev_bus_reset(void);
uint8_t dev_srq(uint8_t cmd);                  /* 1: assert SRQ during the stop bit of this command */
uint16_t dev_srq_mask(void);                   /* bit a set: assert SRQ on a command to address a */
void dev_service(void);                        /* call often: queues releases that did not fit before */
void dev_command(uint8_t cmd);                 /* after every command (SendReset, Flush) */
uint8_t dev_talk(uint8_t cmd, uint8_t *buf);   /* reply to a Talk: number of bytes, 0 = stay silent */
void dev_talk_result(uint8_t ok);              /* the reply went out without collision (1) or not (0) */
void dev_listen(uint8_t cmd, const uint8_t *d, uint8_t n);

/* input from the PC */
void dev_key(uint8_t code, uint8_t up);        /* ADB key code 0x00..0x7F (right modifiers 7B/7C/7D) */
void dev_move(int16_t dx, int16_t dy);
void dev_button(uint8_t down);
void dev_rbutton(uint8_t down);                /* right button: Control + click, Control reaching the Mac first */
void dev_release_all(void);                    /* every held key up, button up, PSW released */
uint8_t dev_anything_held(void);
uint8_t dev_kbd_pending(void);
uint8_t dev_mouse_pending(void);

#endif
