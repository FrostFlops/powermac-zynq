/* ADB keyboard + mouse, see adb_dev.h. Part of the ACZ7015 repository, GPL-3.0. */
#include "adb_dev.h"

adb_dev_t dev;

enum { PEND_NONE, PEND_KBD, PEND_MOUSE };

#define K_POWER   0x7F
#define K_CAPS    0x39
#define K_DELETE  0x33
#define K_CONTROL 0x36
#define K_SHIFT   0x38
#define K_OPTION  0x3A
#define K_COMMAND 0x37
#define K_CLEAR   0x47
#define K_F14     0x6B      /* Scroll Lock on the Extended Keyboard */
#define K_RSHIFT  0x7B
#define K_ROPTION 0x7C
#define K_RCONTROL 0x7D

static uint8_t is_down(uint8_t c) { return (dev.down[c >> 3] >> (c & 7)) & 1; }
static void set_down(uint8_t c, uint8_t v)
{
    if (v) dev.down[c >> 3] |= (uint8_t)(1u << (c & 7));
    else dev.down[c >> 3] &= (uint8_t)~(1u << (c & 7));
}

static void kq_clear(void) { dev.q_head = 0; dev.q_n = 0; }

static uint8_t kq_push(uint8_t v)
{
    if (dev.q_n >= KQ_SIZE) { dev.overflow++; return 0; }
    dev.q[(uint8_t)(dev.q_head + dev.q_n) % KQ_SIZE] = v;
    dev.q_n++;
    return 1;
}

/* A key press needs room for itself and some releases behind it: a release must never be lost. */
static uint8_t kq_room_for_press(void) { return dev.q_n < KQ_SIZE - KQ_RESERVE; }

static uint8_t kq_at(uint8_t i) { return dev.q[(uint8_t)(dev.q_head + i) % KQ_SIZE]; }

static void kq_pop(uint8_t n)
{
    if (n > dev.q_n) n = dev.q_n;
    dev.q_head = (uint8_t)((dev.q_head + n) % KQ_SIZE);
    dev.q_n = (uint8_t)(dev.q_n - n);
}

static void id_reset(adb_id_t *id, uint8_t addr, uint8_t handler)
{
    id->addr = addr;
    id->handler = handler;
    id->srq_en = 1;
    id->collided = 0;
}

void dev_init(void)
{
    uint8_t i;
    for (i = 0; i < 16; i++) dev.down[i] = dev.up_later[i] = 0;
    dev.caps = 0;
    dev.mouse_hold = dev.ctrl_added = dev.ctrl_up_after = 0;
    dev.btn_live = 0;
    dev.overflow = 0;
    dev_bus_reset();
}

void dev_bus_reset(void)
{
    id_reset(&dev.kbd, KBD_DEFAULT_ADDR, KBD_DEFAULT_HANDLER);
    id_reset(&dev.mouse, MOUSE_DEFAULT_ADDR, MOUSE_DEFAULT_HANDLER);
    kq_clear();
    dev.leds = 7;
    dev.dx = dev.dy = 0;
    dev.bq_head = dev.bq_n = 0;
    dev.btn_sent = dev.btn_live;
    dev.pend_dev = PEND_NONE;
    dev.changed = 1;
}

uint8_t dev_kbd_pending(void) { return dev.q_n != 0; }
uint8_t dev_mouse_pending(void)
{
    if (dev.mouse_hold) {                      /* a right click: Control must reach the Mac first */
        if (dev.q_n) return 0;
        dev.mouse_hold = 0;
    }
    return dev.dx != 0 || dev.dy != 0 || dev.bq_n != 0;
}

uint16_t dev_srq_mask(void)
{
    uint16_t m = 0;
    if (dev.kbd.srq_en && dev_kbd_pending()) m |= (uint16_t)~(1u << dev.kbd.addr);
    if (dev.mouse.srq_en && dev_mouse_pending()) m |= (uint16_t)~(1u << dev.mouse.addr);
    return m;
}

uint8_t dev_srq(uint8_t cmd)
{
    uint8_t addr = cmd >> 4;
    if ((cmd & 0x0F) == 0) return 0;                       /* SendReset */
    if (dev.kbd.srq_en && dev_kbd_pending() && dev.kbd.addr != addr) return 1;
    if (dev.mouse.srq_en && dev_mouse_pending() && dev.mouse.addr != addr) return 1;
    return 0;
}

void dev_command(uint8_t cmd)
{
    uint8_t addr = cmd >> 4;
    if ((cmd & 0x0F) == 0) { dev_bus_reset(); return; }    /* SendReset, any address */
    if ((cmd & 0x0F) == 1) {                                /* Flush */
        if (dev.kbd.addr == addr) kq_clear();
        else if (dev.mouse.addr == addr) {
            dev.dx = dev.dy = 0;
            dev.bq_head = dev.bq_n = 0;
            dev.btn_sent = dev.btn_live;
        }
    }
}

static int8_t clamp7(int16_t v) { return (int8_t)(v > 63 ? 63 : (v < -64 ? -64 : v)); }

static uint8_t reg3(const adb_id_t *id, uint8_t *buf)
{
    buf[0] = (uint8_t)(0x40 | (id->srq_en ? 0x20 : 0) | (plat_rand4() & 0x0F));
    buf[1] = id->handler;
    return 2;
}

static uint8_t kbd_reg2(uint8_t *buf)
{
    uint16_t clr = 0, r;                                   /* bits of keys that are down: active low */
    if (is_down(K_DELETE)) clr |= 1u << 14;
    if (dev.caps) clr |= 1u << 13;
    if (is_down(K_POWER)) clr |= 1u << 12;
    if (is_down(K_CONTROL) || is_down(K_RCONTROL)) clr |= 1u << 11;
    if (is_down(K_SHIFT) || is_down(K_RSHIFT)) clr |= 1u << 10;
    if (is_down(K_OPTION) || is_down(K_ROPTION)) clr |= 1u << 9;
    if (is_down(K_COMMAND)) clr |= 1u << 8;
    if (is_down(K_CLEAR)) clr |= 1u << 7;
    if (is_down(K_F14)) clr |= 1u << 6;
    r = (uint16_t)((0xFFF8u ^ clr) | (dev.leds & 7u));
    buf[0] = (uint8_t)(r >> 8);
    buf[1] = (uint8_t)(r & 0xFF);
    return 2;
}

uint8_t dev_talk(uint8_t cmd, uint8_t *buf)
{
    uint8_t addr = cmd >> 4, reg = cmd & 3;
    dev.pend_dev = PEND_NONE;
    if ((cmd & 0x0C) != 0x0C) return 0;
    if (dev.kbd.addr == addr) {
        dev.pend_dev = PEND_KBD;
        dev.pend_reg = reg;
        if (reg == 3) return reg3(&dev.kbd, buf);
        if (reg == 2) return kbd_reg2(buf);
        if (reg == 0 && dev.q_n) {
            uint8_t a = kq_at(0);
            if ((a & 0x7F) == K_POWER) {                    /* 7F7F / FFFF, always alone */
                buf[0] = buf[1] = a;
                dev.pend_cnt = 1;
            } else if (dev.q_n > 1 && (kq_at(1) & 0x7F) != K_POWER) {
                buf[0] = a;
                buf[1] = kq_at(1);
                dev.pend_cnt = 2;
            } else {
                buf[0] = a;
                buf[1] = 0xFF;
                dev.pend_cnt = 1;
            }
            return 2;
        }
        dev.pend_dev = PEND_NONE;
        return 0;
    }
    if (dev.mouse.addr == addr) {
        dev.pend_dev = PEND_MOUSE;
        dev.pend_reg = reg;
        if (reg == 3) return reg3(&dev.mouse, buf);
        if (reg == 0 && dev_mouse_pending()) {
            uint8_t b = dev.bq_n ? dev.bq[dev.bq_head] : dev.btn_sent;
            dev.pend_cx = clamp7(dev.dx);
            dev.pend_cy = clamp7(dev.dy);
            buf[0] = (uint8_t)((b ? 0x00 : 0x80) | ((uint8_t)dev.pend_cy & 0x7F));
            buf[1] = (uint8_t)(0x80 | ((uint8_t)dev.pend_cx & 0x7F));
            return 2;
        }
        dev.pend_dev = PEND_NONE;
        return 0;
    }
    return 0;
}

void dev_talk_result(uint8_t ok)
{
    adb_id_t *id = dev.pend_dev == PEND_KBD ? &dev.kbd : (dev.pend_dev == PEND_MOUSE ? &dev.mouse : 0);
    if (!id) return;
    if (dev.pend_reg == 3) {
        id->collided = ok ? 0 : 1;
    } else if (ok && dev.pend_reg == 0) {
        if (dev.pend_dev == PEND_KBD) {
            kq_pop(dev.pend_cnt);
        } else {
            dev.dx = (int16_t)(dev.dx - dev.pend_cx);
            dev.dy = (int16_t)(dev.dy - dev.pend_cy);
            if (dev.bq_n) {
                dev.btn_sent = dev.bq[dev.bq_head];
                dev.bq_head = (uint8_t)((dev.bq_head + 1) % BQ_SIZE);
                dev.bq_n--;
            }
            if (dev.ctrl_up_after && !dev.bq_n && !dev.btn_sent) {   /* right click done: Control up */
                dev.ctrl_up_after = 0;
                dev.ctrl_added = 0;
                dev_key(K_CONTROL, 1);
            }
        }
    }
    dev.pend_dev = PEND_NONE;
}

static uint8_t handler_ok(uint8_t is_kbd, uint8_t h)
{
    return is_kbd ? (h == 2 || h == 3) : (h == 1 || h == 2);
}

void dev_listen(uint8_t cmd, const uint8_t *d, uint8_t n)
{
    uint8_t addr = cmd >> 4, reg = cmd & 3, is_kbd;
    adb_id_t *id;
    if ((cmd & 0x0C) != 0x08 || n < 2) return;
    if (dev.kbd.addr == addr) { id = &dev.kbd; is_kbd = 1; }
    else if (dev.mouse.addr == addr) { id = &dev.mouse; is_kbd = 0; }
    else return;
    if (reg == 3) {
        uint8_t na = d[0] & 0x0F, h = d[1];
        switch (h) {
        case 0x00:
            if (na) id->addr = na;
            id->srq_en = (d[0] >> 5) & 1;
            break;
        case 0xFE:
            if (!id->collided && na) id->addr = na;
            break;
        case 0xFD:                                          /* move if the activator is pressed: none here */
        case 0xFF:                                          /* self-test: nothing to test */
            break;
        default:
            if (handler_ok(is_kbd, h)) id->handler = h;
            break;
        }
        dev.changed = 1;
    } else if (reg == 2 && is_kbd) {
        dev.leds = d[1] & 7;
        dev.changed = 1;
    }
}

/* The code that goes on the bus for a key, and the other key that sends the same code with handler 2. */
static uint8_t bus_code(uint8_t c)
{
    if (dev.kbd.handler == 3) return c;
    if (c == K_RSHIFT) return K_SHIFT;
    if (c == K_ROPTION) return K_OPTION;
    if (c == K_RCONTROL) return K_CONTROL;
    return c;
}

static uint8_t twin(uint8_t c)
{
    switch (c) {
    case K_SHIFT: return K_RSHIFT;
    case K_RSHIFT: return K_SHIFT;
    case K_OPTION: return K_ROPTION;
    case K_ROPTION: return K_OPTION;
    case K_CONTROL: return K_RCONTROL;
    case K_RCONTROL: return K_CONTROL;
    default: return 0xFF;
    }
}

static void push_up_or_later(uint8_t c, uint8_t code)
{
    if (!kq_push((uint8_t)(code | 0x80))) dev.up_later[c >> 3] |= (uint8_t)(1u << (c & 7));
}

void dev_key(uint8_t code, uint8_t up)
{
    uint8_t c = code & 0x7F, t, twin_held;
    if (c == K_CAPS) {                                      /* locking key: toggle on each press */
        if (up || !kq_room_for_press()) return;
        dev.caps ^= 1;
        kq_push(dev.caps ? K_CAPS : (uint8_t)(K_CAPS | 0x80));
        return;
    }
    if (up ? !is_down(c) : is_down(c)) return;              /* repeats and stray releases */
    if (!up && !kq_room_for_press()) { dev.overflow++; return; }   /* dropped whole: never half */
    set_down(c, !up);
    t = twin(c);
    /* With handler 2 both shift keys send 0x38: only the first press and the last release go out. */
    twin_held = dev.kbd.handler != 3 && t != 0xFF && is_down(t);
    if (!twin_held) {
        if (up) push_up_or_later(c, bus_code(c));
        else kq_push(bus_code(c));
    }
    if (c == K_POWER) plat_psw(!up);
}

void dev_service(void)
{
    uint8_t i, b;
    for (i = 0; i < 16; i++) {
        if (!dev.up_later[i]) continue;
        for (b = 0; b < 8; b++) {
            if (!(dev.up_later[i] & (1u << b))) continue;
            if (dev.q_n >= KQ_SIZE) return;
            dev.up_later[i] &= (uint8_t)~(1u << b);
            kq_push((uint8_t)(bus_code((uint8_t)(i * 8 + b)) | 0x80));
        }
    }
}

void dev_rbutton(uint8_t down)
{
    if (down) {
        if (!is_down(K_CONTROL) && !is_down(K_RCONTROL) && kq_room_for_press()) {
            dev_key(K_CONTROL, 0);
            dev.ctrl_added = 1;
            dev.mouse_hold = 1;
        }
        dev.ctrl_up_after = 0;
        dev_button(1);
    } else {
        dev_button(0);
        if (dev.ctrl_added) dev.ctrl_up_after = 1;
    }
}

void dev_move(int16_t dx, int16_t dy)
{
    int32_t x = (int32_t)dev.dx + dx, y = (int32_t)dev.dy + dy;
    if (x > 8000) x = 8000;
    if (x < -8000) x = -8000;
    if (y > 8000) y = 8000;
    if (y < -8000) y = -8000;
    dev.dx = (int16_t)x;
    dev.dy = (int16_t)y;
}

void dev_button(uint8_t down)
{
    uint8_t last;
    down = down ? 1 : 0;
    dev.btn_live = down;
    last = dev.bq_n ? dev.bq[(uint8_t)(dev.bq_head + dev.bq_n - 1) % BQ_SIZE] : dev.btn_sent;
    if (down == last) return;
    if (dev.bq_n >= BQ_SIZE) {                              /* full: drop the oldest pair, keep the latest state */
        dev.bq_head = (uint8_t)((dev.bq_head + 2) % BQ_SIZE);
        dev.bq_n = (uint8_t)(dev.bq_n - 2);
    }
    dev.bq[(uint8_t)(dev.bq_head + dev.bq_n) % BQ_SIZE] = down;
    dev.bq_n++;
}

void dev_release_all(void)
{
    uint8_t i, b;
    for (i = 0; i < 16; i++) {
        uint8_t m = dev.down[i];
        if (!m) continue;
        for (b = 0; b < 8; b++)
            if ((m >> b) & 1 && (uint8_t)(i * 8 + b) != K_CAPS) dev_key((uint8_t)(i * 8 + b), 1);
    }
    dev_button(0);
    if (dev.ctrl_added) dev.ctrl_up_after = 1;
    plat_psw(0);
}

uint8_t dev_anything_held(void)
{
    uint8_t i;
    for (i = 0; i < 16; i++) {
        uint8_t m = dev.down[i];
        if (i == (K_CAPS >> 3)) m &= (uint8_t)(0xFFu ^ (1u << (K_CAPS & 7)));
        if (m) return 1;
    }
    return dev.btn_live;
}
