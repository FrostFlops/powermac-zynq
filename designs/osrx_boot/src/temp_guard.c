/* Overheating guard. The chip has no heat sink on this board, and the receiver in the PL makes most of its heat. The
 * PL reads the chip's sensor (designs/hdmi_osrx/rtl/chip_temp.v) and passes the degrees bit by bit through a spare
 * EMIO GPIO (adb_bridge.v); this program asks once a second. Above TEMP_LIMIT three times in a row it holds the
 * receiver's clocks in reset: no picture on the panel and the network, while the ADB keyboard and mouse, the network
 * port and this program go on. Below TEMP_BACK the clocks start again and the receiver aligns by itself.
 * Nothing here waits: the main loop has to look at the ADB line every 10 us.
 * PC test: mac_adb/test/test_zynq.c. Part of the ACZ7015 repository, GPL-3.0. */
#include "temp_guard.h"
#include "adb_zynq.h"

temp_guard_t temp_guard;

static void judge(uint8_t t)
{
    static uint8_t above;
    temp_guard.now = t;
    if (t > temp_guard.max) temp_guard.max = t;
    if (!temp_guard.hot) {
        above = t > TEMP_LIMIT ? (uint8_t)(above + 1) : 0;
        if (above < 3) return;
        above = 0;
        temp_guard.hot = 1;
        temp_guard.trips++;
    } else if (t < TEMP_BACK && t != 0)
        temp_guard.hot = 0;
}

void temp_guard_poll(void)
{
    static uint8_t bit, passes, value;          /* bit: 0 idle, else 1 + the number of the bit asked for */
    static uint32_t last;
    if (bit == 0) {
        if (adb_zynq_seconds() == last) return;
        last = adb_zynq_seconds();
        value = 0;
        passes = 0;
        bit = 1;
        adb_zynq_extra((uint32_t)temp_guard.hot);
        return;
    }
    if (++passes < 8) return;                   /* the PL needs some 50 MHz clocks to answer */
    passes = 0;
    if (adb_zynq_extra((uint32_t)(bit - 1) << 1 | temp_guard.hot)) value |= (uint8_t)(1u << (bit - 1));
    if (bit < 8) {
        adb_zynq_extra((uint32_t)bit << 1 | temp_guard.hot);
        bit++;
    } else {
        bit = 0;
        judge(value);
        adb_zynq_extra((uint32_t)temp_guard.hot);
    }
}
