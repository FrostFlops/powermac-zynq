/* Boot image for the oversampling HDMI receiver of the ACZ7015, and the ADB keyboard and mouse of the Power Mac: the
 * FSBL of this PS-only design loads the bitstream of designs/hdmi_osrx, then this program
 * says so on the PS UART and serves the Mac's ADB bus (mac_adb/fw/adb_zynq.c) through the EMIO GPIOs that lead to
 * adb_bridge.v in the PL. The video needs nothing from it: the four TMDS pairs of J7 sampled at 2.4 GS/s and decoded
 * by following every edge of the TMDS clock, the picture to the panel on J5 and to the PC over the PL Ethernet port (192.168.1.50, UDP 5000; designs/hdmi_rx/host/hdmi_view.py, whose
 * --adb fpga sends the PC's keyboard and mouse back the same way).
 * It also watches the chip's temperature and switches the receiver off above 100 degrees C (temp_guard.c).
 * In the loop nothing may block: a line of text goes to the UART one character per pass, when its FIFO has room.
 * Part of the ACZ7015 repository, GPL-3.0. */
#include <stdio.h>
#include "xil_exception.h"
#include "xil_io.h"
#include "adb_zynq.h"
#include "temp_guard.h"
#include "sleep.h"

#define UART1_SR   0xE000102Cu              /* channel status: bit 4 = transmit FIFO full */
#define UART1_FIFO 0xE0001030u

int main(void)
{
    static char line[96];
    const char *p = line;
    uint32_t minutes = 0;
    uint8_t hot = 0;
    int adb;

    /* No interrupts are used here, but the BSP leaves the core open to them, and while the PL is loaded again over
     * JTAG its interrupt lines to the PS float and read as active: the core then sat in the BSP's empty handler. */
    Xil_ExceptionDisableMask(XIL_EXCEPTION_ALL);
    printf("\r\nACZ7015 HDMI OSRX BOOT (built " __DATE__ " " __TIME__ ")\r\n");
    printf("PL: hdmi_osrx, HDMI input on J7 at 2.4 GS/s, picture on the panel at J5 and on the PL Ethernet "
           "port 192.168.1.50:5000\r\n");
    adb = adb_zynq_init();
    printf(adb ? "ADB: keyboard and mouse on GPIO0 pin 31 (PSW pin 32), events as UDP command 16\r\n"
               : "ADB: off, the design in the PL has no adb_bridge\r\n");
    while (!adb) {
        sleep(60);
        printf("up %u min\r\n", (unsigned)++minutes);
    }
    for (;;) {
        adb_zynq_poll();
        temp_guard_poll();
        if (*p) {
            if (!(Xil_In32(UART1_SR) & 0x10u)) Xil_Out32(UART1_FIFO, (uint8_t)*p++);
        } else if (temp_guard.hot != hot && adb_zynq_idle()) {
            hot = temp_guard.hot;
            snprintf(line, sizeof line, hot ? "TEMPERATURE %u C: receiver off until below %u C\r\n"
                                            : "TEMPERATURE %u C: receiver on again (limit %u C)\r\n",
                     temp_guard.now, hot ? TEMP_BACK : TEMP_LIMIT);
            p = line;
        } else if (adb_zynq_seconds() / 60 != minutes && adb_zynq_idle()) {     /* snprintf takes its time */
            minutes = adb_zynq_seconds() / 60;
            snprintf(line, sizeof line, "up %u min, chip %u C (max %u), ADB commands %u, replies %u + %u, collisions %u\r\n",
                     (unsigned)minutes, temp_guard.now, temp_guard.max, adb_stat.cmd, adb_stat.kreply, adb_stat.mreply, adb_stat.coll);
            p = line;
        }
    }
    return 0;
}
