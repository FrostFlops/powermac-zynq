/* Hardware access of adb_zynq.c: the EMIO GPIOs (PS GPIO banks 2 and 3) wired to designs/hdmi_osrx/rtl/adb_bridge.v
 * in the PL, and the Cortex-A9 global timer. With ADB_SIM defined the PC test (test/test_zynq.c) supplies the
 * functions and lets simulated time pass in them. Bit layout: see the head of adb_bridge.v.
 * Part of the ACZ7015 repository, GPL-3.0. */
#ifndef ADB_HW_H
#define ADB_HW_H

#include <stdint.h>

#ifdef ADB_SIM
uint32_t hw_in2(void);                  /* emio_i[31:0] */
uint32_t hw_in3(void);                  /* emio_i[63:32] */
void hw_out2(uint32_t v);               /* emio_o[31:0] */
void hw_out3(uint32_t v);               /* emio_o[63:32] */
void hw_init(void);
uint64_t hw_ticks(void);
#define HW_TICKS_PER_SECOND 333333343u
#else
#include "xil_io.h"
#include "acz_time.h"                   /* designs/osrx_boot/src: starts the global timer if nothing has */
#define HW_GPIO 0xE000A000u             /* PS GPIO controller, UG585 appendix B.19 */
static inline uint32_t hw_in2(void) { return Xil_In32(HW_GPIO + 0x68u); }       /* DATA_2_RO */
static inline uint32_t hw_in3(void) { return Xil_In32(HW_GPIO + 0x6Cu); }       /* DATA_3_RO */
static inline void hw_out2(uint32_t v) { Xil_Out32(HW_GPIO + 0x48u, v); }       /* DATA_2 */
static inline void hw_out3(uint32_t v) { Xil_Out32(HW_GPIO + 0x4Cu, v); }       /* DATA_3 */
static inline void hw_init(void)
{
    hw_out2(0);
    hw_out3(0);
    Xil_Out32(HW_GPIO + 0x284u, 0xFFFFFFFFu);       /* DIRM_2: outputs (the inputs have pins of their own) */
    Xil_Out32(HW_GPIO + 0x288u, 0xFFFFFFFFu);       /* OEN_2 */
    Xil_Out32(HW_GPIO + 0x2C4u, 0xFFFFFFFFu);       /* DIRM_3 */
    Xil_Out32(HW_GPIO + 0x2C8u, 0xFFFFFFFFu);       /* OEN_3 */
}
static inline uint64_t hw_ticks(void) { return acz_time_ticks(); }
#define HW_TICKS_PER_SECOND ((uint32_t)ACZ_TICKS_PER_SECOND)
#endif

#endif
