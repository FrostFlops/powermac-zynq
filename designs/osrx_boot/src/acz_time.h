/* Time base: the Cortex-A9 global timer (half the CPU clock, 333.33 MHz on the ACZ7015).
 * Works with both BSP flavours: the system-device-tree BSP of Vitis 2024+ (xiltimer.h; its start-up code does not
 * start the global timer, the sleep functions do on first use) and the older one (xtime_l.h, started at reset).
 * Part of the ACZ7015 repository, GPL-3.0. */
#ifndef ACZ_TIME_H
#define ACZ_TIME_H

#include <stdint.h>
#if __has_include("xiltimer.h")
#include "xiltimer.h"
#else
#include "xtime_l.h"
#endif

#define ACZ_TICKS_PER_SECOND ((uint64_t)(COUNTS_PER_SECOND))

/* Global timer count; starts the timer on the first call if nothing has started it yet. */
uint64_t acz_time_ticks(void);

static inline uint64_t acz_ticks_to_ns(uint64_t ticks)
{
   return ticks * 1000000000ULL / ACZ_TICKS_PER_SECOND;
}

static inline uint64_t acz_ticks_to_us(uint64_t ticks)
{
   return ticks * 1000000ULL / ACZ_TICKS_PER_SECOND;
}

#endif
