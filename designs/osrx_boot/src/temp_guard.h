/* Overheating guard, see temp_guard.c. Part of the ACZ7015 repository, GPL-3.0. */
#ifndef TEMP_GUARD_H
#define TEMP_GUARD_H

#include <stdint.h>

#ifndef TEMP_LIMIT
#define TEMP_LIMIT 100          /* above this, in degrees C, the receiver is switched off ... */
#endif
#ifndef TEMP_BACK
#define TEMP_BACK 85            /* ... and below this on again */
#endif

typedef struct {
    uint8_t now, max;           /* degrees C; 0: not read yet, or a design without the sensor */
    uint8_t hot;                /* 1: the receiver is off */
    uint16_t trips;
} temp_guard_t;
extern temp_guard_t temp_guard;

/* Call it once per pass of the main loop: a fraction of a microsecond, twice for every eight passes at most. */
void temp_guard_poll(void);

#endif
