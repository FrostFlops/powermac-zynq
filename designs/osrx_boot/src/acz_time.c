/* Global timer access; see acz_time.h.
 * Part of the ACZ7015 repository, GPL-3.0. */
#include "acz_time.h"
#include "xil_io.h"

#define GTIMER_BASE    0xF8F00200u /* SCU global timer */
#define GTIMER_LOW     (GTIMER_BASE + 0x00u)
#define GTIMER_HIGH    (GTIMER_BASE + 0x04u)
#define GTIMER_CONTROL (GTIMER_BASE + 0x08u)

uint64_t acz_time_ticks(void)
{
   static int checked;
   XTime now;
   if (!checked)
   {
      if (!(Xil_In32(GTIMER_CONTROL) & 1u))
      {
         /* stopped: clear and start it, prescaler 0, no comparator, no interrupt */
         Xil_Out32(GTIMER_CONTROL, 0);
         Xil_Out32(GTIMER_LOW, 0);
         Xil_Out32(GTIMER_HIGH, 0);
         Xil_Out32(GTIMER_CONTROL, 1u);
      }
      checked = 1;
   }
   XTime_GetTime(&now);
   return (uint64_t)now;
}
