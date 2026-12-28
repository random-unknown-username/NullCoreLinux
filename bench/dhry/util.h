#ifndef _DHRY_UTIL_H
#define _DHRY_UTIL_H
#define CLOCK_TYPE "CLOCK_MONOTONIC"  // Preserve the original debug string for identical ELF layout. Timing uses rdcycle.
#define HZ 1000000
#define Too_Small_Time 1
long time_us(void);
#define Start_Timer() Begin_Time = time_us()
#define Stop_Timer()  End_Time   = time_us()
void setStats(int enable);
#endif
