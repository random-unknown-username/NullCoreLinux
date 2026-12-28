#include <stdio.h>
#include <stdint.h>
static uint32_t start, ins;
void setStats(int enable) {
    uint32_t c, i;
    asm volatile("rdcycle %0\nrdinstret %1" : "=r"(c),"=r"(i) :: "memory");
    if (enable) { start=c; ins=i; }
    else printf("DHRY cycles=%u instret=%u\n",c-start,i-ins);
}
long time_us(void) {
    uint32_t t;
    asm volatile("rdcycle %0":"=r"(t)::"memory");
    return t;
}
