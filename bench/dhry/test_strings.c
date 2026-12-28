#include <stdint.h>
#include <stddef.h>
extern void *__wrap_memcpy(void *, const void *, size_t);
extern int __wrap_strcmp(const char *, const char *);

static unsigned char src[144] __attribute__((aligned(8)));
static unsigned char dst[144] __attribute__((aligned(8)));
static int check(void) {
    for (unsigned i=0; i<sizeof src; i++) src[i]=1+(i*71)%255;
    for (unsigned a=0; a<4; a++)
        for (unsigned b=0; b<4; b++)
            for (unsigned n=0; n<=128; n++) {
                unsigned char *p=src+4+a, *q=dst+4+b;
                q[-1]=0x55; q[n]=0xaa;
                if (__wrap_memcpy(q,p,n)!=q || q[-1]!=0x55 || q[n]!=0xaa) return 1;
                for (unsigned j=0; j<n; j++) if (q[j]!=p[j]) return 2;
                unsigned char save=p[n];
                p[n]=q[n]=0;
                if (__wrap_strcmp((char *)p,(char *)q)) return 3;
                q[n]=255; q[n+1]=0;
                if (__wrap_strcmp((char *)p,(char *)q)>=0 ||
                    __wrap_strcmp((char *)q,(char *)p)<=0) return 4;
                p[n]=save;
            }
    return 0;
}
#ifdef BARE
__asm__(".section .text.start,\"ax\"\n.global _start\n_start: li sp,0x80100000\ncall main\n1: j 1b\n.text");
#endif
int main(void) {
    int rc=check();
#ifdef BARE
    *(volatile unsigned *)0x10000004=rc;
#endif
    return rc;
}
