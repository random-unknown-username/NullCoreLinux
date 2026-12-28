#include <stdio.h>
#include <unistd.h>
#include <sys/wait.h>
#include <sys/reboot.h>
int main(void) {
    const char *tests[] = {"/strict","/inline","/copy","/compare","/strings","/both","/lto","/tuned"};
    for (unsigned i=0;i<sizeof tests/sizeof *tests;i++) {
        printf("START %s\n", tests[i]);
        fflush(stdout);
        pid_t p=fork();
        if (!p) { execl(tests[i],tests[i],(char *)0); _exit(127); }
        int status;
        if (p<0 || waitpid(p,&status,0)!=p || status) {
            puts("DHRY FAIL");
            reboot(RB_POWER_OFF);
            return 1;
        }
    }
    puts("DHRY PASS");
    fflush(stdout);
    reboot(RB_POWER_OFF);
    return 1;
}
