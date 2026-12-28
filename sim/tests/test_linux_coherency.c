/* ZynqOoO-LinuxSoC Real-Linux Coherency & Atomics Torture Test:
 *   1. Self-modifying code (SMC) + Dirty Writeback D$ + FENCE.I on l1_icache_2x.v
 *   2. Sv32 Executable Page Remap + SFENCE.VMA VA-targeted flush + FENCE.I
 *   3. RV32A LR.W/SC.W reservation clear on ECALL trap, CLINT MTIP interrupt, SRET, and SW
 *   4. ROB-head non-speculative AMO*.W ordering under back-to-back speculative loads/stores/branches
 */
#include <stdint.h>

#define MMIO_UART_TX      (*(volatile uint32_t *)0x10000000u)
#define MMIO_SIM_EXIT     (*(volatile uint32_t *)0x10000004u)

#define CLINT_MTIMECMP_LO (*(volatile uint32_t *)0x02004000u)
#define CLINT_MTIMECMP_HI (*(volatile uint32_t *)0x02004004u)
#define CLINT_MTIME_LO    (*(volatile uint32_t *)0x0200BFF8u)

#define PTE_V (1u << 0)
#define PTE_R (1u << 1)
#define PTE_W (1u << 2)
#define PTE_X (1u << 3)
#define PTE_G (1u << 5)
#define PTE_A (1u << 6)
#define PTE_D (1u << 7)
#define PTE_PPN(pa)              ((((uint32_t)(pa)) >> 12) << 10)
#define MAKE_BRANCH_PTE(l2_pa)   (PTE_PPN(l2_pa) | PTE_V)
#define MAKE_LEAF_PTE(pa, flags) (PTE_PPN(pa) | (flags) | PTE_V | PTE_A | PTE_D)

#define VA_EXEC_PAGE 0x90001000u

static uint32_t g_l1_pt[1024]   __attribute__((section(".bss.page_aligned"), aligned(4096)));
static uint32_t g_l2_pt[1024]   __attribute__((section(".bss.page_aligned"), aligned(4096)));
static uint32_t g_smc_buf[1024] __attribute__((section(".bss.page_aligned"), aligned(4096)));
static uint32_t g_exec_a[1024]  __attribute__((section(".bss.page_aligned"), aligned(4096)));
static uint32_t g_exec_b[1024]  __attribute__((section(".bss.page_aligned"), aligned(4096)));

static volatile uint32_t g_resv_word = 0;
static volatile uint32_t g_amo_arr[8];
static volatile uint32_t g_ecall_cnt = 0;
static volatile uint32_t g_mtip_cnt  = 0;
static volatile uint32_t g_err       = 0;

static void putc_mmio(char c) { MMIO_UART_TX = (uint32_t)(unsigned char)c; }
static void puts_mmio(const char *s) { while (*s) putc_mmio(*s++); }
static void put_hex32(uint32_t v) {
    static const char H[16] = "0123456789abcdef";
    puts_mmio("0x");
    for (int i = 28; i >= 0; i -= 4) putc_mmio(H[(v >> i) & 0xFu]);
}

/* Encode: addi a0, zero, imm12  (imm12 in [-2048..2047]) */
static inline uint32_t enc_addi_a0(int32_t imm12) {
    return (((uint32_t)imm12 & 0xFFFu) << 20) | (10u << 7) | 0x13u;
}
#define INST_RET 0x00008067u /* jalr zero, ra, 0 */

void __attribute__((used, aligned(4), noinline)) m_trap_c(uint32_t mcause, uint32_t mepc) {
    if (mcause == 0x80000007u) {
        CLINT_MTIMECMP_HI = 0xFFFFFFFFu;
        CLINT_MTIMECMP_LO = 0xFFFFFFFFu;
        g_mtip_cnt++;
        return;
    }
    if (mcause == 11u || mcause == 9u) {
        g_ecall_cnt++;
        /* If called from S-mode (mcause==9), elevate MPP back to M-mode */
        if (mcause == 9u) {
            uint32_t ms;
            __asm__ volatile("csrr %0, mstatus" : "=r"(ms));
            ms |= (3u << 11);
            __asm__ volatile("csrw mstatus, %0" :: "r"(ms));
        }
        __asm__ volatile("csrw mepc, %0" :: "r"(mepc + 4u));
        return;
    }
    g_err |= 0x8000u | (mcause & 0xFFu);
    if (!(mcause & 0x80000000u)) __asm__ volatile("csrw mepc, %0" :: "r"(mepc + 4u));
}

__asm__(
    ".section .text.start\n"
    ".global _start\n"
    "_start:\n"
    "    li sp, 0x80080000\n"
    "    la t0, __bss_start\n"
    "    la t1, __bss_end\n"
    "1:  bgeu t0, t1, 2f\n"
    "    sw zero, 0(t0)\n"
    "    addi t0, t0, 4\n"
    "    j 1b\n"
    "2:  call main\n"
    "    li t0, 0x10000004\n"
    "    sw a0, 0(t0)\n"
    "3:  j 3b\n"
    ".section .text\n"
    ".balign 4\n"
    ".global m_trap_entry\n"
    "m_trap_entry:\n"
    "    addi sp, sp, -64\n"
    "    sw ra,  0(sp)\n sw t0,  4(sp)\n sw t1,  8(sp)\n sw t2, 12(sp)\n"
    "    sw a0, 16(sp)\n sw a1, 20(sp)\n sw a2, 24(sp)\n sw a3, 28(sp)\n"
    "    sw a4, 32(sp)\n sw a5, 36(sp)\n sw a6, 40(sp)\n sw a7, 44(sp)\n"
    "    csrr a0, mcause\n csrr a1, mepc\n call m_trap_c\n"
    "    lw ra,  0(sp)\n lw t0,  4(sp)\n lw t1,  8(sp)\n lw t2, 12(sp)\n"
    "    lw a0, 16(sp)\n lw a1, 20(sp)\n lw a2, 24(sp)\n lw a3, 28(sp)\n"
    "    lw a4, 32(sp)\n lw a5, 36(sp)\n lw a6, 40(sp)\n lw a7, 44(sp)\n"
    "    addi sp, sp, 64\n"
    "    mret\n"
);
extern void m_trap_entry(void);

typedef uint32_t (*fn_u32_t)(void);

/* Test 1: Self-Modifying Code + Dirty Write-Back L1 D$ + FENCE.I on l1_icache_2x */
static int test_fencei_smc(void) {
    fn_u32_t fn = (fn_u32_t)(uintptr_t)g_smc_buf;

    g_smc_buf[0] = enc_addi_a0(0x111);
    g_smc_buf[1] = INST_RET;
    __asm__ volatile("fence.i" ::: "memory");
    uint32_t r1 = fn();
    if (r1 != 0x111u) return 1;

    /* Call again so instruction line is HOT in l1_icache_2x, then overwrite via SW (dirty in D$!) */
    if (fn() != 0x111u) return 2;
    g_smc_buf[0] = enc_addi_a0(0x222);
    __asm__ volatile("fence.i" ::: "memory");
    uint32_t r2 = fn();
    if (r2 != 0x222u) return 3;

    /* Second overwrite on different word inside same 16B half-line (NOP + addi a0, zero, 0x333 + ret) */
    g_smc_buf[0] = 0x00000013u; /* nop */
    g_smc_buf[1] = enc_addi_a0(0x333);
    g_smc_buf[2] = INST_RET;
    __asm__ volatile("fence.i" ::: "memory");
    uint32_t r3 = fn();
    if (r3 != 0x333u) return 4;

    return 0;
}

/* Test 2: Sv32 Executable Page Remap + SFENCE.VMA VA-targeted flush */
void __attribute__((used, noinline)) s_mode_sfence_exec(void) {
    fn_u32_t fn = (fn_u32_t)(uintptr_t)VA_EXEC_PAGE;
    uint32_t r_a = fn();
    if (r_a != 0x456u) g_err |= 0x01u;

    /* Remap VA_EXEC_PAGE from g_exec_a -> g_exec_b WITHOUT touching PA of g_exec_a! */
    g_l2_pt[1] = MAKE_LEAF_PTE((uintptr_t)g_exec_b, PTE_R | PTE_W | PTE_X);
    /* Targeted SFENCE.VMA for VA_EXEC_PAGE + FENCE.I (same VIPT index, different PA!) */
    uint32_t va = VA_EXEC_PAGE;
    __asm__ volatile("sfence.vma %0, zero\n fence.i\n" :: "r"(va) : "memory");

    uint32_t r_b = fn();
    if (r_b != 0x789u) g_err |= 0x02u;

    /* Also test SRET clears RV32A reservation (LR.W -> SRET -> SC.W must FAIL!) */
    volatile uint32_t *p = &g_resv_word;
    *p = 0xABCD0001u;
    uint32_t old = 0, st = 0;
    __asm__ volatile(
        "lr.w  %0, (%2)\n"
        "la    t0, 1f\n"
        "csrw  sepc, t0\n"
        "csrr  t1, sstatus\n"
        "ori   t1, t1, (1 << 8)\n" /* SPP = S-mode so sret stays in S-mode! */
        "csrw  sstatus, t1\n"
        "sret\n"
        "1:\n"
        "sc.w  %1, %3, (%2)\n"
        : "=&r"(old), "=&r"(st)
        : "r"(p), "r"(0xDEAD0001u)
        : "t0", "t1", "memory"
    );
    if (old != 0xABCD0001u || st == 0u || *p != 0xABCD0001u) g_err |= 0x04u;

    /* Return cleanly to M-mode via S-mode ECALL */
    __asm__ volatile("ecall");
}

/* Test 3: RV32A LR.W/SC.W Trap Reservation Clear (ECALL, CLINT MTIP, SW) + Non-Spec AMO Ordering */
static int test_rv32a_trap_resv(void) {
    volatile uint32_t *p = &g_resv_word;
    uint32_t old = 0, st = 0;

    /* 3a. Clean LR.W -> SC.W succeeds */
    *p = 0x1010u;
    __asm__ volatile("lr.w %0, (%1)" : "=r"(old) : "r"(p) : "memory");
    __asm__ volatile("sc.w %0, %1, (%2)" : "=r"(st) : "r"(0x2020u), "r"(p) : "memory");
    if (old != 0x1010u || st != 0u || *p != 0x2020u) return 1;

    /* 3b. LR.W -> ECALL trap -> MRET -> SC.W MUST FAIL! */
    uint32_t ec_before = g_ecall_cnt;
    __asm__ volatile(
        "lr.w %0, (%2)\n"
        "ecall\n"
        "sc.w %1, %3, (%2)\n"
        : "=&r"(old), "=&r"(st)
        : "r"(p), "r"(0x3030u)
        : "memory"
    );
    if (g_ecall_cnt != ec_before + 1u || old != 0x2020u || st == 0u || *p != 0x2020u) return 2;

    /* 3c. LR.W -> CLINT MTIP interrupt -> MRET -> SC.W MUST FAIL! (arm MIE AFTER lr.w -> race-free at any DDR latency!) */
    uint32_t t0 = CLINT_MTIME_LO;
    CLINT_MTIMECMP_HI = 0u;
    CLINT_MTIMECMP_LO = t0 + 300u;
    __asm__ volatile("csrs mie, %0" :: "r"(1u << 7));
    uint32_t mt_before = g_mtip_cnt;
    __asm__ volatile("lr.w %0, (%1)" : "=r"(old) : "r"(p) : "memory");
    __asm__ volatile("csrs mstatus, %0" :: "r"(1u << 3));
    for (volatile int d = 0; d < 1200 && g_mtip_cnt == mt_before; d++) {}
    __asm__ volatile("sc.w %0, %1, (%2)" : "=r"(st) : "r"(0x4040u), "r"(p) : "memory");
    __asm__ volatile("csrc mstatus, %0" :: "r"(1u << 3));
    if (g_mtip_cnt != mt_before + 1u || st == 0u || *p != 0x2020u) return 3;

    /* 3d. LR.W -> conflicting SW -> SC.W MUST FAIL! */
    __asm__ volatile("lr.w %0, (%1)" : "=r"(old) : "r"(p) : "memory");
    *p = 0x5050u;
    __asm__ volatile("sc.w %0, %1, (%2)" : "=r"(st) : "r"(0x6060u), "r"(p) : "memory");
    if (st == 0u || *p != 0x5050u) return 4;

    /* 3e. ROB-head non-speculative AMO*.W ordering under back-to-back speculative loads/stores/branches */
    for (int i = 0; i < 8; i++) g_amo_arr[i] = (uint32_t)(i * 10);
    uint32_t acc = 0;
    for (int iter = 0; iter < 16; iter++) {
        volatile uint32_t *q = &g_amo_arr[iter & 7];
        uint32_t pre = *q;
        uint32_t a_old;
        /* Speculative branch around non-speculative AMOADD.W */
        if ((iter & 1) == 0) {
            __asm__ volatile("amoadd.w %0, %1, (%2)" : "=r"(a_old) : "r"(7u), "r"(q) : "memory");
            if (a_old != pre) return 5;
        } else {
            __asm__ volatile("amoswap.w %0, %1, (%2)" : "=r"(a_old) : "r"(pre + 11u), "r"(q) : "memory");
            if (a_old != pre) return 6;
        }
        uint32_t post = *q;
        acc += post - pre;
    }
    /* 8 iterations add 7 (=56), 8 iterations add 11 (=88) -> total 144 */
    if (acc != 144u) return 7;

    return 0;
}

int main(void) {
    __asm__ volatile("csrw mtvec, %0" :: "r"((uintptr_t)m_trap_entry));

    /* 1. FENCE.I Self-Modifying Code Test */
    int rc_smc = test_fencei_smc();
    if (rc_smc != 0) g_err |= (uint32_t)(rc_smc << 4);

    /* 2. RV32A Trap/Interrupt/SW Reservation Clear + Non-Spec AMO Ordering */
    int rc_amo = test_rv32a_trap_resv();
    if (rc_amo != 0) g_err |= (uint32_t)(rc_amo << 8);

    /* 3. Sv32 Executable Page Remap + SFENCE.VMA + SRET Reservation Clear */
    g_exec_a[0] = enc_addi_a0(0x456);
    g_exec_a[1] = INST_RET;
    g_exec_b[0] = enc_addi_a0(0x789);
    g_exec_b[1] = INST_RET;
    __asm__ volatile("fence.i" ::: "memory");

    g_l1_pt[0x040] = MAKE_LEAF_PTE(0x10000000u, PTE_R | PTE_W | PTE_G);
    g_l1_pt[0x200] = MAKE_LEAF_PTE(0x80000000u, PTE_R | PTE_W | PTE_X | PTE_G);
    g_l1_pt[0x240] = MAKE_BRANCH_PTE((uintptr_t)g_l2_pt);
    g_l2_pt[1]     = MAKE_LEAF_PTE((uintptr_t)g_exec_a, PTE_R | PTE_W | PTE_X);

    uint32_t satp_val = (1u << 31) | (3u << 22) | (((uint32_t)(uintptr_t)g_l1_pt) >> 12);
    __asm__ volatile("csrw satp, %0" :: "r"(satp_val) : "memory");
    __asm__ volatile("sfence.vma zero, zero" ::: "memory");

    __asm__ volatile(
        "csrr  t0, mstatus\n"
        "li    t1, ~(3 << 11)\n"
        "and   t0, t0, t1\n"
        "li    t1, (1 << 11)\n"
        "or    t0, t0, t1\n"
        "csrw  mstatus, t0\n"
        "la    t0, 1f\n"
        "csrw  mepc, t0\n"
        "mret\n"
        "1:\n"
        "call  s_mode_sfence_exec\n"
        ::: "t0", "t1", "t2", "t3", "t4", "t5", "t6",
            "a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7", "ra", "memory"
    );

    __asm__ volatile("csrw satp, zero" ::: "memory");
    __asm__ volatile("sfence.vma zero, zero" ::: "memory");

    int ok = (rc_smc == 0) && (rc_amo == 0) && (g_err == 0u);
    puts_mmio("[LINUX-COH] smc_fencei="); putc_mmio(rc_smc == 0 ? '1' : '0');
    puts_mmio(" sfence_exec="); putc_mmio((g_err & 0x3u) == 0 ? '1' : '0');
    puts_mmio(" resv_trap_sret="); putc_mmio(((rc_amo == 0) && ((g_err & 0x4u) == 0)) ? '1' : '0');
    puts_mmio(" err="); put_hex32(g_err);
    puts_mmio(ok ? " pass=1\n" : " pass=0\n");
    return ok ? 0 : 1;
}
