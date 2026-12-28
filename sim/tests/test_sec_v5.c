/* ZynqOoO-LinuxSoC v5 Hardware Verification: Zkt, Spec-Alloc Gate, Zicfiss, Zicfilp */
#include <stdint.h>

#define MMIO_UART_TX  (*(volatile uint32_t *)0x10000000u)
#define MMIO_SIM_EXIT (*(volatile uint32_t *)0x10000004u)

static void putc_mmio(char c) { MMIO_UART_TX = (uint32_t)(unsigned char)c; }
static void puts_mmio(const char *s) { while (*s) putc_mmio(*s++); }
static void put_u32(uint32_t v) {
    char b[12]; int n = 0;
    if (!v) { putc_mmio('0'); return; }
    while (v) { b[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n--) putc_mmio(b[n]);
}
static void put_hex32(uint32_t v) {
    static const char H[16] = "0123456789abcdef";
    puts_mmio("0x");
    for (int i = 28; i >= 0; i -= 4) putc_mmio(H[(v >> i) & 0xFu]);
}

static inline uint32_t rdcyc(void) {
    uint32_t c; __asm__ volatile("rdcycle %0" : "=r"(c) :: "memory"); return c;
}
static inline void wr_seccfg(uint32_t v) { __asm__ volatile("csrw 0x800, %0" :: "r"(v) : "memory"); }
static inline uint32_t rd_secstat(void)  { uint32_t v; __asm__ volatile("csrr %0, 0x801" : "=r"(v)); return v; }
static inline uint32_t rd_secbad(void)   { uint32_t v; __asm__ volatile("csrr %0, 0x802" : "=r"(v)); return v; }
static inline uint32_t rd_secexp(void)   { uint32_t v; __asm__ volatile("csrr %0, 0x803" : "=r"(v)); return v; }

static volatile uint32_t g_trap_cnt = 0;
static volatile uint32_t g_last_cause = 0;
static volatile uint32_t g_last_status = 0;
static volatile uint32_t g_last_bad = 0;
static volatile uint32_t g_last_exp = 0;
static volatile uint32_t g_resume_pc = 0;
static volatile uint32_t g_umode_done = 0;
static volatile uint32_t g_target_hit = 0;

void __attribute__((used, noinline)) m_trap_c(uint32_t mcause, uint32_t mepc) {
    if (mcause == 8u) {
        /* U-mode ECALL: return to M-mode */
        g_umode_done = 1u;
        uint32_t ms;
        __asm__ volatile("csrr %0, mstatus" : "=r"(ms));
        ms |= (3u << 11);
        __asm__ volatile("csrw mstatus, %0" :: "r"(ms));
        __asm__ volatile("csrw mepc, %0" :: "r"(mepc + 4u));
        return;
    }
    g_trap_cnt++;
    g_last_cause  = mcause;
    g_last_status = rd_secstat();
    g_last_bad    = rd_secbad();
    g_last_exp    = rd_secexp();
    if (g_resume_pc) {
        uint32_t r = g_resume_pc;
        g_resume_pc = 0u;
        __asm__ volatile("csrw mepc, %0" :: "r"(r));
    } else {
        __asm__ volatile("csrw mepc, %0" :: "r"(mepc + 4u));
    }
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

/* 1. Zkt Constant-Time Division Timing Check */
static uint32_t __attribute__((noinline)) time_div(int32_t a, int32_t b) {
    uint32_t t0, t1;
    int32_t q;
    __asm__ volatile(
        "rdcycle %0\n"
        "div %2, %3, %4\n"
        "add zero, %2, zero\n"
        "rdcycle %1\n"
        : "=&r"(t0), "=&r"(t1), "=&r"(q)
        : "r"(a), "r"(b)
        : "memory"
    );
    (void)q;
    return t1 - t0;
}

/* 2. Speculative L1D Allocation Isolation Check */
static volatile uint8_t g_evict[32768] __attribute__((aligned(64)));
static volatile uint8_t g_probe[64 * 64] __attribute__((aligned(64)));
static volatile uint32_t g_limit_num[16] __attribute__((aligned(64)));
static volatile uint32_t g_limit_den[16] __attribute__((aligned(64)));
static volatile uint8_t g_data_tbl[64] __attribute__((aligned(64)));
static volatile uint32_t g_sink = 0;

static void __attribute__((noinline)) evict_l1d(void) {
    uint32_t acc = 0;
    for (uint32_t i = 0; i < sizeof(g_evict); i += 32u) acc += g_evict[i];
    g_sink ^= acc;
}

static void __attribute__((noinline)) guarded_read(uint32_t idx) {
    uint32_t lim = g_limit_num[0] / g_limit_den[0];
    if (idx < lim) {
        uint8_t v = g_data_tbl[idx];
        g_sink ^= g_probe[(uint32_t)v * 64u];
    }
}

static uint32_t __attribute__((noinline)) measure_probe_slot(uint32_t slot) {
    volatile uint8_t *p = &g_probe[slot * 64u];
    uint32_t t0, t1, val;
    __asm__ volatile(
        "rdcycle %0\n"
        "lbu %2, 0(%3)\n"
        "xor %2, %2, %2\n"
        "rdcycle %1\n"
        : "=&r"(t0), "=&r"(t1), "=&r"(val)
        : "r"(p)
        : "memory"
    );
    g_sink ^= val;
    return t1 - t0;
}

static uint32_t run_spec_alloc_probe(uint32_t fence_on, uint32_t target_slot, uint32_t *t_target, uint32_t *t_other) {
    wr_seccfg(fence_on ? 2u : 0u);
    g_limit_num[0] = 0x10000010u;
    g_limit_den[0] = 0x01000001u; /* 0x10000010 / 0x01000001 = 16 (35-cycle div window!) */
    for (uint32_t i = 0; i < 16u; i++) g_data_tbl[i] = (uint8_t)(i & 7u);
    g_data_tbl[40] = (uint8_t)target_slot;
    /* Train predictor taken on in-bounds indices */
    for (int r = 0; r < 24; r++) guarded_read((uint32_t)(r & 15));
    /* Evict g_probe from 16 KiB L1D, then warm g_data_tbl[40] & g_limit_den[0] (not g_probe!) */
    evict_l1d();
    uint32_t w = g_data_tbl[40] + g_limit_den[0];
    __asm__ volatile("" :: "r"(w) : "memory");
    /* Out-of-bounds call: branch waits ~50 cyc on L1D miss + div while OoO LSU reaches g_probe[target_slot*64] */
    guarded_read(40u);
    *t_target = measure_probe_slot(target_slot);
    *t_other  = measure_probe_slot((target_slot + 17u) & 63u);
    wr_seccfg(0u);
    return (*t_target + 8u < *t_other) ? 1u : 0u;
}

/* 3 & 4. U-Mode Zicfiss Shadow-Stack & Zicfilp Landing-Pad Helpers */
static uint32_t __attribute__((noinline)) leaf_ok(uint32_t x) { return x + 7u; }
static uint32_t __attribute__((noinline)) nested_ok(uint32_t x) { return leaf_ok(x * 3u) + 1u; }

void __attribute__((noinline, used)) alt_target(void) {
    g_target_hit = 1u;
}

/* Indirect call target WITH ratified Zicfilp lpad (auipc x0, 0) */
uint32_t __attribute__((noinline, naked)) lpad_valid_fn(uint32_t x) {
    __asm__ volatile(
        "auipc zero, 0\n"
        "addi a0, a0, 42\n"
        "ret\n"
    );
}

/* Indirect call target WITHOUT lpad (must trap when Zicfilp enabled) */
uint32_t __attribute__((noinline, naked)) lpad_missing_fn(uint32_t x) {
    __asm__ volatile(
        "addi a0, a0, 99\n"
        "ret\n"
    );
}

static volatile uint32_t g_u_res = 0;

void __attribute__((noinline, used)) umode_sec_suite(void) {
    uint32_t ok = 0u;

    /* 3a: Valid nested call/ret with Zicfiss enabled */
    wr_seccfg(4u);
    uint32_t r = nested_ok(5u);
    if (r == 23u && rd_secstat() == 0u) ok |= 1u;

    /* 3b: Mismatched return address with Zicfiss enabled -> must trap before alt_target runs */
    g_target_hit = 0u;
    g_trap_cnt = 0u;
    __asm__ volatile(
        "la t0, 2f\n"
        "sw t0, %0\n"
        "jal ra, 1f\n"
        "j 2f\n"
        "1:\n"
        "la ra, alt_target\n"
        "ret\n"
        "2:\n"
        : "=m"(g_resume_pc)
        :
        : "t0", "ra", "memory"
    );
    if (g_trap_cnt == 1u && g_last_cause == 2u && g_last_status == 1u &&
        g_target_hit == 0u && g_last_bad == (uint32_t)(uintptr_t)alt_target) {
        ok |= 2u;
    }

    /* 4a: Valid indirect call to lpad_valid_fn with Zicfilp enabled */
    wr_seccfg(8u);
    uint32_t (*volatile fp_ok)(uint32_t) = lpad_valid_fn;
    uint32_t r2 = fp_ok(10u);
    if (r2 == 52u && rd_secstat() == 1u) { /* secstatus still 1 until cleared */ }
    __asm__ volatile("csrw 0x801, zero" ::: "memory");
    r2 = fp_ok(10u);
    if (r2 == 52u && rd_secstat() == 0u) ok |= 4u;

    /* 4b: Indirect call to lpad_missing_fn with Zicfilp enabled -> must trap with status=2 */
    g_trap_cnt = 0u;
    uint32_t (*volatile fp_bad)(uint32_t) = lpad_missing_fn;
    __asm__ volatile(
        "la t0, 3f\n"
        "sw t0, %0\n"
        "mv t1, %1\n"
        "jalr ra, t1, 0\n"
        "3:\n"
        : "=m"(g_resume_pc)
        : "r"(fp_bad)
        : "t0", "t1", "ra", "a0", "memory"
    );
    if (g_trap_cnt == 1u && g_last_cause == 2u && g_last_status == 2u &&
        g_last_bad == (uint32_t)(uintptr_t)lpad_missing_fn) {
        ok |= 8u;
    }

    wr_seccfg(0u);
    g_u_res = ok;
    __asm__ volatile("ecall");
}

int main(void) {
    __asm__ volatile("csrw mtvec, %0" :: "r"((uintptr_t)m_trap_entry));

    /* Test 1: Zkt Constant-Time Division */
    wr_seccfg(0u);
    uint32_t d_off_big = time_div(0x7FFFFFFF, 3);
    uint32_t d_off_sml = time_div(10, 3);
    wr_seccfg(1u);
    uint32_t d_on_big  = time_div(0x7FFFFFFF, 3);
    uint32_t d_on_sml  = time_div(10, 3);
    uint32_t d_on_zero = time_div(10, 0);
    uint32_t d_on_ovf  = time_div((int32_t)0x80000000u, -1);
    wr_seccfg(0u);
    int zkt_ok = (d_off_big > d_off_sml + 12u) &&
                 (d_on_big == d_on_sml) && (d_on_big == d_on_zero) && (d_on_big == d_on_ovf);

    /* Test 2: Speculative L1D Allocation Fence */
    uint32_t t_hit_off, t_oth_off, t_hit_on, t_oth_on;
    uint32_t alloc_off = run_spec_alloc_probe(0u, 37u, &t_hit_off, &t_oth_off);
    uint32_t alloc_on  = run_spec_alloc_probe(1u, 45u, &t_hit_on,  &t_oth_on);
    int spec_ok = (alloc_off == 1u) && (alloc_on == 0u);

    /* Test 3 & 4: Drop to U-mode (MPP=00) to run Zicfiss + Zicfilp */
    __asm__ volatile(
        "csrr t0, mstatus\n"
        "li t1, ~(3 << 11)\n"
        "and t0, t0, t1\n"
        "csrw mstatus, t0\n"
        "la t0, 1f\n"
        "csrw mepc, t0\n"
        "mret\n"
        "1:\n"
        "call umode_sec_suite\n"
        ::: "t0", "t1", "t2", "t3", "t4", "t5", "t6",
            "a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7", "ra", "memory"
    );

    int cfi_ok = (g_umode_done == 1u) && (g_u_res == 0xFu);
    int all_ok = zkt_ok && spec_ok && cfi_ok;

    puts_mmio("[SEC-V5] Zkt: off(big="); put_u32(d_off_big); puts_mmio(",sml="); put_u32(d_off_sml);
    puts_mmio(") on(big="); put_u32(d_on_big); puts_mmio(",sml="); put_u32(d_on_sml);
    puts_mmio(",z="); put_u32(d_on_zero); puts_mmio(",ovf="); put_u32(d_on_ovf);
    puts_mmio(") ok="); putc_mmio(zkt_ok ? '1' : '0'); puts_mmio("\n");

    puts_mmio("[SEC-V5] SpecFence: off(tgt="); put_u32(t_hit_off); puts_mmio(",oth="); put_u32(t_oth_off);
    puts_mmio(",alloc="); putc_mmio(alloc_off ? '1' : '0');
    puts_mmio(") on(tgt="); put_u32(t_hit_on); puts_mmio(",oth="); put_u32(t_oth_on);
    puts_mmio(",alloc="); putc_mmio(alloc_on ? '1' : '0');
    puts_mmio(") ok="); putc_mmio(spec_ok ? '1' : '0'); puts_mmio("\n");

    puts_mmio("[SEC-V5] CFI(Zicfiss+Zicfilp): u_res="); put_hex32(g_u_res);
    puts_mmio(" last_st="); put_u32(g_last_status);
    puts_mmio(" bad="); put_hex32(g_last_bad);
    puts_mmio(" ok="); putc_mmio(cfi_ok ? '1' : '0'); puts_mmio("\n");

    puts_mmio(all_ok ? "[SEC-V5] ALL PASS\n" : "[SEC-V5] FAIL\n");
    return all_ok ? 0 : 1;
}
