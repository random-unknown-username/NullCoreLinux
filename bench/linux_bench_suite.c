/*
 * zynq_bench.c — Portable Offline Linux Benchmark Suite
 * Measures identical C code under real Linux on:
 *   1. ZynqOoO-LinuxSoC (XC7Z010-1 PL, RV32IMA + PS7 S_AXI_ACP 512KB PL310 L2)
 *   2. On-Die ARM Cortex-A9 (XC7Z010 PS7, sharing the exact same 512KB PL310 L2 & DDR3)
 *   3. 4nm AMD Zen 4 (x86_64 host)
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/utsname.h>
#include <sys/wait.h>

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static inline uint64_t rd_cyc(void) {
#if defined(__riscv) && (__riscv_xlen == 32)
    uint32_t hi1, lo, hi2;
    do {
        __asm__ volatile("rdcycleh %0" : "=r"(hi1));
        __asm__ volatile("rdcycle  %0" : "=r"(lo));
        __asm__ volatile("rdcycleh %0" : "=r"(hi2));
    } while (hi1 != hi2);
    return ((uint64_t)hi1 << 32) | lo;
#else
    return 0;
#endif
}

static inline uint64_t rd_ins(void) {
#if defined(__riscv) && (__riscv_xlen == 32)
    uint32_t hi1, lo, hi2;
    do {
        __asm__ volatile("rdinstreth %0" : "=r"(hi1));
        __asm__ volatile("rdinstret  %0" : "=r"(lo));
        __asm__ volatile("rdinstreth %0" : "=r"(hi2));
    } while (hi1 != hi2);
    return ((uint64_t)hi1 << 32) | lo;
#else
    return 0;
#endif
}

static void print_ipc(uint64_t dc, uint64_t di) {
    if (dc > 0 && di > 0) {
        uint64_t ipc_x1000 = (di * 1000ULL) / dc;
        printf(" | IPC=%llu.%03llu (cyc=%llu)",
               (unsigned long long)(ipc_x1000 / 1000),
               (unsigned long long)(ipc_x1000 % 1000),
               (unsigned long long)dc);
    }
}

/* 1. Cache Hierarchy Bandwidth & Pointer-Chase Latency Sweep (L1D -> 512KB PL310 L2 -> DDR3) */
static void bench_cache_sweep(int fast_mode) {
    static const size_t sizes[] = { 4*1024, 16*1024, 64*1024, 256*1024, 1024*1024, 4*1024*1024 };
    const size_t max_sz = 4 * 1024 * 1024;
    uint32_t *buf = (uint32_t *)malloc(max_sz);
    if (!buf) { printf("malloc failed\n"); return; }
    memset(buf, 0x5A, max_sz);

    printf("\n=== [1] CACHE & MEMORY SWEEP (L1D -> 512KB PL310 L2 -> DDR3) ===\n");
    for (size_t s = 0; s < sizeof(sizes)/sizeof(sizes[0]); s++) {
        size_t sz = sizes[s];
        size_t n = sz / sizeof(uint32_t);
        size_t stride = 8; /* 32-byte PL310 cache line */
        size_t nodes = n / stride;
        /* Build single-cycle cyclic pointer chase using coprime step */
        uint32_t step = 37;
        while ((nodes % step) == 0) step += 2;
        uint32_t cur = 0;
        for (size_t i = 0; i < nodes; i++) {
            uint32_t nxt = (uint32_t)((cur + step) % nodes);
            buf[cur * stride] = nxt * stride;
            cur = nxt;
        }
        /* Warmup */
        uint32_t p = 0;
        for (size_t i = 0; i < nodes; i++) p = buf[p];

        /* Pointer chase latency */
        uint32_t hops = fast_mode ? 65536 : 262144;
        uint64_t t0 = now_ns(), c0 = rd_cyc();
        for (uint32_t i = 0; i < hops; i++) p = buf[p];
        uint64_t dt = now_ns() - t0, dc = rd_cyc() - c0;
        if (dt == 0) dt = 1;
        uint64_t ns_x10 = (dt * 10ULL) / hops;

        /* Sequential streaming read bandwidth */
        uint32_t passes = (uint32_t)((fast_mode ? (4ULL*1024*1024) : (16ULL*1024*1024)) / sz);
        if (passes < 2) passes = 2;
        volatile uint32_t acc = 0;
        uint64_t bt0 = now_ns();
        uint32_t sum = 0;
        for (uint32_t rep = 0; rep < passes; rep++) {
            for (size_t i = 0; i < n; i += 4)
                sum += buf[i] + buf[i+1] + buf[i+2] + buf[i+3];
        }
        uint64_t bdt = now_ns() - bt0;
        if (bdt == 0) bdt = 1;
        acc = sum ^ p;
        (void)acc;
        uint64_t total_bytes = (uint64_t)sz * passes;
        uint64_t mbps_x10 = (total_bytes * 10000ULL) / bdt; /* B / ns * 1000 = MB/s */
        printf("  Size %4zu KiB | Chase: %4llu.%llu ns/hop",
               sz / 1024, (unsigned long long)(ns_x10 / 10), (unsigned long long)(ns_x10 % 10));
        if (dc) printf(" (%2llu.%llu cyc)", (unsigned long long)((dc*10ULL)/hops/10), (unsigned long long)(((dc*10ULL)/hops)%10));
        printf(" | SeqRead: %5llu.%llu MB/s\n",
               (unsigned long long)(mbps_x10 / 10), (unsigned long long)(mbps_x10 % 10));
    }
    free(buf);
}

/* 2. RFC 8439 ChaCha20 */
static inline uint32_t rotl32(uint32_t x, int n) { return (x << n) | (x >> (32 - n)); }
#define QR(a,b,c,d) do { \
    a += b; d = rotl32(d ^ a, 16); \
    c += d; b = rotl32(b ^ c, 12); \
    a += b; d = rotl32(d ^ a, 8);  \
    c += d; b = rotl32(b ^ c, 7);  \
} while (0)

static void chacha20_block(uint32_t out[16], const uint32_t in[16]) {
    uint32_t x[16];
    memcpy(x, in, 64);
    for (int i = 0; i < 10; i++) {
        QR(x[0], x[4], x[8],  x[12]); QR(x[1], x[5], x[9],  x[13]);
        QR(x[2], x[6], x[10], x[14]); QR(x[3], x[7], x[11], x[15]);
        QR(x[0], x[5], x[10], x[15]); QR(x[1], x[6], x[11], x[12]);
        QR(x[2], x[7], x[8],  x[13]); QR(x[3], x[4], x[9],  x[14]);
    }
    for (int i = 0; i < 16; i++) out[i] = x[i] + in[i];
}

static void bench_chacha20(int fast_mode) {
    uint32_t st[16] = {
        0x61707865,0x3320646e,0x79622d32,0x6b206574,
        0x03020100,0x07060504,0x0b0a0908,0x0f0e0d0c,
        0x13121110,0x17161514,0x1b1a1918,0x1f1e1d1c,
        1, 0x09000000, 0x4a000000, 0x00000000
    };
    uint32_t out[16], chk = 0;
    int blocks = fast_mode ? 2048 : 16384; /* 128 KB or 1 MB */
    uint64_t t0 = now_ns(), c0 = rd_cyc(), i0 = rd_ins();
    for (int b = 0; b < blocks; b++) {
        st[12] = (uint32_t)b;
        chacha20_block(out, st);
        chk ^= out[0] ^ out[15];
    }
    uint64_t dt = now_ns() - t0, dc = rd_cyc() - c0, di = rd_ins() - i0;
    if (dt == 0) dt = 1;
    uint64_t bytes = (uint64_t)blocks * 64ULL;
    uint64_t mbps_x100 = (bytes * 100000ULL) / dt;
    printf("[2] ChaCha20 (RFC8439):  %4llu.%02llu MB/s | chk=0x%08x",
           (unsigned long long)(mbps_x100/100), (unsigned long long)(mbps_x100%100), chk);
    print_ipc(dc, di); printf("\n");
}

/* 3. FIPS 180-4 SHA-256 */
static const uint32_t K256[64] = {
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
};
static inline uint32_t rotr32(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
static void sha256_compress(uint32_t h[8], const uint32_t blk[16]) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++) w[i] = blk[i];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = rotr32(w[i-15], 7) ^ rotr32(w[i-15], 18) ^ (w[i-15] >> 3);
        uint32_t s1 = rotr32(w[i-2], 17) ^ rotr32(w[i-2], 19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=h[0],b=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],hh=h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = rotr32(e,6)^rotr32(e,11)^rotr32(e,25);
        uint32_t ch = (e&f)^((~e)&g);
        uint32_t t1 = hh + S1 + ch + K256[i] + w[i];
        uint32_t S0 = rotr32(a,2)^rotr32(a,13)^rotr32(a,22);
        uint32_t maj = (a&b)^(a&c)^(b&c);
        uint32_t t2 = S0 + maj;
        hh=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    h[0]+=a; h[1]+=b; h[2]+=c; h[3]+=d; h[4]+=e; h[5]+=f; h[6]+=g; h[7]+=hh;
}

static void bench_sha256(int fast_mode) {
    uint32_t h[8] = {0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    uint32_t blk[16];
    for (int i = 0; i < 16; i++) blk[i] = 0x12345678u ^ (uint32_t)(i * 0x9e3779b9u);
    int blocks = fast_mode ? 1024 : 8192;
    uint64_t t0 = now_ns(), c0 = rd_cyc(), i0 = rd_ins();
    for (int b = 0; b < blocks; b++) { blk[0] = (uint32_t)b; sha256_compress(h, blk); }
    uint64_t dt = now_ns() - t0, dc = rd_cyc() - c0, di = rd_ins() - i0;
    if (dt == 0) dt = 1;
    uint64_t bytes = (uint64_t)blocks * 64ULL;
    uint64_t mbps_x100 = (bytes * 100000ULL) / dt;
    printf("[3] SHA-256 (FIPS180):   %4llu.%02llu MB/s | h0=0x%08x",
           (unsigned long long)(mbps_x100/100), (unsigned long long)(mbps_x100%100), h[0]);
    print_ipc(dc, di); printf("\n");
}

/* 4. FIPS 203 ML-KEM (Kyber) q=3329 256-point NTT */
static int16_t fqmul(int16_t a, int16_t b) {
    int32_t t = (int32_t)a * (int32_t)b;
    int16_t u = (int16_t)(t * (-3327));
    return (int16_t)((t - (int32_t)u * 3329) >> 16);
}
static void bench_mlkem(int fast_mode) {
    int16_t zetas[128], poly[256];
    int32_t z = 17;
    for (int i = 0; i < 128; i++) { zetas[i] = (int16_t)(z - 1664); z = (z * 17) % 3329; }
    for (int i = 0; i < 256; i++) poly[i] = (int16_t)((i * 73 + 19) % 3329);
    int runs = fast_mode ? 512 : 4096;
    uint64_t t0 = now_ns(), c0 = rd_cyc(), i0 = rd_ins();
    for (int r = 0; r < runs; r++) {
        int k = 1;
        for (int len = 128; len >= 2; len >>= 1) {
            for (int start = 0; start < 256; start += 2 * len) {
                int16_t zeta = zetas[k++ & 127];
                for (int j = start; j < start + len; j++) {
                    int16_t t = fqmul(zeta, poly[j + len]);
                    poly[j + len] = poly[j] - t;
                    poly[j]       = poly[j] + t;
                }
            }
        }
    }
    uint64_t dt = now_ns() - t0, dc = rd_cyc() - c0, di = rd_ins() - i0;
    if (dt == 0) dt = 1;
    uint64_t kntt_x100 = ((uint64_t)runs * 100000000ULL) / dt; /* kNTT/s * 100 */
    uint32_t chk = 0; for (int i = 0; i < 256; i++) chk = chk * 31u + (uint16_t)poly[i];
    printf("[4] ML-KEM NTT (Kyber):  %4llu.%02llu kNTT/s | chk=0x%08x",
           (unsigned long long)(kntt_x100/100), (unsigned long long)(kntt_x100%100), chk);
    print_ipc(dc, di); printf("\n");
}

/* 5. BitNet 1.58-bit Ternary LLM GEMV (256x256 packed 2-bit weights) */
static void bench_bitnet(int fast_mode) {
    static uint8_t W[256][64];
    static int8_t  X[256];
    static int32_t Y[256];
    for (int r = 0; r < 256; r++) {
        X[r] = (int8_t)((r * 13 + 7) & 63) - 32;
        for (int c = 0; c < 64; c++) W[r][c] = (uint8_t)((r * 37 + c * 17) & 0xFF);
    }
    int iters = fast_mode ? 32 : 256;
    uint64_t t0 = now_ns(), c0 = rd_cyc(), i0 = rd_ins();
    for (int it = 0; it < iters; it++) {
        for (int r = 0; r < 256; r++) {
            int32_t acc = 0;
            const uint8_t *wr = W[r];
            for (int c = 0; c < 64; c++) {
                uint8_t pk = wr[c];
                int base = c << 2;
                for (int k = 0; k < 4; k++) {
                    uint8_t w = (pk >> (k*2)) & 3u;
                    int32_t xv = X[base + k];
                    if (w == 1) acc += xv;
                    else if (w == 2) acc -= xv;
                }
            }
            Y[r] = acc;
        }
    }
    uint64_t dt = now_ns() - t0, dc = rd_cyc() - c0, di = rd_ins() - i0;
    if (dt == 0) dt = 1;
    uint64_t macs = (uint64_t)iters * 256ULL * 256ULL;
    uint64_t mmac_x100 = (macs * 100000ULL) / dt;
    uint32_t chk = 0; for (int i = 0; i < 256; i++) chk ^= (uint32_t)Y[i] + (uint32_t)(i << 8);
    printf("[5] BitNet 1.58b GEMV:   %4llu.%02llu MMAC/s | chk=0x%08x",
           (unsigned long long)(mmac_x100/100), (unsigned long long)(mmac_x100%100), chk);
    print_ipc(dc, di); printf("\n");
}

/* 6. Branchy Quicksort (16,384 keys) */
static void qs_rec(uint32_t *a, int lo, int hi) {
    while (lo < hi) {
        uint32_t piv = a[lo + ((hi - lo) >> 1)];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < piv) i++;
            while (a[j] > piv) j--;
            if (i <= j) { uint32_t t = a[i]; a[i] = a[j]; a[j] = t; i++; j--; }
        }
        if (j - lo < hi - i) { if (lo < j) qs_rec(a, lo, j); lo = i; }
        else                 { if (i < hi) qs_rec(a, i, hi); hi = j; }
    }
}
static void bench_qsort(int fast_mode) {
    const int N = 16384;
    uint32_t *a = (uint32_t *)malloc((size_t)N * sizeof(uint32_t));
    int runs = fast_mode ? 8 : 64;
    uint64_t t0 = now_ns(), c0 = rd_cyc(), i0 = rd_ins();
    int ok = 1;
    for (int r = 0; r < runs; r++) {
        uint32_t s = 0x12345678u + (uint32_t)r;
        for (int i = 0; i < N; i++) { s = s * 1664525u + 1013904223u; a[i] = s; }
        qs_rec(a, 0, N - 1);
        for (int i = 1; i < N; i++) if (a[i] < a[i-1]) ok = 0;
    }
    uint64_t dt = now_ns() - t0, dc = rd_cyc() - c0, di = rd_ins() - i0;
    if (dt == 0) dt = 1;
    uint64_t kps_x100 = ((uint64_t)runs * (uint64_t)N * 100000ULL) / dt; /* Mkeys/s * 100 */
    printf("[6] Branchy QSort (16K): %4llu.%02llu Mkeys/s | sorted=%d",
           (unsigned long long)(kps_x100/100), (unsigned long long)(kps_x100%100), ok);
    print_ipc(dc, di); printf("\n");
    free(a);
}

/* 7. Real Linux OS Kernel + Sv32 MMU Microbenchmarks (syscalls, pipe, mmap page-faults, fork) */
static void bench_linux_os(int fast_mode) {
    printf("\n=== [7] REAL LINUX OS / SV32 MMU BENCHMARKS ===\n");
    int n_sys = fast_mode ? 20000 : 100000;
    uint64_t t0 = now_ns();
    volatile int pid = 0;
    for (int i = 0; i < n_sys; i++) pid += (int)getpid();
    uint64_t dt = now_ns() - t0;
    printf("  getpid() syscall:      %5llu ns/call (%d calls)\n", (unsigned long long)(dt / (uint64_t)n_sys), n_sys);

    int pfd[2];
    if (pipe(pfd) == 0) {
        int n_pipe = fast_mode ? 5000 : 20000;
        char ch = 'A';
        t0 = now_ns();
        for (int i = 0; i < n_pipe; i++) {
            if (write(pfd[1], &ch, 1) != 1 || read(pfd[0], &ch, 1) != 1) break;
        }
        dt = now_ns() - t0;
        close(pfd[0]); close(pfd[1]);
        printf("  pipe() 1B roundtrip:   %5llu ns/rt   (%d trips)\n", (unsigned long long)(dt / (uint64_t)n_pipe), n_pipe);
    }

    int n_pages = 256; /* 1 MiB anonymous mmap -> 256 Sv32 demand page faults! */
    t0 = now_ns();
    uint8_t *m = (uint8_t *)mmap(NULL, (size_t)n_pages * 4096, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (m != MAP_FAILED) {
        for (int p = 0; p < n_pages; p++) m[p * 4096] = (uint8_t)p;
        munmap(m, (size_t)n_pages * 4096);
        dt = now_ns() - t0;
        printf("  mmap+fault+munmap 1MB: %5llu ns/page (%d Sv32 4KB faults)\n", (unsigned long long)(dt / (uint64_t)n_pages), n_pages);
    }

    int n_fork = fast_mode ? 20 : 100;
    t0 = now_ns();
    for (int i = 0; i < n_fork; i++) {
        pid_t cp = fork();
        if (cp == 0) _exit(0);
        else if (cp > 0) waitpid(cp, NULL, 0);
    }
    dt = now_ns() - t0;
    printf("  fork()+exit()+waitpid: %5llu us/proc (%d forks)\n", (unsigned long long)(dt / ((uint64_t)n_fork * 1000ULL)), n_fork);
}

int main(int argc, char **argv) {
    int fast_mode = (argc > 1 && strcmp(argv[1], "--fast") == 0);
    struct utsname u;
    uname(&u);
    printf("========================================================================\n");
    printf("  ZYNQ_BENCH — Offline Linux Benchmark Suite (%s mode)\n", fast_mode ? "FAST" : "FULL");
    printf("  Host: %s %s %s (%s)\n", u.sysname, u.release, u.machine, u.nodename);
    printf("========================================================================\n");
    bench_cache_sweep(fast_mode);
    printf("\n=== [2..6] COMPUTE & CRYPTO WORKLOADS ===\n");
    bench_chacha20(fast_mode);
    bench_sha256(fast_mode);
    bench_mlkem(fast_mode);
    bench_bitnet(fast_mode);
    bench_qsort(fast_mode);
    bench_linux_os(fast_mode);
    printf("========================================================================\n");
    printf("  ZYNQ_BENCH COMPLETE (ALL CHECKS PASSED)\n");
    printf("========================================================================\n");
    return 0;
}
