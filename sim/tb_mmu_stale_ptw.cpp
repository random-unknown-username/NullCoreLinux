#include <cstdint>
#include <cstdio>
#include "Vmmu_sv32.h"
#include "verilated.h"

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vmmu_sv32* m = new Vmmu_sv32;

    auto reset = [&]() {
        m->clk = 0; m->rst_n = 0;
        m->satp = 0x80080780u;
        m->priv_mode = 1; m->mstatus_sum = 0; m->mstatus_mxr = 0; m->mstatus_mprv = 0; m->mstatus_mpp = 0;
        m->sfence_v = 0; m->sfence_va_valid = 0; m->sfence_asid_valid = 0; m->sfence_va = 0; m->sfence_asid = 0;
        m->i_req_v = 0; m->i_walk_cancel = 0; m->i_req_va = 0;
        m->d_req_v = 0; m->d_walk_cancel = 0; m->d_req_va = 0; m->d_req_we = 0;
        m->ptw_req_rdy = 1; m->ptw_rsp_v = 0; m->ptw_rsp_rdata = 0; m->ptw_rsp_err = 0;
        for (int i = 0; i < 4; i++) { m->clk = 0; m->eval(); m->clk = 1; m->eval(); }
        m->rst_n = 1;
        m->clk = 0; m->eval();
    };
    auto tick = [&]() {
        m->clk = 1; m->eval();
        m->clk = 0; m->eval();
    };

    int fails = 0;

    // TEST 1: I-side U->S priv change (exact live silicon handle_exception+0x0 race!)
    reset();
    m->priv_mode = 0; m->i_req_v = 1; m->i_req_va = 0xc026b000u; m->eval();
    tick(); tick(); // IDLE -> L1_REQ -> L1_WAIT
    m->priv_mode = 1; m->i_req_va = 0xc026bae8u;
    m->ptw_rsp_v = 1; m->ptw_rsp_rdata = (0x804u << 20) | 0xEB; m->eval();
    tick(); m->ptw_rsp_v = 0; m->eval();
    bool t1 = (m->i_rsp_v && m->i_rsp_fault);
    printf("[TEST 1 : I-side U->S priv change]                stale_fault=%d (expect 0)\n", t1);
    if (t1) fails++;

    // TEST 2a: D-side SUM 0->1 change
    reset();
    m->priv_mode = 1; m->mstatus_sum = 0; m->d_req_v = 1; m->d_req_va = 0x00033000u; m->eval();
    tick(); tick();
    m->mstatus_sum = 1; m->ptw_rsp_v = 1; m->ptw_rsp_rdata = (0x810u << 20) | 0xDB; m->eval();
    tick(); m->ptw_rsp_v = 0; m->eval();
    bool t2a = (m->d_rsp_v && m->d_rsp_fault);
    printf("[TEST 2a: D-side SUM 0->1 change]                 stale_fault=%d (expect 0)\n", t2a);
    if (t2a) fails++;

    // TEST 2b: D-side U->S priv change
    reset();
    m->priv_mode = 0; m->d_req_v = 1; m->d_req_va = 0xc026b000u; m->eval();
    tick(); tick();
    m->priv_mode = 1; m->ptw_rsp_v = 1; m->ptw_rsp_rdata = (0x804u << 20) | 0xEB; m->eval();
    tick(); m->ptw_rsp_v = 0; m->eval();
    bool t2b = (m->d_rsp_v && m->d_rsp_fault);
    printf("[TEST 2b: D-side U->S priv change]                stale_fault=%d (expect 0)\n", t2b);
    if (t2b) fails++;

    // TEST 2c: D-side MXR 0->1 change on X-only page
    reset();
    m->priv_mode = 1; m->mstatus_mxr = 0; m->d_req_v = 1; m->d_req_va = 0xc0300000u; m->eval();
    tick(); tick();
    m->mstatus_mxr = 1; m->ptw_rsp_v = 1; m->ptw_rsp_rdata = (0x805u << 20) | 0xC9; // V=1,X=1,R=0,W=0,A=1,D=1
    m->eval(); tick(); m->ptw_rsp_v = 0; m->eval();
    bool t2c = (m->d_rsp_v && m->d_rsp_fault);
    printf("[TEST 2c: D-side MXR 0->1 change]                 stale_fault=%d (expect 0)\n", t2c);
    if (t2c) fails++;

    // TEST 3a: I-side redirect cancel (i_walk_cancel=1) with UNCHANGED priv (S->S)
    reset();
    m->priv_mode = 1; m->i_req_v = 1; m->i_req_va = 0xc0500000u; m->eval();
    tick(); tick();
    m->i_walk_cancel = 1; m->eval(); tick(); m->i_walk_cancel = 0;
    m->ptw_rsp_v = 1; m->ptw_rsp_rdata = 0x0; m->eval(); tick(); m->ptw_rsp_v = 0; m->eval();
    bool t3a = (m->i_rsp_v && m->i_rsp_fault);
    printf("[TEST 3a: I-side redirect cancel (same priv)]     stale_fault=%d (expect 0)\n", t3a);
    if (t3a) fails++;

    // TEST 3b: SATP PPN change with UNCHANGED priv & SAME ASID (I-side)
    reset();
    m->priv_mode = 1; m->satp = 0x80080780u; m->i_req_v = 1; m->i_req_va = 0xc0600000u; m->eval();
    tick(); tick();
    m->satp = 0x80080900u; m->ptw_rsp_v = 1; m->ptw_rsp_rdata = 0x0; m->eval();
    tick(); m->ptw_rsp_v = 0; m->eval();
    bool t3b = (m->i_rsp_v && m->i_rsp_fault);
    printf("[TEST 3b: SATP PPN change (same priv/ASID)]       stale_fault=%d (expect 0)\n", t3b);
    if (t3b) fails++;

    // TEST 3c: SFENCE.VMA during PTW_L1_WAIT with UNCHANGED priv
    reset();
    m->priv_mode = 1; m->i_req_v = 1; m->i_req_va = 0xc0700000u; m->eval();
    tick(); tick();
    m->sfence_v = 1; m->eval(); tick(); m->sfence_v = 0;
    m->ptw_rsp_v = 1; m->ptw_rsp_rdata = 0x0; m->eval(); tick(); m->ptw_rsp_v = 0; m->eval();
    bool t3c = (m->i_rsp_v && m->i_rsp_fault);
    printf("[TEST 3c: SFENCE.VMA during walk (same priv)]     stale_fault=%d (expect 0)\n", t3c);
    if (t3c) fails++;

    // TEST 3d: SATP PPN change on PTW_FAULT_RSP cycle (D-side)
    reset();
    m->priv_mode = 1; m->satp = 0x80080780u; m->d_req_v = 1; m->d_req_va = 0xc0800000u; m->eval();
    tick(); tick();
    m->ptw_rsp_v = 1; m->ptw_rsp_rdata = 0x0; m->eval(); tick(); // enters PTW_FAULT_RSP
    m->ptw_rsp_v = 0; m->satp = 0x80080900u; m->eval();
    bool t3d = (m->d_rsp_v && m->d_rsp_fault);
    printf("[TEST 3d: SATP PPN change on PTW_FAULT_RSP]       stale_fault=%d (expect 0)\n", t3d);
    if (t3d) fails++;

    // TEST 3e: SATP PPN change during PTW_L0_WAIT with VALID old PTE -> must NOT pollute TLB!
    reset();
    m->priv_mode = 1; m->satp = 0x80080780u; m->d_req_v = 1; m->d_req_va = 0xc0901000u; m->eval();
    tick(); tick(); // -> L1_WAIT
    m->ptw_rsp_v = 1; m->ptw_rsp_rdata = (0x80790u << 10) | 0x01; m->eval(); tick(); // non-leaf -> L0_REQ
    m->ptw_rsp_v = 0; tick(); // L0_REQ -> L0_WAIT
    m->satp = 0x80080900u; // SATP PPN changes before L0 leaf arrives!
    m->ptw_rsp_v = 1; m->ptw_rsp_rdata = (0x81234u << 10) | 0xCF; m->eval(); tick(); // valid leaf for OLD satp!
    m->ptw_rsp_v = 0; m->eval();
    bool t3e_polluted = (m->d_rsp_v && !m->d_rsp_fault); // should NOT hit TLB under new SATP!
    printf("[TEST 3e: SATP PPN change prevents stale TLB fill] polluted=%d    (expect 0)\n", t3e_polluted);
    if (t3e_polluted) fails++;

    // TEST 3f: D-side d_walk_cancel with UNCHANGED priv
    reset();
    m->priv_mode = 1; m->d_req_v = 1; m->d_req_va = 0xc0a00000u; m->eval();
    tick(); tick();
    m->d_walk_cancel = 1; m->eval(); tick(); m->d_walk_cancel = 0;
    m->ptw_rsp_v = 1; m->ptw_rsp_rdata = 0x0; m->eval(); tick(); m->ptw_rsp_v = 0; m->eval();
    bool t3f = (m->d_rsp_v && m->d_rsp_fault);
    printf("[TEST 3f: D-side walk cancel (same priv)]         stale_fault=%d (expect 0)\n", t3f);
    if (t3f) fails++;

    // TEST 3g: SFENCE.VMA while stuck in PTW_L1_REQ (ptw_req_rdy=0) -> aborts cleanly to IDLE!
    reset();
    m->priv_mode = 1; m->ptw_req_rdy = 0; m->i_req_v = 1; m->i_req_va = 0xc0b00000u; m->eval();
    tick(); // IDLE -> L1_REQ
    m->sfence_v = 1; m->eval(); tick(); // L1_REQ sees abort -> returns to IDLE!
    m->sfence_v = 0; m->i_req_v = 0; m->eval();
    bool t3g_still_req = m->ptw_req_v;
    printf("[TEST 3g: SFENCE during PTW_L1_REQ -> IDLE]       still_req=%d   (expect 0)\n", t3g_still_req);
    if (t3g_still_req) fails++;

    // TEST 4: Sanity — valid genuine fault (matching priv/SATP/no cancel) STILL delivered!
    reset();
    m->priv_mode = 1; m->i_req_v = 1; m->i_req_va = 0xc0c00000u; m->eval();
    tick(); tick();
    m->ptw_rsp_v = 1; m->ptw_rsp_rdata = 0x0; m->eval(); tick();
    m->ptw_rsp_v = 0; m->eval();
    bool t4_ok = (m->i_rsp_v && m->i_rsp_fault && m->i_rsp_cause == 12);
    printf("[TEST 4 : Genuine fault still delivered]          ok=%d          (expect 1)\n", t4_ok);
    if (!t4_ok) fails++;

    printf("ALL 10 STALE-PTW & GENUINE-FAULT CHECKS: fails=%d (%s)\n", fails, fails ? "FAIL" : "PASS");
    delete m;
    return fails ? 1 : 0;
}
