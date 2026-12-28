// =============================================================================
// zynqooo_sbi.S — Minimal Standards-Compliant RISC-V SBI v0.2 + v0.1 Firmware
//   Entry: 0x8000_0000 (M-mode)
//   DTB  : 0x8010_0000 (passed in a1 to S-mode Linux)
//   Linux: 0x8040_0000 (RV32IMA Sv32 Image, entered via MRET with a0=0, a1=DTB)
//   CLINT: 0x0200_0000 (msip=+0x0, mtimecmp=+0x4000, mtime=+0xBFF8)
//   UART : 0x1000_0000 (+0x0 TX byte, +0x4 EXIT)
// =============================================================================
    .section .text.init, "ax"
    .globl _start
_start:
    // Clear BSS / setup M-mode stack in mscratch
    la      sp, _mstack_top
    csrw    mscratch, sp

    // Set M-mode trap handler (direct mode)
    la      t0, _mtrap
    csrw    mtvec, t0

    // Set CLINT mtimecmp = 0xFFFF_FFFF_FFFF_FFFF so no spurious MTIP at boot
    li      t0, 0x02004000
    li      t1, -1
    sw      t1, 4(t0)
    sw      t1, 0(t0)

    // Delegate exceptions to S-mode EXCEPT S-mode ECALL (bit 9) & M-mode ECALL (bit 11):
    // bits: 0(iam),1(iaf),2(ii),3(ebrk),4(lam),5(laf),6(sam),7(saf),8(uecall),12(ipf),13(lpf),15(spf) = 0xB1FF
    li      t0, 0x0000B1FF
    csrw    medeleg, t0

    // Delegate S-mode interrupts (SSIP=1, STIP=5, SEIP=9) = 0x222
    li      t0, 0x00000222
    csrw    mideleg, t0

    // Enable S-mode software & timer interrupts + M-mode timer interrupt in mie?
    // Keep MTIE=0 until Linux calls SBI set_timer; clear pending sip/mip bits.
    csrw    mie, zero
    csrw    mip, zero
    csrw    satp, zero
    sfence.vma zero, zero

    // Prepare MSTATUS: MPP = 01 (S-mode, bits 12:11 = 0x0800), MPIE = 0, MIE = 0
    li      t0, 0x00000800
    csrw    mstatus, t0

    // Unlock all 4 GiB for S/U-mode on PMP-enabled targets (QEMU) + enable CY/TM/IR counters (mcounteren/scounteren)
    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x1F
    csrw    pmpcfg0, t0
    li      t0, 7
    csrw    mcounteren, t0
    csrw    scounteren, t0

    // Print boot banner "SBI>" to UART 0x1000_0000 (byte store works on both ns16550a & LinuxSoC!)
    li      t2, 0x10000000
    li      t1, 'S'; sb t1, 0(t2)
    li      t1, 'B'; sb t1, 0(t2)
    li      t1, 'I'; sb t1, 0(t2)
    li      t1, '>'; sb t1, 0(t2)
    li      t1, '\n'; sb t1, 0(t2)

    // Jump to Linux Image at 0x8040_0000 (4 MiB aligned for RV32 Sv32 superpage!) with a0 = 0, a1 = DTB (0x8010_0000)
    li      t0, 0x80400000
    csrw    mepc, t0
    li      a0, 0
    li      a1, 0x80100000
    mret

// -----------------------------------------------------------------------------
// M-Mode Trap Handler (SBI ECALLs from S-mode + M-mode CLINT Timer Forwarding)
// -----------------------------------------------------------------------------
    .align 4
_mtrap:
    csrrw   sp, mscratch, sp
    addi    sp, sp, -64
    sw      t0,  0(sp)
    sw      t1,  4(sp)
    sw      t2,  8(sp)
    sw      t3, 12(sp)
    sw      a2, 16(sp)
    sw      a3, 20(sp)

    csrr    t0, mcause
    // Check M-mode Timer Interrupt (0x8000_0007)
    li      t1, 0x80000007
    beq     t0, t1, _handle_mtip

    // Check S-mode ECALL (9)
    li      t1, 9
    beq     t0, t1, _handle_sbi

    // Unexpected M-mode trap: print '!' + cause hex digit and exit(mcause)
    li      t2, 0x10000000
    li      t1, '!'
    sw      t1, 0(t2)
    sw      t0, 4(t2)
1:  j       1b

_handle_mtip:
    // Disable MTIE (bit 7 = 0x80) and assert STIP (bit 5 = 0x20) in mip
    li      t1, 0x80
    csrc    mie, t1
    li      t1, 0x20
    csrs    mip, t1
    j       _mret_exit

_handle_sbi:
    // Advance mepc past the 4-byte ecall instruction
    csrr    t0, mepc
    addi    t0, t0, 4
    csrw    mepc, t0

    // a7 = Extension ID (EID), a6 = Function ID (FID)
    // 1. Legacy Console Putchar (EID = 0x01)
    li      t1, 0x01
    beq     a7, t1, _sbi_putchar

    // 2. Legacy Console Getchar (EID = 0x02)
    li      t1, 0x02
    beq     a7, t1, _sbi_getchar

    // 3. Legacy Set Timer (EID = 0x00)
    beq     a7, zero, _sbi_set_timer

    // 4. Legacy Shutdown (EID = 0x08)
    li      t1, 0x08
    beq     a7, t1, _sbi_shutdown

    // 5. SBI v0.2 BASE Extension (EID = 0x10)
    li      t1, 0x10
    beq     a7, t1, _sbi_base

    // 6. SBI v0.2 TIME Extension (EID = 0x54494D45)
    li      t1, 0x54494D45
    beq     a7, t1, _sbi_set_timer

    // 7. SBI v0.3 SRST Extension (EID = 0x53525354)
    li      t1, 0x53525354
    beq     a7, t1, _sbi_shutdown

    // 8. RFENCE / IPI (single-hart UP -> trivial success!)
    li      t1, 0x52464E43
    beq     a7, t1, _sbi_rfence
    li      t1, 0x735049
    beq     a7, t1, _sbi_ok0

    // Unsupported extension -> SBI_ERR_NOT_SUPPORTED (-2)
    li      a0, -2
    li      a1, 0
    j       _mret_exit

_sbi_putchar:
    li      t2, 0x10000000
    sb      a0, 0(t2)
    li      a0, 0
    j       _mret_exit

_sbi_getchar:
    li      a0, -1
    j       _mret_exit

_sbi_set_timer:
    // RV32: 64-bit stime_value passed in {a1 (hi), a0 (lo)} — write hi=-1 first to avoid spurious MTIP!
    li      t2, 0x02004000
    li      t1, -1
    sw      t1, 4(t2)          // mtimecmp_hi = 0xFFFF_FFFF
    sw      a0, 0(t2)          // mtimecmp_lo
    sw      a1, 4(t2)          // mtimecmp_hi
    li      t1, 0x20
    csrc    mip, t1            // clear STIP
    li      t1, 0x80
    csrs    mie, t1            // re-enable MTIE
    li      a0, 0
    li      a1, 0
    j       _mret_exit

_sbi_rfence:
    fence.i
    sfence.vma zero, zero
_sbi_ok0:
    li      a0, 0
    li      a1, 0
    j       _mret_exit

_sbi_base:
    // FID 0: GET_SPEC_VERSION -> 0x00000002 (SBI v0.2)
    beq     a6, zero, _base_ver
    li      t1, 1
    beq     a6, t1, _base_impl_id
    li      t1, 2
    beq     a6, t1, _base_impl_ver
    li      t1, 3
    beq     a6, t1, _base_probe
    // FID 4/5/6: mvendorid, marchid, mimpid -> 0
    li      a0, 0
    li      a1, 0
    j       _mret_exit

_base_ver:
    li      a0, 0
    li      a1, 0x00000002
    j       _mret_exit
_base_impl_id:
    li      a0, 0
    li      a1, 0x5A594E51
    j       _mret_exit
_base_impl_ver:
    li      a0, 0
    li      a1, 1
    j       _mret_exit
_base_probe:
    // a0 = extension ID to probe
    li      t2, 1
    beq     a0, zero, _probe_yes
    li      t1, 0x01
    beq     a0, t1, _probe_yes
    li      t1, 0x02
    beq     a0, t1, _probe_yes
    li      t1, 0x08
    beq     a0, t1, _probe_yes
    li      t1, 0x10
    beq     a0, t1, _probe_yes
    li      t1, 0x54494D45
    beq     a0, t1, _probe_yes
    li      t1, 0x53525354
    beq     a0, t1, _probe_yes
    li      t1, 0x52464E43
    beq     a0, t1, _probe_yes
    li      a0, 0
    li      a1, 0
    j       _mret_exit
_probe_yes:
    li      a0, 0
    li      a1, 1
    j       _mret_exit

_sbi_shutdown:
    li      t2, 0x10000000
    sw      zero, 4(t2)
2:  j       2b

_mret_exit:
    lw      t0,  0(sp)
    lw      t1,  4(sp)
    lw      t2,  8(sp)
    lw      t3, 12(sp)
    lw      a2, 16(sp)
    lw      a3, 20(sp)
    addi    sp, sp, 64
    csrrw   sp, mscratch, sp
    mret

    .section .bss
    .align 4
_mstack:
    .space 4096
_mstack_top:
