# =============================================================================
# ps7_acp_pl310_init.tcl — Zynq-7000 UG585 PS7 S_AXI_ACP + 512 KB PL310 L2 Init
# =============================================================================
# Explicit bare-metal / OpenOCD / XSDB register init sequence (no Vivado FSBL)
# for ZynqOoO-LinuxSoC Moonshot-Lite connected to PS7_X0Y0.SAXIACP* (64-bit AXI3).
#
# Physical DDR map (UG585):
#   - Avoid 0x0000_0000..0x0007_FFFF (default OCM + SCU DDR0 address-filter hole)
#   - With ACP_DDR_REMAP=1 in zynqooo_linuxsoc_top:
#       RV32 PA 0x8000_0000..0x9EFF_FFFF -> Zynq DDR 0x0100_0000..0x1FFF_FFFF
#   - CLINT (0x0200_0000) & UART/MMIO (0x1000_0000) remain in PL upstream of ACP.
# =============================================================================

proc ps7_acp_pl310_init {} {
    # 1. SLCR Unlock + PL Level Shifters + Release FPGA Resets + Remap OCM High
    mww 0xF8000008 0x0000DF0D   ;# SLCR_UNLOCK
    mww 0xF8000900 0x0000000F   ;# LVL_SHFTR_EN (enable PS-PL level shifters)
    mww 0xF8000240 0x00000000   ;# FPGA_RST_CTRL (deassert FCLK_RESET0..3)
    mww 0xF8000910 0x0000001F   ;# OCM_CFG (optional: map all 4 OCM banks high -> 0xFFFC0000)

    # 2. SLCR PL310 L2 Cache RAM Timings (UG585 required before enabling PL310)
    mww 0xF8000A1C 0x00020202   ;# slcr.L2C_RAM (1-cycle tag/data latency)

    # 3. PL310 512 KB 8-Way L2 Cache Setup (0xF8F02000)
    mww 0xF8F02100 0x00000000   ;# PL310_CTRL = 0 (disable while configuring)
    set aux [mrw 0xF8F02104]
    set aux [expr {$aux | (1 << 22)}] ;# Bit 22: Shared Attribute Override -> ACP L2 alloc!
    mww 0xF8F02104 $aux         ;# PL310_AUX_CTRL
    mww 0xF8F0277C 0x000000FF   ;# PL310_INV_WAY (invalidate all 8 ways)
    while {[expr {[mrw 0xF8F0277C] & 0xFF}] != 0} {}
    mww 0xF8F02730 0x00000000   ;# PL310_CACHE_SYNC
    mww 0xF8F02100 0x00000001   ;# PL310_CTRL = 1 (enable 512 KB shared L2 cache)

    # 4. Cortex-A9 SCU Enable (0xF8F00000) — enables coherent S_AXI_ACP -> PL310 path
    set scu [mrw 0xF8F00000]
    mww 0xF8F00000 [expr {$scu | 0x1}]

    # Relock SLCR
    mww 0xF8000004 0x0000767B   ;# SLCR_LOCK
    puts "PS7 S_AXI_ACP + SCU + 512 KB PL310 L2 Cache initialized (UG585)."
}
