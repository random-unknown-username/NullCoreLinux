// ============================================================================
// zynqooo_linuxsoc_top.v — ZynqOoO-LinuxSoC "2-Wide Moonshot-Lite" Top
// ============================================================================
// Two-wide RV32IMA core with Sv32 and synchronous 1x/2x clocks.
// The physical register file uses prf_2x_6r3w. The board enables DDR remapping.
//   - 64-Bit PS7.S_AXI_ACP AXI3-Ready Master (Shared 512 KB 8-Way PL310 L2 Cache!):
//       * Set USE_ACP_L2=1 (default): drives ARCACHE/AWCACHE=4'b1111 (WB R/W-alloc),
//         ARUSER/AWUSER=5'b00001 (SCU coherent + PL310 allocate), WID==AWID,
//         3-bit IDs in [2:0] (I$=0, D$ MSHR=4..5), 32B-aligned 4x64b bursts (LEN=3, SIZE=3).
//       * Live Zynq-7000 PS7 Board-Top Hookup (PS7_X0Y0.SAXIACP*):
//           SAXIACPARID[2:0] <= m_axi_arid[2:0], SAXIACPARLEN[3:0] <= m_axi_arlen[3:0],
//           SAXIACPARSIZE[1:0] <= m_axi_arsize[1:0], SAXIACPAWID[2:0] <= m_axi_awid[2:0],
//           SAXIACPWID[2:0] <= m_axi_wid[2:0], SAXIACPAWLEN[3:0] <= m_axi_awlen[3:0],
//           SAXIACPAWSIZE[1:0] <= m_axi_awsize[1:0], SAXIACPARCACHE <= m_axi_arcache,
//           SAXIACPAWCACHE <= m_axi_awcache, SAXIACPARUSER <= m_axi_aruser, SAXIACPAWUSER <= m_axi_awuser.
//       * UG585 Physical Memory Map & IOP Isolation:
//           - CLINT (0x0200_0000) & UART/MMIO (0x1000_0000) stay in PL upstream of S_AXI_ACP.
//           - Set ACP_DDR_REMAP=1 on live Zynq silicon to map RV32 0x8000_0000..0x9EFF_FFFF
//             -> Zynq DDR 0x0100_0000..0x1FFF_FFFF (avoids 0x0000_0000..0x0007_FFFF OCM/SCU
//             filter hole and 0x8000_0000 M_AXI_GP1!).
//           - L1D dirty writebacks always emit full 32B lines (WSTRB=8'hFF x 4 beats, locked WID).
//       * Required UG585 SLCR + PL310 + SCU Init Sequence (No Vivado FSBL — see scripts/ps7_acp_pl310_init.tcl):
//           1. SLCR_UNLOCK  (0xF800_0008) = 0xDF0D
//              LVL_SHFTR_EN (0xF800_0900) = 0x0000_000F; FPGA_RST_CTRL(0xF800_0240) = 0x0;
//              OCM_CFG      (0xF800_0910) = 0x0000_001F (optional: move OCM high)
//           2. slcr.L2C_RAM (0xF800_0A1C) = 0x0002_0202 (PL310 RAM timings)
//           3. PL310_AUX    (0xF8F0_2104) |= (1 << 22) [Shared Attribute Override -> ACP L2 alloc!]
//              PL310_INV_WAY(0xF8F0_277C) = 0xFF (poll until 0)
//              PL310_CTRL   (0xF8F0_2100) = 0x1 (Enable 512 KB 8-Way PL310 L2)
//           4. SCU_CTRL     (0xF8F0_0000) |= 0x1 (Enable ARM Cortex-A9 SCU)
// ============================================================================
`timescale 1ns/1ps

module zynqooo_linuxsoc_top #(
    parameter integer FEAT_MMU_CACHE   = 1,
    /* verilator lint_off UNUSEDPARAM */
    parameter integer FEAT_FPU         = 0,
    /* verilator lint_on UNUSEDPARAM */
    parameter integer FEAT_LINUX_READY = 1,
    parameter integer USE_ACP_L2       = 1,
    parameter integer ACP_DDR_REMAP    = 0,
    parameter integer ICACHE_KB        = 8,
    parameter integer DCACHE_KB        = 16,
    parameter integer N_MSHR           = 2,
    parameter integer N_IQA            = 6,
    parameter integer N_IQB            = 8,
    parameter integer N_IQM            = 8,
    parameter integer NCHK             = 8,
    parameter integer CHKW             = 3
)(
    input  wire        clk,
    input  wire        clk_2x,
    input  wire        rst_n,
    input  wire [31:0] reset_pc_i,      // Tie to 32'h8000_0000 in FPGA; ELF entry in Verilator

    // ---- 64-Bit PS7 S_AXI_ACP (512 KB PL310 L2) / S_AXI_HP0 AXI3/AXI4 Master ----
    output wire        m_axi_arvalid,
    input  wire        m_axi_arready,
    output wire [3:0]  m_axi_arid,
    output wire [31:0] m_axi_araddr,
    output wire [7:0]  m_axi_arlen,
    output wire [2:0]  m_axi_arsize,
    output wire [1:0]  m_axi_arburst,
    output wire [3:0]  m_axi_arcache,
    output wire [4:0]  m_axi_aruser,
    output wire [2:0]  m_axi_arprot,
    output wire [1:0]  m_axi_arlock,

    input  wire        m_axi_rvalid,
    output wire        m_axi_rready,
    input  wire [3:0]  m_axi_rid,
    input  wire [63:0] m_axi_rdata,
    input  wire [1:0]  m_axi_rresp,
    input  wire        m_axi_rlast,

    output wire        m_axi_awvalid,
    input  wire        m_axi_awready,
    output wire [3:0]  m_axi_awid,
    output wire [31:0] m_axi_awaddr,
    output wire [7:0]  m_axi_awlen,
    output wire [2:0]  m_axi_awsize,
    output wire [1:0]  m_axi_awburst,
    output wire [3:0]  m_axi_awcache,
    output wire [4:0]  m_axi_awuser,
    output wire [2:0]  m_axi_awprot,
    output wire [1:0]  m_axi_awlock,

    output wire        m_axi_wvalid,
    input  wire        m_axi_wready,
    output wire [3:0]  m_axi_wid,
    output wire [63:0] m_axi_wdata,
    output wire [7:0]  m_axi_wstrb,
    output wire        m_axi_wlast,

    input  wire        m_axi_bvalid,
    output wire        m_axi_bready,
    input  wire [3:0]  m_axi_bid,
    input  wire [1:0]  m_axi_bresp,

    // ---- Uncached MMIO (0x1000_0000: +0x0 UART_TX, +0x4 SIM_EXIT, +0x8 ROI_MARK) ----
    output wire        mmio_tx_v,
    output wire [7:0]  mmio_tx_byte,
    output wire        mmio_exit_v,
    output wire [31:0] mmio_exit_code,
    output wire        mmio_roi_v,
    output wire [31:0] mmio_roi_val,

    // ---- Architectural & SoC Performance Counters ----
    output wire [63:0] mcycle_o,
    output wire [63:0] minstret_o,
    output wire [31:0] perf_ic_hits,
    output wire [31:0] perf_ic_misses,
    output wire [31:0] perf_dc_hits,
    output wire [31:0] perf_dc_misses,
    output wire [31:0] perf_dc_coalesces,
    output wire [31:0] perf_dc_writebacks,
    output wire [31:0] perf_dc_prefetches,
    output wire [31:0] perf_itlb_hits,
    output wire [31:0] perf_itlb_misses,
    output wire [31:0] perf_dtlb_hits,
    output wire [31:0] perf_dtlb_misses,

    // ---- Debug Commit Tap ----
    output wire        dbg_cm0_v,
    output wire [31:0] dbg_cm0_pc,
    output wire [4:0]  dbg_cm0_rd,
    output wire [31:0] dbg_cm0_data,
    output wire        dbg_cm1_v,
    output wire [31:0] dbg_cm1_pc,
    output wire [4:0]  dbg_cm1_rd,
    output wire [31:0] dbg_cm1_data
);
    localparam integer DECW    = 114;
    localparam integer BPMW    = 112;
    localparam integer BPMW_EX = 48;

    // =========================================================================
    // 0. SYNCHRONOUS clk_2x PHASE TRACKER + DISTRIBUTED RESET TREE
    // =========================================================================
    (* max_fanout = 64 *) (* keep = "true" *) reg rst_fe_n_q, rst_rn_n_q, rst_iq_n_q, rst_ex_n_q;
    always @(posedge clk) begin
        rst_fe_n_q <= rst_n; rst_rn_n_q <= rst_n; rst_iq_n_q <= rst_n; rst_ex_n_q <= rst_n;
    end
    wire rst_fe_n = rst_n & rst_fe_n_q;
    wire rst_rn_n = rst_n & rst_rn_n_q;
    wire rst_iq_n = rst_n & rst_iq_n_q;
    wire rst_ex_n = rst_n & rst_ex_n_q;

`ifdef SYNTHESIS
    wire rst_2x_a_n_q, rst_2x_b_n_q;
    (* keep = "true", dont_touch = "true" *) FDRE #(.INIT(1'b0)) u_rst_2x_a (.C(clk_2x), .CE(1'b1), .R(1'b0), .D(rst_n), .Q(rst_2x_a_n_q));
    (* keep = "true", dont_touch = "true" *) FDRE #(.INIT(1'b0)) u_rst_2x_b (.C(clk_2x), .CE(1'b1), .R(1'b0), .D(rst_n), .Q(rst_2x_b_n_q));
    wire rst_2x_a_n = rst_2x_a_n_q;
    wire rst_2x_b_n = rst_2x_b_n_q;
`else
    reg rst_2x_a_n_q, rst_2x_b_n_q;
    always @(posedge clk_2x) begin rst_2x_a_n_q <= rst_n; rst_2x_b_n_q <= rst_n; end
    wire rst_2x_a_n = rst_2x_a_n_q;
    wire rst_2x_b_n = rst_2x_b_n_q;
`endif

    reg core_tog_q, core_tog_2x_q;
    always @(posedge clk)    if (!rst_n)      core_tog_q    <= 1'b0; else core_tog_q    <= ~core_tog_q;
    always @(posedge clk_2x) if (!rst_2x_a_n) core_tog_2x_q <= 1'b0; else core_tog_2x_q <= core_tog_q;
    wire ph0_2x = (core_tog_q != core_tog_2x_q);
    wire ph1_2x = !ph0_2x;

    // =========================================================================
    // Global Control / Flush / CSR / Privileged State Declarations
    // =========================================================================
    reg  [1:0]  priv_q;       // 2'b11=M, 2'b01=S, 2'b00=U
    wire [31:0] satp_q;
    reg  [31:0] mstatus_q;
    wire [31:0] mtvec_q;
    wire [31:0] stvec_q;
    wire [31:0] mscratch_q, mepc_q, mcause_q, mtval_q;
    wire [31:0] sscratch_q, sepc_q, scause_q, stval_q;
    wire [15:0] medeleg_q;
    wire [11:0] mideleg_q;
    wire [11:0] mie_q;
    reg         stip_q, ssip_q;
    reg         replay_nospec_q;

    // Hardware Security & Speculative Hardening State (Custom U-mode CSRs 0x800..0x803)
    //   0x800 useccfg[3:0] : [0]=Zkt const-time div, [1]=Spectre-v1 L1D/TLB fence, [2]=Zicfiss SSP, [3]=Zicfilp ELP
    //   0x801 secstatus    : 0=OK, 1=Zicfiss ROP mismatch trapped, 2=Zicfilp JOP LPAD violation trapped
    //   0x802 secbadtgt    : offending target / faulting PC
    //   0x803 secexptgt    : expected shadow-stack return address
    reg  [3:0]  sec_cfg_q;
    reg  [3:0]  sec_status_q;
    wire [29:0] sec_badtgt_w_q, sec_exptgt_w_q;
    reg  [4:0]  ssp_sp_q, ssp_top_idx_q;
    reg  [5:0]  ssp_depth_q;
    reg         elp_expect_q;
    reg         trap_is_cfi_q;
    reg  [3:0]  trap_cfi_kind_q;

    wire [63:0] clint_mtime;
    wire        clint_mtip, clint_msip;
    wire        amo_done_w;

    wire        rn_ready;
    wire        rob_empty, sq_empty, sq_comm_empty;
    wire [4:0]  rob_head_idx;
    wire        rob_h0_ok_o, rob_h0_exc_o, rob_h0_replay_o;
    wire [31:0] rob_h0_pc_o;
    wire [63:0] mcycle_q, minstret_q;
    assign mcycle_o   = mcycle_q;
    assign minstret_o = minstret_q;

    // 1-Cycle Registered Global Branch Mispredict / Resolve (severs EX->global fanout, cuts 41->~14 lev!)
    reg             br_mispred_q, br_resolve_ok_q, br_redir_use_tk_q, ex_bp_use_tk_q;
    reg  [CHKW-1:0] br_ex_chk_id_q;
    reg  [4:0]      br_ex_rob_q;
    reg  [NCHK-1:0] br_flush_mask_q, br_resolve_mask_q;
    reg  [29:0]     br_redirect_pc_w_q;
    wire [29:0]     br_taken_tgt_q;

    wire            br_mispred       = br_mispred_q;
    wire            br_resolve_ok    = br_resolve_ok_q;
    wire [CHKW-1:0] br_mispred_id    = br_ex_chk_id_q;
    wire [CHKW-1:0] br_resolve_id    = br_ex_chk_id_q;
    wire [NCHK-1:0] br_flush_mask    = br_flush_mask_q;
    wire [NCHK-1:0] br_resolve_mask  = br_resolve_mask_q;
    wire [29:0]     br_redirect_pc_w = br_redir_use_tk_q ? br_taken_tgt_q : br_redirect_pc_w_q;

    wire            ex_br_mispred, ex_br_resolve_ok;
    wire [CHKW-1:0] res_chk_id;
    wire [4:0]      res_rob_id;
    wire [NCHK-1:0] res_chk_onehot = ({{(NCHK-1){1'b0}}, 1'b1} << res_chk_id);

    (* keep = "true" *) reg            br_m_iqa_q, br_m_iqb_q, br_m_iqm_q, br_m_lsu_q;
    (* keep = "true" *) reg [NCHK-1:0] br_f_iqa_q, br_f_iqb_q, br_f_iqm_q, br_f_lsu_q;
    always @(posedge clk) begin
        if (!rst_ex_n) begin
            br_m_iqa_q <= 1'b0; br_m_iqb_q <= 1'b0; br_m_iqm_q <= 1'b0; br_m_lsu_q <= 1'b0;
        end else begin
            br_m_iqa_q <= ex_br_mispred; br_m_iqb_q <= ex_br_mispred;
            br_m_iqm_q <= ex_br_mispred; br_m_lsu_q <= ex_br_mispred;
        end
        br_f_iqa_q <= res_chk_onehot; br_f_iqb_q <= res_chk_onehot;
        br_f_iqm_q <= res_chk_onehot; br_f_lsu_q <= res_chk_onehot;
    end

    wire        sys_redirect_c;
    wire [29:0] sys_redirect_pc_w_c;
    reg         sys_redirect_q;
    reg  [29:0] sys_redirect_pc_w_q;
    reg         trap_flush_q, rob_replay_fire_q, rob_h0_replay_q;
    reg         trap_to_s_q;
    reg  [31:0] trap_pc_q, trap_cause_q, trap_tval_q;
    reg  [29:0] rob_replay_pc_w_q;
    wire        trap_flush       = trap_flush_q;
    wire        rob_replay_fire  = rob_replay_fire_q;
    wire        pipe_flush       = trap_flush_q || rob_replay_fire_q;
    wire        sys_redirect     = sys_redirect_q;

    // Pure-FF trap vector target (cuts L21 -> L09 & deletes 30-bit trap_redir_pc_w_q!)
    wire [31:0] tvec_sel        = trap_to_s_q ? stvec_q : mtvec_q;
    wire [29:0] trap_redir_pc_w = (tvec_sel[0] && trap_cause_q[31])
                                  ? (tvec_sel[31:2] + {26'd0, trap_cause_q[3:0]})
                                  : tvec_sel[31:2];

    // 100% Pure-FF fe_redirect (1 LUT4 = L01 -> cuts BOTH L24 cones to <= L14!)
    wire        fe_redirect      = trap_flush_q || rob_replay_fire_q || sys_redirect_q || br_mispred_q;
    wire [29:0] fe_redirect_pc_w = trap_flush_q      ? trap_redir_pc_w :
                                   rob_replay_fire_q ? rob_replay_pc_w_q :
                                   sys_redirect_q    ? sys_redirect_pc_w_q :
                                                       br_redirect_pc_w;

    // =========================================================================
    // 1. Sv32 MMU + 128b clk_2x L1 I$ + clk_2x 2-MSHR L1 D$ + 2:1 S_AXI_HP0 Arbiter
    // =========================================================================
    wire        mmu_i_req_v;
    wire [31:0] mmu_i_req_va;
    wire        mmu_i_rsp_v;
    wire [33:0] mmu_i_rsp_paddr;
    wire        mmu_i_rsp_fault;
    wire [3:0]  mmu_i_rsp_cause;
    wire        mmu_i_stall;

    wire        mmu_d_req_v;
    wire [31:0] mmu_d_req_va;
    wire        mmu_d_req_we;
    wire        mmu_d_rsp_v;
    wire [33:0] mmu_d_rsp_paddr;
    wire        mmu_d_rsp_fault;
    wire [3:0]  mmu_d_rsp_cause;
    wire        mmu_d_stall;

    wire        ptw_req_v, ptw_req_rdy, ptw_rsp_v, ptw_rsp_err;
    wire [33:0] ptw_req_paddr;
    wire [31:0] ptw_rsp_rdata;

    reg         sfence_v_q, sfence_va_v_q, sfence_asid_v_q;
    reg  [31:0] sfence_va_q;
    reg  [8:0]  sfence_asid_q;
    reg  [29:0] sfence_npc_w_q;
    wire        mmu_i_walk_cancel, mmu_d_walk_cancel;

    mmu_sv32 #(.FEAT_MMU(FEAT_MMU_CACHE)) u_mmu (
        .clk              (clk),
        .rst_n            (rst_ex_n),
        .satp             (satp_q),
        .priv_mode        (priv_q),
        .mstatus_sum      (mstatus_q[18]),
        .mstatus_mxr      (mstatus_q[19]),
        .mstatus_mprv     (mstatus_q[17]),
        .mstatus_mpp      (mstatus_q[12:11]),
        .sfence_v         (sfence_v_q),
        .sfence_va_valid  (sfence_va_v_q),
        .sfence_asid_valid(sfence_asid_v_q),
        .sfence_va        (sfence_va_q),
        .sfence_asid      (sfence_asid_q),
        .i_req_v          (mmu_i_req_v),
        .i_walk_cancel    (mmu_i_walk_cancel),
        .i_req_va         (mmu_i_req_va),
        .i_rsp_v          (mmu_i_rsp_v),
        .i_rsp_paddr      (mmu_i_rsp_paddr),
        .i_rsp_fault      (mmu_i_rsp_fault),
        .i_rsp_cause      (mmu_i_rsp_cause),
        .i_stall          (mmu_i_stall),
        .d_req_v          (mmu_d_req_v),
        .d_walk_cancel    (mmu_d_walk_cancel),
        .d_req_va         (mmu_d_req_va),
        .d_req_we         (mmu_d_req_we),
        .d_rsp_v          (mmu_d_rsp_v),
        .d_rsp_paddr      (mmu_d_rsp_paddr),
        .d_rsp_fault      (mmu_d_rsp_fault),
        .d_rsp_cause      (mmu_d_rsp_cause),
        .d_stall          (mmu_d_stall),
        .ptw_req_v        (ptw_req_v),
        .ptw_req_rdy      (ptw_req_rdy),
        .ptw_req_paddr    (ptw_req_paddr),
        .ptw_rsp_v        (ptw_rsp_v),
        .ptw_rsp_rdata    (ptw_rsp_rdata),
        .ptw_rsp_err      (ptw_rsp_err),
        .perf_itlb_hits   (perf_itlb_hits),
        .perf_itlb_misses (perf_itlb_misses),
        .perf_dtlb_hits   (perf_dtlb_hits),
        .perf_dtlb_misses (perf_dtlb_misses)
    );

    // ---- 1.0-Core-Cycle 128-Bit (4-Word) clk_2x VIPT L1 I-Cache (5.0 BRAM36eq!) ----
    wire         ic_arvalid, ic_arready, ic_rvalid, ic_rready, ic_rlast;
    wire [3:0]   ic_arid, ic_rid;
    wire [31:0]  ic_araddr;
    wire [7:0]   ic_arlen;
    wire [2:0]   ic_arsize;
    wire [1:0]   ic_arburst, ic_rresp;
    wire [63:0]  ic_rdata;

    wire         ic_ready, ic_f1_hit, ic_f1_miss;
    wire [127:0] ic_f1_line128;
    wire [3:0]   ic_f1_is_cf, ic_f1_is_br, ic_f1_is_jal;
    wire [7:0]   ic_f1_cf_sum;
    wire [31:0]  ic_f1_s0_inst;
    wire [18:0]  ic_f1_s0_off19;

    reg  [29:0]  pc_w_q;
    reg          fe_exc_hold_q;
    reg          f1_v_q, f1_exc_q;
    reg  [3:0]   f1_cause_q;
    reg  [29:0]  f1_pc_w_q, f1_f0_npc_q;
    reg  [19:0]  f1_exp_off0_q;
    reg          f1_exp_hi_z_q, f1_exp_hi_o_q;
    reg  [19:0]  f1_pa_tag_q;

    wire         f0_ic_en;
    wire         ic_flush_v;
    wire         f1_stall;

    l1_icache_2x #(.CACHE_KB(ICACHE_KB)) u_icache (
        .clk           (clk),
        .clk_2x        (clk_2x),
        .rst_n         (rst_fe_n),
        .rst_2x_n      (rst_2x_a_n),
        .ph0_2x        (ph0_2x),
        .ph1_2x        (ph1_2x),
        .f0_en         (f0_ic_en),
        .f0_pc_w       (pc_w_q),
        .f1_v          (f1_v_q && !f1_exc_q && !f1_stall),
        .f1_pa_tag     (f1_pa_tag_q),
        .f1_set        (f1_pc_w_q[9:3]),
        .f1_rot        (f1_pc_w_q[1:0]),
        .fe_redirect   (fe_redirect),
        .ic_flush_v    (ic_flush_v),
        .ic_ready      (ic_ready),
        .f1_hit        (ic_f1_hit),
        .f1_miss       (ic_f1_miss),
        .f1_line128    (ic_f1_line128),
        .f1_is_cf_o    (ic_f1_is_cf),
        .f1_is_br_o    (ic_f1_is_br),
        .f1_is_jal_o   (ic_f1_is_jal),
        .f1_cf_sum_o   (ic_f1_cf_sum),
        .f1_s0_inst_o  (ic_f1_s0_inst),
        .f1_s0_off19_o (ic_f1_s0_off19),
        .m_axi_arvalid (ic_arvalid),
        .m_axi_arready (ic_arready),
        .m_axi_arid    (ic_arid),
        .m_axi_araddr  (ic_araddr),
        .m_axi_arlen   (ic_arlen),
        .m_axi_arsize  (ic_arsize),
        .m_axi_arburst (ic_arburst),
        .m_axi_rvalid  (ic_rvalid),
        .m_axi_rready  (ic_rready),
        .m_axi_rid     (ic_rid),
        .m_axi_rdata   (ic_rdata),
        .m_axi_rresp   (ic_rresp),
        .m_axi_rlast   (ic_rlast),
        .perf_hits     (perf_ic_hits),
        .perf_misses   (perf_ic_misses)
    );

    // ---- 1.0-Core-Cycle VIPT clk_2x Non-Blocking 2-MSHR L1 D-Cache (3.0 BRAM36eq!) ----
    wire        dc_req_v, dc_req_rdy, dc_req_we, dc_req_is_vipt;
    wire [31:0] dc_req_addr, dc_req_wdata;
    wire [3:0]  dc_req_wstrb, dc_req_id;
    wire [19:0] dc_m1_pa_tag;
    wire        dc_m1_cancel;
    wire        dc_m1_no_alloc;
    wire        dc_rsp_comb_v;
    wire [3:0]  dc_rsp_comb_id;
    wire [31:0] dc_rsp_comb_rdata;
    wire        dc_m1_hit, dc_m1_ld_miss, dc_st_hit, dc_ld_drain_v, dc_mshr_idle;
    wire [3:0]  dc_ld_drain_id;
    wire [31:0] dc_m1_rdata, dc_dr_rdata;
    wire        dc_flush_all_v, dc_flush_all_busy;
    wire        dc_rsp_reg_v_u, dc_rsp_fill_u;
    wire [3:0]  dc_rsp_reg_id_u;
    wire [31:0] dc_rsp_reg_rdata_u;
    wire [63:0] dc_rsp_rdata64_u;

    wire        dc_arvalid, dc_arready, dc_rvalid, dc_rready, dc_rlast;
    wire [3:0]  dc_arid, dc_rid;
    wire [31:0] dc_araddr;
    wire [7:0]  dc_arlen;
    wire [2:0]  dc_arsize;
    wire [1:0]  dc_arburst, dc_rresp;
    wire [63:0] dc_rdata;

    wire        dc_awvalid, dc_awready, dc_wvalid, dc_wready, dc_wlast, dc_bvalid, dc_bready;
    wire [3:0]  dc_awid, dc_bid;
    wire [31:0] dc_awaddr;
    wire [7:0]  dc_awlen, dc_wstrb;
    wire [2:0]  dc_awsize;
    wire [1:0]  dc_awburst, dc_bresp;
    wire [63:0] dc_wdata;

    l1_cache_mshr #(
        .FEAT_L1_AXI    (FEAT_MMU_CACHE),
        .IS_ICACHE      (0),
        .CACHE_KB       (DCACHE_KB),
        .WAYS           (4),
        .N_MSHR         (N_MSHR),
        .ENABLE_PREFETCH(0)
    ) u_dcache (
        .clk             (clk),
        .clk_2x          (clk_2x),
        .rst_n           (rst_ex_n),
        .rst_2x_n        (rst_2x_b_n),
        .ph0_2x          (ph0_2x),
        .ph1_2x          (ph1_2x),
        .req_v           (dc_req_v),
        .req_rdy         (dc_req_rdy),
        .req_we          (dc_req_we),
        .req_is_vipt     (dc_req_is_vipt),
        .req_addr        (dc_req_addr),
        .req_wdata       (dc_req_wdata),
        .req_wstrb       (dc_req_wstrb),
        .req_id          (dc_req_id),
        .m1_pa_tag_i     (dc_m1_pa_tag),
        .m1_cancel_i     (dc_m1_cancel),
        .m1_no_alloc_i   (dc_m1_no_alloc),
        .rsp_v           (dc_rsp_reg_v_u),
        .rsp_id          (dc_rsp_reg_id_u),
        .rsp_rdata       (dc_rsp_reg_rdata_u),
        .rsp_rdata64     (dc_rsp_rdata64_u),
        .rsp_is_miss_fill(dc_rsp_fill_u),
        .rsp_comb_v      (dc_rsp_comb_v),
        .rsp_comb_id     (dc_rsp_comb_id),
        .rsp_comb_rdata  (dc_rsp_comb_rdata),
        .m1_hit_o        (dc_m1_hit),
        .m1_ld_miss_o    (dc_m1_ld_miss),
        .st_hit_o        (dc_st_hit),
        .ld_drain_v_o    (dc_ld_drain_v),
        .ld_drain_id_o   (dc_ld_drain_id),
        .m1_rdata_o      (dc_m1_rdata),
        .dr_rdata_o      (dc_dr_rdata),
        .mshr_idle_o     (dc_mshr_idle),
        .flush_all_v     (dc_flush_all_v),
        .flush_all_busy  (dc_flush_all_busy),
        .snoop_req_v     (1'b0),
        .snoop_invalidate(1'b0),
        .snoop_addr      (32'd0),
        .snoop_ack_v     (u_dc_snoop_ack),
        .snoop_dirty_wb  (u_dc_snoop_dirty),
        .m_axi_arvalid   (dc_arvalid),
        .m_axi_arready   (dc_arready),
        .m_axi_arid      (dc_arid),
        .m_axi_araddr    (dc_araddr),
        .m_axi_arlen     (dc_arlen),
        .m_axi_arsize    (dc_arsize),
        .m_axi_arburst   (dc_arburst),
        .m_axi_rvalid    (dc_rvalid),
        .m_axi_rready    (dc_rready),
        .m_axi_rid       (dc_rid),
        .m_axi_rdata     (dc_rdata),
        .m_axi_rresp     (dc_rresp),
        .m_axi_rlast     (dc_rlast),
        .m_axi_awvalid   (dc_awvalid),
        .m_axi_awready   (dc_awready),
        .m_axi_awid      (dc_awid),
        .m_axi_awaddr    (dc_awaddr),
        .m_axi_awlen     (dc_awlen),
        .m_axi_awsize    (dc_awsize),
        .m_axi_awburst   (dc_awburst),
        .m_axi_wvalid    (dc_wvalid),
        .m_axi_wready    (dc_wready),
        .m_axi_wdata     (dc_wdata),
        .m_axi_wstrb     (dc_wstrb),
        .m_axi_wlast     (dc_wlast),
        .m_axi_bvalid    (dc_bvalid),
        .m_axi_bready    (dc_bready),
        .m_axi_bid       (dc_bid),
        .m_axi_bresp     (dc_bresp),
        .perf_hits       (perf_dc_hits),
        .perf_misses     (perf_dc_misses),
        .perf_coalesces  (perf_dc_coalesces),
        .perf_writebacks (perf_dc_writebacks),
        .perf_prefetches (perf_dc_prefetches)
    );

    axi4_arb_2to1 #(.USE_ACP_L2(USE_ACP_L2), .ACP_DDR_REMAP(ACP_DDR_REMAP)) u_axi_arb (
        .clk       (clk),        .rst_n     (rst_ex_n),
        .m0_arvalid(ic_arvalid), .m0_arready(ic_arready), .m0_arid(ic_arid),
        .m0_araddr (ic_araddr),  .m0_arlen  (ic_arlen),   .m0_arsize(ic_arsize), .m0_arburst(ic_arburst),
        .m0_rvalid (ic_rvalid),  .m0_rready (ic_rready),  .m0_rid (ic_rid),
        .m0_rdata  (ic_rdata),   .m0_rresp  (ic_rresp),   .m0_rlast(ic_rlast),
        .m1_arvalid(dc_arvalid), .m1_arready(dc_arready), .m1_arid(dc_arid),
        .m1_araddr (dc_araddr),  .m1_arlen  (dc_arlen),   .m1_arsize(dc_arsize), .m1_arburst(dc_arburst),
        .m1_rvalid (dc_rvalid),  .m1_rready (dc_rready),  .m1_rid (dc_rid),
        .m1_rdata  (dc_rdata),   .m1_rresp  (dc_rresp),   .m1_rlast(dc_rlast),
        .m1_awvalid(dc_awvalid), .m1_awready(dc_awready), .m1_awid(dc_awid),
        .m1_awaddr (dc_awaddr),  .m1_awlen  (dc_awlen),   .m1_awsize(dc_awsize), .m1_awburst(dc_awburst),
        .m1_wvalid (dc_wvalid),  .m1_wready (dc_wready),  .m1_wdata(dc_wdata),
        .m1_wstrb  (dc_wstrb),   .m1_wlast  (dc_wlast),
        .m1_bvalid (dc_bvalid),  .m1_bready (dc_bready),  .m1_bid (dc_bid),      .m1_bresp(dc_bresp),
        .s_arvalid (m_axi_arvalid), .s_arready(m_axi_arready), .s_arid(m_axi_arid),
        .s_araddr  (m_axi_araddr),  .s_arlen  (m_axi_arlen),   .s_arsize(m_axi_arsize), .s_arburst(m_axi_arburst),
        .s_arcache (m_axi_arcache), .s_aruser (m_axi_aruser),  .s_arprot(m_axi_arprot), .s_arlock(m_axi_arlock),
        .s_rvalid  (m_axi_rvalid),  .s_rready (m_axi_rready),  .s_rid (m_axi_rid),
        .s_rdata   (m_axi_rdata),   .s_rresp  (m_axi_rresp),   .s_rlast(m_axi_rlast),
        .s_awvalid (m_axi_awvalid), .s_awready(m_axi_awready), .s_awid(m_axi_awid),
        .s_awaddr  (m_axi_awaddr),  .s_awlen  (m_axi_awlen),   .s_awsize(m_axi_awsize), .s_awburst(m_axi_awburst),
        .s_awcache (m_axi_awcache), .s_awuser (m_axi_awuser),  .s_awprot(m_axi_awprot), .s_awlock(m_axi_awlock),
        .s_wvalid  (m_axi_wvalid),  .s_wready (m_axi_wready),  .s_wid (m_axi_wid),
        .s_wdata   (m_axi_wdata),   .s_wstrb  (m_axi_wstrb),   .s_wlast(m_axi_wlast),
        .s_bvalid  (m_axi_bvalid),  .s_bready (m_axi_bready),  .s_bid (m_axi_bid),      .s_bresp(m_axi_bresp)
    );

    // =========================================================================
    // 2. FRONTEND: F0 (ITLB + VIPT 128b I$ + uBTB/TAGE) -> F1 -> 4-Bank 16e FQ
    // =========================================================================
    reg  [4:0]  fq_head_q, fq_tail_q, fq_cnt_q;
    reg  [3:0]  fq_v_q;
    reg         fq_can_push4_q;
    reg  [1:0]  fq_ra_b0_q, fq_ra_b1_q, fq_ra_b2_q, fq_ra_b3_q;
    (* keep = "true" *) reg [1:0] fq_hrot0_q, fq_hrot1_q, fq_hrot2_q, fq_hrot3_q;
    // 4-Bank 16-Entry Fetch Queue (64b/entry: {is_exc[63], seq[62], pc_w[61:32], inst[31:0]})
    (* ram_style = "distributed" *) reg [63:0] fq_b0 [0:3];
    (* ram_style = "distributed" *) reg [63:0] fq_b1 [0:3];
    (* ram_style = "distributed" *) reg [63:0] fq_b2 [0:3];
    (* ram_style = "distributed" *) reg [63:0] fq_b3 [0:3];
    (* ram_style = "distributed" *) reg [BPMW-1:0] fq_meta_ram [0:15];
    (* ram_style = "distributed" *) reg [BPMW_EX-1:0] chk_bp_meta_q [0:NCHK-1];

    // Pure-FF f1_stall severs ic_f1_hit from f0_base_go & clk_2x BRAM enables!
    wire        fq_can_push4  = fq_can_push4_q;
    assign      f1_stall      = f1_v_q && !fq_can_push4;
    wire        f1_hit_accept = f1_v_q && !f1_exc_q && ic_f1_hit && !f1_stall && !fe_redirect;
    wire        f1_exc_accept = f1_v_q &&  f1_exc_q && !f1_stall && !fe_redirect;
    wire        f1_miss_rply  = f1_v_q && !f1_exc_q && ic_f1_miss && !f1_stall && !fe_redirect;

    // F1 Direct 4:1 f1_s0_inst Mux (deleted redundant f1_arr[0..3] rotation -> -220 Est.LCs, -120 LUT6!)
    wire [1:0]  f1_rot   = f1_pc_w_q[1:0];
    wire [2:0]  f1_avail = 3'd4 - {1'b0, f1_rot};

    wire [31:0] f1_w0 = ic_f1_line128[31:0];
    wire [31:0] f1_w1 = ic_f1_line128[63:32];
    wire [31:0] f1_w2 = ic_f1_line128[95:64];
    wire [31:0] f1_w3 = ic_f1_line128[127:96];

    // Pre-way 8-bit CF summary from u_icache (ready at L04 -> cuts fq_can_push4/u_bp Path 1 -5 lev!)
    wire       f1_has_cf0    = ic_f1_cf_sum[0];
    wire [1:0] f1_s0         = ic_f1_cf_sum[2:1];
    wire       f1_has_cf1    = ic_f1_cf_sum[3];
    wire [1:0] f1_s1         = ic_f1_cf_sum[5:4];
    wire       f1_s0_is_br   = ic_f1_cf_sum[6];
    wire       f1_s0_is_jal  = ic_f1_cf_sum[7];

    wire [29:0] f1_pc_end = {f1_pc_w_q[29:2] + 28'd1, 2'b00};

    wire [1:0]  f1_s0_widx   = f1_rot + f1_s0;
    // Pre-way selected s0_inst & s0_off19 from u_icache (ready at L05-L06 -> cuts Cone 2 -7 lev!)
    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] f1_s0_inst   = ic_f1_s0_inst;
    /* verilator lint_on UNUSEDSIGNAL */
    wire [29:0] f1_s0_pc_w   = {f1_pc_w_q[29:2], f1_s0_widx};
    wire [29:0] f1_s1_pc_w   = {f1_pc_w_q[29:2], f1_rot + f1_s1};

    wire [4:0]  f1_s0_rd     = f1_s0_inst[11:7];
    wire [4:0]  f1_s0_rs1    = f1_s0_inst[19:15];
    wire f1_s0_is_jalr = f1_has_cf0 && !f1_s0_is_br && !f1_s0_is_jal;
    wire f1_s0_is_call = (f1_s0_is_jal || f1_s0_is_jalr) && (f1_s0_rd == 5'd1 || f1_s0_rd == 5'd5);
    wire f1_s0_is_ret  = f1_s0_is_jalr && (f1_s0_rd != 5'd1 && f1_s0_rd != 5'd5) &&
                         (f1_s0_rs1 == 5'd1 || f1_s0_rs1 == 5'd5) && (f1_s0_inst[31:20] == 12'd0);
    wire f1_s0_is_ind  = f1_s0_is_jalr && !f1_s0_is_ret;

    wire [29:0] f1_eff_call_ret = f1_s0_pc_w + 30'd1;
    // Carry-Select 10b+9b+11b Target Adder driven by pre-way ic_f1_s0_off19 (cuts pc_w_q L21 -> L15!)
    wire [18:0] f1_s0_off19     = ic_f1_s0_off19;
    wire        f1_s0_off_sgn   = f1_s0_inst[31];
    wire [10:0] f1_tgt_lo11     = {1'b0, f1_s0_pc_w[9:0]} + {1'b0, f1_s0_off19[9:0]};
    wire [9:0]  f1_tgt_mid0     = {1'b0, f1_pc_w_q[18:10]} + {1'b0, f1_s0_off19[18:10]};
    wire [9:0]  f1_tgt_mid1     = {1'b0, f1_pc_w_q[18:10]} + {1'b0, f1_s0_off19[18:10]} + 10'd1;
    wire [9:0]  f1_tgt_mid      = f1_tgt_lo11[10] ? f1_tgt_mid1 : f1_tgt_mid0;
    wire [10:0] f1_hi_p0        = f1_pc_w_q[29:19];
    wire [10:0] f1_hi_p1        = f1_pc_w_q[29:19] + 11'd1;
    wire [10:0] f1_hi_m1        = f1_pc_w_q[29:19] - 11'd1;
    wire [10:0] f1_tgt_hi11     = (f1_s0_off_sgn == f1_tgt_mid[9]) ? f1_hi_p0 : (f1_s0_off_sgn ? f1_hi_m1 : f1_hi_p1);
    wire [29:0] f1_s0_tgt_w     = {f1_tgt_hi11, f1_tgt_mid[8:0], f1_tgt_lo11[9:0]};

    wire        bp_f0_pred_taken, bp_f0_tk_br, bp_f0_nt_cut;
    wire [1:0]  bp_f0_ntlen;
    wire [29:0] bp_f0_pred_target, bp_f0_ubtb_tgt;
    wire        bp_f1_pred_dir;
    wire [2:0]  bp_f1_tage_prov, bp_f1_prov_ctr;
    wire [1:0]  bp_f1_prov_u, bp_f1_bim_ctr;
    wire        bp_f1_alt_pred, bp_f1_ghr_mismatch;
    wire [3:0]  bp_f1_u0_mask, bp_f1_ras_sp_post;
    wire [43:0] bp_f1_ghr_snap;
    wire [15:0] bp_f1_path_snap;
    wire [29:0] bp_f1_ras_top, bp_f1_ibtc_target;

    wire [29:0] f1_npc_if_tk = f1_s0_is_jal  ? f1_s0_tgt_w :
                               f1_s0_is_ret  ? bp_f1_ras_top :
                               f1_s0_is_jalr ? bp_f1_ibtc_target : f1_s0_tgt_w;
    wire [29:0] f1_npc_if_nt = !f1_has_cf0   ? f1_pc_end :
                               f1_s0_is_br   ? (f1_has_cf1 ? f1_s1_pc_w : f1_pc_end) : f1_npc_if_tk;
    wire [2:0]  f1_ec_if_tk  = {1'b0, f1_s0} + 3'd1;
    wire [2:0]  f1_ec_if_nt  = !f1_has_cf0   ? f1_avail :
                               f1_s0_is_br   ? (f1_has_cf1 ? {1'b0, f1_s1} : f1_avail) : f1_ec_if_tk;

    // Carry-Select 18b+2b Expected Offset Compare (upper 18b decremented from PURE FF -> cuts L22 -> L15!)
    wire [18:0] f1_exp_hi_m1 = {1'b0, f1_exp_off0_q[19:2]} - 19'd1;
    wire [2:0]  f1_exp_lo3   = {1'b0, f1_exp_off0_q[1:0]} - {1'b0, f1_s0};
    wire [20:0] f1_exp_s0    = { (f1_exp_lo3[2] ? f1_exp_hi_m1 : {1'b0, f1_exp_off0_q[19:2]}), f1_exp_lo3[1:0] };
    wire [19:0] f1_s0_off20 = {f1_s0_off_sgn, f1_s0_off19};
    wire        f1_s0_hi_ok = f1_s0_off_sgn ? ((f1_exp_hi_o_q && !f1_exp_s0[20]) || (f1_exp_hi_z_q && f1_exp_s0[20]))
                                            : (f1_exp_hi_z_q && !f1_exp_s0[20]);
    // Balanced 2-Level 3-Bit LUT6 20b Target Offset Compare (cuts f1_override -2 lev!)
    wire [6:0] f1_te_g;
    genvar gte;
    generate
        for (gte = 0; gte < 6; gte = gte + 1) begin : g_f1_teq
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_te (
                .I0(f1_s0_off20[gte*3+0]), .I1(f1_exp_s0[gte*3+0]),
                .I2(f1_s0_off20[gte*3+1]), .I3(f1_exp_s0[gte*3+1]),
                .I4(f1_s0_off20[gte*3+2]), .I5(f1_exp_s0[gte*3+2]), .O(f1_te_g[gte])
            );
`else
            assign f1_te_g[gte] = (f1_s0_off20[gte*3 +: 3] == f1_exp_s0[gte*3 +: 3]);
`endif
        end
    endgenerate
    // Plain assign (f1_s0_off20[19] == f1_s0_off20[18] sign bit -> Yosys emits clean 0-dup LUT4!)
    assign f1_te_g[6] = f1_s0_hi_ok && (f1_s0_off20[19:18] == f1_exp_s0[19:18]);
    wire f1_tgt_eq_f0 = (&f1_te_g[3:0]) & (&f1_te_g[6:4]);
    wire f1_f0_is_end = (f1_f0_npc_q == f1_pc_end);
    wire f1_s1_eq_f0  = f1_exp_hi_z_q && (f1_exp_off0_q[19:2] == 18'd0) && (f1_exp_off0_q[1:0] == f1_s1);
    // Pre-computed 2-level LUT6 RAS/IBTC target comparisons (cuts f1_override L22 -> L12!)
    wire [9:0] ras_eq_g, ibtc_eq_g;
    genvar gfe;
    generate
        for (gfe = 0; gfe < 10; gfe = gfe + 1) begin : g_f1_jeq
            assign ras_eq_g[gfe]  = (bp_f1_ras_top[gfe*3 +: 3]     == f1_f0_npc_q[gfe*3 +: 3]);
            assign ibtc_eq_g[gfe] = (bp_f1_ibtc_target[gfe*3 +: 3] == f1_f0_npc_q[gfe*3 +: 3]);
        end
    endgenerate
    wire f1_ras_eq_f0  = (&ras_eq_g[4:0])  & (&ras_eq_g[9:5]);
    wire f1_ibtc_eq_f0 = (&ibtc_eq_g[4:0]) & (&ibtc_eq_g[9:5]);
    wire f1_jalr_neq   = f1_s0_is_ret ? !f1_ras_eq_f0 : !f1_ibtc_eq_f0;
    wire f1_ovr_if_tk  = f1_s0_is_jalr ? f1_jalr_neq : !f1_tgt_eq_f0;
    wire f1_ovr_if_nt = !f1_has_cf0   ? !f1_f0_is_end : !(f1_has_cf1 ? f1_s1_eq_f0 : f1_f0_is_end);

    wire        f1_take           = !f1_has_cf0 ? 1'b0 : (f1_s0_is_br ? bp_f1_pred_dir : 1'b1);
    wire [29:0] f1_target_w       = !f1_has_cf0 ? f1_pc_end : f1_npc_if_tk;
    wire [2:0]  f1_emit_cnt       = f1_exc_accept ? 3'd1 : (f1_take ? f1_ec_if_tk : f1_ec_if_nt);
    wire [29:0] f1_true_next_pc_w = f1_take ? f1_npc_if_tk : f1_npc_if_nt;
    wire        f1_npc_mismatch   = f1_take ? f1_ovr_if_tk : f1_ovr_if_nt;
    wire        f1_override       = f1_hit_accept && (f1_npc_mismatch || bp_f1_ghr_mismatch);

    wire [29:0] f0_seq_next_pc_w  = {pc_w_q[29:2] + 28'd1, 2'b00};
    wire [29:0] f0_pred_next_pc_w = bp_f0_pred_taken ? bp_f0_pred_target : f0_seq_next_pc_w;
    // Fast Parallel F0 Expected Offset (subtracts uBTB target IN PARALLEL w/ tag hit -> cuts L19 -> L11!)
    wire [29:0] f0_ubtb_off_w     = bp_f0_ubtb_tgt - pc_w_q;
    wire [2:0]  f0_seq_off_w      = 3'd4 - {1'b0, pc_w_q[1:0]};
    wire [19:0] f0_exp_off0_lo    = bp_f0_tk_br  ? f0_ubtb_off_w[19:0] :
                                    bp_f0_nt_cut ? {18'd0, bp_f0_ntlen} : {17'd0, f0_seq_off_w};
    wire        f0_exp_hi_z       = bp_f0_tk_br  ? (f0_ubtb_off_w[29:20] == 10'd0)   : 1'b1;
    wire        f0_exp_hi_o       = bp_f0_tk_br  ? (f0_ubtb_off_w[29:20] == 10'h3FF) : 1'b0;

    // Pure-FF F0 Gate (decoupled from f1_override, ic_f1_hit, and u_rob combinational paths!)
    wire   f0_base_go        = rn_ready && ic_ready && !fe_exc_hold_q && !fe_redirect && !f1_stall && !rob_h0_replay_q;
    assign mmu_i_req_v       = f0_base_go;
    assign mmu_i_walk_cancel = fe_redirect || f1_override || f1_miss_rply;
    assign mmu_i_req_va      = {pc_w_q, 2'b00};
    wire   f0_itlb_hit       = f0_base_go && mmu_i_rsp_v && !mmu_i_rsp_fault;
    wire   f0_itlb_fault     = f0_base_go && mmu_i_rsp_v &&  mmu_i_rsp_fault;
    assign f0_ic_en          = f0_base_go;

    // BP Checkpoint & EX Update Wires
    wire            rn_bp_chk_save_v;
    wire [CHKW-1:0] rn_bp_chk_save_id;
    wire [BPMW-1:0] rn_bp_chk_save_meta;

    reg                ex_bp_upd_v_q, ex_bp_is_cond_q, ex_bp_is_ind_jalr_q, ex_bp_taken_q;
    reg  [29:0]        ex_bp_pc_w_q, ex_bp_target_w_q;
    reg  [BPMW_EX-1:0] ex_bp_meta_q;

    branch_pred_hybrid_30b #(.NCHK(NCHK), .CHKW(CHKW)) u_bp (
        .clk             (clk),
        .clk_2x          (clk_2x),
        .rst_n           (rst_fe_n),
        .rst_2x_n        (rst_2x_a_n),
        .ph0_2x          (ph0_2x),
        .ph1_2x          (ph1_2x),
        .f0_rd_en        (f0_base_go),
        .f0_adv_en       (f0_itlb_hit),
        .f0_pc_w         (pc_w_q),
        .f0_pred_taken   (bp_f0_pred_taken),
        .f0_pred_target  (bp_f0_pred_target),
        .f0_ubtb_tgt     (bp_f0_ubtb_tgt),
        .f0_tk_br_o      (bp_f0_tk_br),
        .f0_nt_cut_o     (bp_f0_nt_cut),
        .f0_ntlen_o      (bp_f0_ntlen),
        .f1_pred_dir     (bp_f1_pred_dir),
        .f1_tage_prov    (bp_f1_tage_prov),
        .f1_prov_ctr     (bp_f1_prov_ctr),
        .f1_prov_u       (bp_f1_prov_u),
        .f1_bim_ctr      (bp_f1_bim_ctr),
        .f1_alt_pred     (bp_f1_alt_pred),
        .f1_u0_mask      (bp_f1_u0_mask),
        .f1_ghr_snap     (bp_f1_ghr_snap),
        .f1_ghr_mismatch (bp_f1_ghr_mismatch),
        .f1_path_snap    (bp_f1_path_snap),
        .f1_valid        (f1_hit_accept),
        .f1_override     (f1_override),
        .f1_miss_replay  (f1_miss_rply),
        .f1_has_cond_br  (f1_s0_is_br),
        .f1_cond_taken   (f1_take),
        .f1_cond_has_cf1 (f1_has_cf1),
        .f1_cond_nt_len  (f1_has_cf1 ? f1_s1 : 2'd0),
        .f1_cond_target  (f1_target_w),
        .f1_is_call      (f1_s0_is_call),
        .f1_is_ret       (f1_s0_is_ret),
        .f1_call_ret_pc  (f1_eff_call_ret),
        .f1_uncond_train (f1_s0_is_jal || f1_s0_is_ret || f1_s0_is_jalr),
        .f1_uncond_is_ret(f1_s0_is_ret),
        .f1_uncond_is_ind(f1_s0_is_ind),
        .f1_uncond_target(f1_target_w),
        .f1_ras_top      (bp_f1_ras_top),
        .f1_ibtc_target  (bp_f1_ibtc_target),
        .f1_ras_sp_post  (bp_f1_ras_sp_post),
        .chk_save_v      (rn_bp_chk_save_v),
        .chk_save_id     (rn_bp_chk_save_id),
        .chk_save_ghr    (rn_bp_chk_save_meta[43:0]),
        .chk_save_path   (rn_bp_chk_save_meta[59:44]),
        .chk_save_ras_sp (rn_bp_chk_save_meta[63:60]),
        .ex_upd_v        (ex_bp_upd_v_q),
        .ex_is_cond      (ex_bp_is_cond_q),
        .ex_is_ind_jalr  (ex_bp_is_ind_jalr_q),
        .ex_taken        (ex_bp_taken_q),
        .ex_mispred      (br_mispred),
        .ex_chk_id       (br_mispred_id),
        .ex_pc_w         (ex_bp_pc_w_q),
        .ex_target_w     (ex_bp_use_tk_q ? br_taken_tgt_q : ex_bp_target_w_q),
        .ex_tage_prov    (ex_bp_meta_q[14:12]),
        .ex_prov_ctr     (ex_bp_meta_q[11:9]),
        .ex_prov_u       (ex_bp_meta_q[8:7]),
        .ex_bim_ctr      (ex_bp_meta_q[6:5]),
        .ex_alt_pred     (ex_bp_meta_q[4]),
        .ex_u0_mask      (ex_bp_meta_q[3:0]),
        .trap_flush      (pipe_flush),
        .sys_redirect    (sys_redirect)
    );

    // Compact 112b BP meta (stores 2b f1_s0 instead of 30b f1_pc_w_q -> saves 10 RAM32M + 84 FFs!)
    wire [BPMW-1:0] f1_packed_meta = {
        f1_take, f1_target_w, f1_s0,
        bp_f1_tage_prov, bp_f1_prov_ctr, bp_f1_prov_u, bp_f1_bim_ctr,
        bp_f1_alt_pred, bp_f1_u0_mask, bp_f1_ras_sp_post, bp_f1_path_snap, bp_f1_ghr_snap
    };

    // 4-Bank Direct Single-Rotation FQ Push (rotates once by f1_rot - fq_trot & shares f1_pc_w_q[29:2] -> -220 Est.LCs, -120 LUT6!)
    wire        f1_push_any = f1_hit_accept || f1_exc_accept;
    wire [1:0]  fq_trot = fq_tail_q[1:0], fq_trow = fq_tail_q[3:2], fq_trow_p1 = fq_trow + 2'd1;
    wire [1:0]  f1_to_fq_sh = f1_rot - fq_trot;
    wire [1:0]  fq_s_b0 = 2'd0 - fq_trot, fq_s_b1 = 2'd1 - fq_trot, fq_s_b2 = 2'd2 - fq_trot, fq_s_b3 = 2'd3 - fq_trot;
    wire [1:0]  fq_w_b0 = f1_to_fq_sh, fq_w_b1 = f1_to_fq_sh + 2'd1, fq_w_b2 = f1_to_fq_sh + 2'd2, fq_w_b3 = f1_to_fq_sh + 2'd3;
    wire [1:0]  fq_wa_b0 = (2'd0 < fq_trot) ? fq_trow_p1 : fq_trow;
    wire [1:0]  fq_wa_b1 = (2'd1 < fq_trot) ? fq_trow_p1 : fq_trow;
    wire [1:0]  fq_wa_b2 = (2'd2 < fq_trot) ? fq_trow_p1 : fq_trow;
    wire [1:0]  fq_wa_b3 = fq_trow;
    wire [31:0] fq_i_b0 = (fq_w_b0 == 2'd0) ? f1_w0 : (fq_w_b0 == 2'd1) ? f1_w1 : (fq_w_b0 == 2'd2) ? f1_w2 : f1_w3;
    wire [31:0] fq_i_b1 = (fq_w_b1 == 2'd0) ? f1_w0 : (fq_w_b1 == 2'd1) ? f1_w1 : (fq_w_b1 == 2'd2) ? f1_w2 : f1_w3;
    wire [31:0] fq_i_b2 = (fq_w_b2 == 2'd0) ? f1_w0 : (fq_w_b2 == 2'd1) ? f1_w1 : (fq_w_b2 == 2'd2) ? f1_w2 : f1_w3;
    wire [31:0] fq_i_b3 = (fq_w_b3 == 2'd0) ? f1_w0 : (fq_w_b3 == 2'd1) ? f1_w1 : (fq_w_b3 == 2'd2) ? f1_w2 : f1_w3;
    wire        fq_ex_b0 = f1_exc_accept && (fq_s_b0 == 2'd0);
    wire        fq_ex_b1 = f1_exc_accept && (fq_s_b1 == 2'd0);
    wire        fq_ex_b2 = f1_exc_accept && (fq_s_b2 == 2'd0);
    wire        fq_ex_b3 = f1_exc_accept && (fq_s_b3 == 2'd0);
    wire        f1_pg_end = (f1_pc_w_q[9:2] == 8'hFF);
    wire        fq_sq_b0 = !fq_ex_b0 && !(f1_take && (fq_s_b0 == f1_s0)) && !(f1_pg_end && (fq_w_b0 == 2'd3));
    wire        fq_sq_b1 = !fq_ex_b1 && !(f1_take && (fq_s_b1 == f1_s0)) && !(f1_pg_end && (fq_w_b1 == 2'd3));
    wire        fq_sq_b2 = !fq_ex_b2 && !(f1_take && (fq_s_b2 == f1_s0)) && !(f1_pg_end && (fq_w_b2 == 2'd3));
    wire        fq_sq_b3 = !fq_ex_b3 && !(f1_take && (fq_s_b3 == f1_s0)) && !(f1_pg_end && (fq_w_b3 == 2'd3));
    wire [63:0] fq_wd_b0 = {fq_ex_b0, fq_sq_b0, f1_pc_w_q[29:2], fq_w_b0, fq_i_b0};
    wire [63:0] fq_wd_b1 = {fq_ex_b1, fq_sq_b1, f1_pc_w_q[29:2], fq_w_b1, fq_i_b1};
    wire [63:0] fq_wd_b2 = {fq_ex_b2, fq_sq_b2, f1_pc_w_q[29:2], fq_w_b2, fq_i_b2};
    wire [63:0] fq_wd_b3 = {fq_ex_b3, fq_sq_b3, f1_pc_w_q[29:2], fq_w_b3, fq_i_b3};
    wire fq_we_b0 = f1_push_any && ({1'b0, fq_s_b0} < f1_emit_cnt);
    wire fq_we_b1 = f1_push_any && ({1'b0, fq_s_b1} < f1_emit_cnt);
    wire fq_we_b2 = f1_push_any && ({1'b0, fq_s_b2} < f1_emit_cnt);
    wire fq_we_b3 = f1_push_any && ({1'b0, fq_s_b3} < f1_emit_cnt);

    always @(posedge clk) begin
        if (rn_bp_chk_save_v) chk_bp_meta_q[rn_bp_chk_save_id] <= rn_bp_chk_save_meta[BPMW-1:64];
        if (f1_hit_accept && (f1_s0_is_br || f1_s0_is_jalr))
            fq_meta_ram[fq_tail_q[3:0] + {2'd0, f1_s0}] <= f1_packed_meta;
        if (fq_we_b0) fq_b0[fq_wa_b0] <= fq_wd_b0;
        if (fq_we_b1) fq_b1[fq_wa_b1] <= fq_wd_b1;
        if (fq_we_b2) fq_b2[fq_wa_b2] <= fq_wd_b2;
        if (fq_we_b3) fq_b3[fq_wa_b3] <= fq_wd_b3;
    end

    wire [2:0] fq_pop_cnt;
    wire [4:0] fq_head_next = fe_redirect ? 5'd0 : (fq_head_q + {2'd0, fq_pop_cnt});
    wire [4:0] fq_push_cnt  = f1_push_any ? {2'd0, f1_emit_cnt} : 5'd0;
    wire [4:0] fq_tail_next = fe_redirect ? 5'd0 : (fq_tail_q + fq_push_cnt);
    wire [4:0] fq_cnt_pre   = fq_cnt_q + fq_push_cnt;
    wire [4:0] fq_cnt_next  = fe_redirect ? 5'd0 : (fq_cnt_pre - {2'd0, fq_pop_cnt});

    function [7:0] calc_fq_ra;
        input [3:0] h;
        reg [1:0] r0, r1, rt;
        begin
            r0 = h[3:2]; r1 = h[3:2] + 2'd1; rt = h[1:0];
            calc_fq_ra = {r0, (2'd2 < rt) ? r1 : r0, (2'd1 < rt) ? r1 : r0, (2'd0 < rt) ? r1 : r0};
        end
    endfunction
    wire [7:0] fq_ra_next = calc_fq_ra(fq_head_next[3:0]);

    reg [3:0] fe_exc_cause_q;

    always @(posedge clk) begin
        if (!rst_fe_n) begin
            pc_w_q         <= reset_pc_i[31:2];
            fe_exc_hold_q  <= 1'b0;
            fe_exc_cause_q <= 4'd0;
            f1_v_q         <= 1'b0;
            f1_exc_q       <= 1'b0;
            f1_cause_q     <= 4'd0;
            f1_pc_w_q      <= 30'd0;
            f1_f0_npc_q    <= 30'd0;
            f1_exp_off0_q  <= 20'd0;
            f1_exp_hi_z_q  <= 1'b1;
            f1_exp_hi_o_q  <= 1'b0;
            f1_pa_tag_q    <= 20'd0;
            fq_head_q      <= 5'd0;
            fq_tail_q      <= 5'd0;
            fq_cnt_q       <= 5'd0;
            fq_v_q         <= 4'd0;
            fq_can_push4_q <= 1'b1;
            fq_ra_b0_q     <= 2'd0; fq_ra_b1_q <= 2'd0; fq_ra_b2_q <= 2'd0; fq_ra_b3_q <= 2'd0;
            fq_hrot0_q     <= 2'd0; fq_hrot1_q <= 2'd0; fq_hrot2_q <= 2'd0; fq_hrot3_q <= 2'd0;
        end else begin
            fq_ra_b0_q <= fq_ra_next[1:0]; fq_ra_b1_q <= fq_ra_next[3:2];
            fq_ra_b2_q <= fq_ra_next[5:4]; fq_ra_b3_q <= fq_ra_next[7:6];
            fq_hrot0_q <= fq_head_next[1:0]; fq_hrot1_q <= fq_head_next[1:0];
            fq_hrot2_q <= fq_head_next[1:0]; fq_hrot3_q <= fq_head_next[1:0];

            if (f1_exc_accept) fe_exc_cause_q <= f1_cause_q;

            if (fe_redirect) begin
                pc_w_q         <= fe_redirect_pc_w;
                fe_exc_hold_q  <= 1'b0;
                f1_v_q         <= 1'b0;
                f1_exc_q       <= 1'b0;
                fq_head_q      <= 5'd0;
                fq_tail_q      <= 5'd0;
                fq_cnt_q       <= 5'd0;
                fq_v_q         <= 4'd0;
                fq_can_push4_q <= 1'b1;
            end else begin
                if (f1_miss_rply) begin
                    pc_w_q <= f1_pc_w_q;
                    f1_v_q <= 1'b0;
                end else if (f1_override) begin
                    pc_w_q <= f1_true_next_pc_w;
                    f1_v_q <= 1'b0;
                end else if (!f1_stall && ic_ready) begin
                    if (f0_itlb_hit) begin
                        pc_w_q        <= f0_pred_next_pc_w;
                        f1_v_q        <= 1'b1;
                        f1_exc_q      <= 1'b0;
                        f1_pc_w_q     <= pc_w_q;
                        f1_f0_npc_q   <= f0_pred_next_pc_w;
                        f1_exp_off0_q <= f0_exp_off0_lo;
                        f1_exp_hi_z_q <= f0_exp_hi_z;
                        f1_exp_hi_o_q <= f0_exp_hi_o;
                        f1_pa_tag_q   <= mmu_i_rsp_paddr[31:12];
                    end else if (f0_itlb_fault) begin
                        fe_exc_hold_q <= 1'b1;
                        f1_v_q        <= 1'b1;
                        f1_exc_q      <= 1'b1;
                        f1_cause_q    <= mmu_i_rsp_cause;
                        f1_pc_w_q     <= pc_w_q;
                    end else begin
                        f1_v_q <= 1'b0;
                    end
                end else if (f1_exc_accept) begin
                    f1_v_q <= 1'b0;
                end

                fq_tail_q      <= fq_tail_next;
                fq_head_q      <= fq_head_next;
                fq_cnt_q       <= fq_cnt_next;
                fq_v_q         <= {(fq_cnt_next >= 5'd4), (fq_cnt_next >= 5'd3), (fq_cnt_next >= 5'd2), (fq_cnt_next >= 5'd1)};
                fq_can_push4_q <= (fq_cnt_next <= 5'd12);
            end
        end
    end

    // =========================================================================
    // 3. 4-SLOT FQ WINDOW -> 2-WIDE PHYSICAL / 4-INST MACRO-FUSION DECODE -> RN
    // =========================================================================
    // Only decode sl0 full 64b; sl1/sl2/sl3 skip 30b PC (u1_pc uses ONE 4:1 mux inside u_dec -> -65 LUT6, -100 Est.LCs!)
    wire [63:0] fq_r0 = fq_b0[fq_ra_b0_q], fq_r1 = fq_b1[fq_ra_b1_q], fq_r2 = fq_b2[fq_ra_b2_q], fq_r3 = fq_b3[fq_ra_b3_q];
    wire [63:0] fq_sl0 = (fq_hrot0_q == 2'd0) ? fq_r0 : (fq_hrot0_q == 2'd1) ? fq_r1 : (fq_hrot0_q == 2'd2) ? fq_r2 : fq_r3;
    wire [33:0] fq_s1_m = (fq_hrot1_q == 2'd0) ? {fq_r1[63:62], fq_r1[31:0]} :
                          (fq_hrot1_q == 2'd1) ? {fq_r2[63:62], fq_r2[31:0]} :
                          (fq_hrot1_q == 2'd2) ? {fq_r3[63:62], fq_r3[31:0]} : {fq_r0[63:62], fq_r0[31:0]};
    wire [33:0] fq_s2_m = (fq_hrot2_q == 2'd0) ? {fq_r2[63:62], fq_r2[31:0]} :
                          (fq_hrot2_q == 2'd1) ? {fq_r3[63:62], fq_r3[31:0]} :
                          (fq_hrot2_q == 2'd2) ? {fq_r0[63:62], fq_r0[31:0]} : {fq_r1[63:62], fq_r1[31:0]};
    wire [32:0] fq_s3_m = (fq_hrot3_q == 2'd0) ? {fq_r3[63], fq_r3[31:0]} :
                          (fq_hrot3_q == 2'd1) ? {fq_r0[63], fq_r0[31:0]} :
                          (fq_hrot3_q == 2'd2) ? {fq_r1[63], fq_r1[31:0]} : {fq_r2[63], fq_r2[31:0]};

    wire [3:0] fq_idx0 = fq_head_q[3:0], fq_idx1 = fq_head_q[3:0] + 4'd1, fq_idx2 = fq_head_q[3:0] + 4'd2, fq_idx3 = fq_head_q[3:0] + 4'd3;

    wire            d0_u0_v, d0_u1_v, d0_u0_chk, d0_u0_stop, d0_u0_fused;
    wire [DECW-1:0] d0_u0_pk, d0_u1_pk;
    wire [2:0]      d0_pop_cnt;
    wire [3:0]      d0_bp_fqi;

    decode_linux_2w #(.DECW(DECW)) u_dec (
        .cfg_l2_en  (!satp_q[31]),
        .fq_v       (fq_v_q),
        .fq_seq     ({1'b0, fq_s2_m[32], fq_s1_m[32], fq_sl0[62]}),
        .fq_exc     ({fq_s3_m[32], fq_s2_m[33], fq_s1_m[33], fq_sl0[63]}),
        .fq_i0      (fq_sl0[31:0]),  .fq_i1(fq_s1_m[31:0]),  .fq_i2(fq_s2_m[31:0]),  .fq_i3(fq_s3_m[31:0]),
        .fq_pc0     (fq_sl0[61:32]),
        .fq_r0_pc   (fq_r0[61:32]),  .fq_r1_pc(fq_r1[61:32]), .fq_r2_pc(fq_r2[61:32]), .fq_r3_pc(fq_r3[61:32]),
        .fq_hrot1   (fq_hrot1_q),
        .fq_idx0    (fq_idx0), .fq_idx1(fq_idx1), .fq_idx2(fq_idx2), .fq_idx3(fq_idx3),
        .u0_v       (d0_u0_v), .u1_v(d0_u1_v),
        .u0_is_chk  (d0_u0_chk), .u0_is_stop(d0_u0_stop), .u0_is_fused(d0_u0_fused),
        .u0_pack    (d0_u0_pk), .u1_pack(d0_u1_pk),
        .pop_cnt    (d0_pop_cnt), .bp_fq_idx(d0_bp_fqi)
    );

    wire [BPMW-1:0] d0_bp_meta_rd = fq_meta_ram[d0_bp_fqi];

    reg            rn_v0_q, rn_v1_q;
    reg [DECW-1:0] rn_u0_q, rn_u1_q;
    reg [BPMW-1:0] rn_bp_meta_q;

    wire disp0_en, disp1_en;
    wire rn_all_consumed = !rn_v0_q || (disp0_en && (!rn_v1_q || disp1_en));
    wire rn_shift_1      = rn_v0_q && rn_v1_q && disp0_en && !disp1_en;
    wire d0_push         = rn_all_consumed && d0_u0_v && rn_ready && !fe_redirect;
    wire rn_shift_refill = rn_shift_1 && d0_u0_v && rn_ready && !fe_redirect &&
                           !(rn_u1_q[5] && d0_u0_chk) &&
                           !rn_u1_q[6] && !rn_u1_q[111] && !d0_u0_stop;
    assign fq_pop_cnt    = d0_push         ? d0_pop_cnt :
                           rn_shift_refill ? (d0_u0_fused ? 3'd2 : 3'd1) : 3'd0;

    // Reset-free CE-gated RN payload registers (with zero-bubble 1-uop refill on rn_shift_1!)
    always @(posedge clk) begin
        if (d0_push) begin
            rn_u0_q      <= d0_u0_pk;
            rn_u1_q      <= d0_u1_pk;
            rn_bp_meta_q <= d0_bp_meta_rd;
        end else if (rn_shift_1 && !fe_redirect) begin
            rn_u0_q      <= rn_u1_q;
            if (rn_shift_refill) begin
                rn_u1_q <= d0_u0_pk;
                if (!rn_u1_q[5] && d0_u0_chk) rn_bp_meta_q <= d0_bp_meta_rd;
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_rn_n || fe_redirect) begin
            rn_v0_q <= 1'b0;
            rn_v1_q <= 1'b0;
        end else if (d0_push) begin
            rn_v0_q <= 1'b1;
            rn_v1_q <= d0_u1_v;
        end else if (rn_shift_1) begin
            rn_v0_q <= 1'b1;
            rn_v1_q <= rn_shift_refill;
        end else if (disp0_en) begin
            rn_v0_q <= 1'b0;
            rn_v1_q <= 1'b0;
        end
    end

    // Unpack RN u0 & u1 (DECW = 114 bits!)
    wire [DECW-1:0] rn_arr [0:1];
    assign rn_arr[0] = rn_u0_q; assign rn_arr[1] = rn_u1_q;

    wire [1:0]  r_dst [0:1];
    wire        r_exc [0:1];
    wire [2:0]  r_f3 [0:1], r_sysk [0:1];
    wire        r_auipc [0:1], r_jal [0:1], r_fused [0:1], r_f2_swp [0:1];
    wire [29:0] r_pc_w [0:1];
    wire [4:0]  r_rs1 [0:1], r_rs2 [0:1], r_rd [0:1];
    wire [5:0]  r_alu [0:1];
    wire        r_uimm [0:1], r_lui [0:1];
    wire [31:0] r_imm [0:1];
    wire        r_ld [0:1], r_st [0:1], r_br [0:1], r_jalr [0:1], r_mul [0:1], r_div [0:1], r_sys [0:1];
    wire        r_chk [0:1], r_li0 [0:1], r_zero [0:1], r_flex [0:1];
    wire [1:0]  r_sha [0:1];
    wire        r_l2_idx [0:1];
    wire [1:0]  r_l2_sh [0:1];

    genvar ru;
    generate
        for (ru = 0; ru < 2; ru = ru + 1) begin : g_unp
            wire [DECW-1:0] w = rn_arr[ru];
            assign r_dst[ru]    = w[113:112];
            assign r_exc[ru]    = w[111];
            assign r_l2_idx[ru] = w[110];
            assign r_l2_sh[ru]  = w[109:108];
            assign r_auipc[ru]  = w[107];
            assign r_jal[ru]    = w[106];
            assign r_fused[ru]  = w[105];
            assign r_f2_swp[ru] = w[104];
            assign r_pc_w[ru]   = w[103:74];
            assign r_rs1[ru]    = w[73:69];
            assign r_rs2[ru]    = w[68:64];
            assign r_rd[ru]     = w[63:59];
            assign r_alu[ru]    = w[58:53];
            assign r_f3[ru]     = w[52:50];
            assign r_sysk[ru]   = w[49:47];
            assign r_uimm[ru]   = w[46];
            assign r_lui[ru]    = w[45];
            assign r_imm[ru]    = w[44:13];
            assign r_ld[ru]     = w[12];
            assign r_st[ru]     = w[11];
            assign r_br[ru]     = w[10];
            assign r_jalr[ru]   = w[9];
            assign r_mul[ru]    = w[8];
            assign r_div[ru]    = w[7];
            assign r_sys[ru]    = w[6];
            assign r_chk[ru]    = w[5];
            assign r_li0[ru]    = w[4];
            assign r_zero[ru]   = w[3];
            assign r_sha[ru]    = w[2:1];
            assign r_flex[ru]   = w[0];
        end
    endgenerate

    // =========================================================================
    // 4. RENAME + DYNAMIC LOAD-BALANCED 2-WIDE DISPATCH STEERING
    // =========================================================================
    reg sys_inflight_q;
    reg div_inflight_q;
    reg [NCHK-1:0] div_inflight_brm_q;

    wire fl_can1, fl_can2, chk_can1;
    wire rob_can1, rob_can2, sq_can1, sq_can2;
    wire iqa_can1, iqb_can1, iqm_can1, iqm_can2;

    // Dynamic IQ-A -> IQ-B steering on pure-FF can_disp1_q (decode always maps flex->dst=1; cuts Path 3 -3 lev!)
    wire u0_flip_b = r_flex[0] && iqb_can1 && (!iqa_can1 || (rn_v1_q && !r_flex[1] && (r_dst[1] == 2'd1)));
    wire [1:0] u0_dst = u0_flip_b ? 2'd2 : r_dst[0];

    wire [1:0] u1_raw_dst = rn_v1_q ? r_dst[1] : 2'd0;
    wire u1_flip_b = rn_v1_q && r_flex[1] && ((u0_dst == 2'd1) || !iqa_can1) && (u0_dst != 2'd2) && iqb_can1;
    wire [1:0] u1_dst = u1_flip_b ? 2'd2 : u1_raw_dst;

    wire u0_res_ok = rn_ready && !fe_redirect && !sys_inflight_q && fl_can1 && rob_can1 &&
                     (!r_sys[0] || (rob_empty && sq_empty && !div_inflight_q)) &&
                     (!r_div[0] || !div_inflight_q) &&
                     (!r_chk[0] || chk_can1) &&
                     (!r_st[0]  || sq_can1) &&
                     ((u0_dst != 2'd1) || iqa_can1) &&
                     ((u0_dst != 2'd2) || iqb_can1) &&
                     ((u0_dst != 2'd3) || iqm_can1);

    assign disp0_en = rn_v0_q && u0_res_ok;

    wire u1_conflict = r_sys[0] || r_sys[1] || r_exc[0] || r_exc[1] ||
                       (r_div[0] && r_div[1]) || (r_div[1] && div_inflight_q) ||
                       (r_chk[0] && r_chk[1]) ||
                       (u0_dst == 2'd1 && u1_dst == 2'd1) ||
                       (u0_dst == 2'd2 && u1_dst == 2'd2);

    wire u1_res_ok = fl_can2 && rob_can2 && !u1_conflict &&
                     (!r_chk[1] || chk_can1) &&
                     (!r_st[1]  || (r_st[0] ? sq_can2 : sq_can1)) &&
                     ((u1_dst != 2'd1) || iqa_can1) &&
                     ((u1_dst != 2'd2) || iqb_can1) &&
                     ((u1_dst != 2'd3) || ((u0_dst == 2'd3) ? iqm_can2 : iqm_can1));

    assign disp1_en = disp0_en && rn_v1_q && u1_res_ok;

    wire [5:0]      u0_ps1, u0_ps2, u0_pd, u0_old_pd, u1_ps1, u1_ps2, u1_pd, u1_old_pd;
    wire            u0_alloc_pd, u1_alloc_pd;
    wire [NCHK-1:0] u0_brmask, u1_brmask;
    wire [CHKW-1:0] u0_chk_id, u1_chk_id;
    wire            u0_rdy1, u0_rdy2, u1_rdy1, u1_rdy2;

    wire        cm0_v, cm1_v, cm0_alloc_pd, cm1_alloc_pd, cm0_free_v, cm1_free_v, cm0_is_store, cm1_is_store;
    wire [5:0]  cm0_old_pd, cm1_old_pd;
    wire [1:0]  sq_commit_cnt;

    wire        uw_active, uw_busy_q, uw0_v, uw1_v;
    wire [4:0]  uw0_rd, uw1_rd;
    wire [5:0]  uw0_old_pd, uw1_old_pd;

    wire        wk0_v, wk1_v, wk2_v;
    wire [5:0]  wk0_rd, wk1_rd, wk2_rd;

    rename_rat_2w #(.NCHK(NCHK), .CHKW(CHKW)) u_rn (
        .clk           (clk),          .rst_n        (rst_rn_n),
        .u0_v          (rn_v0_q),      .u0_rs1       (r_rs1[0]),     .u0_rs2(r_rs2[0]), .u0_rd(r_rd[0]),
        .u0_is_li0     (r_li0[0]),     .u0_is_br     (r_chk[0]),
        .u1_v          (rn_v1_q),      .u1_rs1       (r_rs1[1]),     .u1_rs2(r_rs2[1]), .u1_rd(r_rd[1]),
        .u1_is_li0     (r_li0[1]),     .u1_is_br     (r_chk[1]),
        .disp0_en      (disp0_en),     .disp1_en     (disp1_en),
        .fl_can1       (fl_can1),      .fl_can2      (fl_can2),
        .chk_can1      (chk_can1),     .rn_ready     (rn_ready),
        .u0_ps1        (u0_ps1),       .u0_ps2       (u0_ps2),       .u0_pd(u0_pd),     .u0_old_pd(u0_old_pd),
        .u0_alloc_pd   (u0_alloc_pd),  .u0_brmask    (u0_brmask),    .u0_chk_id(u0_chk_id),
        .u1_ps1        (u1_ps1),       .u1_ps2       (u1_ps2),       .u1_pd(u1_pd),     .u1_old_pd(u1_old_pd),
        .u1_alloc_pd   (u1_alloc_pd),  .u1_brmask    (u1_brmask),    .u1_chk_id(u1_chk_id),
        .wk0_v         (wk0_v),        .wk0_rd       (wk0_rd),
        .wk1_v         (wk1_v),        .wk1_rd       (wk1_rd),
        .wk2_v         (wk2_v),        .wk2_rd       (wk2_rd),
        .u0_rdy1       (u0_rdy1),      .u0_rdy2      (u0_rdy2),
        .u1_rdy1       (u1_rdy1),      .u1_rdy2      (u1_rdy2),
        .cm0_v         (cm0_v),        .cm0_alloc_pd (cm0_alloc_pd),
        .cm0_free_v    (cm0_free_v),   .cm0_old_pd   (cm0_old_pd),
        .cm1_v         (cm1_v),        .cm1_alloc_pd (cm1_alloc_pd),
        .cm1_free_v    (cm1_free_v),   .cm1_old_pd   (cm1_old_pd),
        .uw_active     (uw_active),    .uw_busy_q    (uw_busy_q),
        .uw0_v         (uw0_v),        .uw0_rd       (uw0_rd),       .uw0_old_pd(uw0_old_pd),
        .uw1_v         (uw1_v),        .uw1_rd       (uw1_rd),       .uw1_old_pd(uw1_old_pd),
        .br_resolve_ok (br_resolve_ok),.br_resolve_id(br_resolve_id),
        .br_mispred    (br_mispred),   .br_mispred_id(br_mispred_id),
        .trap_flush    (pipe_flush)
    );

    assign rn_bp_chk_save_v    = (disp0_en && r_chk[0]) || (disp1_en && r_chk[1]);
    assign rn_bp_chk_save_id   = (disp0_en && r_chk[0]) ? u0_chk_id : u1_chk_id;
    assign rn_bp_chk_save_meta = rn_bp_meta_q;

    wire [4:0] disp0_rob_idx, disp1_rob_idx;
    wire [3:0] sq_tail_cur;
    wire [2:0] sq_alloc0_idx, sq_alloc1_idx;
    wire       sq_drain_ready;

    // =========================================================================
    // 5. SPLIT ISSUE QUEUES: IQ-A (P0 S2+BM), IQ-B (P1 BR/F2/MUL/DIV/SYS), IQ-M (2W LSU)
    // =========================================================================
    // PAYA (46b): {rob[45:41], alu[40:35], sha[34:33], uimm[32], imm[31:0]} (-3 RAM32M!)
    localparam integer PAYA_W = 46;
    // PAYB (94b): {rob, alu, sha, uimm, auipc, jal, br, fused, f2swp, jalr, mul, div, sys, sysk, f3, chkid, pc_w, imm}
    localparam integer PAYB_W = 5 + 6 + 2 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 3 + 3 + CHKW + 30 + 32; // = 94 bits
    // PAYM (48b): {rob[47:43], sqt[42:39], f3[38:36], l2_idx[35], l2_sh[34:33], pad[32], imm[31:0]}
    localparam integer PAYM_W = 48;

    wire [PAYA_W-1:0] u0_paya = {disp0_rob_idx, r_alu[0], r_sha[0], r_uimm[0], r_imm[0]};
    wire [PAYA_W-1:0] u1_paya = {disp1_rob_idx, r_alu[1], r_sha[1], r_uimm[1], r_imm[1]};

    // Pre-add +1 for fused F2 branch PC at dispatch -> eliminates serial +1 adder in Pipe 1 EX!
    wire [29:0] u0_b_pc_w = (r_br[0] && r_fused[0]) ? (r_pc_w[0] + 30'd1) : r_pc_w[0];
    wire [29:0] u1_b_pc_w = (r_br[1] && r_fused[1]) ? (r_pc_w[1] + 30'd1) : r_pc_w[1];
    wire [PAYB_W-1:0] u0_payb = {disp0_rob_idx, r_alu[0], r_sha[0], r_uimm[0], r_auipc[0], r_jal[0],
                                 r_br[0], (r_br[0] && r_fused[0]), r_f2_swp[0], r_jalr[0],
                                 r_mul[0], r_div[0], r_sys[0], r_sysk[0], r_f3[0], u0_chk_id, u0_b_pc_w, r_imm[0]};
    wire [PAYB_W-1:0] u1_payb = {disp1_rob_idx, r_alu[1], r_sha[1], r_uimm[1], r_auipc[1], r_jal[1],
                                 r_br[1], (r_br[1] && r_fused[1]), r_f2_swp[1], r_jalr[1],
                                 r_mul[1], r_div[1], r_sys[1], r_sysk[1], r_f3[1], u1_chk_id, u1_b_pc_w, r_imm[1]};

    wire [3:0] u0_sq_tag   = r_st[0] ? {1'b0, sq_tail_cur[2:0]} : sq_tail_cur;
    wire [3:0] sq_after_u0 = sq_tail_cur + {3'd0, (disp0_en && r_st[0])};
    wire [3:0] u1_sq_tag   = r_st[1] ? {1'b0, sq_after_u0[2:0]} : sq_after_u0;

    wire [PAYM_W-1:0] u0_paym = {disp0_rob_idx, u0_sq_tag, r_f3[0], r_l2_idx[0], r_l2_sh[0], 1'b0, r_imm[0]};
    wire [PAYM_W-1:0] u1_paym = {disp1_rob_idx, u1_sq_tag, r_f3[1], r_l2_idx[1], r_l2_sh[1], 1'b0, r_imm[1]};

    // IQ-A Dispatch
    wire u0_to_a = disp0_en && (u0_dst == 2'd1);
    wire u1_to_a = disp1_en && (u1_dst == 2'd1);
    wire              iqa_d0_v   = u0_to_a || u1_to_a;
    wire [5:0]        iqa_d0_rs1 = u0_to_a ? u0_ps1 : u1_ps1;
    wire [5:0]        iqa_d0_rs2 = u0_to_a ? u0_ps2 : u1_ps2;
    wire [5:0]        iqa_d0_pd  = u0_to_a ? u0_pd  : u1_pd;
    wire              iqa_d0_r1  = u0_to_a ? (r_lui[0] ? 1'b1 : u0_rdy1) : (r_lui[1] ? 1'b1 : u1_rdy1);
    wire              iqa_d0_r2  = u0_to_a ? (!r_uimm[0] ? u0_rdy2 : 1'b1)
                                           : (!r_uimm[1] ? u1_rdy2 : 1'b1);
    wire [NCHK-1:0]   iqa_d0_brm = u0_to_a ? u0_brmask : u1_brmask;
    wire              iqa_d0_wr  = (iqa_d0_pd != 6'd0);
    wire [PAYA_W-1:0] iqa_d0_pay = u0_to_a ? u0_paya : u1_paya;

    // IQ-B Dispatch
    wire u0_to_b = disp0_en && (u0_dst == 2'd2);
    wire u1_to_b = disp1_en && (u1_dst == 2'd2);
    wire              iqb_d0_v   = u0_to_b || u1_to_b;
    wire [5:0]        iqb_d0_rs1 = u0_to_b ? u0_ps1 : u1_ps1;
    wire [5:0]        iqb_d0_rs2 = u0_to_b ? u0_ps2 : u1_ps2;
    wire [5:0]        iqb_d0_pd  = u0_to_b ? u0_pd  : u1_pd;
    wire u0_b_use1 = !r_lui[0] && !r_auipc[0] && !r_jal[0] &&
                     !(r_sys[0] && (r_sysk[0] == 3'd1 || r_sysk[0] == 3'd2 || r_sysk[0] == 3'd6 || (r_sysk[0] == 3'd0 && r_f3[0][2])));
    wire u1_b_use1 = !r_lui[1] && !r_auipc[1] && !r_jal[1] &&
                     !(r_sys[1] && (r_sysk[1] == 3'd1 || r_sysk[1] == 3'd2 || r_sysk[1] == 3'd6 || (r_sysk[1] == 3'd0 && r_f3[1][2])));
    wire u0_b_use2 = r_br[0] || (r_sys[0] && (r_sysk[0] == 3'd3 || r_sysk[0] == 3'd5)) || (!r_uimm[0] && !r_jalr[0] && !r_sys[0]);
    wire u1_b_use2 = r_br[1] || (r_sys[1] && (r_sysk[1] == 3'd3 || r_sysk[1] == 3'd5)) || (!r_uimm[1] && !r_jalr[1] && !r_sys[1]);
    wire              iqb_d0_r1  = u0_to_b ? (u0_b_use1 ? u0_rdy1 : 1'b1) : (u1_b_use1 ? u1_rdy1 : 1'b1);
    wire              iqb_d0_r2  = u0_to_b ? (u0_b_use2 ? u0_rdy2 : 1'b1) : (u1_b_use2 ? u1_rdy2 : 1'b1);
    wire [NCHK-1:0]   iqb_d0_brm = u0_to_b ? u0_brmask : u1_brmask;
    wire u0_is_amo = r_sys[0] && (r_sysk[0] == 3'd5);
    wire u1_is_amo = r_sys[1] && (r_sysk[1] == 3'd5);
    wire              iqb_d0_flg = u0_to_b ? (r_div[0] || u0_is_amo) : (r_div[1] || u1_is_amo);
    wire              iqb_d0_wr  = ((iqb_d0_pd != 6'd0) && !(u0_to_b ? u0_is_amo : u1_is_amo)) || iqb_d0_flg;
    wire              iqb_d0_br  = u0_to_b ? r_chk[0] : r_chk[1];
    wire              iqb_d0_f2  = u0_to_b ? (r_br[0] && r_fused[0]) : (r_br[1] && r_fused[1]);
    wire [PAYB_W-1:0] iqb_d0_pay = u0_to_b ? u0_payb : u1_payb;

    // IQ-M Dispatch (ALLOW_D1=1 Even/Odd Banked RAM32M -> 2 mem ops/cycle!)
    wire u0_to_m = disp0_en && (u0_dst == 2'd3);
    wire u1_to_m = disp1_en && (u1_dst == 2'd3);
    wire              iqm_d0_v   = u0_to_m || u1_to_m;
    wire              iqm_d1_v   = u0_to_m && u1_to_m;
    wire [5:0]        iqm_d0_rs1 = u0_to_m ? u0_ps1 : u1_ps1;
    wire [5:0]        iqm_d0_rs2 = u0_to_m ? u0_ps2 : u1_ps2;
    wire [5:0]        iqm_d0_pd  = u0_to_m ? u0_pd  : u1_pd;
    wire              iqm_d0_r1  = u0_to_m ? u0_rdy1 : u1_rdy1;
    wire              iqm_d0_r2  = u0_to_m ? ((r_st[0] || r_l2_idx[0]) ? u0_rdy2 : 1'b1)
                                           : ((r_st[1] || r_l2_idx[1]) ? u1_rdy2 : 1'b1);
    wire [NCHK-1:0]   iqm_d0_brm = u0_to_m ? u0_brmask : u1_brmask;
    wire              iqm_d0_flg = u0_to_m ? r_ld[0] : r_ld[1]; // 1 = LOAD, 0 = STORE!
    wire [PAYM_W-1:0] iqm_d0_pay = u0_to_m ? u0_paym : u1_paym;

    wire              iqm_d1_r2  = (r_st[1] || r_l2_idx[1]) ? u1_rdy2 : 1'b1;

    wire              p0_is_v, p0_is_wk_v;
    wire [5:0]        p0_is_rs1, p0_is_rs2, p0_is_pd;
    wire [NCHK-1:0]   p0_is_brm;
    wire [PAYA_W-1:0] p0_is_pay;

    wire              p1_is_v, p1_is_wk_v, p1_is_div_flag, p1_is_fused;
    wire [5:0]        p1_is_rs1, p1_is_rs2, p1_is_pd;
    wire [NCHK-1:0]   p1_is_brm;
    wire [PAYB_W-1:0] p1_is_pay;

    wire              p2_is_v, p2_is_is_ld;
    wire [1:0]        p2_is_st_mode;
    wire [5:0]        p2_is_rs1, p2_is_rs2, p2_is_pd;
    wire [NCHK-1:0]   p2_is_brm;
    wire [PAYM_W-1:0] p2_is_pay;

    wire div_busy, div_near_done, div_pre_fix, div_fixing_v, div_done_v;
    wire [31:0] div_fix_res_comb, div_res_out;
    wire lsu_busy, lsu_hold_busy, lsu_m1_busy;
    wire u_dc_snoop_ack, u_dc_snoop_dirty;
    wire u_iqa_can2, u_iqa_any, u_iqa_flag, u_iqa_f2;
    wire [1:0] u_iqa_stm, u_iqb_stm;
    wire u_iqb_can2, u_iqb_any;
    wire u_iqm_any, u_iqm_wkv, u_iqm_f2;
    wire [7:0] u_sq_addr_v;
    wire u_cm0_fused, u_cm1_fused;

    // Zero-Skid IQ-M Issue Gate (pure-FF rob_h0_replay_q severs u_rob -> u_iqm!)
    wire iq_m_en_fast  = !lsu_busy && !rob_h0_replay_q && !rob_replay_fire_q && (!replay_nospec_q || (!p2_m0_v_q && !lsu_m1_busy));
    wire iq_m_std_fast = iq_m_en_fast;

    iq_age_matrix #(.N(N_IQA), .PAYLOADW(PAYA_W), .BRW(NCHK), .ALLOW_D1(0), .ORDERED_ST_LD(0), .SPLIT_STA_STD(0)) u_iqa (
        .clk(clk), .rst_n(rst_iq_n),
        .br_flush(br_m_iqa_q), .br_flush_mask(br_f_iqa_q),
        .br_resolve_ok(br_resolve_ok), .br_resolve_mask(br_resolve_mask),
        .trap_flush(pipe_flush),
        .disp0_v(iqa_d0_v), .disp0_rs1(iqa_d0_rs1), .disp0_rs2(iqa_d0_rs2), .disp0_pd(iqa_d0_pd),
        .disp0_rdy1(iqa_d0_r1), .disp0_rdy2(iqa_d0_r2), .disp0_brmask(iqa_d0_brm),
        .disp0_flag(1'b0), .disp0_wr(iqa_d0_wr), .disp0_br(1'b0), .disp0_f2(1'b0), .disp0_pay(iqa_d0_pay),
        .disp1_v(1'b0), .disp1_rs1(6'd0), .disp1_rs2(6'd0), .disp1_pd(6'd0),
        .disp1_rdy1(1'b1), .disp1_rdy2(1'b1), .disp1_brmask({NCHK{1'b0}}),
        .disp1_flag(1'b0), .disp1_wr(1'b0), .disp1_br(1'b0), .disp1_f2(1'b0), .disp1_pay({PAYA_W{1'b0}}),
        .can_disp1(iqa_can1), .can_disp2(u_iqa_can2), .any_valid(u_iqa_any),
        .wk0_v(wk0_v), .wk0_rd(wk0_rd), .wk1_v(wk1_v), .wk1_rd(wk1_rd),
        .wk2_v(wk2_v), .wk2_rd(wk2_rd),
        .issue_en(1'b1), .issue_wr_en(1'b1), .issue_multi_en(1'b0), .issue_br_en(1'b1), .issue_std_en(1'b0),
        .iss_v(p0_is_v), .iss_wk_v(p0_is_wk_v), .iss_rs1(p0_is_rs1), .iss_rs2(p0_is_rs2),
        .iss_pd(p0_is_pd), .iss_flag(u_iqa_flag), .iss_f2(u_iqa_f2), .iss_st_mode(u_iqa_stm), .iss_brmask(p0_is_brm), .iss_pay(p0_is_pay)
    );

    iq_age_matrix #(.N(N_IQB), .PAYLOADW(PAYB_W), .BRW(NCHK), .ALLOW_D1(0), .ORDERED_ST_LD(0), .SPLIT_STA_STD(0)) u_iqb (
        .clk(clk), .rst_n(rst_iq_n),
        .br_flush(br_m_iqb_q), .br_flush_mask(br_f_iqb_q),
        .br_resolve_ok(br_resolve_ok), .br_resolve_mask(br_resolve_mask),
        .trap_flush(pipe_flush),
        .disp0_v(iqb_d0_v), .disp0_rs1(iqb_d0_rs1), .disp0_rs2(iqb_d0_rs2), .disp0_pd(iqb_d0_pd),
        .disp0_rdy1(iqb_d0_r1), .disp0_rdy2(iqb_d0_r2), .disp0_brmask(iqb_d0_brm),
        .disp0_flag(iqb_d0_flg), .disp0_wr(iqb_d0_wr), .disp0_br(iqb_d0_br), .disp0_f2(iqb_d0_f2), .disp0_pay(iqb_d0_pay),
        .disp1_v(1'b0), .disp1_rs1(6'd0), .disp1_rs2(6'd0), .disp1_pd(6'd0),
        .disp1_rdy1(1'b1), .disp1_rdy2(1'b1), .disp1_brmask({NCHK{1'b0}}),
        .disp1_flag(1'b0), .disp1_wr(1'b0), .disp1_br(1'b0), .disp1_f2(1'b0), .disp1_pay({PAYB_W{1'b0}}),
        .can_disp1(iqb_can1), .can_disp2(u_iqb_can2), .any_valid(u_iqb_any),
        .wk0_v(wk0_v), .wk0_rd(wk0_rd), .wk1_v(wk1_v), .wk1_rd(wk1_rd),
        .wk2_v(wk2_v), .wk2_rd(wk2_rd),
        .issue_en(1'b1), .issue_wr_en(!div_near_done && !div_pre_fix),
        .issue_multi_en(1'b1),
        .issue_br_en(!(p1_is_v && p1_is_fused)), .issue_std_en(1'b0),
        .iss_v(p1_is_v), .iss_wk_v(p1_is_wk_v), .iss_rs1(p1_is_rs1), .iss_rs2(p1_is_rs2),
        .iss_pd(p1_is_pd), .iss_flag(p1_is_div_flag), .iss_f2(p1_is_fused), .iss_st_mode(u_iqb_stm), .iss_brmask(p1_is_brm), .iss_pay(p1_is_pay)
    );

    iq_age_matrix #(.N(N_IQM), .PAYLOADW(PAYM_W), .BRW(NCHK), .ALLOW_D1(1), .ORDERED_ST_LD(1), .SPLIT_STA_STD(1)) u_iqm (
        .clk(clk), .rst_n(rst_iq_n),
        .br_flush(br_m_iqm_q), .br_flush_mask(br_f_iqm_q),
        .br_resolve_ok(br_resolve_ok), .br_resolve_mask(br_resolve_mask),
        .trap_flush(pipe_flush),
        .disp0_v(iqm_d0_v), .disp0_rs1(iqm_d0_rs1), .disp0_rs2(iqm_d0_rs2), .disp0_pd(iqm_d0_pd),
        .disp0_rdy1(iqm_d0_r1), .disp0_rdy2(iqm_d0_r2), .disp0_brmask(iqm_d0_brm),
        .disp0_flag(iqm_d0_flg), .disp0_wr(1'b0), .disp0_br(1'b0), .disp0_f2(1'b0), .disp0_pay(iqm_d0_pay),
        .disp1_v(iqm_d1_v), .disp1_rs1(u1_ps1), .disp1_rs2(u1_ps2), .disp1_pd(u1_pd),
        .disp1_rdy1(u1_rdy1), .disp1_rdy2(iqm_d1_r2),
        .disp1_brmask(u1_brmask), .disp1_flag(r_ld[1]), .disp1_wr(1'b0), .disp1_br(1'b0), .disp1_f2(1'b0), .disp1_pay(u1_paym),
        .can_disp1(iqm_can1), .can_disp2(iqm_can2), .any_valid(u_iqm_any),
        .wk0_v(wk0_v), .wk0_rd(wk0_rd), .wk1_v(wk1_v), .wk1_rd(wk1_rd),
        .wk2_v(wk2_v), .wk2_rd(wk2_rd),
        .issue_en(iq_m_en_fast), .issue_wr_en(iq_m_en_fast), .issue_multi_en(1'b0), .issue_br_en(1'b1), .issue_std_en(iq_m_std_fast),
        .iss_v(p2_is_v), .iss_wk_v(u_iqm_wkv), .iss_rs1(p2_is_rs1), .iss_rs2(p2_is_rs2),
        .iss_pd(p2_is_pd), .iss_flag(p2_is_is_ld), .iss_f2(u_iqm_f2), .iss_st_mode(p2_is_st_mode), .iss_brmask(p2_is_brm), .iss_pay(p2_is_pay)
    );

    // =========================================================================
    // 6. 64x32 6R4W DOUBLE-PUMPED clk_2x RAMB18E1 SDP PRF (12x RAMB18E1, 0 RAM64M!)
    // =========================================================================
    wire [31:0] op0, op1, op2, op3, op4, op5;
    wire        w0_v_prf, w1_v_prf, w3_v_prf;
    wire [5:0]  w0_rd_prf, w1_rd_prf, w3_rd_prf;
    wire [31:0] w0_data_prf, w1_data_prf, w3_data_prf;
    wire        fwd_a0_v, fwd_a1_v, fwd_ld_v;
    wire [5:0]  fwd_a0_rd, fwd_a1_rd, fwd_ld_rd;

    prf_2x_6r3w u_prf (
        .clk(clk), .clk_2x(clk_2x), .rst_n(rst_ex_n), .rst_2x_n(rst_2x_a_n), .ph0_2x(ph0_2x), .ph1_2x(ph1_2x),
        .raddr0(p0_is_rs1), .raddr1(p0_is_rs2),
        .raddr2(p1_is_rs1), .raddr3(p1_is_rs2),
        .raddr4(p2_is_rs1), .raddr5(p2_is_rs2),
        .w0_v(w0_v_prf), .w0_rd(w0_rd_prf), .w0_data(w0_data_prf),
        .w1_v(w1_v_prf), .w1_rd(w1_rd_prf), .w1_data(w1_data_prf),
        .w3_v(w3_v_prf), .w3_rd(w3_rd_prf), .w3_data(w3_data_prf),
        .fwd_a0_v(fwd_a0_v), .fwd_a0_rd(fwd_a0_rd),
        .fwd_a1_v(fwd_a1_v), .fwd_a1_rd(fwd_a1_rd),
        .fwd_ld_v(fwd_ld_v), .fwd_ld_rd(fwd_ld_rd),
        .op0(op0), .op1(op1), .op2(op2), .op3(op3), .op4(op4), .op5(op5)
    );

    // =========================================================================
    // 7. EXECUTE PIPES: P0 (DSP48 S2+BM), P1 (DSP48+1C-MUL+BR/F2+DIV+PRIV), P2 (LSU)
    // =========================================================================

    // ---- PIPE 0: Pure clk_2x DSP48E1 ALU0 + Full Shifter + Full Bitmanip (-2 DSP, -150 LCs!) ----
    reg               p0_ex_v_q, p0_wb_v_q;
    reg  [5:0]        p0_ex_pd_q, p0_wb_pd_q;
    reg  [4:0]        p0_wb_rob_q;
    reg  [NCHK-1:0]   p0_ex_brm_q, p0_wb_brm_q;
    reg  [PAYA_W-1:0] p0_ex_pay_q;

    wire p0_is_killed = pipe_flush || (br_mispred && |(p0_is_brm & br_flush_mask));
    wire p0_ex_killed = pipe_flush || (br_mispred && |(p0_ex_brm_q & br_flush_mask));
    wire p0_wb_ok     = p0_wb_v_q && !pipe_flush && !(br_mispred && |(p0_wb_brm_q & br_flush_mask));

    wire [4:0]  p0_ex_rob    = p0_ex_pay_q[45:41];
    wire [5:0]  p0_ex_alu    = p0_ex_pay_q[40:35];
    wire [1:0]  p0_ex_sha    = p0_ex_pay_q[34:33];
    wire        p0_ex_uimm   = p0_ex_pay_q[32];
    wire [31:0] p0_ex_imm    = p0_ex_pay_q[31:0];

    wire [31:0] p0_res_q;
    wire        u_p0_slt_ex;
    alu_dsp48_2x #(.ENABLE_BITMANIP(1), .ENABLE_SHIFTER(1)) u_alu0 (
        .clk(clk), .clk_2x(clk_2x), .rst_n(rst_ex_n), .ph0_2x(ph0_2x), .ph1_2x(ph1_2x),
        .alu_op(p0_ex_alu), .shadd_pre(p0_ex_sha),
        .a(op0), .b(p0_ex_uimm ? p0_ex_imm : op1),
        .res_q(p0_res_q), .slt_ex_o(u_p0_slt_ex)
    );

    // ---- PIPE 1: Pure DSP48E1 ALU1 + 1-Cycle clk_2x MUL + Branch/F2/JALR + DIV + Priv ----
    reg               p1_ex_v_q, p1_wb_v_q, p1_wb_pd_nz_q, p1_wb_is_f2_q;
    reg  [1:0]        w1_mux_sel_q;
    reg  [5:0]        p1_ex_pd_q, p1_wb_pd_q;
    reg  [4:0]        p1_wb_rob_q;
    reg  [31:0]       p1_wb_spec_data_q;
    reg  [NCHK-1:0]   p1_ex_brm_q, p1_wb_brm_q;
    reg  [PAYB_W-1:0] p1_ex_pay_q;

    wire [31:0]     p1_ex_imm   = p1_ex_pay_q[31:0];
    wire [29:0]     p1_ex_pc_w  = p1_ex_pay_q[61:32];
    wire [CHKW-1:0] p1_ex_chk   = p1_ex_pay_q[62 + CHKW - 1 : 62];
    localparam integer B1 = 62 + CHKW;
    wire [2:0]      p1_ex_f3    = p1_ex_pay_q[B1 + 2 : B1];
    wire [2:0]      p1_ex_sysk  = p1_ex_pay_q[B1 + 5 : B1 + 3];
    wire            p1_ex_sys   = p1_ex_pay_q[B1 + 6];
    wire            p1_ex_div   = p1_ex_pay_q[B1 + 7];
    wire            p1_ex_mul   = p1_ex_pay_q[B1 + 8];
    wire            p1_ex_jalr  = p1_ex_pay_q[B1 + 9];
    wire            p1_ex_f2swp = p1_ex_pay_q[B1 + 10];
    wire            p1_ex_fused = p1_ex_pay_q[B1 + 11];
    wire            p1_ex_br    = p1_ex_pay_q[B1 + 12];
    wire            p1_ex_jal   = p1_ex_pay_q[B1 + 13];
    wire            p1_ex_auipc = p1_ex_pay_q[B1 + 14];
    wire            p1_ex_uimm  = p1_ex_pay_q[B1 + 15];
    wire [1:0]      p1_ex_sha   = p1_ex_pay_q[B1 + 17 : B1 + 16];
    wire [5:0]      p1_ex_alu   = p1_ex_pay_q[B1 + 23 : B1 + 18];
    wire [4:0]      p1_ex_rob   = p1_ex_pay_q[B1 + 28 : B1 + 24];

    wire p1_is_killed = pipe_flush || (br_mispred && |(p1_is_brm & br_flush_mask));
    wire p1_ex_killed = pipe_flush || (br_mispred && |(p1_ex_brm_q & br_flush_mask));
    wire p1_ex_fire   = p1_ex_v_q && !p1_ex_killed;
    wire p1_wb_ok     = p1_wb_v_q && !pipe_flush && !(br_mispred && |(p1_wb_brm_q & br_flush_mask));

    wire [31:0] p1_alu_a = p1_ex_auipc ? {p1_ex_pc_w, 2'b00} : op2;
    wire [31:0] p1_alu_b = p1_ex_uimm ? (p1_ex_fused ? {{20{p1_ex_imm[11]}}, p1_ex_imm[11:0]} : p1_ex_imm) : op3;
    wire [31:0] p1_alu_res_q;
    wire        p1_slt_ex;
    wire        p1_ex_is_slt = !p1_ex_sys && (!p1_ex_br || p1_ex_fused) && !p1_ex_jalr && !p1_ex_jal && !p1_ex_mul && !p1_ex_div &&
                               ((p1_ex_alu == 6'd3) || (p1_ex_alu == 6'd4));

    alu_dsp48_2x #(.ENABLE_BITMANIP(0), .ENABLE_SHIFTER(0)) u_alu1 (
        .clk(clk), .clk_2x(clk_2x), .rst_n(rst_ex_n), .ph0_2x(ph0_2x), .ph1_2x(ph1_2x),
        .alu_op(p1_ex_alu), .shadd_pre(p1_ex_sha),
        .a(p1_alu_a), .b(p1_alu_b), .res_q(p1_alu_res_q), .slt_ex_o(p1_slt_ex)
    );

    wire        mul_wb_v_raw;
    wire [31:0] mul_wb_res;
    dsp_mul_1cyc_2x u_mul (
        .clk(clk), .clk_2x(clk_2x), .rst_n(rst_ex_n), .rst_2x_n(rst_2x_b_n), .ph0_2x(ph0_2x), .ph1_2x(ph1_2x),
        .v_in(p1_ex_fire && p1_ex_mul),
        .funct3_lo(p1_ex_f3[1:0]), .op_a(op2), .op_b(op3),
        .v_out(mul_wb_v_raw), .res_out(mul_wb_res)
    );

    // ---- F2 Fused Branch 2nd-Cycle Comparison & Branch/JALR Resolution ----
    reg               f2_cmp_v_q, f2_cmp_swp_q;
    reg [31:0]        f2_cmp_op3_q;
    reg [2:0]         f2_cmp_f3_q;
    reg [CHKW-1:0]    f2_cmp_chk_q;
    reg [4:0]         f2_cmp_rob_q;
    reg [NCHK-1:0]    f2_cmp_brm_q;
    reg [29:0]        f2_cmp_fall_tgt_q, f2_cmp_fetch_pc_w_q;
    reg [BPMW_EX-1:0] f2_cmp_meta_q;

    reg               f2_rob_done_v_q;
    reg [4:0]         f2_rob_done_rob_q;
    reg [NCHK-1:0]    f2_rob_done_brm_q;
    reg [31:0]        f2_rob_done_data_q;

    wire [31:0] w1_mux_data;
    wire [31:0] f2_lhs = f2_cmp_swp_q ? f2_cmp_op3_q : w1_mux_data;
    wire [31:0] f2_rhs = f2_cmp_swp_q ? w1_mux_data  : f2_cmp_op3_q;
    wire [31:0] br_lhs = f2_cmp_v_q ? f2_lhs : op2;
    wire [31:0] br_rhs = f2_cmp_v_q ? f2_rhs : op3;
    wire [2:0]  br_f3  = f2_cmp_v_q ? f2_cmp_f3_q : p1_ex_f3;

    wire [32:0] br_diff = {1'b0, br_lhs} - {1'b0, br_rhs};
    wire        br_lt_u = br_diff[32];
    wire        br_lt_s = (br_lhs[31] ^ br_rhs[31]) ? br_lhs[31] : br_diff[31];
    wire [31:0] br_xor  = br_lhs ^ br_rhs;
    wire        br_eq   = ~(|br_xor[7:0]) & ~(|br_xor[15:8]) & ~(|br_xor[23:16]) & ~(|br_xor[31:24]);
    reg         br_cond_taken;
    always @(*) begin
        case (br_f3)
            3'b000: br_cond_taken =  br_eq;   3'b001: br_cond_taken = !br_eq;
            3'b100: br_cond_taken =  br_lt_s; 3'b101: br_cond_taken = !br_lt_s;
            3'b110: br_cond_taken =  br_lt_u; 3'b111: br_cond_taken = !br_lt_u;
            default: br_cond_taken = 1'b0;
        endcase
    end

    // Hard DSP48E1 30-Bit Branch Taken Target (PREG=1, CEP=1 -> deletes 30b adder + f2_cmp_taken_tgt_q!)
    wire [29:0] br_imm_w     = p1_ex_fused ? {{19{p1_ex_imm[31]}}, p1_ex_imm[31:21]} : p1_ex_imm[31:2];
    wire [47:0] br_tgt_dsp_p;
    wire [29:0] u_bt_ac; wire [17:0] u_bt_bc; wire [47:0] u_bt_pc; wire [3:0] u_bt_co;
    wire        u_bt_cc, u_bt_ms, u_bt_ov, u_bt_ud, u_bt_pd, u_bt_pbd;
    DSP48E1 #(
        .USE_MULT("NONE"), .USE_DPORT("FALSE"), .USE_SIMD("ONE48"), .USE_PATTERN_DETECT("NO_PATDET"),
        .A_INPUT("DIRECT"), .B_INPUT("DIRECT"),
        .AREG(0), .BREG(0), .CREG(0), .DREG(0), .ADREG(0), .MREG(0), .PREG(1),
        .ACASCREG(0), .BCASCREG(0), .OPMODEREG(0), .ALUMODEREG(0), .INMODEREG(0), .CARRYINREG(0), .CARRYINSELREG(0)
    ) u_br_tgt_dsp (
        .CLK(clk),
        .A({18'd0, br_imm_w[29:18]}), .B(br_imm_w[17:0]), .C({18'd0, p1_ex_pc_w}), .D(25'd0),
        .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
        .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000), .OPMODE(7'b011_00_11), .ALUMODE(4'b0000),
        .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
        .CEM(1'b0), .CEP(1'b1), .CECTRL(1'b0), .CEALUMODE(1'b0), .CEINMODE(1'b0), .CECARRYIN(1'b0),
        .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(!rst_ex_n),
        .RSTCTRL(1'b0), .RSTALUMODE(1'b0), .RSTINMODE(1'b0), .RSTALLCARRYIN(1'b0),
        .P(br_tgt_dsp_p), .PCOUT(u_bt_pc), .ACOUT(u_bt_ac), .BCOUT(u_bt_bc), .CARRYOUT(u_bt_co),
        .CARRYCASCOUT(u_bt_cc), .MULTSIGNOUT(u_bt_ms), .OVERFLOW(u_bt_ov), .UNDERFLOW(u_bt_ud),
        .PATTERNDETECT(u_bt_pd), .PATTERNBDETECT(u_bt_pbd)
    );
    assign      br_taken_tgt_q = br_tgt_dsp_p[29:0];
    wire [29:0] br_fall_tgt    = p1_ex_pc_w + 30'd1;

    wire [31:0] jalr_sum32   = (op2 + p1_ex_imm) & 32'hFFFF_FFFE;
    wire [29:0] jalr_tgt_w   = jalr_sum32[31:2];
    wire [31:0] jalr_link32  = {p1_ex_pc_w + 30'd1, 2'b00};

    wire f2_cmp_killed = pipe_flush || (br_mispred && |(f2_cmp_brm_q & br_flush_mask));
    wire f2_cmp_ok     = f2_cmp_v_q && !f2_cmp_killed;

    wire [BPMW_EX-1:0] ex_bp_meta_now    = chk_bp_meta_q[p1_ex_chk];
    wire [BPMW_EX-1:0] res_bp_meta       = f2_cmp_v_q ? f2_cmp_meta_q : ex_bp_meta_now;
    wire               res_meta_pred_tk  = res_bp_meta[47];
    wire [29:0]        res_meta_pred_tgt = res_bp_meta[46:17];
    wire [29:0]        ex_fetch_pc_now   = p1_ex_pc_w - {28'd0, ex_bp_meta_now[16:15]};
    wire [29:0]        res_fetch_pc_w    = f2_cmp_v_q ? f2_cmp_fetch_pc_w_q : ex_fetch_pc_now;

    wire        ex_nonf2_br_v    = p1_ex_fire && ((p1_ex_br && !p1_ex_fused) || p1_ex_jalr);
    wire        res_is_jalr      = !f2_cmp_v_q && p1_ex_jalr;
    wire        res_is_cond      = f2_cmp_v_q || p1_ex_br;
    assign      res_chk_id       = f2_cmp_v_q ? f2_cmp_chk_q : p1_ex_chk;
    assign      res_rob_id       = f2_cmp_v_q ? f2_cmp_rob_q : p1_ex_rob;
    wire [29:0] res_fall_tgt     = f2_cmp_v_q ? f2_cmp_fall_tgt_q : br_fall_tgt;
    wire [29:0] res_actual_tgt   = (f2_cmp_v_q && br_cond_taken) ? br_taken_tgt_q : res_fall_tgt;

    // Balanced 3-level LUT6 30-bit equality for JALR target check (direct cond branch tgt is exact from F1!)
    wire [9:0] je_g;
    genvar gj;
    generate
        for (gj = 0; gj < 10; gj = gj + 1) begin : g_jeq
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_je (
                .I0(jalr_tgt_w[gj*3+0]), .I1(res_meta_pred_tgt[gj*3+0]),
                .I2(jalr_tgt_w[gj*3+1]), .I3(res_meta_pred_tgt[gj*3+1]),
                .I4(jalr_tgt_w[gj*3+2]), .I5(res_meta_pred_tgt[gj*3+2]), .O(je_g[gj])
            );
`else
            assign je_g[gj] = (jalr_tgt_w[gj*3 +: 3] == res_meta_pred_tgt[gj*3 +: 3]);
`endif
        end
    endgenerate
    wire        jalr_tgt_eq      = (&je_g[4:0]) & (&je_g[9:5]);
    wire        ex_br_op_v       = f2_cmp_ok || ex_nonf2_br_v;
    wire        br_match_tk      = res_meta_pred_tk;
    wire        br_match_nt      = !res_meta_pred_tk;
    wire        jalr_match       = res_meta_pred_tk && jalr_tgt_eq;
    wire        ex_pred_match    = res_is_jalr ? jalr_match : (br_cond_taken ? br_match_tk : br_match_nt);
    assign      ex_br_mispred    = ex_br_op_v && !ex_pred_match;
    assign      ex_br_resolve_ok = ex_br_op_v &&  ex_pred_match;
    wire [29:0] ex_br_redirect_w = res_is_jalr ? jalr_tgt_w : res_actual_tgt;
    wire        ex_br_taken_now  = res_is_jalr ? 1'b1 : br_cond_taken;
    wire [29:0] ex_br_target_now = res_is_jalr ? jalr_tgt_w : br_taken_tgt_q;
    wire        ex_redir_use_tk  = !f2_cmp_v_q && !res_is_jalr && br_cond_taken;
    wire        ex_bp_use_tk     = !f2_cmp_v_q && !res_is_jalr;

    // Non-Blocking Restoring Divider (with Zkt constant-time mode via useccfg[0])
    wire div_flush_now = pipe_flush || (br_mispred && div_inflight_q && |(div_inflight_brm_q & br_flush_mask));
    div_radix4 u_div (
        .clk(clk), .rst_n(rst_ex_n), .flush(div_flush_now),
        .zkt_en(sec_cfg_q[0]),
        .start_v(p1_ex_fire && p1_ex_div),
        .funct3_lo(p1_ex_f3[1:0]), .op_a(op2), .op_b(op3),
        .busy(div_busy), .near_done(div_near_done), .pre_fix(div_pre_fix),
        .fixing_v(div_fixing_v), .fix_res_comb(div_fix_res_comb),
        .done_v(div_done_v), .res_out(div_res_out)
    );

    reg [5:0] div_pd_q;
    reg       div_pd_nz_q, div_wk_v_q;
    reg [4:0] div_rob_q;
    wire      div_wb_ok = div_done_v && !div_flush_now;

    // ---- PRIVILEGED CSR / MRET / SRET / ECALL / SFENCE.VMA / FENCE.I / RV32A AMO / CLINT ----
    wire        sys_ex_v     = p1_ex_fire && p1_ex_sys;
    wire        sys_is_csr   = sys_ex_v && (p1_ex_sysk == 3'd0);
    wire        sys_is_mret  = sys_ex_v && (p1_ex_sysk == 3'd1);
    wire        sys_is_ecall = sys_ex_v && (p1_ex_sysk == 3'd2);
    wire        sys_is_sfnc  = sys_ex_v && (p1_ex_sysk == 3'd3);
    wire        sys_is_fnci  = sys_ex_v && (p1_ex_sysk == 3'd4);
    wire        sys_is_amo   = (FEAT_LINUX_READY != 0) && sys_ex_v && (p1_ex_sysk == 3'd5);
    wire        sys_is_sret  = (FEAT_LINUX_READY != 0) && sys_ex_v && (p1_ex_sysk == 3'd6);

    reg         fencei_pend_q;
    reg  [29:0] fencei_pc_w_q;
    reg  [4:0]  fencei_rob_q;
    assign dc_flush_all_v = sys_is_fnci;
    wire   fencei_done_w  = fencei_pend_q && !dc_flush_all_busy;
    assign ic_flush_v     = fencei_done_w;

    localparam [31:0] SSTATUS_MASK = 32'h000C_6122;
    wire [11:0] mip_live  = {4'd0, clint_mtip, 1'b0, stip_q, 1'b0, clint_msip, 1'b0, ssip_q, 1'b0};
    wire [11:0] csr_addr  = p1_ex_imm[11:0];
    wire [4:0]  csr_zimm5 = p1_ex_imm[16:12];
    wire [31:0] csr_wsrc  = p1_ex_f3[2] ? {27'd0, csr_zimm5} : op2;

    reg [31:0] csr_rdata;
    always @(*) begin
        case (csr_addr)
            12'h100: csr_rdata = (FEAT_LINUX_READY != 0) ? (mstatus_q & SSTATUS_MASK) : 32'd0;
            12'h104: csr_rdata = (FEAT_LINUX_READY != 0) ? {20'd0, (mie_q & mideleg_q)} : 32'd0;
            12'h105: csr_rdata = (FEAT_LINUX_READY != 0) ? stvec_q : 32'd0;
            12'h140: csr_rdata = (FEAT_LINUX_READY != 0) ? sscratch_q : 32'd0;
            12'h141: csr_rdata = (FEAT_LINUX_READY != 0) ? sepc_q : 32'd0;
            12'h142: csr_rdata = (FEAT_LINUX_READY != 0) ? scause_q : 32'd0;
            12'h143: csr_rdata = (FEAT_LINUX_READY != 0) ? stval_q : 32'd0;
            12'h144: csr_rdata = (FEAT_LINUX_READY != 0) ? {20'd0, (mip_live & mideleg_q)} : 32'd0;
            12'h180: csr_rdata = satp_q;
            12'h300: csr_rdata = mstatus_q;
            12'h301: csr_rdata = (FEAT_LINUX_READY != 0) ? 32'h4004_1101 : 32'h4004_1100;
            12'h302: csr_rdata = (FEAT_LINUX_READY != 0) ? {16'd0, medeleg_q} : 32'd0;
            12'h303: csr_rdata = (FEAT_LINUX_READY != 0) ? {20'd0, mideleg_q} : 32'd0;
            12'h304: csr_rdata = (FEAT_LINUX_READY != 0) ? {20'd0, mie_q} : 32'd0;
            12'h305: csr_rdata = mtvec_q;
            12'h340: csr_rdata = mscratch_q;
            12'h341: csr_rdata = mepc_q;
            12'h342: csr_rdata = mcause_q;
            12'h343: csr_rdata = mtval_q;
            12'h344: csr_rdata = (FEAT_LINUX_READY != 0) ? {20'd0, mip_live} : 32'd0;
            12'h800: csr_rdata = {28'd0, sec_cfg_q};
            12'h801: csr_rdata = {28'd0, sec_status_q};
            12'h802: csr_rdata = {sec_badtgt_w_q, 2'b00};
            12'h803: csr_rdata = {sec_exptgt_w_q, 2'b00};
            12'hB00, 12'hC00: csr_rdata = mcycle_q[31:0];
            12'hB80, 12'hC80: csr_rdata = mcycle_q[63:32];
            12'hC01: csr_rdata = clint_mtime[31:0];
            12'hC81: csr_rdata = clint_mtime[63:32];
            12'hB02, 12'hC02: csr_rdata = minstret_q[31:0];
            12'hB82, 12'hC82: csr_rdata = minstret_q[63:32];
            12'hF14: csr_rdata = 32'd0;
            default: csr_rdata = 32'd0;
        endcase
    end

    wire csr_do_write = sys_is_csr && ((p1_ex_f3[1:0] == 2'b01) || (csr_zimm5 != 5'd0));
    wire [31:0] csr_wval = (p1_ex_f3[1:0] == 2'b01) ? csr_wsrc :
                           (p1_ex_f3[1:0] == 2'b10) ? (csr_rdata | csr_wsrc) :
                                                      (csr_rdata & ~csr_wsrc);

    wire csr_needs_flush = csr_do_write && ((csr_addr == 12'h180) || (csr_addr == 12'h300) || (csr_addr == 12'h100) || (csr_addr == 12'h800));
    assign sys_redirect_c      = !pipe_flush && (sys_is_mret || sys_is_sret || sfence_v_q || csr_needs_flush || fencei_done_w);
    assign sys_redirect_pc_w_c = fencei_done_w ? fencei_pc_w_q :
                                 sfence_v_q    ? sfence_npc_w_q :
                                 sys_is_mret   ? mepc_q[31:2]  :
                                 sys_is_sret   ? sepc_q[31:2]  : (p1_ex_pc_w + 30'd1);

    // 1-Cycle Registered Trap / Replay / SFENCE Engine (severs u_rob -> u_mmu/u_lsu/u_dcache/u_iqm!)
    reg         lsu_exc_v_q;
    reg  [4:0]  lsu_exc_rob_q;
    reg  [3:0]  lsu_exc_cause_q;
    reg  [31:0] lsu_exc_va_q;

    wire        lsu_exc_v;
    wire [4:0]  lsu_exc_rob;
    wire [3:0]  lsu_exc_cause;
    wire [31:0] lsu_exc_va;

    wire m_ie = (priv_q != 2'b11) || mstatus_q[3];
    wire s_ie = (priv_q == 2'b00) || ((priv_q == 2'b01) && mstatus_q[1]);
    wire m_mtip_take = clint_mtip && mie_q[7] && !mideleg_q[7] && m_ie;
    wire m_msip_take = clint_msip && mie_q[3] && !mideleg_q[3] && m_ie;
    wire m_stip_take = stip_q     && mie_q[5] && !mideleg_q[5] && m_ie;
    wire m_ssip_take = ssip_q     && mie_q[1] && !mideleg_q[1] && m_ie;
    wire s_stip_take = stip_q     && mie_q[5] &&  mideleg_q[5] && s_ie;
    wire s_ssip_take = ssip_q     && mie_q[1] &&  mideleg_q[1] && s_ie;
    wire irq_m_any   = m_mtip_take || m_msip_take || m_stip_take || m_ssip_take;
    wire irq_s_any   = !irq_m_any && (s_stip_take || s_ssip_take);
    wire irq_pending = (FEAT_LINUX_READY != 0) && (irq_m_any || irq_s_any);
    wire [31:0] irq_cause = m_mtip_take ? 32'h8000_0007 :
                            m_msip_take ? 32'h8000_0003 :
                            (m_stip_take || s_stip_take) ? 32'h8000_0005 : 32'h8000_0001;

    // ---- Ultra-Compact Hardware CFI + FE-Exc RAM32M Engine (2x RAM32M replaces 160 FFs + ~500 LUTs!) ----
    (* ram_style = "distributed" *) reg [29:0] ssp_ram          [0:31];
    (* ram_style = "distributed" *) reg [29:0] rob_jalr_tgt_ram [0:31];
    // Even/Odd 16x5b RAM32M: {is_fe_exc[4], cfi_call[3], cfi_ret[2], cfi_ind[1], cfi_lpad[0]}
    (* ram_style = "distributed" *) reg [4:0]  rob_aux_even     [0:15];
    (* ram_style = "distributed" *) reg [4:0]  rob_aux_odd      [0:15];

    wire u0_cfi_call = (r_jal[0] || r_jalr[0]) && (r_rd[0] == 5'd1);
    wire u0_cfi_ret  = r_jalr[0] && (r_rd[0] == 5'd0) && (r_rs1[0] == 5'd1) && (r_imm[0][11:0] == 12'd0);
    wire u0_cfi_ind  = r_jalr[0] && !u0_cfi_ret;
    wire u0_cfi_lpad = r_auipc[0] && (r_rd[0] == 5'd0);

    wire u1_cfi_call = (r_jal[1] || r_jalr[1]) && (r_rd[1] == 5'd1);
    wire u1_cfi_ret  = r_jalr[1] && (r_rd[1] == 5'd0) && (r_rs1[1] == 5'd1) && (r_imm[1][11:0] == 12'd0);
    wire u1_cfi_ind  = r_jalr[1] && !u1_cfi_ret;
    wire u1_cfi_lpad = r_auipc[1] && (r_rd[1] == 5'd0);

    wire [4:0] aux_d0 = {r_exc[0], u0_cfi_call, u0_cfi_ret, u0_cfi_ind, u0_cfi_lpad};
    wire [4:0] aux_d1 = {r_exc[1], u1_cfi_call, u1_cfi_ret, u1_cfi_ind, u1_cfi_lpad};
    wire       aux_we_e = disp0_en && (disp0_rob_idx[0] ? disp1_en : 1'b1);
    wire       aux_we_o = disp0_en && (disp0_rob_idx[0] ? 1'b1     : disp1_en);
    wire [3:0] aux_wa_e = disp0_rob_idx[0] ? disp1_rob_idx[4:1] : disp0_rob_idx[4:1];
    wire [3:0] aux_wa_o = disp0_rob_idx[4:1];
    wire [4:0] aux_wd_e = disp0_rob_idx[0] ? aux_d1 : aux_d0;
    wire [4:0] aux_wd_o = disp0_rob_idx[0] ? aux_d0 : aux_d1;

    wire [4:0] rob_h1_idx = rob_head_idx + 5'd1;
    wire [3:0] aux_ra_e   = rob_head_idx[0] ? rob_h1_idx[4:1] : rob_head_idx[4:1];
    wire [3:0] aux_ra_o   = rob_head_idx[4:1];
    wire [4:0] aux_rd_e   = rob_aux_even[aux_ra_e];
    wire [4:0] aux_rd_o   = rob_aux_odd[aux_ra_o];
    wire [4:0] h0_aux     = rob_head_idx[0] ? aux_rd_o : aux_rd_e;
    wire [4:0] h1_aux     = rob_head_idx[0] ? aux_rd_e : aux_rd_o;

    wire       h0_is_fe_exc = h0_aux[4];
    wire       h0_cfi_call  = h0_aux[3];
    wire       h0_cfi_ret   = h0_aux[2];
    wire       h0_cfi_ind   = h0_aux[1];
    wire       h0_cfi_lpad  = h0_aux[0];
    wire       h1_cfi_call  = h1_aux[3];
    wire       h1_cfi_ret   = h1_aux[2];
    wire       h1_cfi_ind   = h1_aux[1];
    wire [29:0] h0_jalr_tgt_w = rob_jalr_tgt_ram[rob_head_idx];
    wire [29:0] ssp_top_w     = ssp_ram[ssp_top_idx_q];

    wire cfi_ss_active   = (priv_q == 2'b00) && sec_cfg_q[2];
    wire cfi_lp_active   = (priv_q == 2'b00) && sec_cfg_q[3];
    wire cfi_any_active  = cfi_ss_active || cfi_lp_active;
    wire cfi_hold_c1     = cfi_any_active && (h0_cfi_call || h0_cfi_ret || h0_cfi_ind ||
                                              h1_cfi_call || h1_cfi_ret || h1_cfi_ind ||
                                              elp_expect_q);
    wire cfi_lp_viol_raw = cfi_lp_active && elp_expect_q &&
                           ((rob_h0_ok_o && !h0_cfi_lpad) || sys_is_ecall);
    wire cfi_ss_viol_raw = cfi_ss_active && rob_h0_ok_o && h0_cfi_ret &&
                           (ssp_depth_q != 6'd0) && (h0_jalr_tgt_w != ssp_top_w);
    wire cfi_trap_h0     = cfi_lp_viol_raw || cfi_ss_viol_raw;
    wire cfi_trap_cand   = !pipe_flush && cfi_trap_h0 && sq_comm_empty && !uw_busy_q;

    wire rob_trap_cand   = !pipe_flush && rob_h0_exc_o && sq_comm_empty;
    wire irq_take_cand   = !pipe_flush && irq_pending && !rob_empty && !uw_busy_q && !rob_h0_exc_o && !rob_h0_replay_o && !cfi_trap_h0 && !sys_inflight_q && sq_comm_empty;
    wire ecall_cand      = !pipe_flush && sys_is_ecall;
    wire trap_cand_any   = rob_trap_cand || cfi_trap_cand || irq_take_cand || ecall_cand;
    // Note: Do NOT gate rob_replay_cand with !lsu_exc_v_q — a younger speculative fault must NOT deadlock an older ROB-head replay!
    wire rob_replay_cand = !pipe_flush && rob_h0_replay_o && sq_comm_empty && !lsu_hold_busy && !lsu_exc_v && dc_mshr_idle && !rob_trap_cand && !cfi_trap_h0 && !irq_take_cand;

    wire [3:0]  rob_trap_cause = h0_is_fe_exc ? fe_exc_cause_q : lsu_exc_cause_q;
    wire [31:0] rob_trap_va    = h0_is_fe_exc ? rob_h0_pc_o    : lsu_exc_va_q;
    wire [31:0] ecall_cause    = (priv_q == 2'b11) ? 32'd11 : (priv_q == 2'b01) ? 32'd9 : 32'd8;

    wire [31:0] trap_pc_eff    = (rob_trap_cand || cfi_trap_cand || irq_take_cand) ? rob_h0_pc_o : {p1_ex_pc_w, 2'b00};
    wire [31:0] trap_cause_eff = rob_trap_cand ? {28'd0, rob_trap_cause} :
                                 cfi_trap_cand ? 32'd2 :
                                 irq_take_cand ? irq_cause : ecall_cause;
    wire [31:0] trap_tval_eff  = rob_trap_cand ? rob_trap_va :
                                 cfi_trap_cand ? (cfi_lp_viol_raw ? rob_h0_pc_o : {h0_jalr_tgt_w, 2'b00}) : 32'd0;
    wire        trap_to_s_c    = (FEAT_LINUX_READY != 0) && (
                                 rob_trap_cand ? ((priv_q != 2'b11) && medeleg_q[rob_trap_cause]) :
                                 cfi_trap_cand ? ((priv_q != 2'b11) && medeleg_q[2]) :
                                 irq_take_cand ? irq_s_any :
                                                 ((priv_q != 2'b11) && medeleg_q[ecall_cause[3:0]]));

    assign w1_mux_data = (w1_mux_sel_q == 2'd0) ? p1_alu_res_q :
                         (w1_mux_sel_q == 2'd1) ? mul_wb_res   : p1_wb_spec_data_q;

    // ---- PIPE 2: Zero-Skid VIPT M0->M1 LSU + L2c Indexed AGU + Split STA/STD ----
    reg               p2_m0_v_q, p2_m0_is_ld_q, p2_m0_spec_wk_q;
    reg  [1:0]        p2_m0_st_mode_q;
    reg  [5:0]        p2_m0_pd_q;
    reg  [NCHK-1:0]   p2_m0_brm_q;
    reg  [PAYM_W-1:0] p2_m0_pay_q;

    wire p2_is_killed = pipe_flush || (br_mispred && |(p2_is_brm & br_flush_mask));
    wire p2_m0_killed = pipe_flush || (br_mispred && |(p2_m0_brm_q & br_flush_mask));

    wire [4:0]  p2_m0_rob    = p2_m0_pay_q[47:43];
    wire [3:0]  p2_m0_sqt    = p2_m0_pay_q[42:39];
    wire [2:0]  p2_m0_f3     = p2_m0_pay_q[38:36];
    wire        p2_m0_l2_idx = p2_m0_pay_q[35];
    wire [1:0]  p2_m0_l2_sh  = p2_m0_pay_q[34:33];
    wire [31:0] p2_m0_imm    = p2_m0_pay_q[31:0];

    wire [31:0] p2_m0_sh_base = (p2_m0_l2_sh == 2'd1) ? {op4[30:0], 1'b0} :
                                (p2_m0_l2_sh == 2'd2) ? {op4[29:0], 2'b0} :
                                (p2_m0_l2_sh == 2'd3) ? {op4[28:0], 3'b0} : op4;
    // Fast 12-bit VIPT low-address adder (3 CARRY4s = <= 7 lev on clk_2x!); full 32b AGU runs in u_lsu.u_agu_dsp!
    wire [31:0] p2_m0_agu_b = p2_m0_l2_idx ? op5 : p2_m0_imm;
    wire [11:0] p2_m0_va12  = p2_m0_sh_base[11:0] + p2_m0_agu_b[11:0];
    wire        p2_m0_live  = p2_m0_v_q && !p2_m0_killed;

    wire        ld_wk_v, ld_wb_v, st_wb_v, ld_replay_v;
    wire [5:0]  ld_wk_pd, ld_wb_pd;
    wire [4:0]  ld_wb_rob, st_wb_rob, ld_replay_rob;
    wire [31:0] ld_wb_data;
    wire [NCHK-1:0] ld_wb_brm;

    lsu_soc_mshr #(.NCHK(NCHK), .CHKW(CHKW), .FEAT_FPU(0), .FEAT_LINUX_READY(FEAT_LINUX_READY)) u_lsu (
        .clk              (clk), .rst_n(rst_ex_n),
        .sq_alloc0_v      (disp0_en && r_st[0]),
        .sq_alloc0_brmask (u0_brmask),
        .sq_alloc1_v      (disp1_en && r_st[1]),
        .sq_alloc1_brmask (u1_brmask),
        .disp_fire        (disp0_en),
        .sq_can1          (sq_can1),
        .sq_can2          (sq_can2),
        .sq_tail_cur      (sq_tail_cur),
        .sq_alloc0_idx    (sq_alloc0_idx),
        .sq_alloc1_idx    (sq_alloc1_idx),
        .sq_empty         (sq_empty),
        .sq_comm_empty    (sq_comm_empty),
        .sq_drain_ready   (sq_drain_ready),
        .chk0_save_v      (disp0_en && r_chk[0]),
        .chk0_save_id     (u0_chk_id),
        .chk0_sq_tail     (sq_tail_cur),
        .chk1_save_v      (disp1_en && r_chk[1]),
        .chk1_save_id     (u1_chk_id),
        .chk1_sq_tail     (sq_after_u0),
        .br_resolve_ok    (br_resolve_ok),
        .br_resolve_mask  (br_resolve_mask),
        .br_mispred       (br_m_lsu_q),
        .br_mispred_id    (br_mispred_id),
        .br_flush_mask    (br_f_lsu_q),
        .trap_flush       (pipe_flush),
        .real_trap_flush  (trap_flush),
        .replay_nospec_i  (replay_nospec_q),
        .sec_spectre_en   (sec_cfg_q[1]),
        .sq_commit_cnt    (sq_commit_cnt),
        .lsu_busy         (lsu_busy),
        .lsu_hold_busy    (lsu_hold_busy),
        .lsu_m1_busy      (lsu_m1_busy),
        .m0_v             (p2_m0_live),
        .m0_spec_wk_i     (p2_m0_spec_wk_q),
        .m0_is_store      (!p2_m0_is_ld_q),
        .m0_st_mode       (p2_m0_st_mode_q),
        .m0_va12          (p2_m0_va12),
        .m0_agu_a         (p2_m0_sh_base),
        .m0_agu_b         (p2_m0_agu_b),
        .m0_wdata         (op5),
        .m0_funct3        (p2_m0_f3),
        .m0_pd            (p2_m0_pd_q),
        .m0_rob           (p2_m0_rob),
        .m0_sq_tag        (p2_m0_sqt),
        .m0_brmask        (p2_m0_brm_q),
        .sq_addr_v_o      (u_sq_addr_v),
        .ld_wk_v          (ld_wk_v),
        .ld_wk_pd         (ld_wk_pd),
        .fwd_ld_v         (fwd_ld_v),
        .fwd_ld_rd        (fwd_ld_rd),
        .ld_replay_v      (ld_replay_v),
        .ld_replay_rob    (ld_replay_rob),
        .ld_wb_v          (ld_wb_v),
        .ld_wb_pd         (ld_wb_pd),
        .ld_wb_rob        (ld_wb_rob),
        .ld_wb_data       (ld_wb_data),
        .ld_wb_brm        (ld_wb_brm),
        .st_wb_v          (st_wb_v),
        .st_wb_rob        (st_wb_rob),
        .exc_v            (lsu_exc_v),
        .exc_rob          (lsu_exc_rob),
        .exc_cause        (lsu_exc_cause),
        .exc_va           (lsu_exc_va),
        .mmu_d_req_v      (mmu_d_req_v),
        .mmu_d_walk_cancel(mmu_d_walk_cancel),
        .mmu_d_req_va     (mmu_d_req_va),
        .mmu_d_req_we     (mmu_d_req_we),
        .mmu_d_rsp_v      (mmu_d_rsp_v),
        .mmu_d_rsp_paddr  (mmu_d_rsp_paddr),
        .mmu_d_rsp_fault  (mmu_d_rsp_fault),
        .mmu_d_rsp_cause  (mmu_d_rsp_cause),
        .mmu_d_stall      (mmu_d_stall),
        .ptw_req_v        (ptw_req_v),
        .ptw_req_rdy      (ptw_req_rdy),
        .ptw_req_paddr    (ptw_req_paddr),
        .ptw_rsp_v        (ptw_rsp_v),
        .ptw_rsp_rdata    (ptw_rsp_rdata),
        .ptw_rsp_err      (ptw_rsp_err),
        .dc_req_v         (dc_req_v),
        .dc_req_rdy       (dc_req_rdy),
        .dc_req_we        (dc_req_we),
        .dc_req_is_vipt   (dc_req_is_vipt),
        .dc_req_addr      (dc_req_addr),
        .dc_req_wdata     (dc_req_wdata),
        .dc_req_wstrb     (dc_req_wstrb),
        .dc_req_id        (dc_req_id),
        .dc_m1_pa_tag     (dc_m1_pa_tag),
        .dc_m1_cancel     (dc_m1_cancel),
        .dc_m1_no_alloc   (dc_m1_no_alloc),
        .dc_ld_drain_v    (dc_ld_drain_v),
        .dc_ld_drain_id   (dc_ld_drain_id),
        .dc_m1_rdata      (dc_m1_rdata),
        .dc_dr_rdata      (dc_dr_rdata),
        .dc_reg_rsp_v     (dc_rsp_reg_v_u),
        .dc_reg_rsp_id    (dc_rsp_reg_id_u),
        .dc_reg_rsp_rdata (dc_rsp_reg_rdata_u),
        .dc_m1_hit        (dc_m1_hit),
        .dc_m1_ld_miss    (dc_m1_ld_miss),
        .dc_st_hit_i      (dc_st_hit),
        .mmio_tx_v        (mmio_tx_v),
        .mmio_tx_byte     (mmio_tx_byte),
        .mmio_exit_v      (mmio_exit_v),
        .mmio_exit_code   (mmio_exit_code),
        .mmio_roi_v       (mmio_roi_v),
        .mmio_roi_val     (mmio_roi_val),
        .amo_req_v        (sys_is_amo),
        .amo_req_f5       (p1_ex_imm[4:0]),
        .amo_req_va       (op2),
        .amo_req_src      (op3),
        .amo_req_pd       (p1_ex_pd_q),
        .amo_req_rob      (p1_ex_rob),
        .resv_clear_i     (sys_is_mret || sys_is_sret),
        .amo_done_o       (amo_done_w),
        .clint_mtime_o    (clint_mtime),
        .clint_mtip_o     (clint_mtip),
        .clint_msip_o     (clint_msip)
    );

    // =========================================================================
    // 8. FULL-CROSS-PIPE WAKEUP & COLLISION-FREE 3-PORT PURE-FF PRF WRITEBACK
    // =========================================================================
    assign wk0_v  = p0_is_wk_v;
    assign wk0_rd = p0_is_pd;
    assign wk1_v  = p1_is_wk_v || div_wk_v_q;
    assign wk1_rd = div_wk_v_q ? div_pd_q : p1_is_pd;
    assign wk2_v  = ld_wk_v;
    assign wk2_rd = ld_wk_pd;

    wire p1_ex_amo_raw = p1_ex_sys && (p1_ex_sysk == 3'd5);
    assign fwd_a0_v  = p0_ex_v_q && (p0_ex_pd_q != 6'd0);
    assign fwd_a0_rd = p0_ex_pd_q;
    wire p1_ex_1c_fwd = p1_ex_v_q && !p1_ex_div && !p1_ex_amo_raw && (p1_ex_pd_q != 6'd0);
    wire div_fix_fwd  = div_fixing_v && div_pd_nz_q;
    assign fwd_a1_v  = p1_ex_1c_fwd || div_fix_fwd;
    assign fwd_a1_rd = p1_ex_1c_fwd ? p1_ex_pd_q : div_pd_q;

    assign w0_v_prf    = p0_wb_v_q && (p0_wb_pd_q != 6'd0);
    assign w0_rd_prf   = p0_wb_pd_q;
    assign w0_data_prf = p0_res_q;

    wire p1_wb_prf_v   = p1_wb_v_q && p1_wb_pd_nz_q;
    wire div_wb_prf_v  = div_done_v && div_pd_nz_q;
    assign w1_v_prf    = p1_wb_prf_v || div_wb_prf_v;
    assign w1_rd_prf   = div_done_v ? div_pd_q : p1_wb_pd_q;
    assign w1_data_prf = w1_mux_data;

    wire ld_wb_killed  = pipe_flush || (br_mispred && |(ld_wb_brm & br_flush_mask));
    assign w3_v_prf    = ld_wb_v && (ld_wb_pd != 6'd0);
    assign w3_rd_prf   = ld_wb_pd;
    assign w3_data_prf = ld_wb_data;

    // =========================================================================
    // 9. 32-ENTRY REORDER BUFFER (2-Wide In-Order Commit + Precise Traps + D$-Miss Replay)
    // =========================================================================
    wire wb_f2_ok = f2_rob_done_v_q && !pipe_flush && !(br_mispred && |(f2_rob_done_brm_q & br_flush_mask));

    rob_commit_2w #(.ROB_SZ(32), .NCHK(NCHK), .CHKW(CHKW)) u_rob (
        .clk            (clk),          .rst_n         (rst_rn_n),
        .disp0_v        (disp0_en),     .disp0_pc      ({r_pc_w[0], 2'b00}),
        .disp0_arch_rd  (r_rd[0]),
        .disp0_old_pd   (u0_old_pd),    .disp0_alloc_pd(u0_alloc_pd),
        .disp0_is_store (r_st[0]),      .disp0_is_fused(r_fused[0]),
        .disp0_is_li0   (r_zero[0]),    .disp0_is_br   (r_chk[0]),
        .disp0_is_exc   (r_exc[0]),     .disp0_chk_id  (u0_chk_id),
        .disp1_v        (disp1_en),     .disp1_pc      ({r_pc_w[1], 2'b00}),
        .disp1_arch_rd  (r_rd[1]),
        .disp1_old_pd   (u1_old_pd),    .disp1_alloc_pd(u1_alloc_pd),
        .disp1_is_store (r_st[1]),      .disp1_is_fused(r_fused[1]),
        .disp1_is_li0   (r_zero[1]),    .disp1_is_br   (r_chk[1]),
        .disp1_is_exc   (r_exc[1]),     .disp1_chk_id  (u1_chk_id),
        .disp_fire      (disp0_en),
        .rob_can1       (rob_can1),     .rob_can2      (rob_can2),
        .rob_empty      (rob_empty),    .rob_head_idx  (rob_head_idx),
        .disp0_rob_idx  (disp0_rob_idx),.disp1_rob_idx (disp1_rob_idx),
        .wb_p0_v        (p0_wb_ok),     .wb_p0_rob     (p0_wb_rob_q),   .wb_p0_data(p0_res_q),
        .wb_p1_v        (p1_wb_ok && !p1_wb_is_f2_q), .wb_p1_rob(p1_wb_rob_q), .wb_p1_data(w1_mux_data),
        .wb_p2a_v       ((ld_wb_v && !ld_wb_killed) || fencei_done_w),
        .wb_p2a_rob     (fencei_done_w ? fencei_rob_q : ld_wb_rob),
        .wb_p2a_data    (fencei_done_w ? 32'd0 : ld_wb_data),
        .wb_p2b_v       (1'b0),         .wb_p2b_rob    (5'd0),          .wb_p2b_data(32'd0),
        .wb_st_v        (st_wb_v),      .wb_st_rob     (st_wb_rob),
        .wb_md_v        (div_wb_ok),    .wb_md_rob     (div_rob_q),     .wb_md_data(p1_wb_spec_data_q),
        .wb_f2_v        (wb_f2_ok),     .wb_f2_rob     (f2_rob_done_rob_q), .wb_f2_data(f2_rob_done_data_q),
        .wb_fp_v        (1'b0),         .wb_fp_rob     (5'd0),          .wb_fp_data(32'd0),
        .wb_exc_v       (lsu_exc_v),    .wb_exc_rob    (lsu_exc_rob),
        .wb_replay_v    (ld_replay_v),  .wb_replay_rob (ld_replay_rob),
        .br_mispred     (br_mispred),   .br_mispred_id (br_mispred_id),
        .trap_flush     (pipe_flush),   .cm_hold       (irq_take_cand),
        .cfi_hold_c1    (cfi_hold_c1),  .cfi_trap_h0   (cfi_trap_h0),
        .uw_active      (uw_active),    .uw_busy_q     (uw_busy_q),
        .uw0_v          (uw0_v),        .uw0_rd        (uw0_rd),        .uw0_old_pd(uw0_old_pd),
        .uw1_v          (uw1_v),        .uw1_rd        (uw1_rd),        .uw1_old_pd(uw1_old_pd),
        .rob_h0_ok_o    (rob_h0_ok_o),
        .rob_h0_exc_o   (rob_h0_exc_o), .rob_h0_replay_o(rob_h0_replay_o), .rob_h0_pc_o(rob_h0_pc_o),
        .cm0_v          (cm0_v),        .cm0_alloc_pd  (cm0_alloc_pd),
        .cm0_free_v     (cm0_free_v),   .cm0_old_pd    (cm0_old_pd),    .cm0_is_store(cm0_is_store),
        .cm1_v          (cm1_v),        .cm1_alloc_pd  (cm1_alloc_pd),
        .cm1_free_v     (cm1_free_v),   .cm1_old_pd    (cm1_old_pd),    .cm1_is_store(cm1_is_store),
        .sq_commit_cnt  (sq_commit_cnt),
        .sq_drain_ready (sq_drain_ready),
        .mcycle_q       (mcycle_q),     .minstret_q    (minstret_q),
        .dbg_cm0_pc     (dbg_cm0_pc),   .dbg_cm0_rd    (dbg_cm0_rd),    .dbg_cm0_data(dbg_cm0_data), .dbg_cm0_fused(u_cm0_fused),
        .dbg_cm1_pc     (dbg_cm1_pc),   .dbg_cm1_rd    (dbg_cm1_rd),    .dbg_cm1_data(dbg_cm1_data), .dbg_cm1_fused(u_cm1_fused)
    );
    assign dbg_cm0_v = cm0_v;
    assign dbg_cm1_v = cm1_v;

    // =========================================================================
    // 10. SEQUENTIAL PIPELINE LATCHES (Reset-Free Payloads + Minimal Control Reset!)
    // =========================================================================
    always @(posedge clk) begin
        br_ex_chk_id_q      <= res_chk_id;
        br_ex_rob_q         <= res_rob_id;
        br_flush_mask_q     <= res_chk_onehot;
        br_resolve_mask_q   <= res_chk_onehot;
        br_redirect_pc_w_q  <= ex_br_redirect_w;
        br_redir_use_tk_q   <= ex_redir_use_tk;
        ex_bp_use_tk_q      <= ex_bp_use_tk;
        ex_bp_is_cond_q     <= res_is_cond;
        ex_bp_is_ind_jalr_q <= res_is_jalr;
        ex_bp_taken_q       <= ex_br_taken_now;
        ex_bp_pc_w_q        <= res_fetch_pc_w;
        ex_bp_target_w_q    <= ex_br_target_now;
        ex_bp_meta_q        <= res_bp_meta;

        f2_cmp_swp_q        <= p1_ex_f2swp;
        f2_cmp_op3_q        <= p1_ex_uimm ? op3 : 32'd0;
        f2_cmp_f3_q         <= p1_ex_f3;
        f2_cmp_chk_q        <= p1_ex_chk;
        f2_cmp_rob_q        <= p1_ex_rob;
        f2_cmp_brm_q        <= br_resolve_ok ? (p1_ex_brm_q & ~br_resolve_mask) : p1_ex_brm_q;
        f2_cmp_fall_tgt_q   <= br_fall_tgt;
        f2_cmp_fetch_pc_w_q <= ex_fetch_pc_now;
        f2_cmp_meta_q       <= ex_bp_meta_now;

        f2_rob_done_rob_q   <= f2_cmp_rob_q;
        f2_rob_done_brm_q   <= br_resolve_ok ? (f2_cmp_brm_q & ~br_resolve_mask) : f2_cmp_brm_q;
        f2_rob_done_data_q  <= w1_mux_data;

        if (sys_is_fnci) begin
            fencei_pc_w_q <= p1_ex_pc_w + 30'd1;
            fencei_rob_q  <= p1_ex_rob;
        end
        if (sys_is_sfnc) begin
            sfence_va_v_q   <= (p1_ex_imm[4:0] != 5'd0);
            sfence_asid_v_q <= (p1_ex_imm[9:5] != 5'd0);
            sfence_va_q     <= op2;
            sfence_asid_q   <= op3[8:0];
            sfence_npc_w_q  <= p1_ex_pc_w + 30'd1;
        end
        if (trap_cand_any) begin
            trap_pc_q       <= trap_pc_eff;
            trap_cause_q    <= trap_cause_eff;
            trap_tval_q     <= trap_tval_eff;
            trap_to_s_q     <= trap_to_s_c;
            trap_is_cfi_q   <= !rob_trap_cand && cfi_trap_cand;
            trap_cfi_kind_q <= cfi_lp_viol_raw ? 4'd2 : 4'd1;
        end
        if (p1_ex_fire && p1_ex_jalr) begin
            rob_jalr_tgt_ram[p1_ex_rob] <= jalr_tgt_w;
        end
        if (cm0_v && cfi_ss_active && h0_cfi_call) begin
            ssp_ram[ssp_sp_q] <= rob_h0_pc_o[31:2] + 30'd1;
        end
        if (aux_we_e) rob_aux_even[aux_wa_e] <= aux_wd_e;
        if (aux_we_o) rob_aux_odd[aux_wa_o]  <= aux_wd_o;
        if (sys_redirect_c) begin
            sys_redirect_pc_w_q <= sys_redirect_pc_w_c;
        end
        if (rob_replay_cand) begin
            rob_replay_pc_w_q <= rob_h0_pc_o[31:2];
        end

        p0_ex_pd_q  <= p0_is_pd;
        p0_ex_brm_q <= br_resolve_ok ? (p0_is_brm & ~br_resolve_mask) : p0_is_brm;
        p0_ex_pay_q <= p0_is_pay;
        p0_wb_pd_q  <= p0_ex_pd_q;
        p0_wb_rob_q <= p0_ex_rob;
        p0_wb_brm_q <= br_resolve_ok ? (p0_ex_brm_q & ~br_resolve_mask) : p0_ex_brm_q;

        p1_ex_pd_q        <= p1_is_pd;
        p1_ex_brm_q       <= br_resolve_ok ? (p1_is_brm & ~br_resolve_mask) : p1_is_brm;
        p1_ex_pay_q       <= p1_is_pay;
        p1_wb_pd_nz_q     <= (p1_ex_pd_q != 6'd0);
        p1_wb_is_f2_q     <= p1_ex_fused;
        w1_mux_sel_q      <= div_fixing_v ? 2'd2 :
                             p1_ex_mul    ? 2'd1 :
                             (p1_ex_jalr || p1_ex_jal || sys_is_csr || p1_ex_is_slt) ? 2'd2 : 2'd0;
        p1_wb_spec_data_q <= div_fixing_v ? div_fix_res_comb :
                             (p1_ex_jalr || p1_ex_jal) ? jalr_link32 :
                             p1_ex_is_slt ? {31'd0, p1_slt_ex} : csr_rdata;
        p1_wb_pd_q        <= p1_ex_pd_q;
        p1_wb_rob_q       <= p1_ex_rob;
        p1_wb_brm_q       <= br_resolve_ok ? (p1_ex_brm_q & ~br_resolve_mask) : p1_ex_brm_q;

        if (p1_ex_fire && p1_ex_div) begin
            div_pd_q    <= p1_ex_pd_q;
            div_pd_nz_q <= (p1_ex_pd_q != 6'd0);
            div_rob_q   <= p1_ex_rob;
        end

        p2_m0_is_ld_q   <= p2_is_is_ld;
        p2_m0_st_mode_q <= p2_is_st_mode;
        p2_m0_pd_q      <= p2_is_pd;
        p2_m0_brm_q     <= br_resolve_ok ? (p2_is_brm & ~br_resolve_mask) : p2_is_brm;
        p2_m0_pay_q     <= p2_is_pay;

        // Reset-free exception payload registers
        if (!pipe_flush && lsu_exc_v && (!br_mispred || ((lsu_exc_rob - rob_head_idx) <= (br_ex_rob_q - rob_head_idx)))) begin
            if (!lsu_exc_v_q || ((lsu_exc_rob - rob_head_idx) < (lsu_exc_rob_q - rob_head_idx))) begin
                lsu_exc_rob_q   <= lsu_exc_rob;
                lsu_exc_cause_q <= lsu_exc_cause;
                lsu_exc_va_q    <= lsu_exc_va;
            end
        end
    end

    // Shared-CE Explicit FDRE Config CSR Bank (mtvec, stvec, satp, medeleg, mideleg, mie -> 6 -> 1 CtrlSet!)
    wire        csr_cfg_ce = !rst_ex_n || (!trap_flush && !sys_is_mret && !sys_is_sret && csr_do_write);
    wire [31:0] satp_d     = (csr_addr == 12'h180) ? csr_wval : satp_q;
    wire [31:0] mtvec_d    = (csr_addr == 12'h305) ? csr_wval : mtvec_q;
    wire [31:0] stvec_d    = ((FEAT_LINUX_READY != 0) && (csr_addr == 12'h105)) ? csr_wval : stvec_q;
    wire [15:0] medeleg_d  = ((FEAT_LINUX_READY != 0) && (csr_addr == 12'h302)) ? csr_wval[15:0] : medeleg_q;
    wire [11:0] mideleg_d  = ((FEAT_LINUX_READY != 0) && (csr_addr == 12'h303)) ? csr_wval[11:0] : mideleg_q;
    wire [11:0] mie_d      = (FEAT_LINUX_READY != 0) ?
                             ((csr_addr == 12'h304) ? csr_wval[11:0] :
                              (csr_addr == 12'h104) ? ((mie_q & ~mideleg_q) | (csr_wval[11:0] & mideleg_q)) : mie_q) : 12'd0;
`ifdef SYNTHESIS
    genvar gcc;
    generate
        for (gcc = 0; gcc < 32; gcc = gcc + 1) begin : g_ccfg32
            FDRE #(.INIT(1'b0)) u_satp  (.C(clk), .CE(csr_cfg_ce), .R(!rst_ex_n), .D(satp_d[gcc]),  .Q(satp_q[gcc]));
            FDRE #(.INIT(1'b0)) u_mtvec (.C(clk), .CE(csr_cfg_ce), .R(!rst_ex_n), .D(mtvec_d[gcc]), .Q(mtvec_q[gcc]));
            FDRE #(.INIT(1'b0)) u_stvec (.C(clk), .CE(csr_cfg_ce), .R(!rst_ex_n), .D(stvec_d[gcc]), .Q(stvec_q[gcc]));
        end
        for (gcc = 0; gcc < 16; gcc = gcc + 1) begin : g_ccfg16
            FDRE #(.INIT(1'b0)) u_med (.C(clk), .CE(csr_cfg_ce), .R(!rst_ex_n), .D(medeleg_d[gcc]), .Q(medeleg_q[gcc]));
        end
        for (gcc = 0; gcc < 12; gcc = gcc + 1) begin : g_ccfg12
            FDRE #(.INIT(1'b0)) u_mid (.C(clk), .CE(csr_cfg_ce), .R(!rst_ex_n), .D(mideleg_d[gcc]), .Q(mideleg_q[gcc]));
            FDRE #(.INIT(1'b0)) u_mie (.C(clk), .CE(csr_cfg_ce), .R(!rst_ex_n), .D(mie_d[gcc]),     .Q(mie_q[gcc]));
        end
    endgenerate
`else
    reg [31:0] satp_r, mtvec_r, stvec_r;
    reg [15:0] medeleg_r;
    reg [11:0] mideleg_r, mie_r;
    always @(posedge clk) begin
        if (!rst_ex_n) begin
            satp_r <= 32'd0; mtvec_r <= 32'd0; stvec_r <= 32'd0;
            medeleg_r <= 16'd0; mideleg_r <= 12'd0; mie_r <= 12'd0;
        end else if (csr_cfg_ce) begin
            satp_r <= satp_d; mtvec_r <= mtvec_d; stvec_r <= stvec_d;
            medeleg_r <= medeleg_d; mideleg_r <= mideleg_d; mie_r <= mie_d;
        end
    end
    assign satp_q = satp_r; assign mtvec_q = mtvec_r; assign stvec_q = stvec_r;
    assign medeleg_q = medeleg_r; assign mideleg_q = mideleg_r; assign mie_q = mie_r;
`endif

    // Shared-CE Explicit FDRE Trap/Scratch CSR Bank (collapses 8 x 32b CtrlSets -> 1 CtrlSet!)
    wire        csr_trap_ce = trap_flush_q || csr_do_write;
    wire [31:0] mepc_d     = (trap_flush_q && !trap_to_s_q) ? trap_pc_q :
                             (!trap_flush_q && csr_do_write && (csr_addr == 12'h341)) ? {csr_wval[31:2], 2'b00} : mepc_q;
    wire [31:0] mcause_d   = (trap_flush_q && !trap_to_s_q) ? trap_cause_q :
                             (!trap_flush_q && csr_do_write && (csr_addr == 12'h342)) ? csr_wval : mcause_q;
    wire [31:0] mtval_d    = (trap_flush_q && !trap_to_s_q) ? trap_tval_q :
                             (!trap_flush_q && csr_do_write && (csr_addr == 12'h343)) ? csr_wval : mtval_q;
    wire [31:0] mscratch_d = (!trap_flush_q && csr_do_write && (csr_addr == 12'h340)) ? csr_wval : mscratch_q;
    wire [31:0] sepc_d     = (FEAT_LINUX_READY != 0) ?
                             ((trap_flush_q && trap_to_s_q) ? trap_pc_q :
                              (!trap_flush_q && csr_do_write && (csr_addr == 12'h141)) ? {csr_wval[31:2], 2'b00} : sepc_q) : 32'd0;
    wire [31:0] scause_d   = (FEAT_LINUX_READY != 0) ?
                             ((trap_flush_q && trap_to_s_q) ? trap_cause_q :
                              (!trap_flush_q && csr_do_write && (csr_addr == 12'h142)) ? csr_wval : scause_q) : 32'd0;
    wire [31:0] stval_d    = (FEAT_LINUX_READY != 0) ?
                             ((trap_flush_q && trap_to_s_q) ? trap_tval_q :
                              (!trap_flush_q && csr_do_write && (csr_addr == 12'h143)) ? csr_wval : stval_q) : 32'd0;
    wire [31:0] sscratch_d = (FEAT_LINUX_READY != 0) ?
                             ((!trap_flush_q && csr_do_write && (csr_addr == 12'h140)) ? csr_wval : sscratch_q) : 32'd0;
    wire [29:0] sec_badtgt_d = (trap_flush_q && trap_is_cfi_q) ? trap_tval_q[31:2] : sec_badtgt_w_q;
    wire [29:0] sec_exptgt_d = (trap_flush_q && trap_is_cfi_q) ? ssp_top_w         : sec_exptgt_w_q;
`ifdef SYNTHESIS
    genvar gc_b;
    generate
        for (gc_b = 0; gc_b < 32; gc_b = gc_b + 1) begin : g_csr_ff
            FDRE #(.INIT(1'b0)) u_mepc (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(mepc_d[gc_b]),     .Q(mepc_q[gc_b]));
            FDRE #(.INIT(1'b0)) u_mcau (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(mcause_d[gc_b]),   .Q(mcause_q[gc_b]));
            FDRE #(.INIT(1'b0)) u_mtvl (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(mtval_d[gc_b]),    .Q(mtval_q[gc_b]));
            FDRE #(.INIT(1'b0)) u_mscr (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(mscratch_d[gc_b]), .Q(mscratch_q[gc_b]));
            FDRE #(.INIT(1'b0)) u_sepc (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(sepc_d[gc_b]),     .Q(sepc_q[gc_b]));
            FDRE #(.INIT(1'b0)) u_scau (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(scause_d[gc_b]),   .Q(scause_q[gc_b]));
            FDRE #(.INIT(1'b0)) u_stvl (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(stval_d[gc_b]),    .Q(stval_q[gc_b]));
            FDRE #(.INIT(1'b0)) u_sscr (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(sscratch_d[gc_b]), .Q(sscratch_q[gc_b]));
        end
        for (gc_b = 0; gc_b < 30; gc_b = gc_b + 1) begin : g_sec_ff
            FDRE #(.INIT(1'b0)) u_sbad (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(sec_badtgt_d[gc_b]), .Q(sec_badtgt_w_q[gc_b]));
            FDRE #(.INIT(1'b0)) u_sexp (.C(clk), .CE(csr_trap_ce), .R(1'b0), .D(sec_exptgt_d[gc_b]), .Q(sec_exptgt_w_q[gc_b]));
        end
    endgenerate
`else
    reg [31:0] mepc_r, mcause_r, mtval_r, mscratch_r, sepc_r, scause_r, stval_r, sscratch_r;
    reg [29:0] sec_badtgt_r, sec_exptgt_r;
    always @(posedge clk) begin
        if (csr_trap_ce) begin
            mepc_r <= mepc_d; mcause_r <= mcause_d; mtval_r <= mtval_d; mscratch_r <= mscratch_d;
            sepc_r <= sepc_d; scause_r <= scause_d; stval_r <= stval_d; sscratch_r <= sscratch_d;
            sec_badtgt_r <= sec_badtgt_d; sec_exptgt_r <= sec_exptgt_d;
        end
    end
    assign mepc_q = mepc_r; assign mcause_q = mcause_r; assign mtval_q = mtval_r; assign mscratch_q = mscratch_r;
    assign sepc_q = sepc_r; assign scause_q = scause_r; assign stval_q = stval_r; assign sscratch_q = sscratch_r;
    assign sec_badtgt_w_q = sec_badtgt_r; assign sec_exptgt_w_q = sec_exptgt_r;
`endif

    always @(posedge clk) begin
        if (!rst_ex_n) begin
            br_mispred_q       <= 1'b0; br_resolve_ok_q <= 1'b0; ex_bp_upd_v_q <= 1'b0;
            trap_flush_q       <= 1'b0; rob_replay_fire_q <= 1'b0; rob_h0_replay_q <= 1'b0;
            sys_redirect_q     <= 1'b0; sfence_v_q <= 1'b0;
            div_inflight_q     <= 1'b0; div_inflight_brm_q <= {NCHK{1'b0}}; div_wk_v_q <= 1'b0;
            sys_inflight_q     <= 1'b0; fencei_pend_q <= 1'b0; replay_nospec_q <= 1'b0;
            p0_ex_v_q <= 1'b0; p0_wb_v_q <= 1'b0;
            p1_ex_v_q <= 1'b0; p1_wb_v_q <= 1'b0;
            f2_cmp_v_q <= 1'b0; f2_rob_done_v_q <= 1'b0;
            p2_m0_v_q <= 1'b0; p2_m0_spec_wk_q <= 1'b0;
            priv_q <= 2'b11; mstatus_q <= 32'h0000_1800;
            stip_q <= 1'b0; ssip_q <= 1'b0;
            sec_cfg_q <= 4'd0; sec_status_q <= 4'd0;
            ssp_sp_q <= 5'd0; ssp_top_idx_q <= 5'd31; ssp_depth_q <= 6'd0;
            elp_expect_q <= 1'b0;
            lsu_exc_v_q <= 1'b0;
        end else begin
            div_wk_v_q        <= div_pre_fix && div_pd_nz_q && !div_flush_now;
            trap_flush_q      <= trap_cand_any;
            rob_replay_fire_q <= rob_replay_cand;
            rob_h0_replay_q   <= !pipe_flush && rob_h0_replay_o;
            sys_redirect_q    <= sys_redirect_c;
            sfence_v_q        <= sys_is_sfnc;
            br_mispred_q      <= !pipe_flush && ex_br_mispred;
            br_resolve_ok_q <= !pipe_flush && ex_br_resolve_ok;
            ex_bp_upd_v_q   <= !pipe_flush && ex_br_op_v;
            f2_cmp_v_q      <= !pipe_flush && p1_ex_fire && p1_ex_fused;
            f2_rob_done_v_q <= !pipe_flush && f2_cmp_ok;

            p0_ex_v_q <= !pipe_flush && p0_is_v && !p0_is_killed;
            p0_wb_v_q <= !pipe_flush && p0_ex_v_q && !p0_ex_killed;
            p1_ex_v_q <= !pipe_flush && p1_is_v && !p1_is_killed;
            p1_wb_v_q <= !pipe_flush && p1_ex_fire && !p1_ex_div && !sys_is_ecall && !sys_is_amo && !sys_is_fnci;
            p2_m0_v_q <= !pipe_flush && p2_is_v && !p2_is_killed;
            p2_m0_spec_wk_q <= !pipe_flush && p2_is_v && !p2_is_killed && p2_is_is_ld && (p2_is_pd != 6'd0);

            if (trap_flush || cm0_v) replay_nospec_q <= 1'b0;
            else if (rob_replay_fire) replay_nospec_q <= 1'b1;

            if (pipe_flush || fencei_done_w) fencei_pend_q <= 1'b0;
            else if (sys_is_fnci)            fencei_pend_q <= 1'b1;

            if (div_flush_now || div_done_v) begin
                div_inflight_q <= 1'b0;
            end else begin
                if (div_inflight_q && br_resolve_ok)
                    div_inflight_brm_q <= div_inflight_brm_q & ~br_resolve_mask;
                if (disp0_en && r_div[0]) begin
                    div_inflight_q     <= 1'b1;
                    div_inflight_brm_q <= br_resolve_ok ? (u0_brmask & ~br_resolve_mask) : u0_brmask;
                end else if (disp1_en && r_div[1]) begin
                    div_inflight_q     <= 1'b1;
                    div_inflight_brm_q <= br_resolve_ok ? (u1_brmask & ~br_resolve_mask) : u1_brmask;
                end
            end

            if (pipe_flush || (sys_inflight_q && cm0_v)) sys_inflight_q <= 1'b0;
            else if (disp0_en && r_sys[0])               sys_inflight_q <= 1'b1;

            // Fetch & LSU Exception Tracking
            if (pipe_flush) begin
                lsu_exc_v_q     <= 1'b0;
            end else begin
                if (br_mispred) begin
                    if (lsu_exc_v_q && ((lsu_exc_rob_q - rob_head_idx) > (br_ex_rob_q - rob_head_idx)))
                        lsu_exc_v_q <= 1'b0;
                end
                if (lsu_exc_v && (!br_mispred || ((lsu_exc_rob - rob_head_idx) <= (br_ex_rob_q - rob_head_idx)))) begin
                    if (!lsu_exc_v_q || ((lsu_exc_rob - rob_head_idx) < (lsu_exc_rob_q - rob_head_idx))) begin
                        lsu_exc_v_q <= 1'b1;
                    end
                end
            end

            // Architectural Trap (M or S delegated) / MRET / SRET / Control CSR Updates + CFI Commit Updates
            if (cm0_v && !trap_flush_q) begin
                if (cfi_ss_active) begin
                    if (h0_cfi_call) begin
                        ssp_sp_q      <= ssp_sp_q + 5'd1;
                        ssp_top_idx_q <= ssp_sp_q;
                        if (ssp_depth_q != 6'd32) ssp_depth_q <= ssp_depth_q + 6'd1;
                    end else if (h0_cfi_ret && (ssp_depth_q != 6'd0)) begin
                        ssp_sp_q      <= ssp_top_idx_q;
                        ssp_top_idx_q <= ssp_top_idx_q - 5'd1;
                        ssp_depth_q   <= ssp_depth_q - 6'd1;
                    end
                end
                if (cfi_lp_active) begin
                    if (h0_cfi_ind)                     elp_expect_q <= 1'b1;
                    else if (elp_expect_q && h0_cfi_lpad) elp_expect_q <= 1'b0;
                end
            end

            if (trap_flush_q) begin
                if (trap_is_cfi_q) begin
                    sec_status_q   <= trap_cfi_kind_q;
                    sec_cfg_q[3:2] <= 2'b00;
                    elp_expect_q   <= 1'b0;
                    ssp_sp_q       <= 5'd0;
                    ssp_top_idx_q  <= 5'd31;
                    ssp_depth_q    <= 6'd0;
                end
                if (trap_to_s_q) begin
                    mstatus_q[8] <= priv_q[0];
                    mstatus_q[5] <= mstatus_q[1];
                    mstatus_q[1] <= 1'b0;
                    priv_q       <= 2'b01;
                end else begin
                    mstatus_q[12:11] <= priv_q;
                    mstatus_q[7]     <= mstatus_q[3];
                    mstatus_q[3]     <= 1'b0;
                    priv_q           <= 2'b11;
                end
            end else if (sys_is_mret) begin
                priv_q           <= mstatus_q[12:11];
                mstatus_q[3]     <= mstatus_q[7];
                mstatus_q[7]     <= 1'b1;
                mstatus_q[12:11] <= 2'b00;
            end else if (sys_is_sret) begin
                priv_q       <= {1'b0, mstatus_q[8]};
                mstatus_q[1] <= mstatus_q[5];
                mstatus_q[5] <= 1'b1;
                mstatus_q[8] <= 1'b0;
            end else if (csr_do_write) begin
                case (csr_addr)
                    12'h100: if (FEAT_LINUX_READY != 0) mstatus_q <= (mstatus_q & ~SSTATUS_MASK) | (csr_wval & SSTATUS_MASK);
                    12'h144: if ((FEAT_LINUX_READY != 0) && mideleg_q[1]) ssip_q <= csr_wval[1];
                    12'h300: mstatus_q <= csr_wval;
                    12'h344: if (FEAT_LINUX_READY != 0) begin stip_q <= csr_wval[5]; ssip_q <= csr_wval[1]; end
                    12'h800: begin
                        sec_cfg_q     <= csr_wval[3:0];
                        ssp_sp_q      <= 5'd0;
                        ssp_top_idx_q <= 5'd31;
                        ssp_depth_q   <= 6'd0;
                        elp_expect_q  <= 1'b0;
                    end
                    12'h801: sec_status_q <= csr_wval[3:0];
                    default: ;
                endcase
            end
        end
    end

`ifndef SYNTHESIS
    // Simulation-Only ROI Performance Profiler (zero LUTs in synthesis!)
    reg     prof_roi_q;
    integer p_nocm;
    integer p_cyc, p_misp, p_brok, p_f1_ovr, p_fq_empty, p_disp0, p_disp1, p_disp2;
    integer p_st_rob, p_st_iqa, p_st_iqb, p_st_iqm, p_st_sq, p_st_fl, p_st_chk;
    integer p_p0, p_p1, p_ld, p_st, p_fused;
    integer p_1u_no_v1, p_1u_aa, p_1u_bb, p_1u_chk, p_1u_iqa, p_1u_iqb, p_1u_iqm, p_1u_rob;
    integer p_iqm_busy, p_iqm_skid, p_iqm_stblk, p_iqm_opwait, p_iqm_iss;
    integer p_ovr_ghr, p_ovr_cf1, p_ovr_btb_m, p_ovr_btb_fp;
    integer p_f_f2, p_f_s2a, p_f_s2b, p_f_l2c, p_ld_stlf;
    always @(posedge clk) begin
        if (!rst_n) begin
            prof_roi_q <= 0; p_nocm <= 0; p_cyc <= 0; p_misp <= 0; p_brok <= 0; p_f1_ovr <= 0; p_fq_empty <= 0;
            p_disp0 <= 0; p_disp1 <= 0; p_disp2 <= 0;
            p_st_rob <= 0; p_st_iqa <= 0; p_st_iqb <= 0; p_st_iqm <= 0; p_st_sq <= 0; p_st_fl <= 0; p_st_chk <= 0;
            p_p0 <= 0; p_p1 <= 0; p_ld <= 0; p_st <= 0; p_fused <= 0;
            p_1u_no_v1 <= 0; p_1u_aa <= 0; p_1u_bb <= 0; p_1u_chk <= 0; p_1u_iqa <= 0; p_1u_iqb <= 0; p_1u_iqm <= 0; p_1u_rob <= 0;
            p_iqm_busy <= 0; p_iqm_skid <= 0; p_iqm_stblk <= 0; p_iqm_opwait <= 0; p_iqm_iss <= 0;
            p_ovr_ghr <= 0; p_ovr_cf1 <= 0; p_ovr_btb_m <= 0; p_ovr_btb_fp <= 0;
            p_f_f2 <= 0; p_f_s2a <= 0; p_f_s2b <= 0; p_f_l2c <= 0; p_ld_stlf <= 0;
        end else begin
            if (cm0_v || cm1_v) p_nocm <= 0;
            else begin
                p_nocm <= p_nocm + 1;
                if (p_nocm == 5000) begin
                    $display("[STALL@%0d] rob: h=%0d empty=%0d h0_pc=%h h0_exc=%0d h0_rpl=%0d h0_done=%0d uw=%0d | pc=%h f1_v=%0d fq=%0d ic_st=%0d",
                             mcycle_q, rob_head_idx, rob_empty, rob_h0_pc_o, rob_h0_exc_o, rob_h0_replay_o, u_rob.done_q[rob_head_idx], uw_busy_q,
                             {pc_w_q,2'b00}, f1_v_q, fq_cnt_q, u_icache.st_q);
                    $display("  lsu: m1_v=%0d hold_v=%0d ldp_v=%b ldp_k=%b sq_h=%0d sq_d=%0d sq_c=%0d sq_t=%0d st_m1=%0d st_mshr=%0d amo=%0d",
                             u_lsu.m1_v_q, u_lsu.hold_v_q, u_lsu.ldp_v_q, u_lsu.ldp_kill_q, u_lsu.sq_head_q, u_lsu.sq_drain_q, u_lsu.sq_commit_q, u_lsu.sq_tail_q, u_lsu.st_m1_q, u_lsu.st_mshr_q, u_lsu.amo_st_q);
                    $display("  dc : rdy=%0d idle=%0d fl_busy=%0d ar_v=%0d aw_v=%0d w_v=%0d | mmu: ptw=%0d i_r=%0d d_r=%0d",
                             dc_req_rdy, dc_mshr_idle, dc_flush_all_busy, dc_arvalid, dc_awvalid, dc_wvalid,
                             u_mmu.gen_mmu_impl.ptw_state, mmu_i_rsp_v, mmu_d_rsp_v);
                    $display("  iq : iqa=%b iqb=%b iqm=%b iqm_r1=%b iqm_r2=%b lsu_busy=%0d",
                             u_iqa.valid_q, u_iqb.valid_q, u_iqm.valid_q, u_iqm.eff_rdy1, u_iqm.eff_rdy2, lsu_busy);
                end
            end
            if (mmio_roi_v) begin
                if (mmio_roi_val != 32'd0) begin
                    prof_roi_q <= 1'b1;
                end else if (prof_roi_q) begin
                    prof_roi_q <= 1'b0;
                    $display("\n=== LINUXSOC MOONSHOT-LITE ROI PROFILE (cycles=%0d) ===", p_cyc);
                    $display("  BP      : br_ok=%0d br_misp=%0d f1_ovr=%0d (ghr=%0d cf1=%0d btb_m=%0d btb_fp=%0d) fq_empty=%0d",
                             p_brok, p_misp, p_f1_ovr, p_ovr_ghr, p_ovr_cf1, p_ovr_btb_m, p_ovr_btb_fp, p_fq_empty);
                    $display("  DISPATCH: 0u=%0d 1u=%0d 2u=%0d | fused=%0d (f2=%0d s2a=%0d s2b=%0d l2c=%0d)",
                             p_disp0, p_disp1, p_disp2, p_fused, p_f_f2, p_f_s2a, p_f_s2b, p_f_l2c);
                    $display("  1U_WHY  : no_v1=%0d aa=%0d bb=%0d chk=%0d iqa=%0d iqb=%0d iqm=%0d rob=%0d",
                             p_1u_no_v1, p_1u_aa, p_1u_bb, p_1u_chk, p_1u_iqa, p_1u_iqb, p_1u_iqm, p_1u_rob);
                    $display("  STALLS  : rob=%0d iqa=%0d iqb=%0d iqm=%0d sq=%0d fl=%0d chk=%0d",
                             p_st_rob, p_st_iqa, p_st_iqb, p_st_iqm, p_st_sq, p_st_fl, p_st_chk);
                    $display("  IQM_ACT : iss=%0d lsu_busy=%0d skid=%0d stblk=%0d opwait=%0d | stlf=%0d",
                             p_iqm_iss, p_iqm_busy, p_iqm_skid, p_iqm_stblk, p_iqm_opwait, p_ld_stlf);
                    $display("  PIPES   : p0=%0d p1=%0d ld=%0d st=%0d",
                             p_p0, p_p1, p_ld, p_st);
                end
            end
            if (prof_roi_q) begin
                p_cyc <= p_cyc + 1;
                if (br_mispred)    p_misp <= p_misp + 1;
                if (br_resolve_ok) p_brok <= p_brok + 1;
                if (f1_override) begin
                    p_f1_ovr <= p_f1_ovr + 1;
                    if (bp_f1_ghr_mismatch && !f1_npc_mismatch) p_ovr_ghr <= p_ovr_ghr + 1;
                    else if (!f1_take && f1_s0_is_br && f1_has_cf1) p_ovr_cf1 <= p_ovr_cf1 + 1;
                    else if (f1_take) p_ovr_btb_m <= p_ovr_btb_m + 1;
                    else p_ovr_btb_fp <= p_ovr_btb_fp + 1;
                end
                if (!fq_v_q[0])    p_fq_empty <= p_fq_empty + 1;
                if (!disp0_en)     p_disp0 <= p_disp0 + 1;
                else if (disp1_en) p_disp2 <= p_disp2 + 1;
                else begin
                    p_disp1 <= p_disp1 + 1;
                    if (!rn_v1_q) p_1u_no_v1 <= p_1u_no_v1 + 1;
                    else if (u0_dst == 2'd1 && u1_dst == 2'd1) p_1u_aa <= p_1u_aa + 1;
                    else if (u0_dst == 2'd2 && u1_dst == 2'd2) p_1u_bb <= p_1u_bb + 1;
                    else if (r_chk[0] && r_chk[1]) p_1u_chk <= p_1u_chk + 1;
                    else if (u1_dst == 2'd1 && !iqa_can1) p_1u_iqa <= p_1u_iqa + 1;
                    else if (u1_dst == 2'd2 && !iqb_can1) p_1u_iqb <= p_1u_iqb + 1;
                    else if (u1_dst == 2'd3 && ((u0_dst == 2'd3) ? !iqm_can2 : !iqm_can1)) p_1u_iqm <= p_1u_iqm + 1;
                    else if (!rob_can2) p_1u_rob <= p_1u_rob + 1;
                end
                if (disp0_en && r_fused[0]) begin
                    p_fused <= p_fused + 1;
                    if (r_br[0]) p_f_f2 <= p_f_f2 + 1;
                    else if (r_l2_idx[0]) p_f_l2c <= p_f_l2c + 1;
                end
                if (disp1_en && r_fused[1]) begin
                    p_fused <= p_fused + 1;
                    if (r_br[1]) p_f_f2 <= p_f_f2 + 1;
                    else if (r_l2_idx[1]) p_f_l2c <= p_f_l2c + 1;
                end
                if (rn_v0_q && !disp0_en && !fe_redirect) begin
                    if (!rob_can1) p_st_rob <= p_st_rob + 1;
                    if (u0_dst == 2'd1 && !iqa_can1) p_st_iqa <= p_st_iqa + 1;
                    if (u0_dst == 2'd2 && !iqb_can1) p_st_iqb <= p_st_iqb + 1;
                    if (u0_dst == 2'd3 && !iqm_can1) p_st_iqm <= p_st_iqm + 1;
                    if (r_st[0] && !sq_can1) p_st_sq <= p_st_sq + 1;
                    if (!fl_can1) p_st_fl <= p_st_fl + 1;
                    if (r_chk[0] && !chk_can1) p_st_chk <= p_st_chk + 1;
                end
                if (u_iqm_any) begin
                    if (p2_is_v) p_iqm_iss <= p_iqm_iss + 1;
                    else if (lsu_busy) p_iqm_busy <= p_iqm_busy + 1;
                    else if (|(u_iqm.valid_q & u_iqm.flag_q & u_iqm.eff_rdy1 & u_iqm.eff_rdy2)) p_iqm_stblk <= p_iqm_stblk + 1;
                    else p_iqm_opwait <= p_iqm_opwait + 1;
                end
                if (u_lsu.m1_ld_stlf_ok) p_ld_stlf <= p_ld_stlf + 1;
                if (p0_wb_ok) p_p0 <= p_p0 + 1;
                if (p1_wb_ok) p_p1 <= p_p1 + 1;
                if (ld_wb_v && !ld_wb_killed) p_ld <= p_ld + 1;
                if (st_wb_v)  p_st <= p_st + 1;
            end
        end
    end
`endif

    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_top = |{reset_pc_i[1:0], mmu_i_rsp_paddr[33:32], mmu_i_rsp_paddr[11:0], mmu_i_stall, mmu_d_stall,
                         dc_rsp_fill_u, dc_rsp_rdata64_u, dc_rsp_comb_v, dc_rsp_comb_id, dc_rsp_comb_rdata,
                         u_dc_snoop_ack, u_dc_snoop_dirty, u_iqa_can2, u_iqa_any, u_iqa_flag, u_iqa_f2,
                         u_iqb_can2, u_iqb_any, u_iqm_any, u_iqm_wkv, u_iqm_f2, u_sq_addr_v,
                         u_iqa_stm, u_iqb_stm, u_p0_slt_ex,
                         u_cm0_fused, u_cm1_fused, tvec_sel[1],
                         ic_f1_is_cf, ic_f1_is_br, ic_f1_is_jal, f1_s0_inst[14:12], f1_s0_inst[8], f1_s0_inst[6:0],
                         ex_bp_meta_q[47:15], br_diff[30:0], jalr_sum32[1:0],
                         p1_is_div_flag, div_busy, div_res_out, mul_wb_v_raw,
                         sq_alloc0_idx, sq_alloc1_idx, amo_done_w, p2_m0_pay_q[32],
                         cm0_is_store, cm1_is_store, h1_aux[4], h1_aux[0], rob_h1_idx[0],
                         br_tgt_dsp_p[47:30], u_bt_ac, u_bt_bc, u_bt_pc, u_bt_co, u_bt_cc, u_bt_ms, u_bt_ov, u_bt_ud, u_bt_pd, u_bt_pbd};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
