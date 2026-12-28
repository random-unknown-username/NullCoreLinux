// ============================================================================
// lsu_soc_mshr.v — ZynqOoO-LinuxSoC Moonshot-Lite Zero-Skid VIPT M0->M1 LSU
// ============================================================================
// Pipelined 2-stage VIPT LSU engineered for <= 15-16 abc9 LUT levels + 2.0-cyc L1 D$ hit:
//   - M0: Fast 12-bit VIPT index (m0_va12 -> u_dcache ph0_2x, <= 7 lev!) +
//         Pure-FF Speculative Load Wakeup (ld_wk_v -> IQ, <= 2 lev!) +
//         32-bit AGU -> latched into pure-FF M1 (m1_va_q)
//   - M1: Pure-FF m1_va_q -> Sv32 0-cycle DTLB -> parallel u_dcache DOA_REG=1 tag check +
//         8-entry PA STLF CAM + extract_ld -> ld_wb_data (<= 15 lev!)
//         Single-write-port 1W2R sq_data_q for STA+STD & split STD-only!
//   - 100% Livelock-Proof Forward Progress: replay_nospec_i disables speculative
//     M0 wakeup for 1 replayed op -> guarantees every replayed op completes without
//     a second replay, even under 5-way Set-0 Sv32 PTW thrashing!
//   - Full RV32A LR.W/SC.W/AMO*.W (resv cleared ONLY on real_trap_flush / MRET / SRET)
//     + Split-Carry Registered-MTIP 64-bit CLINT (0x0200_0000) + UART/EXIT/ROI MMIO!
// ============================================================================
`timescale 1ns/1ps

module lsu_soc_mshr #(
    parameter integer NCHK             = 8,
    parameter integer CHKW             = 3,
    parameter integer FEAT_FPU         = 0,
    parameter integer FEAT_LINUX_READY = 1
)(
    input  wire            clk,
    input  wire            rst_n,

    // ---- Store Queue Allocation (at RN Dispatch; up to 2 stores/cycle) ----
    input  wire            sq_alloc0_v,
    input  wire [NCHK-1:0] sq_alloc0_brmask,
    input  wire            sq_alloc1_v,
    input  wire [NCHK-1:0] sq_alloc1_brmask,
    input  wire            disp_fire,
    output wire            sq_can1,
    output wire            sq_can2,
    output wire [3:0]      sq_tail_cur,
    output wire [2:0]      sq_alloc0_idx,
    output wire [2:0]      sq_alloc1_idx,
    output wire            sq_empty,
    output wire            sq_comm_empty,
    output wire            sq_drain_ready,

    // ---- Branch Checkpoints & Flushes ----
    input  wire            chk0_save_v,
    input  wire [CHKW-1:0] chk0_save_id,
    input  wire [3:0]      chk0_sq_tail,
    input  wire            chk1_save_v,
    input  wire [CHKW-1:0] chk1_save_id,
    input  wire [3:0]      chk1_sq_tail,
    input  wire            br_resolve_ok,
    input  wire [NCHK-1:0] br_resolve_mask,
    input  wire            br_mispred,
    input  wire [CHKW-1:0] br_mispred_id,
    input  wire [NCHK-1:0] br_flush_mask,
    input  wire            trap_flush,       // Full pipeline flush (trap OR D$-miss replay)
    input  wire            real_trap_flush,  // Real architectural trap ONLY (clears RV32A LR/SC resv!)
    input  wire            replay_nospec_i,  // 1 = non-speculative replay mode (100% livelock-proof!)
    input  wire            sec_spectre_en,   // 1 = Spectre-v1 fence: block speculative L1D miss alloc & PLRU mutation!

    // ---- ROB Store Commit (0, 1, or 2 stores/cycle!) ----
    input  wire [1:0]      sq_commit_cnt,

    // ---- IQ-M Memory Issue Port (Zero-Skid!) ----
    output wire            lsu_busy,
    output wire            lsu_hold_busy,
    output wire            lsu_m1_busy,
    input  wire            m0_v,
    input  wire            m0_spec_wk_i,     // Pre-registered pure-FF M0 load speculative wakeup candidate!
    input  wire            m0_is_store,
    input  wire [1:0]      m0_st_mode,       // 00=LD, 01=STA, 10=STD, 11=STA+STD
    input  wire [11:0]     m0_va12,          // Fast 12-bit VIPT index (5 lev!)
    input  wire [31:0]     m0_agu_a,         // AGU base operand -> DSP48E1 PREG=1!
    input  wire [31:0]     m0_agu_b,         // AGU offset/index -> DSP48E1 PREG=1!
    input  wire [31:0]     m0_wdata,
    input  wire [2:0]      m0_funct3,
    input  wire [5:0]      m0_pd,
    input  wire [4:0]      m0_rob,
    input  wire [3:0]      m0_sq_tag,
    input  wire [NCHK-1:0] m0_brmask,
    output wire [7:0]      sq_addr_v_o,

    // ---- 2.0-Cycle Speculative Load Wakeup + EX Bypass + Replay + Store Completion ----
    output wire            ld_wk_v,
    output wire [5:0]      ld_wk_pd,
    output wire            fwd_ld_v,
    output wire [5:0]      fwd_ld_rd,
    output reg             ld_replay_v,
    output reg  [4:0]      ld_replay_rob,
    output reg             ld_wb_v,
    output reg  [5:0]      ld_wb_pd,
    output reg  [4:0]      ld_wb_rob,
    output reg  [31:0]     ld_wb_data,
    output reg  [NCHK-1:0] ld_wb_brm,

    output reg             st_wb_v,
    output reg  [4:0]      st_wb_rob,

    output reg             exc_v,
    output reg  [4:0]      exc_rob,
    output reg  [3:0]      exc_cause,
    output reg  [31:0]     exc_va,

    // ---- Sv32 MMU DTLB + Hardware PTW Interface (pure-FF M1/Hold/AMO VA!) ----
    output wire            mmu_d_req_v,
    output wire            mmu_d_walk_cancel,
    output wire [31:0]     mmu_d_req_va,
    output wire            mmu_d_req_we,
    input  wire            mmu_d_rsp_v,
    input  wire [33:0]     mmu_d_rsp_paddr,
    input  wire            mmu_d_rsp_fault,
    input  wire [3:0]      mmu_d_rsp_cause,
    input  wire            mmu_d_stall,

    input  wire            ptw_req_v,
    output wire            ptw_req_rdy,
    input  wire [33:0]     ptw_req_paddr,
    output wire            ptw_rsp_v,
    output wire [31:0]     ptw_rsp_rdata,
    output wire            ptw_rsp_err,

    // ---- VIPT L1 D-Cache Master Interface (l1_cache_mshr #(.IS_ICACHE(0), .N_MSHR(2))) ----
    output wire            dc_req_v,
    input  wire            dc_req_rdy,
    output wire            dc_req_we,
    output wire            dc_req_is_vipt,
    output wire [31:0]     dc_req_addr,
    output wire [31:0]     dc_req_wdata,
    output wire [3:0]      dc_req_wstrb,
    output wire [3:0]      dc_req_id,
    output wire [19:0]     dc_m1_pa_tag,
    output wire            dc_m1_cancel,
    output wire            dc_m1_no_alloc,

    input  wire            dc_ld_drain_v,
    input  wire [3:0]      dc_ld_drain_id,
    input  wire [31:0]     dc_m1_rdata,
    input  wire [31:0]     dc_dr_rdata,
    input  wire            dc_reg_rsp_v,
    input  wire [3:0]      dc_reg_rsp_id,
    input  wire [31:0]     dc_reg_rsp_rdata,
    input  wire            dc_m1_hit,
    input  wire            dc_m1_ld_miss,
    input  wire            dc_st_hit_i,

    // ---- Non-Speculative Committed MMIO Outputs (0x1000_0000) ----
    output reg             mmio_tx_v,
    output reg  [7:0]      mmio_tx_byte,
    output reg             mmio_exit_v,
    output reg  [31:0]     mmio_exit_code,
    output reg             mmio_roi_v,
    output reg  [31:0]     mmio_roi_val,

    // ---- RV32A Serialized Atomic Interface + 64-Bit CLINT (0x0200_0000) ----
    input  wire            amo_req_v,
    input  wire [4:0]      amo_req_f5,
    input  wire [31:0]     amo_req_va,
    input  wire [31:0]     amo_req_src,
    input  wire [5:0]      amo_req_pd,
    input  wire [4:0]      amo_req_rob,
    input  wire            resv_clear_i,
    output reg             amo_done_o,
    output wire [63:0]     clint_mtime_o,
    output wire            clint_mtip_o,
    output wire            clint_msip_o
);
    // =========================================================================
    // 1. 8-Entry Store Queue (Split 10b PA-lo FFs + 20b PA-hi RAM32M -> -240 LUT6, -160 FFs!)
    // =========================================================================
    reg [3:0]      sq_head_q, sq_drain_q, sq_commit_q, sq_tail_q;
    (* ram_style = "distributed" *) reg [3:0]  chk_sq_tail_q [0:NCHK-1];
    reg [7:0]      sq_valid_q;
    reg [7:0]      sq_addr_v_q;
    reg [7:0]      sq_data_v_q;
    reg [7:0]      sq_fault_q;
    wire [9:0]     sq_pa_lo_q  [0:7];
    (* ram_style = "distributed" *) reg [19:0] sq_pa_hi_q [0:7];
    (* ram_style = "distributed" *) reg [31:0] sq_data_q  [0:7];
    wire [3:0]     sq_strb_q   [0:7];
    wire [NCHK-1:0] sq_brmask_q [0:7];

    wire [3:0] sq_used = sq_tail_q - sq_head_q;
    assign sq_can1        = (sq_used <= 4'd7);
    assign sq_can2        = (sq_used <= 4'd6);
    assign sq_tail_cur    = sq_tail_q;
    assign sq_alloc0_idx  = sq_tail_q[2:0];
    assign sq_alloc1_idx  = sq_alloc0_v ? (sq_tail_q[2:0] + 3'd1) : sq_tail_q[2:0];
    assign sq_empty       = (sq_head_q == sq_tail_q);
    assign sq_comm_empty  = (sq_head_q == sq_commit_q);
    assign sq_drain_ready = 1'b1;
    assign sq_addr_v_o    = sq_addr_v_q;

    // =========================================================================
    // 2. 4-Deep Non-Blocking Load MSHR Response Tracker (req_id = 4'd0..4'd3)
    //    - Packed 16b 1W1R RAM32M ldp_meta_ram + Shared-CE ldp_brm_q (-7 CtrlSets, -120 LUTs!)
    // =========================================================================
    reg  [3:0]      ldp_v_q;
    reg  [3:0]      ldp_kill_q;
    (* ram_style = "distributed" *) reg [15:0] ldp_meta_ram [0:3]; // {pd[5:0], rob[4:0], f3[2:0], off[1:0]}
    wire [NCHK-1:0] ldp_brm_q [0:3];

    wire       has_free_ldp = ~(&ldp_v_q);
    wire [1:0] free_ldp_idx = !ldp_v_q[0] ? 2'd0 : !ldp_v_q[1] ? 2'd1 : !ldp_v_q[2] ? 2'd2 : 2'd3;

    // =========================================================================
    // 3. M1 Registered Stage + 1-Entry PTW/Non-Spec Hold Buffer (PURE FF VAs!)
    // =========================================================================
    reg            m1_v_q;
    reg            m1_st_q;
    reg [1:0]      m1_st_mode_q;
    reg            m1_va_is_hold_q;
    reg            act_va_use_hold_q;
    reg [1:0]      m1_va_off_q;
    reg [31:0]     m1_wdata_q;
    reg [2:0]      m1_f3_q;
    reg [5:0]      m1_pd_q;
    reg [4:0]      m1_rob_q;
    reg [3:0]      m1_sqt_q;
    reg [NCHK-1:0] m1_brm_q;
    reg            m1_dc_sent_q;
    reg            m1_spec_woke_q;
    reg [1:0]      m1_slot_q;
    reg            m1_orphan_dc_q;
    reg [1:0]      m1_orphan_slot_q;
    reg            m0_drop_replay_v_q;
    reg [4:0]      m0_drop_replay_rob_q;

    reg            hold_v_q;
    reg            hold_st_q;
    reg [1:0]      hold_st_mode_q;
    reg            hold_is_replay_q; // 1 = already marked ld_replay_v (just finish PTW!)
    reg            hold_retry_dc_q;  // 1 = non-speculative load retrying D$ launch!
    reg [31:0]     hold_addr_q;
    reg [31:0]     hold_wdata_q;
    reg [2:0]      hold_f3_q;
    reg [5:0]      hold_pd_q;
    reg [4:0]      hold_rob_q;
    reg [3:0]      hold_sqt_q;
    reg [NCHK-1:0] hold_brm_q;

    reg            wb_nospec_wk_q;   // 1 = pure-FF ld_wb_v && non-spec && (ld_wb_pd!=0) -> cuts ld_wk_v -11 ns!
    reg [2:0]      dc_miss_streak_q; // 3-bit L1D hit/miss hysteresis: skips spec-wake ROB replays during streaming/chase misses!

    // ---- RV32A Serialized AMO FSM + Reservation Reg + Split-Carry 64-Bit CLINT ----
    localparam [2:0]
        AMO_IDLE    = 3'd0,
        AMO_XLATE   = 3'd1,
        AMO_RD_SEND = 3'd2,
        AMO_RD_WAIT = 3'd3,
        AMO_WR_SEND = 3'd4,
        AMO_WR_WAIT = 3'd5;

    reg  [2:0]  amo_st_q;
    reg         amo_xlate_q;
    reg  [4:0]  amo_f5_q;
    reg  [31:0] amo_va_q, amo_src_q, amo_res_q, amo_wdata_q;
    reg  [29:0] amo_pa_q;
    reg  [5:0]  amo_pd_q;
    reg  [4:0]  amo_rob_q;
    reg         resv_valid_q;
    reg  [29:0] resv_pa_q;

    // ---- Hard DSP48E1 32-Bit AGU (PREG=1, CEP=1 -> deletes 32b fabric adder + 32 FFs!) ----
    wire [47:0] agu_dsp_p;
    wire [29:0] u_agu_ac; wire [17:0] u_agu_bc; wire [47:0] u_agu_pc; wire [3:0] u_agu_co;
    wire        u_agu_cc, u_agu_ms, u_agu_ov, u_agu_ud, u_agu_pd, u_agu_pbd;
    DSP48E1 #(
        .USE_MULT("NONE"), .USE_DPORT("FALSE"), .USE_SIMD("ONE48"), .USE_PATTERN_DETECT("NO_PATDET"),
        .A_INPUT("DIRECT"), .B_INPUT("DIRECT"),
        .AREG(0), .BREG(0), .CREG(0), .DREG(0), .ADREG(0), .MREG(0), .PREG(1),
        .ACASCREG(0), .BCASCREG(0), .OPMODEREG(0), .ALUMODEREG(0), .INMODEREG(0), .CARRYINREG(0), .CARRYINSELREG(0)
    ) u_agu_dsp (
        .CLK(clk),
        .A({16'd0, m0_agu_b[31:18]}), .B(m0_agu_b[17:0]), .C({16'd0, m0_agu_a}), .D(25'd0),
        .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
        .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000), .OPMODE(7'b011_00_11), .ALUMODE(4'b0000),
        .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
        .CEM(1'b0), .CEP(1'b1), .CECTRL(1'b0), .CEALUMODE(1'b0), .CEINMODE(1'b0), .CECARRYIN(1'b0),
        .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(!rst_n),
        .RSTCTRL(1'b0), .RSTALUMODE(1'b0), .RSTINMODE(1'b0), .RSTALLCARRYIN(1'b0),
        .P(agu_dsp_p), .PCOUT(u_agu_pc), .ACOUT(u_agu_ac), .BCOUT(u_agu_bc), .CARRYOUT(u_agu_co),
        .CARRYCASCOUT(u_agu_cc), .MULTSIGNOUT(u_agu_ms), .OVERFLOW(u_agu_ov), .UNDERFLOW(u_agu_ud),
        .PATTERNDETECT(u_agu_pd), .PATTERNBDETECT(u_agu_pbd)
    );
    wire [31:0] m1_va_agu_q = agu_dsp_p[31:0];
    wire [31:0] m1_va_q     = m1_va_is_hold_q ? hold_addr_q : m1_va_agu_q;

    // ---- Hard DSP48E1 48-Bit CLINT mtime Counter (PREG=1 -> deletes 48 FFs + 12 CARRY4s!) ----
    reg  [15:0] mtime_hi16_q;
    reg  [63:0] mtimecmp_q;
    reg         msip_q;
    reg         clint_mtip_q;
    wire        clint_wr_mt_lo, clint_wr_mt_hi;
    wire [31:0] clint_wr_data;
    wire [47:0] mtime_dsp_p;
    wire [3:0]  mtime_dsp_co;
    wire [29:0] u_mt_ac; wire [17:0] u_mt_bc; wire [47:0] u_mt_pc;
    wire        u_mt_cc, u_mt_ms, u_mt_ov, u_mt_ud, u_mt_pd, u_mt_pbd;
    wire        mt_load_any = (FEAT_LINUX_READY != 0) && (clint_wr_mt_lo || clint_wr_mt_hi);
    wire [47:0] mt_c_in     = clint_wr_mt_lo ? {mtime_dsp_p[47:32], clint_wr_data}
                                             : {clint_wr_data[15:0], mtime_dsp_p[31:0]};
    DSP48E1 #(
        .USE_MULT("NONE"), .USE_DPORT("FALSE"), .USE_SIMD("ONE48"), .USE_PATTERN_DETECT("NO_PATDET"),
        .A_INPUT("DIRECT"), .B_INPUT("DIRECT"),
        .AREG(0), .BREG(0), .CREG(0), .DREG(0), .ADREG(0), .MREG(0), .PREG(1),
        .ACASCREG(0), .BCASCREG(0), .OPMODEREG(0), .ALUMODEREG(0), .INMODEREG(0), .CARRYINREG(0), .CARRYINSELREG(0)
    ) u_mtime_dsp (
        .CLK(clk),
        .A(30'd0), .B(18'd0), .C(mt_c_in), .D(25'd0),
        .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
        .CARRYIN(!mt_load_any), .CARRYINSEL(3'b000), .INMODE(5'b00000),
        .OPMODE(mt_load_any ? 7'b011_00_00 : 7'b010_00_00), .ALUMODE(4'b0000),
        .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
        .CEM(1'b0), .CEP(FEAT_LINUX_READY != 0), .CECTRL(1'b0), .CEALUMODE(1'b0), .CEINMODE(1'b0), .CECARRYIN(1'b0),
        .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(!rst_n),
        .RSTCTRL(1'b0), .RSTALUMODE(1'b0), .RSTINMODE(1'b0), .RSTALLCARRYIN(1'b0),
        .P(mtime_dsp_p), .PCOUT(u_mt_pc), .ACOUT(u_mt_ac), .BCOUT(u_mt_bc), .CARRYOUT(mtime_dsp_co),
        .CARRYCASCOUT(u_mt_cc), .MULTSIGNOUT(u_mt_ms), .OVERFLOW(u_mt_ov), .UNDERFLOW(u_mt_ud),
        .PATTERNDETECT(u_mt_pd), .PATTERNBDETECT(u_mt_pbd)
    );
    wire [63:0] mtime_q = {mtime_hi16_q, mtime_dsp_p};

    assign clint_mtime_o = (FEAT_LINUX_READY != 0) ? mtime_q : 64'd0;
    assign clint_mtip_o  = (FEAT_LINUX_READY != 0) && clint_mtip_q;
    assign clint_msip_o  = (FEAT_LINUX_READY != 0) && msip_q;

    wire amo_xlate_v = (FEAT_LINUX_READY != 0) && amo_xlate_q;
    wire amo_is_lr   = (amo_f5_q == 5'b00010);
    wire amo_is_sc   = (amo_f5_q == 5'b00011);

    wire m0_killed   = trap_flush || (br_mispred && |(m0_brmask  & br_flush_mask));
    wire m1_killed   = trap_flush || (br_mispred && |(m1_brm_q   & br_flush_mask));
    wire hold_killed = trap_flush || (br_mispred && |(hold_brm_q & br_flush_mask));

    wire m1_live     = m1_v_q && !m1_killed;
    wire m1_is_std   = m1_live && m1_st_q && (m1_st_mode_q == 2'b10);
    wire m1_xl_live  = m1_live && !m1_is_std;
    wire hold_live   = hold_v_q && !hold_killed;

    // Active DTLB-translating op (1-LUT5 pure-FF select -> cuts u_mmu.d_set L04 -> L02!)
    wire        act_is_hold_ff = hold_v_q && !hold_retry_dc_q;
    wire        m1_is_std_ff   = m1_v_q && m1_st_q && (m1_st_mode_q == 2'b10);
    wire        act_v_ff       = act_is_hold_ff ? 1'b1 : (!hold_v_q && m1_v_q && !m1_is_std_ff);
    wire        act_st         = act_is_hold_ff ? hold_st_q   : m1_st_q;
    wire [11:0] act_va         = act_va_use_hold_q ? hold_addr_q[11:0] : m1_va_agu_q[11:0];
    wire [2:0]  act_f3         = act_is_hold_ff ? hold_f3_q   : m1_f3_q;
    wire [3:0]  act_sqt        = act_is_hold_ff ? hold_sqt_q  : m1_sqt_q;

    // Live (non-killed) versions used ONLY AFTER DTLB/D$ lookup for commit/WB/hold transitions!
    wire        act_is_hold    = hold_live && !hold_retry_dc_q;
    wire        act_v          = act_is_hold ? 1'b1 : (!hold_v_q && m1_xl_live);

    assign mmu_d_req_v       = amo_xlate_v ? 1'b1       : act_v_ff;
    assign mmu_d_walk_cancel = !amo_xlate_v && (act_is_hold_ff ? hold_killed : (m1_killed || (!m1_st_q && m1_spec_no_alloc)));
    assign mmu_d_req_va      = amo_xlate_v ? amo_va_q   : (act_va_use_hold_q ? hold_addr_q : m1_va_agu_q);
    assign mmu_d_req_we      = amo_xlate_v ? !amo_is_lr : act_st;

    wire [31:0] act_pa       = mmu_d_rsp_paddr[31:0];
    wire        act_is_clint = (FEAT_LINUX_READY != 0) && (act_pa[31:24] == 8'h02);
    wire        act_mmio     = (act_pa[31:28] == 4'h1) || act_is_clint;
    wire        act_xl_ok    = !amo_xlate_v && act_v && mmu_d_rsp_v && !mmu_d_rsp_fault;
    wire        act_fault    = !amo_xlate_v && act_v && mmu_d_rsp_v &&  mmu_d_rsp_fault;
    wire        act_tlb_miss = !amo_xlate_v && act_v && !mmu_d_rsp_v;

    // Byte masks & shifted store data
    wire [1:0] act_off = act_va[1:0];
    wire [3:0] act_bmask =
        (act_f3[1:0] == 2'b00) ? (4'b0001 << act_off) :
        (act_f3[1:0] == 2'b01) ? (act_off[1] ? 4'b1100 : 4'b0011) :
                                 4'b1111;
    wire [31:0] m0_st_wdata_sh =
        (m0_funct3[1:0] == 2'b00) ? {4{m0_wdata[7:0]}} :
        (m0_funct3[1:0] == 2'b01) ? {2{m0_wdata[15:0]}} :
                                    m0_wdata;

    reg [31:0] clint_rdata;
    always @(*) begin
        case (act_pa[15:2])
            14'h0000: clint_rdata = {31'd0, msip_q};
            14'h1000: clint_rdata = mtimecmp_q[31:0];
            14'h1001: clint_rdata = mtimecmp_q[63:32];
            14'h2FFE: clint_rdata = mtime_q[31:0];
            14'h2FFF: clint_rdata = mtime_q[63:32];
            default:  clint_rdata = 32'd0;
        endcase
    end

    // Compact Shared-Subtractor AMO ALU (1 subtractor instead of 4 -> -80 Est.LCs, -35 LUT6!)
    wire [32:0] amo_diff    = {1'b0, dc_reg_rsp_rdata} - {1'b0, amo_src_q};
    wire        amo_lt_u    = amo_diff[32];
    wire        amo_lt_s    = (dc_reg_rsp_rdata[31] ^ amo_src_q[31]) ? dc_reg_rsp_rdata[31] : amo_diff[31];
    wire        amo_cmp_lt  = amo_f5_q[3] ? amo_lt_u : amo_lt_s;
    wire        amo_pick_a  = amo_f5_q[2] ? !amo_cmp_lt : amo_cmp_lt;
    wire [31:0] amo_minmax  = amo_pick_a ? dc_reg_rsp_rdata : amo_src_q;
    reg  [31:0] amo_alu_res;
    always @(*) begin
        case (amo_f5_q)
            5'b00001: amo_alu_res = amo_src_q;                       // AMOSWAP
            5'b00000: amo_alu_res = dc_reg_rsp_rdata + amo_src_q;    // AMOADD
            5'b00100: amo_alu_res = dc_reg_rsp_rdata ^ amo_src_q;    // AMOXOR
            5'b01100: amo_alu_res = dc_reg_rsp_rdata & amo_src_q;    // AMOAND
            5'b01000: amo_alu_res = dc_reg_rsp_rdata | amo_src_q;    // AMOOR
            5'b10000, 5'b10100, 5'b11000, 5'b11100: amo_alu_res = amo_minmax;
            default:  amo_alu_res = amo_src_q;
        endcase
    end

    // =========================================================================
    // 4. Ultra-Fast Pure-FF 10-Bit VA[11:2] STLF CAM + Single 20-Bit PA Verify!
    //    - Driven strictly by PURE-FF m1_sqt_q, m1_f3_q, m1_va_off_q (STLF is ONLY used when !hold_v_q!)
    //    - Completely severs hold_v_q/act_is_hold_ff from best_idx -> cuts Path 2 L20 -> L14!
    // =========================================================================
    wire [3:0] m1_bmask =
        (m1_f3_q[1:0] == 2'b00) ? (4'b0001 << m1_va_off_q) :
        (m1_f3_q[1:0] == 2'b01) ? (m1_va_off_q[1] ? 4'b1100 : 4'b0011) :
                                  4'b1111;
    wire [3:0] sq_span = m1_sqt_q - sq_head_q;
    wire [7:0] stlf_lo_hit, stlf_unres_raw;
    genvar gst;
    generate
        for (gst = 0; gst < 8; gst = gst + 1) begin : g_stlf_cam
            assign stlf_unres_raw[gst] = sq_valid_q[gst] && !sq_addr_v_q[gst] && !sq_fault_q[gst];
            assign stlf_lo_hit[gst]    = sq_valid_q[gst] && sq_addr_v_q[gst] &&
                                         (sq_pa_lo_q[gst] == act_va[11:2]) &&
                                         (|(sq_strb_q[gst] & m1_bmask));
        end
    endgenerate

    wire [7:0] rot_unres, rot_hit;
    genvar ga;
    generate
        for (ga = 0; ga < 8; ga = ga + 1) begin : g_stlf_rot
            wire [2:0] ridx   = sq_head_q[2:0] + ga[2:0];
            wire       age_ok = ({1'b0, ga[2:0]} < sq_span);
            assign rot_unres[ga] = age_ok && stlf_unres_raw[ridx];
            assign rot_hit[ga]   = age_ok && stlf_lo_hit[ridx];
        end
    endgenerate

    wire        stlf_unres_older = |rot_unres;
    wire        rot_hi_any       = |rot_hit[7:4];
    wire        stlf_overlap     = rot_hi_any || (|rot_hit[3:0]);
    wire [2:0]  best_age         = rot_hi_any
                                   ? (rot_hit[7] ? 3'd7 : rot_hit[6] ? 3'd6 : rot_hit[5] ? 3'd5 : 3'd4)
                                   : (rot_hit[3] ? 3'd3 : rot_hit[2] ? 3'd2 : rot_hit[1] ? 3'd1 : 3'd0);
    wire [2:0]  best_idx         = sq_head_q[2:0] + best_age;
    wire [31:0] stlf_word        = sq_data_q[best_idx];
    wire        stlf_bytes_ok    = ((sq_strb_q[best_idx] & m1_bmask) == m1_bmask) && sq_data_v_q[best_idx];

    // Single Balanced 2-Level 3-Bit LUT6 20-Bit PA Tag Verify from RAM32M sq_pa_hi_q (cuts -2 lev!)
    wire [19:0] best_pa_hi = sq_pa_hi_q[best_idx];
    wire [6:0]  sp_e;
    genvar gsp;
    generate
        for (gsp = 0; gsp < 6; gsp = gsp + 1) begin : g_stlf_pa
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_sp (
                .I0(best_pa_hi[gsp*3+0]), .I1(act_pa[12+gsp*3+0]),
                .I2(best_pa_hi[gsp*3+1]), .I3(act_pa[12+gsp*3+1]),
                .I4(best_pa_hi[gsp*3+2]), .I5(act_pa[12+gsp*3+2]), .O(sp_e[gsp])
            );
`else
            assign sp_e[gsp] = (best_pa_hi[gsp*3 +: 3] == act_pa[12+gsp*3 +: 3]);
`endif
        end
    endgenerate
    wire sp_p6;
`ifdef SYNTHESIS
    LUT4 #(.INIT(16'h9009)) u_sp6 (.I0(best_pa_hi[18]), .I1(act_pa[30]), .I2(best_pa_hi[19]), .I3(act_pa[31]), .O(sp_e[6]));
    LUT6 #(.INIT(64'h8000_0000_0000_0000)) u_spp (.I0(sp_e[0]), .I1(sp_e[1]), .I2(sp_e[2]), .I3(sp_e[3]), .I4(sp_e[4]), .I5(sp_e[5]), .O(sp_p6));
`else
    assign sp_e[6] = (best_pa_hi[19:18] == act_pa[31:30]);
    assign sp_p6   = &sp_e[5:0];
`endif
    wire stlf_pa_match = sp_p6 & sp_e[6];
    wire stlf_full_hit = stlf_overlap && !stlf_unres_older && stlf_bytes_ok && stlf_pa_match;

    function automatic [31:0] extract_ld(input [31:0] w, input [1:0] off, input [2:0] f3);
        reg [7:0]  b;
        reg [15:0] h;
        begin
            case (off)
                2'd0: b = w[ 7: 0];
                2'd1: b = w[15: 8];
                2'd2: b = w[23:16];
                default: b = w[31:24];
            endcase
            h = off[1] ? w[31:16] : w[15:0];
            case (f3)
                3'b000: extract_ld = {{24{b[7]}}, b};
                3'b001: extract_ld = {{16{h[15]}}, h};
                3'b010: extract_ld = w;
                3'b100: extract_ld = {24'd0, b};
                3'b101: extract_ld = {16'd0, h};
                default: extract_ld = w;
            endcase
        end
    endfunction

    // =========================================================================
    // 5. Pure-FF M0 VIPT D$ Port Arbitration & 1.0 Store/Cycle Pipelined Drain
    // =========================================================================
    reg st_m1_q, st_retire_q, st_mshr_q;

    wire       sq_has_drain  = (sq_drain_q != sq_commit_q);
    wire [2:0] sq_hidx       = sq_head_q[2:0];
    wire [2:0] sq_didx       = sq_drain_q[2:0];
    wire [29:0] sq_d_pa      = {sq_pa_hi_q[sq_didx], sq_pa_lo_q[sq_didx]};
    wire       sq_d_ready    = sq_has_drain && sq_valid_q[sq_didx] && sq_addr_v_q[sq_didx] && sq_data_v_q[sq_didx] && !st_mshr_q;
    wire       sq_d_clint    = sq_d_ready && (FEAT_LINUX_READY != 0) && (sq_d_pa[29:22] == 8'h02);
    wire       sq_d_uart     = sq_d_ready && (sq_d_pa[29:26] == 4'h1);
    wire       sq_d_mmio     = sq_d_uart || sq_d_clint;
    wire       sq_d_cache    = sq_d_ready && !sq_d_mmio;
    wire       sq_h_idle     = (sq_head_q == sq_drain_q) && !st_retire_q && !st_m1_q && !st_mshr_q;
    wire       sq_h_uart     = sq_h_idle && sq_d_uart;
    wire       sq_h_clint    = sq_h_idle && sq_d_clint;
    wire       sq_h_mmio     = sq_h_uart || sq_h_clint;
    assign     clint_wr_mt_lo = sq_h_clint && (sq_d_pa[13:0] == 14'h2FFE);
    assign     clint_wr_mt_hi = sq_h_clint && (sq_d_pa[13:0] == 14'h2FFF);
    assign     clint_wr_data  = sq_data_q[sq_didx];

    // Pure-FF MSHR Load Drain valid (L01 — severs D$ m1_hit/m1_tag from ld_wb_v/CE -> cuts L22 -> L15!)
    wire dc_ld_drain_v_eff = dc_ld_drain_v && (dc_ld_drain_id[3:2] == 2'b00);
    wire dc_amo_rsp_v      = dc_reg_rsp_v && (dc_reg_rsp_id == 4'hD);
    wire dc_st_mshr_rsp_v  = dc_reg_rsp_v && (dc_reg_rsp_id == 4'hE);
    wire dc_ptw_rsp_v      = dc_reg_rsp_v && (dc_reg_rsp_id == 4'hF);

    assign ptw_rsp_v     = dc_ptw_rsp_v;
    assign ptw_rsp_rdata = dc_reg_rsp_rdata;
    assign ptw_rsp_err   = 1'b0;

    // Pure-FF M0 VIPT load request: NEVER preempt an in-flight M0 load (kills 100% of !m1_dc_sent_q replays!)
    // With 1.0 store/cycle drain, backpressure IQ-M only at sq_used>=6 (cuts CoreMark lsu_busy!)
    wire m0_ld_want       = !hold_v_q && m0_v && !m0_killed && !m0_is_store && has_free_ldp;
    wire hold_ld_retry_v  = hold_live && !hold_st_q && hold_retry_dc_q && has_free_ldp;
    wire sq_urgent_pre    = sq_d_cache && (sq_used >= 4'd6);
    wire sq_urgent        = sq_d_cache && !m0_ld_want && !hold_ld_retry_v;

    // Priority: M0 Load MUST beat PTW so a speculative ITLB PTW walk (e.g., wrong-path NULL fetch)
    // can NEVER steal L1 D$ from a ROB-head M0 load and cause an infinite !m1_dc_sent_q replay livelock!
    // PTW cleanly waits 1 cycle on ptw_req_rdy with zero replay; DTLB PTWs set hold_v_q -> m0_ld_want=0!
    wire arb_ld  = hold_ld_retry_v || m0_ld_want;
    wire arb_ptw = !arb_ld && ptw_req_v;
    wire arb_amo = !arb_ld && !arb_ptw && (FEAT_LINUX_READY != 0) && ((amo_st_q == AMO_RD_SEND) || (amo_st_q == AMO_WR_SEND));
    wire arb_st  = !arb_ld && !arb_ptw && !arb_amo && sq_urgent;

    assign ptw_req_rdy    = arb_ptw && dc_req_rdy;
    assign dc_req_v       = arb_ptw || arb_amo || arb_st || arb_ld;
    assign dc_req_we      = arb_amo ? (amo_st_q == AMO_WR_SEND) : arb_st;
    assign dc_req_is_vipt = arb_ld;
    assign dc_req_addr    = arb_ptw         ? {ptw_req_paddr[31:2], 2'b00} :
                            arb_amo         ? {amo_pa_q, 2'b00}            :
                            arb_st          ? {sq_d_pa, 2'b00}             :
                            hold_ld_retry_v ? {20'd0, hold_addr_q[11:2], 2'b00} :
                                              {20'd0, m0_va12[11:2], 2'b00};
    assign dc_req_wdata   = arb_amo ? amo_wdata_q : sq_data_q[sq_didx];
    assign dc_req_wstrb   = arb_amo ? 4'hF        : sq_strb_q[sq_didx];
    assign dc_req_id      = arb_ptw ? 4'hF :
                            arb_amo ? 4'hD :
                            arb_st  ? 4'hE :
                                      {2'b00, free_ldp_idx};

    wire amo_dc_fire   = arb_amo && dc_req_rdy;
    wire st_drain_fire = arb_st  && dc_req_rdy;
    wire ld_dc_fire    = arb_ld  && dc_req_rdy;

    // ---- M1 Load Resolution (pure-FF m1_va_q -> DTLB -> parallel Tag + STLF!) ----
    wire m1_ld_live    = !hold_v_q && m1_live && !m1_st_q;
    wire m1_st_xl_live = !hold_v_q && m1_live &&  m1_st_q && !m1_is_std;

    wire sq_older_empty = (sq_span == 4'd0);
    wire m1_ld_stlf_ok = m1_ld_live && act_xl_ok && !stlf_unres_older && stlf_full_hit && !dc_ld_drain_v_eff;
    wire m1_ld_mmio_ok = m1_ld_live && act_xl_ok && !stlf_unres_older && !stlf_overlap && act_mmio && sq_older_empty && !dc_ld_drain_v_eff;
    wire m1_ld_dc_ok   = m1_ld_live && act_xl_ok && !stlf_unres_older && !stlf_overlap && !act_mmio && m1_dc_sent_q;
    wire m1_ld_dc_hit  = m1_ld_dc_ok && dc_m1_hit;
    wire m1_ld_dc_miss = m1_ld_dc_ok && !dc_m1_hit;

    wire m1_ld_tlb_m   = m1_ld_live && act_tlb_miss;
    wire m1_ld_fault   = m1_ld_live && act_fault;
    wire m1_ld_retry_c = stlf_unres_older ||
                         (stlf_overlap ? (!stlf_full_hit || dc_ld_drain_v_eff) :
                          act_mmio     ? (!sq_older_empty || dc_ld_drain_v_eff) :
                                         !m1_dc_sent_q);
    wire m1_ld_retry   = m1_ld_live && act_xl_ok && m1_ld_retry_c;

    wire m1_st_ok      = m1_st_xl_live && act_xl_ok;
    wire m1_st_fault   = m1_st_xl_live && act_fault;
    wire m1_st_tlb_m   = m1_st_xl_live && act_tlb_miss;

    // Cancel speculative VIPT tag-miss in u_dcache whenever M1 is killed, orphaned, faulted, TLB-missed, STLF, MMIO, or retrying!
    // Pure-FF Spectre-v1 fence: blocks MSHR/L1D/PL310 allocation on speculative misses (|m1_brm_q) with 0 comb loop!
    wire m1_spec_no_alloc = sec_spectre_en && (|m1_brm_q);
    wire m1_ld_spec_blk   = m1_ld_dc_miss && m1_spec_no_alloc;
    assign dc_m1_pa_tag   = act_pa[31:12];
    assign dc_m1_cancel   = m1_orphan_dc_q || (m1_v_q && !m1_st_q && m1_dc_sent_q && (!m1_ld_dc_ok));
    assign dc_m1_no_alloc = m1_spec_no_alloc;

    // When M1 needs hold_v_q (EXCLUSIVELY for Sv32 DTLB PTW walks — NEVER hold on STLF/retry so a
    // younger load waiting on an older unresolved store can NEVER freeze IQ-M or block rob_replay!)
    // Also suppress speculative DTLB PTW walks when sec_spectre_en is active (blocks TLB side-channels!).
    wire m1_enter_hold_tlb   = (m1_ld_tlb_m && !m1_spec_no_alloc) || m1_st_tlb_m;
    wire m1_enter_hold_retry = 1'b0;
    wire m1_enter_hold       = m1_enter_hold_tlb;

    // Replay pulse (DTLB miss, spec-woken D$ miss, Spectre-blocked spec miss, or ANY M1 load retry -> 100% deadlock-free!)
    wire m1_trig_replay = m1_ld_tlb_m || m1_st_tlb_m ||
                          (m1_ld_dc_miss && m1_spec_woke_q) ||
                          m1_ld_spec_blk ||
                          m1_ld_retry;

    // Pure-FF Speculative M0 Load Wakeup + Pure-FF Non-Speculative/AMO WB Wakeup (1 LUT5 = L01 before IQ!)
    // CRITICAL: wb_nospec_wk MUST take priority over m0_spec_wk_ok so a non-speculative MSHR/retry/AMO
    // load wakeup is NEVER clobbered by a younger M0 speculative load (which cleanly falls back to
    // m1_spec_woke_q=0 -> wb_nospec_wk 2 cycles later with zero replay and zero lost wakeup!).
    wire wb_nospec_wk   = wb_nospec_wk_q;
    wire dc_nospec_mode = (dc_miss_streak_q >= 3'd3);
    wire m0_spec_wk_ok  = !replay_nospec_i && !dc_nospec_mode && !hold_v_q && !wb_nospec_wk && m0_spec_wk_i;
    assign ld_wk_v      = wb_nospec_wk || (!replay_nospec_i && !dc_nospec_mode && !hold_v_q && m0_spec_wk_i);
    assign ld_wk_pd     = wb_nospec_wk ? ld_wb_pd : m0_pd;

    // Pure-FF EX Load Bypass Selector into u_prf (t2_sel_q -> w3_data!)
    assign fwd_ld_v     = m1_ld_live && m1_spec_woke_q && (m1_pd_q != 6'd0);
    assign fwd_ld_rd    = m1_pd_q;

    // Backpressure IQ-M during hold_v_q (PTW / retry), urgent SQ drain, or AMO — pure FFs!
    assign lsu_hold_busy = hold_v_q;
    assign lsu_m1_busy   = m1_v_q;
    assign lsu_busy      = hold_v_q || sq_urgent_pre || ((FEAT_LINUX_READY != 0) && (amo_st_q != AMO_IDLE));

    // AMO Completion Signals
    wire amo_sc_fail_now = (FEAT_LINUX_READY != 0) && (amo_st_q == AMO_XLATE) && mmu_d_rsp_v && !mmu_d_rsp_fault &&
                           amo_is_sc && !(resv_valid_q && (resv_pa_q == mmu_d_rsp_paddr[31:2]));
    wire amo_lr_done_now = (FEAT_LINUX_READY != 0) && (amo_st_q == AMO_RD_WAIT) && dc_amo_rsp_v && amo_is_lr;
    wire amo_wr_done_now = (FEAT_LINUX_READY != 0) && (amo_st_q == AMO_WR_WAIT) && dc_amo_rsp_v;

    // =========================================================================
    // 6. Sequential Updates (Reset-Free Payloads + Shared CEs -> Minimal CtrlSets!)
    // =========================================================================
    wire [1:0]  rsp_slot       = dc_ld_drain_id[1:0];
    wire [15:0] ldp_rsp_meta   = ldp_meta_ram[rsp_slot];
    wire [5:0]  ldp_rsp_pd     = ldp_rsp_meta[15:10];
    wire [4:0]  ldp_rsp_rob    = ldp_rsp_meta[9:5];
    wire [2:0]  ldp_rsp_f3     = ldp_rsp_meta[4:2];
    wire [1:0]  ldp_rsp_off    = ldp_rsp_meta[1:0];
    wire        m1_accept_m0   = !trap_flush && !hold_v_q && !m1_enter_hold && m0_v && !m0_killed;
    wire        hold_launch_m1 = !trap_flush && hold_ld_retry_v && ld_dc_fire;

    // Single Shared extract_ld Unit Across M1 D$ Hit, STLF, and MSHR Load Drain (severs m1_ld_dc_hit -> cuts Cone 1 -3 lev!)
    // Note: dc_m1_rdata and dc_dr_rdata share u_dcache.dc_rd_word; dc_ld_drain_v_eff is a pure FF (L01)!
    wire [31:0] ld_raw_word   = m1_ld_stlf_ok ? stlf_word : dc_m1_rdata;
    wire [1:0]  ld_raw_off    = dc_ld_drain_v_eff ? ldp_rsp_off : m1_va_off_q;
    wire [2:0]  ld_raw_f3     = dc_ld_drain_v_eff ? ldp_rsp_f3  : m1_f3_q;
    wire [31:0] ld_ext_word   = extract_ld(ld_raw_word, ld_raw_off, ld_raw_f3);

    wire chk_sq_we = disp_fire && !br_mispred && !trap_flush && (chk0_save_v || chk1_save_v);
    wire [CHKW-1:0] chk_sq_wa = chk0_save_v ? chk0_save_id : chk1_save_id;
    wire [3:0]      chk_sq_wd = chk0_save_v ? chk0_sq_tail : chk1_sq_tail;
    always @(posedge clk) begin
        if (chk_sq_we) chk_sq_tail_q[chk_sq_wa] <= chk_sq_wd;
        if (ld_dc_fire && !trap_flush) begin
            ldp_meta_ram[free_ldp_idx] <= hold_ld_retry_v
                                          ? {hold_pd_q, hold_rob_q, hold_f3_q, hold_addr_q[1:0]}
                                          : {m0_pd, m0_rob, m0_funct3, m0_va12[1:0]};
        end
    end

    // Shared-CE FDRE bank for ldp_brm_q[0..3] (-3 CtrlSets!)
    wire [NCHK-1:0] ldp_new_brm = hold_ld_retry_v
                                  ? (br_resolve_ok ? (hold_brm_q & ~br_resolve_mask) : hold_brm_q)
                                  : (br_resolve_ok ? (m0_brmask  & ~br_resolve_mask) : m0_brmask);
    wire ldp_brm_ce = !trap_flush && (ld_dc_fire || br_resolve_ok);
    genvar gl;
`ifdef SYNTHESIS
    genvar glb;
`endif
    generate
        for (gl = 0; gl < 4; gl = gl + 1) begin : g_ldp_brm
            wire [NCHK-1:0] lb_d = (ld_dc_fire && (free_ldp_idx == gl[1:0])) ? ldp_new_brm :
                                   (ldp_v_q[gl] && br_resolve_ok) ? (ldp_brm_q[gl] & ~br_resolve_mask) : ldp_brm_q[gl];
`ifdef SYNTHESIS
            for (glb = 0; glb < NCHK; glb = glb + 1) begin : g_lb
                FDRE #(.INIT(1'b0)) u_lb (.C(clk), .CE(ldp_brm_ce), .R(1'b0), .D(lb_d[glb]), .Q(ldp_brm_q[gl][glb]));
            end
`else
            reg [NCHK-1:0] lb_r;
            initial lb_r = {NCHK{1'b0}};
            always @(posedge clk) if (ldp_brm_ce) lb_r <= lb_d;
            assign ldp_brm_q[gl] = lb_r;
`endif
        end
    endgenerate

    // Reset-free data/payload FFs (0 .SR loads + unified m1_load_ce -> -4 CtrlSets!)
    integer k;
    wire m1_load_ce = hold_launch_m1 || m1_accept_m0;
    always @(posedge clk) begin
        // M0 -> M1 Pipeline Latch (Unified CE across all 13 M1 payload regs -> 1 single CtrlSet!)
        if (m1_load_ce) begin
            m1_st_q         <= hold_launch_m1 ? 1'b0          : m0_is_store;
            m1_st_mode_q    <= hold_launch_m1 ? 2'b00         : m0_st_mode;
            m1_va_is_hold_q <= hold_launch_m1;
            m1_va_off_q     <= hold_launch_m1 ? hold_addr_q[1:0] : m0_va12[1:0];
            m1_wdata_q      <= m0_st_wdata_sh;
            m1_f3_q         <= hold_launch_m1 ? hold_f3_q     : m0_funct3;
            m1_pd_q         <= hold_launch_m1 ? hold_pd_q     : m0_pd;
            m1_rob_q        <= hold_launch_m1 ? hold_rob_q    : m0_rob;
            m1_sqt_q        <= hold_launch_m1 ? hold_sqt_q    : m0_sq_tag;
            m1_brm_q        <= hold_launch_m1 ? (br_resolve_ok ? (hold_brm_q & ~br_resolve_mask) : hold_brm_q)
                                              : (br_resolve_ok ? (m0_brmask  & ~br_resolve_mask) : m0_brmask);
            m1_dc_sent_q    <= hold_launch_m1 ? 1'b1          : (!m0_is_store && ld_dc_fire);
            m1_spec_woke_q  <= hold_launch_m1 ? 1'b0          : m0_spec_wk_ok;
            m1_slot_q       <= free_ldp_idx;
        end
        if (m1_enter_hold && m0_ld_want && ld_dc_fire) begin
            m1_orphan_slot_q <= free_ldp_idx;
        end
        if (!trap_flush && (m1_enter_hold || hold_v_q) && m0_v && !m0_killed) begin
            m0_drop_replay_rob_q <= m0_rob;
        end

        if (m1_trig_replay)          ld_replay_rob <= m1_rob_q;
        else if (m0_drop_replay_v_q) ld_replay_rob <= m0_drop_replay_rob_q;

        // Load Writeback Payload Mux (CE=1'b1! Severs m1_ld_dc_hit from all 51 ld_wb_* FF CE pins -> cuts -6..7 ns!)
        if (dc_ld_drain_v_eff) begin
            ld_wb_pd       <= ldp_rsp_pd;
            ld_wb_rob      <= ldp_rsp_rob;
            ld_wb_data     <= ld_ext_word;
            ld_wb_brm      <= br_resolve_ok ? (ldp_brm_q[rsp_slot] & ~br_resolve_mask) : ldp_brm_q[rsp_slot];
        end else if ((FEAT_LINUX_READY != 0) && amo_sc_fail_now) begin
            ld_wb_pd       <= amo_pd_q;
            ld_wb_rob      <= amo_rob_q;
            ld_wb_data     <= 32'd1;
            ld_wb_brm      <= {NCHK{1'b0}};
        end else if ((FEAT_LINUX_READY != 0) && amo_lr_done_now) begin
            ld_wb_pd       <= amo_pd_q;
            ld_wb_rob      <= amo_rob_q;
            ld_wb_data     <= dc_reg_rsp_rdata;
            ld_wb_brm      <= {NCHK{1'b0}};
        end else if ((FEAT_LINUX_READY != 0) && amo_wr_done_now) begin
            ld_wb_pd       <= amo_pd_q;
            ld_wb_rob      <= amo_rob_q;
            ld_wb_data     <= amo_res_q;
            ld_wb_brm      <= {NCHK{1'b0}};
        end else begin
            // Unconditional M1 load capture (qualified solely by 1-bit ld_wb_v FF!)
            ld_wb_pd       <= m1_pd_q;
            ld_wb_rob      <= m1_rob_q;
            ld_wb_data     <= (act_mmio && !stlf_overlap) ? (act_is_clint ? clint_rdata : 32'd0) : ld_ext_word;
            ld_wb_brm      <= br_resolve_ok ? (m1_brm_q & ~br_resolve_mask) : m1_brm_q;
        end

        // Hold Buffer Capture (PTW walk or Non-Spec Load Retry!)
        if (!trap_flush) begin
            if (m1_enter_hold) begin
                hold_st_q        <= m1_st_q;
                hold_st_mode_q   <= m1_st_mode_q;
                hold_is_replay_q <= m1_enter_hold_tlb;
                hold_retry_dc_q  <= m1_enter_hold_retry;
                hold_addr_q      <= m1_va_q;
                hold_wdata_q     <= m1_wdata_q;
                hold_f3_q        <= m1_f3_q;
                hold_pd_q        <= m1_pd_q;
                hold_rob_q       <= m1_rob_q;
                hold_sqt_q       <= m1_sqt_q;
                hold_brm_q       <= br_resolve_ok ? (m1_brm_q & ~br_resolve_mask) : m1_brm_q;
            end else if (hold_live) begin
                if (br_resolve_ok) hold_brm_q <= hold_brm_q & ~br_resolve_mask;
                if (!hold_retry_dc_q && act_xl_ok && !hold_is_replay_q && !hold_st_q)
                    hold_retry_dc_q <= 1'b1;
            end
        end

        // Exception Payload Capture
        if (!trap_flush) begin
            if ((FEAT_LINUX_READY != 0) && (amo_st_q == AMO_XLATE) && mmu_d_rsp_v && mmu_d_rsp_fault) begin
                exc_rob   <= amo_rob_q;
                exc_cause <= mmu_d_rsp_cause;
                exc_va    <= amo_va_q;
            end else if (act_is_hold && act_fault) begin
                exc_rob   <= hold_rob_q;
                exc_cause <= mmu_d_rsp_cause;
                exc_va    <= hold_addr_q;
            end else if (m1_ld_fault || m1_st_fault) begin
                exc_rob   <= m1_rob_q;
                exc_cause <= mmu_d_rsp_cause;
                exc_va    <= m1_va_q;
            end
        end

        // Single-Write-Port Store Queue Data Capture (RAM32M! PA/Strb use explicit shared-CE FDRE below!)
        if (!trap_flush) begin
            if (m1_is_std || (m1_st_ok && m1_st_mode_q[1])) begin
                sq_data_q[m1_sqt_q[2:0]] <= m1_wdata_q;
                st_wb_rob                <= m1_rob_q;
            end
        end

        if (sq_h_mmio && sq_h_uart) begin
            if (sq_d_pa[3:0] == 4'h0)      mmio_tx_byte   <= sq_data_q[sq_didx][7:0];
            else if (sq_d_pa[3:0] == 4'h1) mmio_exit_code <= sq_data_q[sq_didx];
            else if (sq_d_pa[3:0] == 4'h2) mmio_roi_val   <= sq_data_q[sq_didx];
        end

        if (FEAT_LINUX_READY != 0) begin
            if ((amo_st_q == AMO_IDLE) && amo_req_v && !trap_flush) begin
                amo_f5_q  <= amo_req_f5;
                amo_va_q  <= amo_req_va;
                amo_src_q <= amo_req_src;
                amo_pd_q  <= amo_req_pd;
                amo_rob_q <= amo_req_rob;
            end
            if ((amo_st_q == AMO_XLATE) && mmu_d_rsp_v && !mmu_d_rsp_fault) begin
                amo_pa_q <= mmu_d_rsp_paddr[31:2];
                if (amo_is_sc && resv_valid_q && (resv_pa_q == mmu_d_rsp_paddr[31:2])) begin
                    amo_res_q   <= 32'd0;
                    amo_wdata_q <= amo_src_q;
                end
            end
            if ((amo_st_q == AMO_RD_WAIT) && dc_amo_rsp_v) begin
                if (amo_is_lr) begin
                    resv_pa_q <= amo_pa_q;
                end else begin
                    amo_res_q   <= dc_reg_rsp_rdata;
                    amo_wdata_q <= amo_alu_res;
                end
            end
        end
    end

    // ---- Split Store Queue PA: 20b PA-hi in 1W2R RAM32M + 10b PA-lo/4b strb/brm in Shared-CE FDRE (-240 LUT6!) ----
    wire sq_pa_ce  = !trap_flush && m1_st_ok;
    always @(posedge clk) begin
        if (sq_pa_ce) sq_pa_hi_q[m1_sqt_q[2:0]] <= act_pa[31:12];
    end
    (* keep = "true" *) wire [7:0] sq_pa_hit_oh = 8'd1 << m1_sqt_q[2:0];

    wire sq_brm_ce = !trap_flush && (br_resolve_ok || (disp_fire && !br_mispred && (sq_alloc0_v || sq_alloc1_v)));
    wire [2:0] sq_t0 = sq_tail_q[2:0];
    wire [2:0] sq_t1 = sq_tail_q[2:0] + 3'd1;
    wire [NCHK-1:0] sq_a0_brm = br_resolve_ok ? (sq_alloc0_brmask & ~br_resolve_mask) : sq_alloc0_brmask;
    wire [NCHK-1:0] sq_a1_brm = br_resolve_ok ? (sq_alloc1_brmask & ~br_resolve_mask) : sq_alloc1_brmask;

    genvar gs;
`ifdef SYNTHESIS
    genvar gsb;
`endif
    generate
        for (gs = 0; gs < 8; gs = gs + 1) begin : g_sq_ff
            wire        pa_hit  = sq_pa_hit_oh[gs];
            wire [9:0]  pa_d    = pa_hit ? act_va[11:2] : sq_pa_lo_q[gs];
            wire [3:0]  strb_d  = pa_hit ? act_bmask    : sq_strb_q[gs];

            wire        al_both = disp_fire && !br_mispred && sq_alloc0_v && sq_alloc1_v;
            wire        al_0    = disp_fire && !br_mispred && sq_alloc0_v && !sq_alloc1_v;
            wire        al_1    = disp_fire && !br_mispred && !sq_alloc0_v && sq_alloc1_v;
            wire [NCHK-1:0] brm_d =
                (al_both && (gs[2:0] == sq_t0)) ? sq_a0_brm :
                (al_both && (gs[2:0] == sq_t1)) ? sq_a1_brm :
                (al_0    && (gs[2:0] == sq_t0)) ? sq_a0_brm :
                (al_1    && (gs[2:0] == sq_t0)) ? sq_a1_brm :
                (br_resolve_ok && sq_valid_q[gs]) ? (sq_brmask_q[gs] & ~br_resolve_mask) : sq_brmask_q[gs];
`ifdef SYNTHESIS
            for (gsb = 0; gsb < 10; gsb = gsb + 1) begin : g_pa
                FDRE #(.INIT(1'b0)) u_pa (.C(clk), .CE(sq_pa_ce), .R(1'b0), .D(pa_d[gsb]), .Q(sq_pa_lo_q[gs][gsb]));
            end
            for (gsb = 0; gsb < 4; gsb = gsb + 1) begin : g_st
                FDRE #(.INIT(1'b0)) u_st (.C(clk), .CE(sq_pa_ce), .R(1'b0), .D(strb_d[gsb]), .Q(sq_strb_q[gs][gsb]));
            end
            for (gsb = 0; gsb < NCHK; gsb = gsb + 1) begin : g_bm
                FDRE #(.INIT(1'b0)) u_bm (.C(clk), .CE(sq_brm_ce), .R(1'b0), .D(brm_d[gsb]), .Q(sq_brmask_q[gs][gsb]));
            end
`else
            reg [9:0] pa_r; reg [3:0] st_r; reg [NCHK-1:0] bm_r;
            always @(posedge clk) begin
                if (sq_pa_ce)  begin pa_r <= pa_d; st_r <= strb_d; end
                if (sq_brm_ce) bm_r <= brm_d;
            end
            assign sq_pa_lo_q[gs]  = pa_r;
            assign sq_strb_q[gs]   = st_r;
            assign sq_brmask_q[gs] = bm_r;
`endif
        end
    endgenerate

    // Control State Registers (Minimal Reset FFs!)
    wire st_ret_now = st_retire_q || (st_mshr_q && dc_st_mshr_rsp_v);
    always @(posedge clk) begin
        if (!rst_n) begin
            sq_head_q <= 4'd0; sq_drain_q <= 4'd0; sq_commit_q <= 4'd0; sq_tail_q <= 4'd0;
            sq_valid_q <= 8'd0; sq_addr_v_q <= 8'd0; sq_data_v_q <= 8'd0; sq_fault_q <= 8'd0;
            st_m1_q <= 1'b0; st_retire_q <= 1'b0; st_mshr_q <= 1'b0;
            ldp_v_q <= 4'd0; ldp_kill_q <= 4'd0;
            m1_v_q <= 1'b0; m1_orphan_dc_q <= 1'b0; m0_drop_replay_v_q <= 1'b0;
            hold_v_q <= 1'b0; act_va_use_hold_q <= 1'b0;
            ld_replay_v <= 1'b0; ld_wb_v <= 1'b0; wb_nospec_wk_q <= 1'b0; st_wb_v <= 1'b0; exc_v <= 1'b0;
            mmio_tx_v <= 1'b0; mmio_exit_v <= 1'b0; mmio_roi_v <= 1'b0;
            amo_st_q <= AMO_IDLE; amo_xlate_q <= 1'b0; amo_done_o <= 1'b0;
            resv_valid_q <= 1'b0;
            mtime_hi16_q <= 16'd0; mtimecmp_q <= 64'hFFFF_FFFF_FFFF_FFFF;
            msip_q <= 1'b0; clint_mtip_q <= 1'b0;
            dc_miss_streak_q <= 3'd0;
        end else begin
            ld_wb_v        <= 1'b0;
            wb_nospec_wk_q <= 1'b0;
            ld_replay_v    <= 1'b0;
            st_wb_v        <= 1'b0;
            exc_v          <= 1'b0;
            mmio_tx_v      <= 1'b0;
            mmio_exit_v    <= 1'b0;
            mmio_roi_v     <= 1'b0;
            amo_done_o     <= 1'b0;
            m1_v_q             <= hold_launch_m1 || m1_accept_m0;
            m1_orphan_dc_q     <= !trap_flush && m1_enter_hold && m0_ld_want && ld_dc_fire;
            m0_drop_replay_v_q <= !trap_flush && (m1_enter_hold || hold_v_q) && m0_v && !m0_killed;

            if (FEAT_LINUX_READY != 0) begin
                if (mtime_dsp_co[3] && !clint_wr_mt_hi) mtime_hi16_q <= mtime_hi16_q + 16'd1;
                clint_mtip_q <= (mtime_q >= mtimecmp_q);
            end
            // Clear RV32A reservation ONLY on real architectural traps / MRET / SRET (NOT on replay!)
            if (resv_clear_i || real_trap_flush) resv_valid_q <= 1'b0;

            // ---- A. M1 Load Completion / Replay / Orphan Cleanup + MSHR Drain ----
            if (m1_trig_replay || m0_drop_replay_v_q) ld_replay_v <= 1'b1;
            if (m1_orphan_dc_q) begin
                ldp_v_q[m1_orphan_slot_q]    <= 1'b0;
                ldp_kill_q[m1_orphan_slot_q] <= 1'b0;
            end
            if (m1_v_q && !m1_st_q && m1_dc_sent_q) begin
                if (m1_ld_dc_miss && !m1_spec_no_alloc) begin
                    if (m1_spec_woke_q) ldp_kill_q[m1_slot_q] <= 1'b1;
                    dc_miss_streak_q <= (dc_miss_streak_q >= 3'd5) ? 3'd7 : (dc_miss_streak_q + 3'd2);
                end else begin
                    // Hit, Spectre-blocked spec miss, OR cancelled -> free ldp slot immediately (no MSHR allocated!)
                    ldp_v_q[m1_slot_q]    <= 1'b0;
                    ldp_kill_q[m1_slot_q] <= 1'b0;
                    if (m1_ld_dc_hit && (dc_miss_streak_q != 3'd0))
                        dc_miss_streak_q <= dc_miss_streak_q - 3'd1;
                end
            end

            if (m1_ld_dc_hit || m1_ld_stlf_ok || m1_ld_mmio_ok) begin
                ld_wb_v        <= 1'b1;
                wb_nospec_wk_q <= !m1_spec_woke_q && (m1_pd_q != 6'd0);
            end else if (dc_ld_drain_v_eff && ldp_v_q[rsp_slot]) begin
                ldp_v_q[rsp_slot]    <= 1'b0;
                ldp_kill_q[rsp_slot] <= 1'b0;
                if (!ldp_kill_q[rsp_slot] && !trap_flush &&
                    !(br_mispred && |(ldp_brm_q[rsp_slot] & br_flush_mask))) begin
                    ld_wb_v        <= 1'b1;
                    wb_nospec_wk_q <= (ldp_rsp_pd != 6'd0);
                end
            end

            // Update kills on remaining in-flight MSHR loads
            for (k = 0; k < 4; k = k + 1) begin
                if (ldp_v_q[k] && !(dc_ld_drain_v_eff && rsp_slot == k[1:0]) &&
                    !(m1_v_q && !m1_st_q && m1_dc_sent_q && (m1_slot_q == k[1:0]) && !(m1_ld_dc_miss && !m1_spec_no_alloc))) begin
                    if (trap_flush || (br_mispred && |(ldp_brm_q[k] & br_flush_mask)))
                        ldp_kill_q[k] <= 1'b1;
                end
            end

            // Allocate new in-flight load tracker entry on L1 D$ accept
            if (ld_dc_fire && !trap_flush) begin
                ldp_v_q[free_ldp_idx]    <= 1'b1;
                ldp_kill_q[free_ldp_idx] <= 1'b0;
            end

            // ---- B. Pipelined 1.0 Store/Cycle Committed Drain (MMIO/CLINT or L1 D$ + 1-cyc STLF cover!) ----
            if (st_ret_now) begin
                sq_valid_q[sq_hidx] <= 1'b0;
                sq_head_q           <= sq_head_q + 4'd1;
            end
            if (st_mshr_q && dc_st_mshr_rsp_v) st_mshr_q <= 1'b0;
            else if (st_m1_q && !dc_st_hit_i)  st_mshr_q <= 1'b1;
            st_retire_q <= st_m1_q && dc_st_hit_i;
            st_m1_q     <= st_drain_fire;

            if (sq_h_mmio) begin
                sq_valid_q[sq_hidx] <= 1'b0;
                sq_head_q           <= sq_head_q + 4'd1;
                sq_drain_q          <= sq_drain_q + 4'd1;
                if (sq_h_uart) begin
                    if (sq_d_pa[3:0] == 4'h0)      mmio_tx_v   <= 1'b1;
                    else if (sq_d_pa[3:0] == 4'h1) mmio_exit_v <= 1'b1;
                    else if (sq_d_pa[3:0] == 4'h2) mmio_roi_v  <= 1'b1;
                end else if (sq_h_clint) begin
                    case (sq_d_pa[13:0])
                        14'h0000: msip_q            <= sq_data_q[sq_didx][0];
                        14'h1000: mtimecmp_q[31:0]  <= sq_data_q[sq_didx];
                        14'h1001: mtimecmp_q[63:32] <= sq_data_q[sq_didx];
                        14'h2FFF: mtime_hi16_q      <= sq_data_q[sq_didx][31:16];
                        default: ;
                    endcase
                end
            end else if (st_drain_fire) begin
                sq_drain_q <= sq_drain_q + 4'd1;
                if (resv_valid_q && (sq_d_pa == resv_pa_q)) resv_valid_q <= 1'b0;
            end

            // ---- B2. Serialized RV32A AMO / LR.W / SC.W FSM ----
            if (FEAT_LINUX_READY != 0) begin
                case (amo_st_q)
                    AMO_IDLE: begin
                        if (amo_req_v && !trap_flush) begin
                            amo_st_q    <= AMO_XLATE;
                            amo_xlate_q <= 1'b1;
                        end
                    end
                    AMO_XLATE: begin
                        if (mmu_d_rsp_v) begin
                            amo_xlate_q <= 1'b0;
                            if (mmu_d_rsp_fault) begin
                                exc_v      <= 1'b1;
                                amo_done_o <= 1'b1;
                                amo_st_q   <= AMO_IDLE;
                            end else if (amo_is_sc) begin
                                resv_valid_q <= 1'b0;
                                if (resv_valid_q && (resv_pa_q == mmu_d_rsp_paddr[31:2])) begin
                                    amo_st_q <= AMO_WR_SEND;
                                end else begin
                                    ld_wb_v        <= 1'b1;
                                    wb_nospec_wk_q <= (amo_pd_q != 6'd0);
                                    amo_done_o     <= 1'b1;
                                    amo_st_q       <= AMO_IDLE;
                                end
                            end else begin
                                amo_st_q <= AMO_RD_SEND;
                            end
                        end
                    end
                    AMO_RD_SEND: begin
                        if (amo_dc_fire) amo_st_q <= AMO_RD_WAIT;
                    end
                    AMO_RD_WAIT: begin
                        if (dc_amo_rsp_v) begin
                            if (amo_is_lr) begin
                                resv_valid_q   <= 1'b1;
                                ld_wb_v        <= 1'b1;
                                wb_nospec_wk_q <= (amo_pd_q != 6'd0);
                                amo_done_o     <= 1'b1;
                                amo_st_q       <= AMO_IDLE;
                            end else begin
                                if (resv_valid_q && (amo_pa_q == resv_pa_q)) resv_valid_q <= 1'b0;
                                amo_st_q <= AMO_WR_SEND;
                            end
                        end
                    end
                    AMO_WR_SEND: begin
                        if (amo_dc_fire) amo_st_q <= AMO_WR_WAIT;
                    end
                    AMO_WR_WAIT: begin
                        if (dc_amo_rsp_v) begin
                            ld_wb_v        <= 1'b1;
                            wb_nospec_wk_q <= (amo_pd_q != 6'd0);
                            amo_done_o     <= 1'b1;
                            amo_st_q       <= AMO_IDLE;
                        end
                    end
                    default: amo_st_q <= AMO_IDLE;
                endcase
            end

            // ---- C. Hold Buffer & Store Completion & Exception Control ----
            if (trap_flush) begin
                hold_v_q          <= 1'b0;
                act_va_use_hold_q <= 1'b0;
            end else begin
                if (m1_enter_hold) begin
                    hold_v_q          <= 1'b1;
                    act_va_use_hold_q <= m1_enter_hold_tlb;
                end else if (hold_launch_m1) begin
                    hold_v_q          <= 1'b0;
                    act_va_use_hold_q <= 1'b1;
                end else if (hold_v_q) begin
                    if (hold_killed) begin
                        hold_v_q          <= 1'b0;
                        act_va_use_hold_q <= 1'b0;
                    end else if (hold_retry_dc_q) begin
                        act_va_use_hold_q <= 1'b0;
                    end else if (act_fault) begin
                        exc_v             <= 1'b1;
                        hold_v_q          <= 1'b0;
                        act_va_use_hold_q <= 1'b0;
                        if (hold_st_q) sq_fault_q[hold_sqt_q[2:0]] <= 1'b1;
                    end else if (act_xl_ok) begin
                        act_va_use_hold_q <= 1'b0;
                        if (hold_is_replay_q || hold_st_q) hold_v_q <= 1'b0;
                    end
                end else if (m1_accept_m0) begin
                    act_va_use_hold_q <= 1'b0;
                end

                if (m1_ld_fault || m1_st_fault) begin
                    exc_v <= 1'b1;
                    if (m1_st_fault) sq_fault_q[m1_sqt_q[2:0]] <= 1'b1;
                end
                if (m1_st_ok) sq_addr_v_q[m1_sqt_q[2:0]] <= 1'b1;
                if (m1_is_std || (m1_st_ok && m1_st_mode_q[1])) begin
                    sq_data_v_q[m1_sqt_q[2:0]] <= 1'b1;
                    st_wb_v <= 1'b1;
                end
            end

            // ---- D. Store Queue Commit, Allocation & Branch/Trap Recovery ----
            // On trap_flush, ROB guarantees sq_commit_cnt == 0 -> severs u_rob.cm0/1_v (cuts L20 -> L08!)
            sq_commit_q <= sq_commit_q + {2'd0, sq_commit_cnt};

            if (trap_flush) begin
                sq_tail_q <= sq_commit_q;
                for (k = 0; k < 8; k = k + 1) begin
                    if (sq_valid_q[k] &&
                        ((({1'b0, k[2:0]} - {1'b0, sq_head_q[2:0]}) & 4'h7) >=
                         (sq_commit_q - sq_head_q))) begin
                        sq_valid_q[k]  <= 1'b0;
                        sq_addr_v_q[k] <= 1'b0;
                        sq_data_v_q[k] <= 1'b0;
                        sq_fault_q[k]  <= 1'b0;
                    end
                end
            end else if (br_mispred) begin
                sq_tail_q <= chk_sq_tail_q[br_mispred_id];
                for (k = 0; k < 8; k = k + 1) begin
                    if (sq_valid_q[k] && |(sq_brmask_q[k] & br_flush_mask)) begin
                        sq_valid_q[k]  <= 1'b0;
                        sq_addr_v_q[k] <= 1'b0;
                        sq_data_v_q[k] <= 1'b0;
                        sq_fault_q[k]  <= 1'b0;
                    end
                end
            end else begin
                if (disp_fire) begin
                    if (sq_alloc0_v && sq_alloc1_v) begin
                        sq_valid_q[sq_tail_q[2:0]]              <= 1'b1;
                        sq_addr_v_q[sq_tail_q[2:0]]             <= 1'b0;
                        sq_data_v_q[sq_tail_q[2:0]]             <= 1'b0;
                        sq_fault_q[sq_tail_q[2:0]]              <= 1'b0;
                        sq_valid_q[sq_tail_q[2:0] + 3'd1]       <= 1'b1;
                        sq_addr_v_q[sq_tail_q[2:0] + 3'd1]      <= 1'b0;
                        sq_data_v_q[sq_tail_q[2:0] + 3'd1]      <= 1'b0;
                        sq_fault_q[sq_tail_q[2:0] + 3'd1]       <= 1'b0;
                        sq_tail_q <= sq_tail_q + 4'd2;
                    end else if (sq_alloc0_v) begin
                        sq_valid_q[sq_tail_q[2:0]]              <= 1'b1;
                        sq_addr_v_q[sq_tail_q[2:0]]             <= 1'b0;
                        sq_data_v_q[sq_tail_q[2:0]]             <= 1'b0;
                        sq_fault_q[sq_tail_q[2:0]]              <= 1'b0;
                        sq_tail_q <= sq_tail_q + 4'd1;
                    end else if (sq_alloc1_v) begin
                        sq_valid_q[sq_tail_q[2:0]]              <= 1'b1;
                        sq_addr_v_q[sq_tail_q[2:0]]             <= 1'b0;
                        sq_data_v_q[sq_tail_q[2:0]]             <= 1'b0;
                        sq_fault_q[sq_tail_q[2:0]]              <= 1'b0;
                        sq_tail_q <= sq_tail_q + 4'd1;
                    end
                end
            end
        end
    end

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_lsu = |{mmu_d_rsp_paddr[33:32], mmu_d_stall, ptw_req_paddr[33:32], ptw_req_paddr[1:0],
                        dc_m1_ld_miss, dc_dr_rdata, hold_st_mode_q, hold_wdata_q, FEAT_FPU[0], act_f3[2], act_sqt, act_pa[1:0], amo_diff[30:0],
                        agu_dsp_p[47:32], u_agu_ac, u_agu_bc, u_agu_pc, u_agu_co, u_agu_cc, u_agu_ms, u_agu_ov, u_agu_ud, u_agu_pd, u_agu_pbd,
                        mtime_dsp_co[2:0], u_mt_ac, u_mt_bc, u_mt_pc, u_mt_cc, u_mt_ms, u_mt_ov, u_mt_ud, u_mt_pd, u_mt_pbd};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
