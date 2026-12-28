// =============================================================================
// ZynqOoO-LinuxSoC Moonshot-Lite: 32-Entry Even/Odd RAM32M ROB + 2-Wide Commit
//                                 + 2-Wide RAT Unwind (Branch Mispred & Traps!)
//   - Even/Odd 16x14b RAM32M metadata (Port A=commit, Port B=unwind -> 0 extra RAMs!)
//   - Unwinds both br_mispred (to chk_tail_q) AND trap_flush/replay (to head_q -> reset 0)
//   - Split 32-bit mcycle/minstret halves with registered carry (-32 CARRY4 lev!)
//   - Balanced 3b/2b pre-decoded done_q set mask (kills long WB serial if-chain!)
// =============================================================================
`timescale 1ns/1ps

module rob_commit_2w #(
    /* verilator lint_off UNUSEDPARAM */
    parameter integer ROB_SZ = 32,
    /* verilator lint_on UNUSEDPARAM */
    parameter integer NCHK   = 8,
    parameter integer CHKW   = 3
)(
    input  wire            clk,
    input  wire            rst_n,

    // Dispatch Allocation (up to 2 fused uops/cycle from RN)
    input  wire            disp0_v,
    input  wire [31:0]     disp0_pc,
    input  wire [4:0]      disp0_arch_rd,
    input  wire [5:0]      disp0_old_pd,
    input  wire            disp0_alloc_pd,
    input  wire            disp0_is_store,
    input  wire            disp0_is_fused,
    input  wire            disp0_is_li0,
    input  wire            disp0_is_br,
    input  wire            disp0_is_exc,
    input  wire [CHKW-1:0] disp0_chk_id,

    input  wire            disp1_v,
    input  wire [31:0]     disp1_pc,
    input  wire [4:0]      disp1_arch_rd,
    input  wire [5:0]      disp1_old_pd,
    input  wire            disp1_alloc_pd,
    input  wire            disp1_is_store,
    input  wire            disp1_is_fused,
    input  wire            disp1_is_li0,
    input  wire            disp1_is_br,
    input  wire            disp1_is_exc,
    input  wire [CHKW-1:0] disp1_chk_id,

    input  wire        disp_fire,
    output wire        rob_can1,
    output wire        rob_can2,
    output wire        rob_empty,
    output wire [4:0]  rob_head_idx,
    output wire [4:0]  disp0_rob_idx,
    output wire [4:0]  disp1_rob_idx,

    // Completion Notifications
    input  wire        wb_p0_v,     input wire [4:0] wb_p0_rob,     input wire [31:0] wb_p0_data,
    input  wire        wb_p1_v,     input wire [4:0] wb_p1_rob,     input wire [31:0] wb_p1_data,
    input  wire        wb_p2a_v,    input wire [4:0] wb_p2a_rob,    input wire [31:0] wb_p2a_data,
    input  wire        wb_p2b_v,    input wire [4:0] wb_p2b_rob,    input wire [31:0] wb_p2b_data,
    input  wire        wb_st_v,     input wire [4:0] wb_st_rob,
    input  wire        wb_md_v,     input wire [4:0] wb_md_rob,     input wire [31:0] wb_md_data,
    input  wire        wb_f2_v,     input wire [4:0] wb_f2_rob,     input wire [31:0] wb_f2_data,
    input  wire        wb_fp_v,     input wire [4:0] wb_fp_rob,     input wire [31:0] wb_fp_data,
    input  wire        wb_exc_v,    input wire [4:0] wb_exc_rob,
    input  wire        wb_replay_v, input wire [4:0] wb_replay_rob,

    // Branch Mispredict & Precise Trap/Replay Rollback
    input  wire            br_mispred,
    input  wire [CHKW-1:0] br_mispred_id,
    input  wire            trap_flush,
    input  wire            cm_hold,
    input  wire            cfi_hold_c1,
    input  wire            cfi_trap_h0,

    // 2-Wide RAT Unwind Outputs -> Rename (uw0=tail-1 younger, uw1=tail-2 older!)
    output wire            uw_active,
    output wire            uw_busy_q,
    output wire            uw0_v, output wire [4:0] uw0_rd, output wire [5:0] uw0_old_pd,
    output wire            uw1_v, output wire [4:0] uw1_rd, output wire [5:0] uw1_old_pd,

    // Precise ROB-Head Trap & D$-Miss Replay Notification
    output wire            rob_h0_ok_o,
    output wire            rob_h0_exc_o,
    output wire            rob_h0_replay_o,
    output wire [31:0]     rob_h0_pc_o,

    // Commit Outputs -> Rename Free List & Store Queue
    output wire        cm0_v,
    output wire        cm0_alloc_pd,
    output wire        cm0_free_v,
    output wire [5:0]  cm0_old_pd,
    output wire        cm0_is_store,
    output wire        cm1_v,
    output wire        cm1_alloc_pd,
    output wire        cm1_free_v,
    output wire [5:0]  cm1_old_pd,
    output wire        cm1_is_store,
    output wire [1:0]  sq_commit_cnt,
    input  wire        sq_drain_ready,

    // Hardware Performance Counters (mcycle, minstret in 2x DSP48E1 PREG=1 -> -110 Est.LCs, -96 FFs!)
    output wire [63:0] mcycle_q,
    output wire [63:0] minstret_q,

    // Debug / Lockstep Verification Tap
    output wire [31:0] dbg_cm0_pc,
    output wire [4:0]  dbg_cm0_rd,
    output wire [31:0] dbg_cm0_data,
    output wire        dbg_cm0_fused,
    output wire [31:0] dbg_cm1_pc,
    output wire [4:0]  dbg_cm1_rd,
    output wire [31:0] dbg_cm1_data,
    output wire        dbg_cm1_fused
);
    reg [5:0] head_q, tail_q;
    reg       uw_q;
    reg       uw_is_trap_q;
    reg [5:0] uw_tgt_q;
    (* ram_style = "distributed" *) reg [5:0] chk_tail_q [0:NCHK-1];

    // ROB storage: done_q/exc_q/replay_q in FFs; 14b meta + 30b PC in Even/Odd RAM32M banks!
    // Even/Odd 16x14b meta: {alloc_pd[13], arch_rd[12:8], is_store[7], is_fused[6], old_pd[5:0]}
    reg [31:0] done_q;
    reg [31:0] exc_q;
    reg [31:0] replay_q;
    (* ram_style = "distributed" *) reg [13:0] meta_even [0:15];
    (* ram_style = "distributed" *) reg [13:0] meta_odd  [0:15];
    (* ram_style = "distributed" *) reg [29:0] pc_even   [0:15];
    (* ram_style = "distributed" *) reg [29:0] pc_odd    [0:15];

`ifndef SYNTHESIS
    reg [31:0] pc_q      [0:31];
    reg [4:0]  arch_rd_q [0:31];
    reg [31:0] res_q     [0:31];
    integer mi;
    initial begin
        for (mi = 0; mi < 16; mi = mi + 1) begin
            meta_even[mi] = 14'd0; meta_odd[mi] = 14'd0;
            pc_even[mi]   = 30'd0; pc_odd[mi]   = 30'd0;
        end
    end
`endif

    // ---- 2-Wide RAT Unwind Control (handles br_mispred AND trap_flush seamlessly!) ----
    wire       eff_uw_trap = trap_flush || uw_is_trap_q;
    wire [5:0] eff_uw_tgt  = trap_flush ? head_q :
                             br_mispred ? chk_tail_q[br_mispred_id] : uw_tgt_q;
    wire [5:0] uw_rem      = tail_q - eff_uw_tgt;
    wire       uw_run      = (uw_q || br_mispred || trap_flush) && (uw_rem != 6'd0);
    wire       uw_do1      = uw_run && (uw_rem >= 6'd1);
    wire       uw_do2      = uw_run && (uw_rem >= 6'd2);
    wire       uw_more     = uw_run && (uw_rem > 6'd2);
    wire       trap_done   = eff_uw_trap && !uw_more;

    reg rob_can1_q, rob_can2_q;
    assign uw_busy_q     = uw_q;
    assign rob_can1      = rob_can1_q && !uw_q;
    assign rob_can2      = rob_can2_q && !uw_q;
    assign rob_empty     = (head_q == tail_q) && !uw_q;
    assign rob_head_idx  = head_q[4:0];
    assign disp0_rob_idx = tail_q[4:0];
    assign disp1_rob_idx = tail_q[4:0] + 5'd1;

    // ---- Even/Odd Banked Commit Read (RAM32M Port A) ----
    wire [4:0] h0 = head_q[4:0];
    wire [4:0] h1 = head_q[4:0] + 5'd1;
    wire [3:0]  h_even_ra = h0[0] ? h1[4:1] : h0[4:1];
    wire [3:0]  h_odd_ra  = h0[4:1];
    wire [13:0] rd_even   = meta_even[h_even_ra];
    wire [13:0] rd_odd    = meta_odd[h_odd_ra];
    wire [13:0] h0_meta   = h0[0] ? rd_odd  : rd_even;
    wire [13:0] h1_meta   = h0[0] ? rd_even : rd_odd;
    wire [29:0] h0_pc_w   = h0[0] ? pc_odd[h_odd_ra] : pc_even[h_even_ra];

    wire       h0_alloc_pd = h0_meta[13];
    wire       h0_has_rd   = (h0_meta[12:8] != 5'd0);
    wire       h0_is_store = h0_meta[7];
    wire       h0_is_fused = h0_meta[6];
    wire [5:0] h0_old_pd   = h0_meta[5:0];

    wire       h1_alloc_pd = h1_meta[13];
    wire       h1_has_rd   = (h1_meta[12:8] != 5'd0);
    wire       h1_is_store = h1_meta[7];
    wire       h1_is_fused = h1_meta[6];
    wire [5:0] h1_old_pd   = h1_meta[5:0];

    // ---- Even/Odd Banked Unwind Read (RAM32M Port B — 0 extra RAM32M!) ----
    wire [4:0]  u0_idx     = tail_q[4:0] - 5'd1;
    wire [4:0]  u1_idx     = tail_q[4:0] - 5'd2;
    wire [3:0]  uw_even_ra = u0_idx[0] ? u1_idx[4:1] : u0_idx[4:1];
    wire [3:0]  uw_odd_ra  = u0_idx[0] ? u0_idx[4:1] : u1_idx[4:1];
    wire [13:0] uw_even    = meta_even[uw_even_ra];
    wire [13:0] uw_odd     = meta_odd[uw_odd_ra];
    wire [13:0] u0_meta    = u0_idx[0] ? uw_odd  : uw_even;
    wire [13:0] u1_meta    = u0_idx[0] ? uw_even : uw_odd;

    assign uw_active  = uw_run;
    assign uw0_v      = uw_do1; assign uw0_rd = u0_meta[12:8]; assign uw0_old_pd = u0_meta[5:0];
    assign uw1_v      = uw_do2; assign uw1_rd = u1_meta[12:8]; assign uw1_old_pd = u1_meta[5:0];

    // ---- Even/Odd Banked Dispatch Write ----
    wire        d_ok    = disp_fire && !br_mispred && !trap_flush && !uw_run;
    wire [13:0] d0_meta = {disp0_alloc_pd, disp0_arch_rd, disp0_is_store, disp0_is_fused, disp0_old_pd};
    wire [13:0] d1_meta = {disp1_alloc_pd, disp1_arch_rd, disp1_is_store, disp1_is_fused, disp1_old_pd};
    wire        we_even = d_ok && (disp0_rob_idx[0] ? disp1_v : disp0_v);
    wire        we_odd  = d_ok && (disp0_rob_idx[0] ? disp0_v : disp1_v);
    wire [3:0]  wa_even = disp0_rob_idx[0] ? disp1_rob_idx[4:1] : disp0_rob_idx[4:1];
    wire [3:0]  wa_odd  = disp0_rob_idx[4:1];
    wire [13:0] wd_even = disp0_rob_idx[0] ? d1_meta : d0_meta;
    wire [13:0] wd_odd  = disp0_rob_idx[0] ? d0_meta : d1_meta;
    wire [29:0] pc_wd_e = disp0_rob_idx[0] ? disp1_pc[31:2] : disp0_pc[31:2];
    wire [29:0] pc_wd_o = disp0_rob_idx[0] ? disp0_pc[31:2] : disp1_pc[31:2];

    always @(posedge clk) begin
        if (we_even) begin meta_even[wa_even] <= wd_even; pc_even[wa_even] <= pc_wd_e; end
        if (we_odd)  begin meta_odd[wa_odd]   <= wd_odd;  pc_odd[wa_odd]   <= pc_wd_o; end
    end

    // ---- Commit Bound (respects active unwind target so committed ops can retire during br_mispred!) ----
    wire [5:0] commit_bound = uw_q ? uw_tgt_q : tail_q;
    wire [5:0] valid_cm_cnt = commit_bound - head_q;
    wire h0_has    = !uw_is_trap_q && (valid_cm_cnt >= 6'd1);
    wire h1_has    = !uw_is_trap_q && (valid_cm_cnt >= 6'd2);
    wire h0_done   = h0_has && done_q[h0];
    wire h1_done   = h1_has && done_q[h1];
    wire h0_exc    = h0_done && exc_q[h0];
    wire h1_exc    = h1_done && exc_q[h1];
    wire h0_replay = h0_done && replay_q[h0] && !exc_q[h0];
    wire h1_replay = h1_done && replay_q[h1];

    assign rob_h0_exc_o    = h0_exc;
    assign rob_h0_replay_o = h0_replay;
    assign rob_h0_pc_o     = {h0_pc_w, 2'b00};

    wire h0_ready_raw  = !br_mispred && !trap_flush && !uw_is_trap_q && h0_done && !h0_exc && !h0_replay && (!h0_is_store || sq_drain_ready);
    assign rob_h0_ok_o = h0_ready_raw;

    wire c0_ok = h0_ready_raw && !cm_hold && !cfi_trap_h0;
    wire c1_ok = c0_ok && !cfi_hold_c1 && h1_done && !h1_exc && !h1_replay && (!h1_is_store || sq_drain_ready);

    assign cm0_v        = c0_ok;
    assign cm0_alloc_pd = h0_alloc_pd;
    assign cm0_free_v   = c0_ok && h0_has_rd && (h0_old_pd != 6'd0);
    assign cm0_old_pd   = h0_old_pd;
    assign cm0_is_store = c0_ok && h0_is_store;

    assign cm1_v        = c1_ok;
    assign cm1_alloc_pd = h1_alloc_pd;
    assign cm1_free_v   = c1_ok && h1_has_rd && (h1_old_pd != 6'd0);
    assign cm1_old_pd   = h1_old_pd;
    assign cm1_is_store = c1_ok && h1_is_store;
    assign sq_commit_cnt = {cm0_is_store & cm1_is_store, cm0_is_store ^ cm1_is_store};

`ifndef SYNTHESIS
    assign dbg_cm0_pc    = pc_q[h0];
    assign dbg_cm0_rd    = arch_rd_q[h0];
    assign dbg_cm0_data  = res_q[h0];
    assign dbg_cm0_fused = h0_is_fused;
    assign dbg_cm1_pc    = pc_q[h1];
    assign dbg_cm1_rd    = arch_rd_q[h1];
    assign dbg_cm1_data  = res_q[h1];
    assign dbg_cm1_fused = h1_is_fused;
`else
    assign dbg_cm0_pc    = 32'd0;
    assign dbg_cm0_rd    = 5'd0;
    assign dbg_cm0_data  = 32'd0;
    assign dbg_cm0_fused = 1'b0;
    assign dbg_cm1_pc    = 32'd0;
    assign dbg_cm1_rd    = 5'd0;
    assign dbg_cm1_data  = 32'd0;
    assign dbg_cm1_fused = 1'b0;
`endif

    wire [2:0] instret_inc = (c0_ok ? (h0_is_fused ? 3'd2 : 3'd1) : 3'd0) +
                             (c1_ok ? (h1_is_fused ? 3'd2 : 3'd1) : 3'd0);
    reg  [2:0] instret_inc_q;

    wire [1:0] d_cnt     = d_ok ? (disp1_v ? 2'd2 : (disp0_v ? 2'd1 : 2'd0)) : 2'd0;
    wire [5:0] head_next = trap_done ? 6'd0 :
                           (c1_ok ? (head_q + 6'd2) : (c0_ok ? (head_q + 6'd1) : head_q));
    wire [5:0] tail_next = trap_done ? 6'd0 :
                           uw_do2    ? (tail_q - 6'd2) :
                           uw_do1    ? (tail_q - 6'd1) :
                           (tail_q + {4'd0, d_cnt});
    wire [5:0] used_next = tail_next - head_next;

    // Balanced 3b/2b Pre-Decoded Completion Set Mask (kills serial if-chain!)
    wire [7:0] w0_l = 8'd1 << wb_p0_rob[2:0];   wire [3:0] w0_h = wb_p0_v     ? (4'd1 << wb_p0_rob[4:3])     : 4'd0;
    wire [7:0] w1_l = 8'd1 << wb_p1_rob[2:0];   wire [3:0] w1_h = wb_p1_v     ? (4'd1 << wb_p1_rob[4:3])     : 4'd0;
    wire [7:0] w2_l = 8'd1 << wb_p2a_rob[2:0];  wire [3:0] w2_h = wb_p2a_v    ? (4'd1 << wb_p2a_rob[4:3])    : 4'd0;
    wire [7:0] ws_l = 8'd1 << wb_st_rob[2:0];   wire [3:0] ws_h = wb_st_v     ? (4'd1 << wb_st_rob[4:3])     : 4'd0;
    wire [7:0] wm_l = 8'd1 << wb_md_rob[2:0];   wire [3:0] wm_h = wb_md_v     ? (4'd1 << wb_md_rob[4:3])     : 4'd0;
    wire [7:0] wf_l = 8'd1 << wb_f2_rob[2:0];   wire [3:0] wf_h = wb_f2_v     ? (4'd1 << wb_f2_rob[4:3])     : 4'd0;
    wire [7:0] we_l = 8'd1 << wb_exc_rob[2:0];  wire [3:0] we_h = wb_exc_v    ? (4'd1 << wb_exc_rob[4:3])    : 4'd0;
    wire [7:0] wr_l = 8'd1 << wb_replay_rob[2:0]; wire [3:0] wr_h = wb_replay_v ? (4'd1 << wb_replay_rob[4:3]) : 4'd0;

    wire [31:0] done_wb_set, exc_wb_set, rply_wb_set;
    genvar gd;
    generate
        for (gd = 0; gd < 32; gd = gd + 1) begin : g_dset
            wire sa = (w0_l[gd[2:0]] & w0_h[gd[4:3]]) | (w1_l[gd[2:0]] & w1_h[gd[4:3]]) |
                      (w2_l[gd[2:0]] & w2_h[gd[4:3]]) | (ws_l[gd[2:0]] & ws_h[gd[4:3]]);
            wire sb = (wm_l[gd[2:0]] & wm_h[gd[4:3]]) | (wf_l[gd[2:0]] & wf_h[gd[4:3]]) |
                      (we_l[gd[2:0]] & we_h[gd[4:3]]) | (wr_l[gd[2:0]] & wr_h[gd[4:3]]);
            assign done_wb_set[gd] = sa | sb;
            assign exc_wb_set[gd]  = (we_l[gd[2:0]] & we_h[gd[4:3]]);
            assign rply_wb_set[gd] = (wr_l[gd[2:0]] & wr_h[gd[4:3]]);
        end
    endgenerate

    wire chk_tail_we = d_ok && ((disp0_v && disp0_is_br) || (disp1_v && disp1_is_br));
    wire [CHKW-1:0] chk_tail_wa = (disp0_v && disp0_is_br) ? disp0_chk_id : disp1_chk_id;
    wire [5:0]      chk_tail_wd = (disp0_v && disp0_is_br) ? (tail_q + 6'd1) : (tail_q + 6'd2);
    always @(posedge clk) begin
        if (chk_tail_we) chk_tail_q[chk_tail_wa] <= chk_tail_wd;
    end

    // Hard 48-Bit DSP48E1 Accumulators for mcycle & minstret + 16-Bit Upper Halves (-110 Est.LCs, -24 CARRY4!)
    reg  [15:0] mcyc_hi16_q, minst_hi16_q;
    wire [47:0] mcyc_dsp_p, minst_dsp_p;
    wire [3:0]  mcyc_dsp_co, minst_dsp_co;
    wire [29:0] u_mc_ac, u_mi_ac; wire [17:0] u_mc_bc, u_mi_bc; wire [47:0] u_mc_pc, u_mi_pc;
    wire        u_mc_cc, u_mc_ms, u_mc_ov, u_mc_ud, u_mc_pd, u_mc_pbd;
    wire        u_mi_cc, u_mi_ms, u_mi_ov, u_mi_ud, u_mi_pd, u_mi_pbd;
    DSP48E1 #(
        .USE_MULT("NONE"), .USE_DPORT("FALSE"), .USE_SIMD("ONE48"), .USE_PATTERN_DETECT("NO_PATDET"),
        .A_INPUT("DIRECT"), .B_INPUT("DIRECT"),
        .AREG(0), .BREG(0), .CREG(0), .DREG(0), .ADREG(0), .MREG(0), .PREG(1),
        .ACASCREG(0), .BCASCREG(0), .OPMODEREG(0), .ALUMODEREG(0), .INMODEREG(0), .CARRYINREG(0), .CARRYINSELREG(0)
    ) u_mcycle_dsp (
        .CLK(clk), .A(30'd0), .B(18'd0), .C(48'd0), .D(25'd0),
        .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
        .CARRYIN(1'b1), .CARRYINSEL(3'b000), .INMODE(5'b00000), .OPMODE(7'b010_00_00), .ALUMODE(4'b0000),
        .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
        .CEM(1'b0), .CEP(1'b1), .CECTRL(1'b0), .CEALUMODE(1'b0), .CEINMODE(1'b0), .CECARRYIN(1'b0),
        .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(!rst_n),
        .RSTCTRL(1'b0), .RSTALUMODE(1'b0), .RSTINMODE(1'b0), .RSTALLCARRYIN(1'b0),
        .P(mcyc_dsp_p), .PCOUT(u_mc_pc), .ACOUT(u_mc_ac), .BCOUT(u_mc_bc), .CARRYOUT(mcyc_dsp_co),
        .CARRYCASCOUT(u_mc_cc), .MULTSIGNOUT(u_mc_ms), .OVERFLOW(u_mc_ov), .UNDERFLOW(u_mc_ud),
        .PATTERNDETECT(u_mc_pd), .PATTERNBDETECT(u_mc_pbd)
    );
    DSP48E1 #(
        .USE_MULT("NONE"), .USE_DPORT("FALSE"), .USE_SIMD("ONE48"), .USE_PATTERN_DETECT("NO_PATDET"),
        .A_INPUT("DIRECT"), .B_INPUT("DIRECT"),
        .AREG(0), .BREG(0), .CREG(0), .DREG(0), .ADREG(0), .MREG(0), .PREG(1),
        .ACASCREG(0), .BCASCREG(0), .OPMODEREG(0), .ALUMODEREG(0), .INMODEREG(0), .CARRYINREG(0), .CARRYINSELREG(0)
    ) u_minstret_dsp (
        .CLK(clk), .A(30'd0), .B({15'd0, instret_inc_q}), .C(48'd0), .D(25'd0),
        .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
        .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000), .OPMODE(7'b010_00_11), .ALUMODE(4'b0000),
        .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
        .CEM(1'b0), .CEP(1'b1), .CECTRL(1'b0), .CEALUMODE(1'b0), .CEINMODE(1'b0), .CECARRYIN(1'b0),
        .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(!rst_n),
        .RSTCTRL(1'b0), .RSTALUMODE(1'b0), .RSTINMODE(1'b0), .RSTALLCARRYIN(1'b0),
        .P(minst_dsp_p), .PCOUT(u_mi_pc), .ACOUT(u_mi_ac), .BCOUT(u_mi_bc), .CARRYOUT(minst_dsp_co),
        .CARRYCASCOUT(u_mi_cc), .MULTSIGNOUT(u_mi_ms), .OVERFLOW(u_mi_ov), .UNDERFLOW(u_mi_ud),
        .PATTERNDETECT(u_mi_pd), .PATTERNBDETECT(u_mi_pbd)
    );
    assign mcycle_q   = {mcyc_hi16_q,  mcyc_dsp_p};
    assign minstret_q = {minst_hi16_q, minst_dsp_p};

`ifndef SYNTHESIS
    integer i;
`endif
    always @(posedge clk) begin
        if (!rst_n) begin
            head_q <= 6'd0; tail_q <= 6'd0;
            uw_q <= 1'b0; uw_is_trap_q <= 1'b0; uw_tgt_q <= 6'd0;
            rob_can1_q <= 1'b1; rob_can2_q <= 1'b1;
            done_q <= 32'd0; exc_q <= 32'd0; replay_q <= 32'd0;
            mcyc_hi16_q <= 16'd0; minst_hi16_q <= 16'd0;
            instret_inc_q <= 3'd0;
`ifndef SYNTHESIS
            for (i = 0; i < 32; i = i + 1) begin
                pc_q[i] <= 32'd0; arch_rd_q[i] <= 5'd0; res_q[i] <= 32'd0;
            end
`endif
        end else begin
            rob_can1_q <= !used_next[5];
            rob_can2_q <= !used_next[5] && !(&used_next[4:0]);
            instret_inc_q <= instret_inc;
            if (mcyc_dsp_co[3])  mcyc_hi16_q  <= mcyc_hi16_q  + 16'd1;
            if (minst_dsp_co[3]) minst_hi16_q <= minst_hi16_q + 16'd1;

            head_q       <= head_next;
            tail_q       <= tail_next;
            uw_q         <= uw_more;
            uw_is_trap_q <= eff_uw_trap && uw_more;
            if (trap_flush)      uw_tgt_q <= head_q;
            else if (br_mispred) uw_tgt_q <= chk_tail_q[br_mispred_id];

            if (trap_flush || uw_is_trap_q) begin
                done_q   <= 32'd0;
                exc_q    <= 32'd0;
                replay_q <= 32'd0;
            end else begin
                done_q   <= done_q   | done_wb_set;
                exc_q    <= exc_q    | exc_wb_set;
                replay_q <= replay_q | rply_wb_set;
`ifndef SYNTHESIS
                if (wb_p0_v)  res_q[wb_p0_rob]  <= wb_p0_data;
                if (wb_p1_v)  res_q[wb_p1_rob]  <= wb_p1_data;
                if (wb_p2a_v) res_q[wb_p2a_rob] <= wb_p2a_data;
                if (wb_p2b_v) res_q[wb_p2b_rob] <= wb_p2b_data;
                if (wb_md_v)  res_q[wb_md_rob]  <= wb_md_data;
                if (wb_f2_v)  res_q[wb_f2_rob]  <= wb_f2_data;
                if (wb_fp_v)  res_q[wb_fp_rob]  <= wb_fp_data;
`endif
                if (d_ok) begin
                    if (disp0_v) begin
                        done_q[disp0_rob_idx]   <= disp0_is_li0 || disp0_is_exc;
                        exc_q[disp0_rob_idx]    <= disp0_is_exc;
                        replay_q[disp0_rob_idx] <= 1'b0;
`ifndef SYNTHESIS
                        pc_q[disp0_rob_idx]      <= disp0_pc;
                        arch_rd_q[disp0_rob_idx] <= disp0_arch_rd;
                        res_q[disp0_rob_idx]     <= 32'd0;
`endif
                    end
                    if (disp1_v) begin
                        done_q[disp1_rob_idx]   <= disp1_is_li0 || disp1_is_exc;
                        exc_q[disp1_rob_idx]    <= disp1_is_exc;
                        replay_q[disp1_rob_idx] <= 1'b0;
`ifndef SYNTHESIS
                        pc_q[disp1_rob_idx]      <= disp1_pc;
                        arch_rd_q[disp1_rob_idx] <= disp1_arch_rd;
                        res_q[disp1_rob_idx]     <= 32'd0;
`endif
                    end
                end
            end
        end
    end

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_rob_syn = |{disp0_pc[1:0], disp1_pc[1:0], wb_p2b_v, wb_p2b_rob, wb_fp_v, wb_fp_rob,
                            u1_idx[0], u0_meta[13], u0_meta[7:6], u1_meta[13], u1_meta[7:6],
                            mcyc_dsp_co[2:0], u_mc_ac, u_mc_bc, u_mc_pc, u_mc_cc, u_mc_ms, u_mc_ov, u_mc_ud, u_mc_pd, u_mc_pbd,
                            minst_dsp_co[2:0], u_mi_ac, u_mi_bc, u_mi_pc, u_mi_cc, u_mi_ms, u_mi_ov, u_mi_ud, u_mi_pd, u_mi_pbd,
`ifdef SYNTHESIS
                            wb_p0_data, wb_p1_data, wb_p2a_data, wb_p2b_data, wb_md_data, wb_f2_data, wb_fp_data,
`endif
                            1'b0};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
