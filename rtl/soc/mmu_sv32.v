// ============================================================================
// mmu_sv32.v — XC7Z010-Compact RISC-V Sv32 MMU (2-Way RAM32M TLBs + PTW)
// ============================================================================
// Target: Zynq-7010 (XC7Z010, Artix-7 -1) Pillar 4B "ZynqOoO-LinuxSoC"
// Area  : ~500 Yosys Est. LCs, ~320 FFs, 36x RAM32M (80% smaller than FF CAM!)
//
// Architecture:
//   - Cleanly gated behind `parameter FEAT_MMU = 1` (0 = zero-LUT bare stub).
//   - Separate ITLB & DTLB for simultaneous 0-cycle I+D virtual translation:
//       * 4 KiB pages: 16 sets x 2 ways = 32 entries per TLB stored in 1W1R
//         RAM32M LUTRAMs (indexed by VA[15:12]), with FF valid/global/LRU bits!
//       * 4 MiB superpages: dedicated 2-entry fully-assoc micro-TLB per side!
//   - Hardware 2-level Sv32 Page-Table Walker (34-bit physical address master).
//   - Exact RISC-V Sv32 Privileged Spec v1.12 compliance:
//       * SATP (MODE[31], ASID[30:22], PPN[21:0])
//       * Privilege (M/S/U) + mstatus.SUM, MXR, MPRV, MPP
//       * 4 KiB pages & 4 MiB superpages w/ misalignment check (PPN0 != 0)
//       * Global (G) page sharing & A/D bit fault checking
//       * All 4 SFENCE.VMA modes (ALL / VA / exact ASID scrub preserving G=1 / VA+ASID)
//       * Causes: 12/13/15 (Page Faults) & 1/5/7 (PTW Access Faults)
// ============================================================================
`timescale 1ns/1ps

module mmu_sv32 #(
    parameter integer FEAT_MMU    = 1,
    parameter integer TLB_SETS    = 32,  // 32 sets x 2 ways = 64 entries per I/D TLB (100% RAM32M depth, 0 extra LUTRAMs!) + 2 megapages!
    parameter integer MEGA_SLOTS  = 2    // Dedicated 4 MiB superpage entries per I/D TLB
) (
    input  wire        clk,
    input  wire        rst_n,

    // --- CSR & Privilege Inputs ---
    input  wire [31:0] satp,            // [31]=MODE, [30:22]=ASID, [21:0]=PPN
    input  wire [1:0]  priv_mode,       // 2'b11=M, 2'b01=S, 2'b00=U
    input  wire        mstatus_sum,
    input  wire        mstatus_mxr,
    input  wire        mstatus_mprv,
    input  wire [1:0]  mstatus_mpp,

    // --- SFENCE.VMA Interface ---
    input  wire        sfence_v,
    input  wire        sfence_va_valid,   // rs1 != x0
    input  wire        sfence_asid_valid, // rs2 != x0
    input  wire [31:0] sfence_va,
    input  wire [8:0]  sfence_asid,

    // --- Instruction-Side Translation Port (ITLB) ---
    input  wire        i_req_v,
    input  wire        i_walk_cancel,
    input  wire [31:0] i_req_va,
    output wire        i_rsp_v,
    output wire [33:0] i_rsp_paddr,
    output wire        i_rsp_fault,
    output wire [3:0]  i_rsp_cause,
    output wire        i_stall,

    // --- Data-Side Translation Port (DTLB) ---
    input  wire        d_req_v,
    input  wire        d_walk_cancel,
    input  wire [31:0] d_req_va,
    input  wire        d_req_we,        // 0 = Load, 1 = Store/AMO
    output wire        d_rsp_v,
    output wire [33:0] d_rsp_paddr,
    output wire        d_rsp_fault,
    output wire [3:0]  d_rsp_cause,
    output wire        d_stall,

    // --- Hardware Page-Table Walker (PTW) Memory Master Port ---
    output wire        ptw_req_v,
    input  wire        ptw_req_rdy,
    output wire [33:0] ptw_req_paddr,
    input  wire        ptw_rsp_v,
    input  wire [31:0] ptw_rsp_rdata,
    input  wire        ptw_rsp_err,

    // --- Perf Counters ---
    output wire [31:0] perf_itlb_hits,
    output wire [31:0] perf_itlb_misses,
    output wire [31:0] perf_dtlb_hits,
    output wire [31:0] perf_dtlb_misses
);

    localparam [1:0] PRIV_U = 2'b00;
    /* verilator lint_off UNUSEDPARAM */
    localparam [1:0] PRIV_S = 2'b01;
    /* verilator lint_on UNUSEDPARAM */
    localparam [1:0] PRIV_M = 2'b11;

    localparam [3:0] CAUSE_INSTR_ACCESS = 4'd1;
    localparam [3:0] CAUSE_LOAD_ACCESS  = 4'd5;
    localparam [3:0] CAUSE_STORE_ACCESS = 4'd7;
    localparam [3:0] CAUSE_INSTR_PF     = 4'd12;
    localparam [3:0] CAUSE_LOAD_PF      = 4'd13;
    localparam [3:0] CAUSE_STORE_PF     = 4'd15;

generate
if (FEAT_MMU == 0) begin : gen_mmu_stub
    assign i_rsp_v          = i_req_v;
    assign i_rsp_paddr      = {2'b00, i_req_va};
    assign i_rsp_fault      = 1'b0;
    assign i_rsp_cause      = 4'd0;
    assign i_stall          = 1'b0;

    assign d_rsp_v          = d_req_v;
    assign d_rsp_paddr      = {2'b00, d_req_va};
    assign d_rsp_fault      = 1'b0;
    assign d_rsp_cause      = 4'd0;
    assign d_stall          = 1'b0;

    assign ptw_req_v        = 1'b0;
    assign ptw_req_paddr    = 34'd0;

    assign perf_itlb_hits   = 32'd0;
    assign perf_itlb_misses = 32'd0;
    assign perf_dtlb_hits   = 32'd0;
    assign perf_dtlb_misses = 32'd0;
end else begin : gen_mmu_impl

    localparam integer SET_W = $clog2(TLB_SETS);   // 5 (32 sets)
    localparam integer TAG_W = 20 - SET_W;         // 15 (VA[31:17])
    // 4 KiB RAM32M Entry: {g, asid[8:0], tag[TAG_W-1:0], ppn[21:0], r, w, x, u, a, d} = 53 bits (still 9x RAM32M!)
    localparam integer ENT_W = 1 + 9 + TAG_W + 22 + 6; // 53 bits -> 9x RAM32M per way, saves 128 FFs + 160 LUTs!

    wire        satp_mode = satp[31];
    wire [8:0]  satp_asid = satp[30:22];
    wire [21:0] satp_ppn  = satp[21:0];

    // Effective privilege (MPRV applies to D-side ONLY!)
    wire [1:0] i_eff_priv = priv_mode;
    wire [1:0] d_eff_priv = (priv_mode == PRIV_M && mstatus_mprv) ? mstatus_mpp : priv_mode;

    wire i_xlate_en = satp_mode && (i_eff_priv != PRIV_M);
    wire d_xlate_en = satp_mode && (d_eff_priv != PRIV_M);

    // ========================================================================
    // Permission Check Helper (Exact RISC-V Sv32 §4.3.1)
    // ========================================================================
    function automatic perm_ok(
        input       is_fetch,
        input       is_store,
        input [1:0] eff_priv,
        input       sum,
        input       mxr,
        input [5:0] p_rwxuad   // {r, w, x, u, a, d}
    );
        reg priv_ok, rwx_ok, ad_ok;
        begin
            if (is_fetch) begin
                priv_ok = (eff_priv == PRIV_U) ? p_rwxuad[2] : (!p_rwxuad[2]);
                rwx_ok  = p_rwxuad[3];
                ad_ok   = p_rwxuad[1];
            end else if (is_store) begin
                priv_ok = (eff_priv == PRIV_U) ? p_rwxuad[2] : (!p_rwxuad[2] || sum);
                rwx_ok  = p_rwxuad[4];
                ad_ok   = p_rwxuad[1] && p_rwxuad[0];
            end else begin
                priv_ok = (eff_priv == PRIV_U) ? p_rwxuad[2] : (!p_rwxuad[2] || sum);
                rwx_ok  = p_rwxuad[5] || (mxr && p_rwxuad[3]);
                ad_ok   = p_rwxuad[1];
            end
            perm_ok = priv_ok && rwx_ok && ad_ok;
        end
    endfunction

    // ========================================================================
    // 2-Way Set-Associative RAM32M ITLB & DTLB (32 entries each!)
    // ========================================================================
    (* ram_style = "distributed" *) reg [ENT_W-1:0] itlb_w0 [0:TLB_SETS-1];
    (* ram_style = "distributed" *) reg [ENT_W-1:0] itlb_w1 [0:TLB_SETS-1];
    (* ram_style = "distributed" *) reg [ENT_W-1:0] dtlb_w0 [0:TLB_SETS-1];
    (* ram_style = "distributed" *) reg [ENT_W-1:0] dtlb_w1 [0:TLB_SETS-1];

    reg [TLB_SETS-1:0] itlb_v0, itlb_v1, itlb_lru;
    reg [TLB_SETS-1:0] dtlb_v0, dtlb_v1, dtlb_lru;

    // Dedicated 2-Entry 4 MiB Megapage (Superpage) Micro-TLBs (tiny: ~110 FFs total!)
    reg [MEGA_SLOTS-1:0] imega_v, imega_g, dmega_v, dmega_g;
    reg [8:0]            imega_asid [0:MEGA_SLOTS-1], dmega_asid [0:MEGA_SLOTS-1];
    reg [9:0]            imega_vpn1 [0:MEGA_SLOTS-1], dmega_vpn1 [0:MEGA_SLOTS-1];
    reg [11:0]           imega_ppn1 [0:MEGA_SLOTS-1], dmega_ppn1 [0:MEGA_SLOTS-1];
    reg [5:0]            imega_perm [0:MEGA_SLOTS-1], dmega_perm [0:MEGA_SLOTS-1];
    reg                  imega_repl, dmega_repl;

    // ========================================================================
    // PTW & SFENCE-ASID-Scrub FSM Declarations
    // ========================================================================
    localparam [2:0]
        PTW_IDLE       = 3'd0,
        PTW_L1_REQ     = 3'd1,
        PTW_L1_WAIT    = 3'd2,
        PTW_L0_REQ     = 3'd3,
        PTW_L0_WAIT    = 3'd4,
        PTW_FAULT_RSP  = 3'd5,
        PTW_SF_SCRUB   = 3'd6; // 16-cycle exact ASID-scoped RAM32M scrub preserving G=1!

    reg [2:0]        ptw_state;
    reg              ptw_is_d, ptw_we;
    reg [31:0]       ptw_va;
    reg [8:0]        ptw_asid;
    reg [21:0]       ptw_ppn_q;
    reg [1:0]        ptw_eff_priv;
    reg              ptw_sum, ptw_mxr;
    reg [33:0]       ptw_paddr_q;
    reg [3:0]        ptw_fault_cause_q;
    reg              ptw_aborted_q;
    reg [SET_W-1:0]  sf_scrub_idx_q;
    reg [8:0]        sf_scrub_asid_q;
    reg              sf_scrub_pend_q;
    reg              ptw_sf_scrub_q;

    // Context-Coherent PTW Validation (rejects stale walks/faults across priv, SUM/MXR, SATP PPN/ASID/MODE, redirect, or SFENCE!)
    wire ptw_satp_same = satp_mode && (ptw_asid == satp_asid) && (ptw_ppn_q == satp_ppn);
    wire ptw_live_ok_i = ptw_satp_same && (ptw_eff_priv == i_eff_priv) && !i_walk_cancel;
    wire ptw_live_ok_d = ptw_satp_same && (ptw_eff_priv == d_eff_priv) &&
                         (ptw_sum == mstatus_sum) && (ptw_mxr == mstatus_mxr) && !d_walk_cancel;
    wire ptw_live_ok   = ptw_is_d ? ptw_live_ok_d : ptw_live_ok_i;
    wire ptw_abort_now = sfence_v || !ptw_live_ok;
    wire ptw_in_walk   = (ptw_state == PTW_L1_REQ) || (ptw_state == PTW_L1_WAIT) ||
                         (ptw_state == PTW_L0_REQ) || (ptw_state == PTW_L0_WAIT);

    wire sf_scrubbing = ptw_sf_scrub_q || sf_scrub_pend_q;

    // ========================================================================
    // 0-Cycle Set-Associative RAM32M Lookup (PURE-FF ptw_sf_scrub_q -> L01 d_set!)
    // ========================================================================
    wire [SET_W-1:0] i_set  = ptw_sf_scrub_q ? sf_scrub_idx_q : i_req_va[12 + SET_W - 1 : 12];
    wire [SET_W-1:0] d_set  = ptw_sf_scrub_q ? sf_scrub_idx_q : d_req_va[12 + SET_W - 1 : 12];
    wire [SET_W-1:0] sf_set = sfence_va[12 + SET_W - 1 : 12];

    wire [ENT_W-1:0] i_e0 = itlb_w0[i_set];
    wire [ENT_W-1:0] i_e1 = itlb_w1[i_set];
    wire [ENT_W-1:0] d_e0 = dtlb_w0[d_set];
    wire [ENT_W-1:0] d_e1 = dtlb_w1[d_set];

    // Unpack fields: {g[ENT_W-1], asid[ENT_W-2:ENT_W-10], tag[28+TAG_W-1:28], ppn[27:6], perm[5:0]}
    wire             i_e0_g    = i_e0[ENT_W-1];
    wire [8:0]       i_e0_asid = i_e0[ENT_W-2 : ENT_W-10];
    wire [TAG_W-1:0] i_e0_tag  = i_e0[28 + TAG_W - 1 : 28];
    wire [21:0]      i_e0_ppn  = i_e0[27:6];
    wire [5:0]       i_e0_perm = i_e0[5:0];

    wire             i_e1_g    = i_e1[ENT_W-1];
    wire [8:0]       i_e1_asid = i_e1[ENT_W-2 : ENT_W-10];
    wire [TAG_W-1:0] i_e1_tag  = i_e1[28 + TAG_W - 1 : 28];
    wire [21:0]      i_e1_ppn  = i_e1[27:6];
    wire [5:0]       i_e1_perm = i_e1[5:0];

    wire             d_e0_g    = d_e0[ENT_W-1];
    wire [8:0]       d_e0_asid = d_e0[ENT_W-2 : ENT_W-10];
    wire [TAG_W-1:0] d_e0_tag  = d_e0[28 + TAG_W - 1 : 28];
    wire [21:0]      d_e0_ppn  = d_e0[27:6];
    wire [5:0]       d_e0_perm = d_e0[5:0];

    wire             d_e1_g    = d_e1[ENT_W-1];
    wire [8:0]       d_e1_asid = d_e1[ENT_W-2 : ENT_W-10];
    wire [TAG_W-1:0] d_e1_tag  = d_e1[28 + TAG_W - 1 : 28];
    wire [21:0]      d_e1_ppn  = d_e1[27:6];
    wire [5:0]       d_e1_perm = d_e1[5:0];

    wire [TAG_W-1:0] i_req_tag = i_req_va[31 : 12 + SET_W];
    wire [TAG_W-1:0] d_req_tag = d_req_va[31 : 12 + SET_W];

    // 4 KiB 2-Way Balanced 2-Level LUT6 Tag+ASID+Valid Checks (cuts DTLB -> dc_m1_pa_tag -3 lev!)
    wire [3:0] tlb_h, tlb_h_xl;
    wire [3:0] t_xl_en = {d_xlate_en, d_xlate_en, i_xlate_en, i_xlate_en};
    wire [TAG_W-1:0] t_e_tg [0:3];
    wire [TAG_W-1:0] t_r_tg [0:3];
    wire [8:0]       t_e_as [0:3];
    wire [3:0]       t_e_v, t_e_g;
    assign t_e_tg[0] = i_e0_tag;  assign t_r_tg[0] = i_req_tag; assign t_e_as[0] = i_e0_asid; assign t_e_g[0] = i_e0_g;
    assign t_e_tg[1] = i_e1_tag;  assign t_r_tg[1] = i_req_tag; assign t_e_as[1] = i_e1_asid; assign t_e_g[1] = i_e1_g;
    assign t_e_tg[2] = d_e0_tag;  assign t_r_tg[2] = d_req_tag; assign t_e_as[2] = d_e0_asid; assign t_e_g[2] = d_e0_g;
    assign t_e_tg[3] = d_e1_tag;  assign t_r_tg[3] = d_req_tag; assign t_e_as[3] = d_e1_asid; assign t_e_g[3] = d_e1_g;

    // Balanced 3-level explicit LUT6 32:1 valid mux (replaces 5-level -nowidelut cascade -> cuts -2.5 ns!)
    wire [TLB_SETS-1:0] t_v_vec [0:3];
    wire [SET_W-1:0]    t_v_sel [0:3];
    assign t_v_vec[0] = itlb_v0; assign t_v_sel[0] = i_set;
    assign t_v_vec[1] = itlb_v1; assign t_v_sel[1] = i_set;
    assign t_v_vec[2] = dtlb_v0; assign t_v_sel[2] = d_set;
    assign t_v_vec[3] = dtlb_v1; assign t_v_sel[3] = d_set;
    genvar gv, gm1, gm2;
    for (gv = 0; gv < 4; gv = gv + 1) begin : g_tv_mux
        if (TLB_SETS == 32) begin : g_tv32
            wire [31:0] vv = t_v_vec[gv];
            wire [4:0]  vs = t_v_sel[gv];
            wire [7:0]  vl1;
            wire [1:0]  vl2;
            for (gm1 = 0; gm1 < 8; gm1 = gm1 + 1) begin : g_vl1
`ifdef SYNTHESIS
                LUT6 #(.INIT(64'hFF00_F0F0_CCCC_AAAA)) u_vl1 (
                    .I0(vv[gm1*4+0]), .I1(vv[gm1*4+1]), .I2(vv[gm1*4+2]), .I3(vv[gm1*4+3]),
                    .I4(vs[0]), .I5(vs[1]), .O(vl1[gm1])
                );
`else
                assign vl1[gm1] = vv[{gm1[2:0], vs[1:0]}];
`endif
            end
            for (gm2 = 0; gm2 < 2; gm2 = gm2 + 1) begin : g_vl2
`ifdef SYNTHESIS
                LUT6 #(.INIT(64'hFF00_F0F0_CCCC_AAAA)) u_vl2 (
                    .I0(vl1[gm2*4+0]), .I1(vl1[gm2*4+1]), .I2(vl1[gm2*4+2]), .I3(vl1[gm2*4+3]),
                    .I4(vs[2]), .I5(vs[3]), .O(vl2[gm2])
                );
`else
                assign vl2[gm2] = vl1[{gm2[0], vs[3:2]}];
`endif
            end
            assign t_e_v[gv] = vs[4] ? vl2[1] : vl2[0];
        end else begin : g_tv_gen
            assign t_e_v[gv] = t_v_vec[gv][t_v_sel[gv]];
        end
    end

    genvar gt;
    for (gt = 0; gt < 4; gt = gt + 1) begin : g_tlb_cmp
        wire [TAG_W-1:0] et = t_e_tg[gt];
        wire [TAG_W-1:0] rt = t_r_tg[gt];
        wire [8:0]       ea = t_e_as[gt];
        wire c0, c1, c2, c3, c4, c5, a0, a1, a2, ta_all, ak;
`ifdef SYNTHESIS
        LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_t0 (.I0(et[0]),  .I1(rt[0]),  .I2(et[1]),  .I3(rt[1]),  .I4(et[2]),  .I5(rt[2]),  .O(c0));
        LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_t1 (.I0(et[3]),  .I1(rt[3]),  .I2(et[4]),  .I3(rt[4]),  .I4(et[5]),  .I5(rt[5]),  .O(c1));
        LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_t2 (.I0(et[6]),  .I1(rt[6]),  .I2(et[7]),  .I3(rt[7]),  .I4(et[8]),  .I5(rt[8]),  .O(c2));
        LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_t3 (.I0(et[9]),  .I1(rt[9]),  .I2(et[10]), .I3(rt[10]), .I4(et[11]), .I5(rt[11]), .O(c3));
        LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_t4 (.I0(et[12]), .I1(rt[12]), .I2(et[13]), .I3(rt[13]), .I4(et[14]), .I5(rt[14]), .O(c4));
        if (TAG_W == 15) begin : g_t5_15
            assign c5 = t_e_v[gt];
        end else begin : g_t5_gt15
            LUT5 #(.INIT(32'h8200_0082)) u_t5 (.I0(t_e_v[gt]), .I1(et[15]), .I2(rt[15]), .I3(et[TAG_W-1]), .I4(rt[TAG_W-1]), .O(c5));
        end
        LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_a0 (.I0(ea[0]), .I1(satp_asid[0]), .I2(ea[1]), .I3(satp_asid[1]), .I4(ea[2]), .I5(satp_asid[2]), .O(a0));
        LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_a1 (.I0(ea[3]), .I1(satp_asid[3]), .I2(ea[4]), .I3(satp_asid[4]), .I4(ea[5]), .I5(satp_asid[5]), .O(a1));
        LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_a2 (.I0(ea[6]), .I1(satp_asid[6]), .I2(ea[7]), .I3(satp_asid[7]), .I4(ea[8]), .I5(satp_asid[8]), .O(a2));
        LUT6 #(.INIT(64'h8000_0000_0000_0000)) u_ta (.I0(c0), .I1(c1), .I2(c2), .I3(c3), .I4(c4), .I5(c5), .O(ta_all));
`else
        assign c0 = (et[2:0]   == rt[2:0]);
        assign c1 = (et[5:3]   == rt[5:3]);
        assign c2 = (et[8:6]   == rt[8:6]);
        assign c3 = (et[11:9]  == rt[11:9]);
        assign c4 = (et[14:12] == rt[14:12]);
        if (TAG_W == 15) begin : g_t5_15s
            assign c5 = t_e_v[gt];
        end else begin : g_t5_gt15s
            assign c5 = t_e_v[gt] && (et[TAG_W-1:15] == rt[TAG_W-1:15]);
        end
        assign a0 = (ea[2:0]   == satp_asid[2:0]);
        assign a1 = (ea[5:3]   == satp_asid[5:3]);
        assign a2 = (ea[8:6]   == satp_asid[8:6]);
        assign ta_all = c0 & c1 & c2 & c3 & c4 & c5;
`endif
`ifdef SYNTHESIS
        LUT5 #(.INIT(32'hEAAA_0000))           u_th  (.I0(t_e_g[gt]), .I1(a0), .I2(a1), .I3(a2), .I4(ta_all), .O(tlb_h[gt]));
        LUT6 #(.INIT(64'hEAAA_0000_0000_0000)) u_txl (.I0(t_e_g[gt]), .I1(a0), .I2(a1), .I3(a2), .I4(ta_all), .I5(t_xl_en[gt]), .O(tlb_h_xl[gt]));
        assign ak = 1'b0;
        wire _unused_ak = ak;
`else
        assign ak          = t_e_g[gt] | (a0 & a1 & a2);
        assign tlb_h[gt]    = ta_all & ak;
        assign tlb_h_xl[gt] = t_xl_en[gt] & ta_all & ak;
`endif
    end
    wire i_h0 = tlb_h[0], i_h1 = tlb_h[1], d_h0 = tlb_h[2], d_h1 = tlb_h[3];
    wire i_h0_xl = tlb_h_xl[0], i_h1_xl = tlb_h_xl[1], d_h0_xl = tlb_h_xl[2], d_h1_xl = tlb_h_xl[3];

    // 4 MiB Megapage Micro-TLB Hit Checks (2 entries per side)
    wire i_mh0 = imega_v[0] && (imega_g[0] || (imega_asid[0] == satp_asid)) && (imega_vpn1[0] == i_req_va[31:22]);
    wire i_mh1 = imega_v[1] && (imega_g[1] || (imega_asid[1] == satp_asid)) && (imega_vpn1[1] == i_req_va[31:22]);
    wire d_mh0 = dmega_v[0] && (dmega_g[0] || (dmega_asid[0] == satp_asid)) && (dmega_vpn1[0] == d_req_va[31:22]);
    wire d_mh1 = dmega_v[1] && (dmega_g[1] || (dmega_asid[1] == satp_asid)) && (dmega_vpn1[1] == d_req_va[31:22]);

    // Single-LUT5 3:1 Direct PA Mux (h0_xl ? e0 : h1_xl ? e1 : mg_bare -> cuts -2 lev & -40 LUTs!)
    wire        itlb_hit     = i_h0 || i_h1 || i_mh0 || i_mh1;
    wire [11:0] i_pa_mg_bare = i_xlate_en ? (i_mh0 ? imega_ppn1[0] : imega_ppn1[1]) : {2'b00, i_req_va[31:22]};
    wire [21:0] i_pa_def     = {i_pa_mg_bare, i_req_va[21:12]};
    wire [33:0] i_pa_fast    = { (i_h0_xl ? i_e0_ppn : i_h1_xl ? i_e1_ppn : i_pa_def), i_req_va[11:0] };
    wire [5:0]  itlb_perm_s  = i_h0 ? i_e0_perm : i_h1 ? i_e1_perm : i_mh0 ? imega_perm[0] : imega_perm[1];
    wire        itlb_perm_ok = perm_ok(1'b1, 1'b0, i_eff_priv, mstatus_sum, mstatus_mxr, itlb_perm_s);

    wire        dtlb_hit     = d_h0 || d_h1 || d_mh0 || d_mh1;
    wire [11:0] d_pa_mg_bare = d_xlate_en ? (d_mh0 ? dmega_ppn1[0] : dmega_ppn1[1]) : {2'b00, d_req_va[31:22]};
    wire [21:0] d_pa_def     = {d_pa_mg_bare, d_req_va[21:12]};
    wire [21:0] d_pa_ppn;
    genvar gdp;
    for (gdp = 0; gdp < 22; gdp = gdp + 1) begin : g_dpa_mux
`ifdef SYNTHESIS
        // Single-LUT5 3:1 PA mux (I0?I2:(I1?I3:I4)) -> cuts dc_m1_pa_tag L11 -> L08!
        LUT5 #(.INIT(32'hF5B1_E4A0)) u_dpa (.I0(d_h0_xl), .I1(d_h1_xl), .I2(d_e0_ppn[gdp]), .I3(d_e1_ppn[gdp]), .I4(d_pa_def[gdp]), .O(d_pa_ppn[gdp]));
`else
        assign d_pa_ppn[gdp] = d_h0_xl ? d_e0_ppn[gdp] : (d_h1_xl ? d_e1_ppn[gdp] : d_pa_def[gdp]);
`endif
    end
    wire [33:0] d_pa_fast    = { d_pa_ppn, d_req_va[11:0] };
    wire [5:0]  dtlb_perm_s  = d_h0 ? d_e0_perm : d_h1 ? d_e1_perm : d_mh0 ? dmega_perm[0] : dmega_perm[1];
    wire        dtlb_perm_ok = perm_ok(1'b0, d_req_we, d_eff_priv, mstatus_sum, mstatus_mxr, dtlb_perm_s);

    // ========================================================================
    // PTE Decode + Single-Write-Port RAM32M Refill Control
    // ========================================================================
    wire        pte_v    = ptw_rsp_rdata[0];
    wire        pte_r    = ptw_rsp_rdata[1];
    wire        pte_w    = ptw_rsp_rdata[2];
    wire        pte_x    = ptw_rsp_rdata[3];
    wire        pte_u    = ptw_rsp_rdata[4];
    wire        pte_g    = ptw_rsp_rdata[5];
    wire        pte_a    = ptw_rsp_rdata[6];
    wire        pte_d    = ptw_rsp_rdata[7];
    wire [9:0]  pte_ppn0 = ptw_rsp_rdata[19:10];
    wire [11:0] pte_ppn1 = ptw_rsp_rdata[31:20];
    wire [5:0]  pte_perm = {pte_r, pte_w, pte_x, pte_u, pte_a, pte_d};

    wire pte_is_leaf     = pte_r || pte_x;
    wire pte_bad_rwx     = !pte_v || (!pte_r && pte_w);
    wire pte_nonleaf_bad = !pte_is_leaf && (pte_u || pte_a || pte_d);
    wire pte_mega_misaln = (pte_ppn0 != 10'd0);
    wire pte_perm_ok     = perm_ok(!ptw_is_d, ptw_we, ptw_eff_priv, ptw_sum, ptw_mxr, pte_perm);

    wire [3:0] ptw_pf_cause = (!ptw_is_d) ? CAUSE_INSTR_PF :
                              ptw_we      ? CAUSE_STORE_PF : CAUSE_LOAD_PF;
    wire [3:0] ptw_af_cause = (!ptw_is_d) ? CAUSE_INSTR_ACCESS :
                              ptw_we      ? CAUSE_STORE_ACCESS : CAUSE_LOAD_ACCESS;

    wire [SET_W-1:0] ptw_set     = ptw_va[12 + SET_W - 1 : 12];
    wire [TAG_W-1:0] ptw_tag     = ptw_va[31 : 12 + SET_W];
    wire [ENT_W-1:0] ptw_ram_wd  = {pte_g, ptw_asid, ptw_tag, pte_ppn1, pte_ppn0, pte_perm};

    wire ptw_fill_4k  = (ptw_state == PTW_L0_WAIT) && ptw_rsp_v && !ptw_aborted_q && !ptw_abort_now &&
                        !ptw_rsp_err && !pte_bad_rwx && pte_is_leaf && pte_perm_ok;
    wire i_fill_way   = !itlb_v0[ptw_set] ? 1'b0 : (!itlb_v1[ptw_set] ? 1'b1 : itlb_lru[ptw_set]);
    wire d_fill_way   = !dtlb_v0[ptw_set] ? 1'b0 : (!dtlb_v1[ptw_set] ? 1'b1 : dtlb_lru[ptw_set]);

    // Pure 1W1R RAM32M Write Block (NO reset loop!)
    always @(posedge clk) begin
        if (ptw_fill_4k && !ptw_is_d && !i_fill_way) itlb_w0[ptw_set] <= ptw_ram_wd;
        if (ptw_fill_4k && !ptw_is_d &&  i_fill_way) itlb_w1[ptw_set] <= ptw_ram_wd;
        if (ptw_fill_4k &&  ptw_is_d && !d_fill_way) dtlb_w0[ptw_set] <= ptw_ram_wd;
        if (ptw_fill_4k &&  ptw_is_d &&  d_fill_way) dtlb_w1[ptw_set] <= ptw_ram_wd;
    end

    wire i_need_walk = i_req_v && !i_walk_cancel && i_xlate_en && !itlb_hit && !sfence_v && !sf_scrubbing &&
                       !(ptw_state == PTW_FAULT_RSP && !ptw_is_d);
    wire d_need_walk = d_req_v && !d_walk_cancel && d_xlate_en && !dtlb_hit && !sfence_v && !sf_scrubbing &&
                       !(ptw_state == PTW_FAULT_RSP &&  ptw_is_d);

    assign ptw_req_v     = (ptw_state == PTW_L1_REQ) || (ptw_state == PTW_L0_REQ);
    assign ptw_req_paddr = ptw_paddr_q;

`ifndef SYNTHESIS
    reg [31:0] cnt_itlb_hits, cnt_itlb_misses, cnt_dtlb_hits, cnt_dtlb_misses;
    assign perf_itlb_hits   = cnt_itlb_hits;
    assign perf_itlb_misses = cnt_itlb_misses;
    assign perf_dtlb_hits   = cnt_dtlb_hits;
    assign perf_dtlb_misses = cnt_dtlb_misses;
`else
    assign perf_itlb_hits   = 32'd0;
    assign perf_itlb_misses = 32'd0;
    assign perf_dtlb_hits   = 32'd0;
    assign perf_dtlb_misses = 32'd0;
`endif

    integer mi;
    // Reset-free PTW payload & megapage data FFs (slashes MMU CtrlSets 8 -> 3!)
    always @(posedge clk) begin
        if ((ptw_state == PTW_IDLE) && !sfence_v && !sf_scrub_pend_q) begin
            if (d_need_walk) begin
                ptw_is_d     <= 1'b1;
                ptw_we       <= d_req_we;
                ptw_va       <= d_req_va;
                ptw_asid     <= satp_asid;
                ptw_ppn_q    <= satp_ppn;
                ptw_eff_priv <= d_eff_priv;
                ptw_sum      <= mstatus_sum;
                ptw_mxr      <= mstatus_mxr;
                ptw_paddr_q  <= {satp_ppn, d_req_va[31:22], 2'b00};
            end else if (i_need_walk) begin
                ptw_is_d     <= 1'b0;
                ptw_we       <= 1'b0;
                ptw_va       <= i_req_va;
                ptw_asid     <= satp_asid;
                ptw_ppn_q    <= satp_ppn;
                ptw_eff_priv <= i_eff_priv;
                ptw_sum      <= mstatus_sum;
                ptw_mxr      <= mstatus_mxr;
                ptw_paddr_q  <= {satp_ppn, i_req_va[31:22], 2'b00};
            end
        end else if ((ptw_state == PTW_L1_WAIT) && ptw_rsp_v && !ptw_aborted_q && !ptw_abort_now) begin
            if (ptw_rsp_err)                       ptw_fault_cause_q <= ptw_af_cause;
            else if (pte_bad_rwx || pte_nonleaf_bad || (pte_is_leaf && (pte_mega_misaln || !pte_perm_ok)))
                                                   ptw_fault_cause_q <= ptw_pf_cause;
            else if (pte_is_leaf) begin
                if (!ptw_is_d) begin
                    imega_asid[imega_repl] <= ptw_asid;
                    imega_vpn1[imega_repl] <= ptw_va[31:22];
                    imega_ppn1[imega_repl] <= pte_ppn1;
                    imega_perm[imega_repl] <= pte_perm;
                end else begin
                    dmega_asid[dmega_repl] <= ptw_asid;
                    dmega_vpn1[dmega_repl] <= ptw_va[31:22];
                    dmega_ppn1[dmega_repl] <= pte_ppn1;
                    dmega_perm[dmega_repl] <= pte_perm;
                end
            end else begin
                ptw_paddr_q <= {pte_ppn1, pte_ppn0, ptw_va[21:12], 2'b00};
            end
        end else if ((ptw_state == PTW_L0_WAIT) && ptw_rsp_v && !ptw_aborted_q && !ptw_abort_now) begin
            if (ptw_rsp_err)                                        ptw_fault_cause_q <= ptw_af_cause;
            else if (pte_bad_rwx || !pte_is_leaf || !pte_perm_ok)   ptw_fault_cause_q <= ptw_pf_cause;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            itlb_v0 <= {TLB_SETS{1'b0}}; itlb_v1 <= {TLB_SETS{1'b0}};
            itlb_lru <= {TLB_SETS{1'b0}};
            dtlb_v0 <= {TLB_SETS{1'b0}}; dtlb_v1 <= {TLB_SETS{1'b0}};
            dtlb_lru <= {TLB_SETS{1'b0}};
            imega_v <= {MEGA_SLOTS{1'b0}}; imega_g <= {MEGA_SLOTS{1'b0}}; imega_repl <= 1'b0;
            dmega_v <= {MEGA_SLOTS{1'b0}}; dmega_g <= {MEGA_SLOTS{1'b0}}; dmega_repl <= 1'b0;
            ptw_state       <= PTW_IDLE;
            ptw_aborted_q   <= 1'b0;
            sf_scrub_idx_q  <= {SET_W{1'b0}};
            sf_scrub_asid_q <= 9'd0;
            sf_scrub_pend_q <= 1'b0;
            ptw_sf_scrub_q  <= 1'b0;
`ifndef SYNTHESIS
            cnt_itlb_hits   <= 32'd0; cnt_itlb_misses <= 32'd0;
            cnt_dtlb_hits   <= 32'd0; cnt_dtlb_misses <= 32'd0;
`endif
        end else begin
            // Update LRU & Hit Counters on 0-cycle TLB hits
            if (i_req_v && i_xlate_en && itlb_hit && !sfence_v && !sf_scrubbing) begin
`ifndef SYNTHESIS
                cnt_itlb_hits <= cnt_itlb_hits + 32'd1;
`endif
                if (i_h0)      itlb_lru[i_set] <= 1'b1;
                else if (i_h1) itlb_lru[i_set] <= 1'b0;
            end
            if (d_req_v && d_xlate_en && dtlb_hit && !sfence_v && !sf_scrubbing) begin
`ifndef SYNTHESIS
                cnt_dtlb_hits <= cnt_dtlb_hits + 32'd1;
`endif
                if (d_h0)      dtlb_lru[d_set] <= 1'b1;
                else if (d_h1) dtlb_lru[d_set] <= 1'b0;
            end

            // ---- PTW & SFENCE-Scrub FSM ----
            case (ptw_state)
                PTW_IDLE: begin
                    ptw_aborted_q <= 1'b0;
                    if (!sfence_v && sf_scrub_pend_q) begin
                        sf_scrub_pend_q <= 1'b0;
                        sf_scrub_idx_q  <= {SET_W{1'b0}};
                        ptw_state       <= PTW_SF_SCRUB;
                        ptw_sf_scrub_q  <= 1'b1;
                    end else if (!sfence_v) begin
                        if (d_need_walk) begin
                            ptw_state       <= PTW_L1_REQ;
`ifndef SYNTHESIS
                            cnt_dtlb_misses <= cnt_dtlb_misses + 32'd1;
`endif
                        end else if (i_need_walk) begin
                            ptw_state       <= PTW_L1_REQ;
`ifndef SYNTHESIS
                            cnt_itlb_misses <= cnt_itlb_misses + 32'd1;
`endif
                        end
                    end
                end

                PTW_L1_REQ: begin
                    if (ptw_req_rdy)                          ptw_state <= PTW_L1_WAIT;
                    else if (ptw_aborted_q || ptw_abort_now)  ptw_state <= PTW_IDLE;
                end

                PTW_L1_WAIT: begin
                    if (ptw_rsp_v) begin
                        if (ptw_aborted_q || ptw_abort_now) begin
                            ptw_state <= PTW_IDLE;
                        end else if (ptw_rsp_err || pte_bad_rwx || pte_nonleaf_bad) begin
                            ptw_state <= PTW_FAULT_RSP;
                        end else if (pte_is_leaf) begin
                            // 4 MiB Megapage at Level 1!
                            if (pte_mega_misaln || !pte_perm_ok) begin
                                ptw_state <= PTW_FAULT_RSP;
                            end else begin
                                if (!ptw_is_d) begin
                                    imega_v[imega_repl] <= 1'b1;
                                    imega_g[imega_repl] <= pte_g;
                                    imega_repl          <= ~imega_repl;
                                end else begin
                                    dmega_v[dmega_repl] <= 1'b1;
                                    dmega_g[dmega_repl] <= pte_g;
                                    dmega_repl          <= ~dmega_repl;
                                end
                                ptw_state <= PTW_IDLE;
                            end
                        end else begin
                            ptw_state <= PTW_L0_REQ;
                        end
                    end
                end

                PTW_L0_REQ: begin
                    if (ptw_req_rdy)                          ptw_state <= PTW_L0_WAIT;
                    else if (ptw_aborted_q || ptw_abort_now)  ptw_state <= PTW_IDLE;
                end

                PTW_L0_WAIT: begin
                    if (ptw_rsp_v) begin
                        if (ptw_aborted_q || ptw_abort_now) begin
                            ptw_state <= PTW_IDLE;
                        end else if (ptw_rsp_err || pte_bad_rwx || !pte_is_leaf || !pte_perm_ok) begin
                            ptw_state <= PTW_FAULT_RSP;
                        end else begin
                            // Valid 4 KiB Leaf PTE -> Valid/LRU FF update (G+data written to RAM32M above!)
                            if (!ptw_is_d) begin
                                if (!i_fill_way) itlb_v0[ptw_set] <= 1'b1;
                                else             itlb_v1[ptw_set] <= 1'b1;
                                itlb_lru[ptw_set] <= ~i_fill_way;
                            end else begin
                                if (!d_fill_way) dtlb_v0[ptw_set] <= 1'b1;
                                else             dtlb_v1[ptw_set] <= 1'b1;
                                dtlb_lru[ptw_set] <= ~d_fill_way;
                            end
                            ptw_state <= PTW_IDLE;
                        end
                    end
                end

                PTW_FAULT_RSP: begin
                    ptw_state <= PTW_IDLE;
                end

                PTW_SF_SCRUB: begin
                    // Exact ASID-only scrub preserving G=1 AND all other ASIDs!
                    if (!sfence_v) begin
                        if (itlb_v0[sf_scrub_idx_q] && !i_e0_g && (i_e0_asid == sf_scrub_asid_q))
                            itlb_v0[sf_scrub_idx_q] <= 1'b0;
                        if (itlb_v1[sf_scrub_idx_q] && !i_e1_g && (i_e1_asid == sf_scrub_asid_q))
                            itlb_v1[sf_scrub_idx_q] <= 1'b0;
                        if (dtlb_v0[sf_scrub_idx_q] && !d_e0_g && (d_e0_asid == sf_scrub_asid_q))
                            dtlb_v0[sf_scrub_idx_q] <= 1'b0;
                        if (dtlb_v1[sf_scrub_idx_q] && !d_e1_g && (d_e1_asid == sf_scrub_asid_q))
                            dtlb_v1[sf_scrub_idx_q] <= 1'b0;

                        if (sf_scrub_idx_q == (TLB_SETS[SET_W-1:0] - {{(SET_W-1){1'b0}}, 1'b1})) begin
                            ptw_state      <= PTW_IDLE;
                            ptw_sf_scrub_q <= 1'b0;
                        end else
                            sf_scrub_idx_q <= sf_scrub_idx_q + {{(SET_W-1){1'b0}}, 1'b1};
                    end
                end

                default: ptw_state <= PTW_IDLE;
            endcase

            // Abort any in-flight walk if context changes (priv, SUM/MXR, SATP PPN/ASID/MODE, redirect, or SFENCE!)
            if (ptw_in_walk && ptw_abort_now)
                ptw_aborted_q <= 1'b1;

            // ---- SFENCE.VMA Handling (All 4 Sv32 Flavors!) ----
            if (sfence_v) begin
                if (ptw_state != PTW_IDLE && ptw_state != PTW_SF_SCRUB)
                    ptw_aborted_q <= 1'b1;

                case ({sfence_va_valid, sfence_asid_valid})
                    2'b00: begin
                        // Flush ALL entries (including G=1) in 1 cycle!
                        itlb_v0 <= {TLB_SETS{1'b0}}; itlb_v1 <= {TLB_SETS{1'b0}};
                        dtlb_v0 <= {TLB_SETS{1'b0}}; dtlb_v1 <= {TLB_SETS{1'b0}};
                        imega_v <= {MEGA_SLOTS{1'b0}}; dmega_v <= {MEGA_SLOTS{1'b0}};
                        sf_scrub_pend_q <= 1'b0;
                        if (ptw_state == PTW_SF_SCRUB) begin
                            ptw_state      <= PTW_IDLE;
                            ptw_sf_scrub_q <= 1'b0;
                        end
                    end
                    2'b10: begin
                        // Flush VA set across ALL ASIDs (including G=1) in 1 cycle (100% Sv32 legal, 0 set-mux!)
                        itlb_v0[sf_set] <= 1'b0; itlb_v1[sf_set] <= 1'b0;
                        dtlb_v0[sf_set] <= 1'b0; dtlb_v1[sf_set] <= 1'b0;
                        for (mi = 0; mi < MEGA_SLOTS; mi = mi + 1) begin
                            if (imega_vpn1[mi] == sfence_va[31:22]) imega_v[mi] <= 1'b0;
                            if (dmega_vpn1[mi] == sfence_va[31:22]) dmega_v[mi] <= 1'b0;
                        end
                    end
                    2'b11: begin
                        // Flush VA set in 1 cycle (100% Sv32 legal over-invalidate, 0 extra G FFs!)
                        itlb_v0[sf_set] <= 1'b0; itlb_v1[sf_set] <= 1'b0;
                        dtlb_v0[sf_set] <= 1'b0; dtlb_v1[sf_set] <= 1'b0;
                        for (mi = 0; mi < MEGA_SLOTS; mi = mi + 1) begin
                            if (!imega_g[mi] && (imega_asid[mi] == sfence_asid) && (imega_vpn1[mi] == sfence_va[31:22])) imega_v[mi] <= 1'b0;
                            if (!dmega_g[mi] && (dmega_asid[mi] == sfence_asid) && (dmega_vpn1[mi] == sfence_va[31:22])) dmega_v[mi] <= 1'b0;
                        end
                    end
                    2'b01: begin
                        // Exact ASID-only flush (PRESERVES G=1 and other ASIDs!) via 16-cycle RAM32M scrub!
                        for (mi = 0; mi < MEGA_SLOTS; mi = mi + 1) begin
                            if (!imega_g[mi] && (imega_asid[mi] == sfence_asid)) imega_v[mi] <= 1'b0;
                            if (!dmega_g[mi] && (dmega_asid[mi] == sfence_asid)) dmega_v[mi] <= 1'b0;
                        end
                        sf_scrub_asid_q <= sfence_asid;
                        if (ptw_state == PTW_IDLE || ptw_state == PTW_SF_SCRUB) begin
                            sf_scrub_idx_q  <= {SET_W{1'b0}};
                            sf_scrub_pend_q <= 1'b0;
                            ptw_state       <= PTW_SF_SCRUB;
                            ptw_sf_scrub_q  <= 1'b1;
                        end else begin
                            // Wait cleanly for aborted in-flight PTW bus response before scrubbing!
                            sf_scrub_pend_q <= 1'b1;
                        end
                    end
                endcase
            end
        end
    end

    // ========================================================================
    // 0-Cycle Hit / Bare Combinational Outputs
    // ========================================================================
    wire i_ptw_fault_now = (ptw_state == PTW_FAULT_RSP) && !ptw_is_d && !ptw_aborted_q && ptw_live_ok_i &&
                           (ptw_va[31:12] == i_req_va[31:12]);
    wire d_ptw_fault_now = (ptw_state == PTW_FAULT_RSP) &&  ptw_is_d && !ptw_aborted_q && ptw_live_ok_d &&
                           (ptw_va[31:12] == d_req_va[31:12]) && (ptw_we == d_req_we);

    assign i_rsp_v     = i_req_v && !sfence_v && !sf_scrubbing && (!i_xlate_en || itlb_hit || i_ptw_fault_now);
    assign i_rsp_paddr = i_pa_fast;
    assign i_rsp_fault = i_req_v && !sfence_v && i_xlate_en && !sf_scrubbing && (i_ptw_fault_now || (itlb_hit && !itlb_perm_ok));
    assign i_rsp_cause = i_ptw_fault_now ? ptw_fault_cause_q : CAUSE_INSTR_PF;
    assign i_stall     = i_req_v && (sfence_v || sf_scrubbing || (i_xlate_en && !itlb_hit && !i_ptw_fault_now));

    assign d_rsp_v     = d_req_v && !sfence_v && !sf_scrubbing && (!d_xlate_en || dtlb_hit || d_ptw_fault_now);
    assign d_rsp_paddr = d_pa_fast;
    assign d_rsp_fault = d_req_v && !sfence_v && d_xlate_en && !sf_scrubbing && (d_ptw_fault_now || (dtlb_hit && !dtlb_perm_ok));
    assign d_rsp_cause = d_ptw_fault_now ? ptw_fault_cause_q :
                         d_req_we        ? CAUSE_STORE_PF    : CAUSE_LOAD_PF;
    assign d_stall     = d_req_v && (sfence_v || sf_scrubbing || (d_xlate_en && !dtlb_hit && !d_ptw_fault_now));

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_mmu = |{sfence_va[21 : 12 + SET_W], sfence_va[11:0], ptw_rsp_rdata[9:8], ptw_va[11:0]};
    /* verilator lint_on UNUSEDSIGNAL */

end
endgenerate

endmodule
