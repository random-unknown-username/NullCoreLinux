// =============================================================================
// ZynqOoO-LinuxSoC Moonshot-Lite: Full-30-Bit-PC Hybrid TAGE + 2-Table 30b ITTAGE
//   - Supports full 32-bit byte PCs (pc_w = PC[31:2]): 0x0, 0x8000_0000, Sv32 VAs!
//   - Decoupled f0_rd_en (pure-FF 3-lev clk_2x BRAM enable!) vs f0_adv_en (ITLB hit!)
//   - F0 (0-cycle): 128-entry 30b uBTB (9b folded tag) + bim2 + 256x2b F0 gshare + 16e RAS
//   - F1 (clk_2x DOA_REG=1, DOB_REG=1 -> 1.0 core cycle!):
//       * 2K Bimodal (1x RAMB18E1 TDP) + 4x 2K TAGE (4x RAMB36E1 TDP, HLEN=5,11,22,44)
//       * Explicit 2-LUT TAGE tag match + 2-level parallel TAGE dir tree (cuts -20 lev!)
//       * 2-Table 30-bit ITTAGE: IT0 base (1x RAMB18E1 SDP 36b) + IT1 tagged (1x RAMB36E1 SDP 72b)
//   - Total BRAM36-eq = 6.0 | EN_const1 == 0 | DOA_REG=1, DOB_REG=1 | REGCEB wired on ALL SDPs!
// =============================================================================
`timescale 1ns/1ps

module branch_pred_hybrid_30b #(
    parameter integer NCHK = 8,
    parameter integer CHKW = 3
)(
    input  wire            clk,
    input  wire            clk_2x,
    input  wire            rst_n,
    input  wire            rst_2x_n,
    input  wire            ph0_2x,
    input  wire            ph1_2x,

    // F0 Fetch Request (f0_rd_en = pure-FF 3-lev BRAM enable; f0_adv_en = ITLB hit!)
    input  wire            f0_rd_en,
    input  wire            f0_adv_en,
    input  wire [29:0]     f0_pc_w,         // Word PC [31:2]

    // F0 Combinational 0-Cycle Prediction
    output wire            f0_pred_taken,
    output wire [29:0]     f0_pred_target,
    output wire [29:0]     f0_ubtb_tgt,
    output wire            f0_tk_br_o,
    output wire            f0_nt_cut_o,
    output wire [1:0]      f0_ntlen_o,

    // F1 Registered BRAM Prediction (1.0 core cycle via clk_2x DOA_REG=1!)
    output wire            f1_pred_dir,
    output wire [2:0]      f1_tage_prov,
    output wire [2:0]      f1_prov_ctr,
    output wire [1:0]      f1_prov_u,
    output wire [1:0]      f1_bim_ctr,
    output wire            f1_alt_pred,
    output wire [3:0]      f1_u0_mask,
    output wire [43:0]     f1_ghr_snap,
    output wire            f1_ghr_mismatch,
    output wire [15:0]     f1_path_snap,

    // F1 Pre-decoded control hints (asserted ONLY on F1 I$ hit!)
    input  wire            f1_valid,
    input  wire            f1_override,
    input  wire            f1_miss_replay,  // 1 = I$ miss in F1 -> rewind f0_ghr/f0_path to F1 pre-branch snap!
    input  wire            f1_has_cond_br,
    input  wire            f1_cond_taken,
    input  wire            f1_cond_has_cf1,
    input  wire [1:0]      f1_cond_nt_len,
    input  wire [29:0]     f1_cond_target,
    input  wire            f1_is_call,
    input  wire            f1_is_ret,
    input  wire [29:0]     f1_call_ret_pc,
    input  wire            f1_uncond_train,
    input  wire            f1_uncond_is_ret,
    input  wire            f1_uncond_is_ind,
    input  wire [29:0]     f1_uncond_target,
    output wire [29:0]     f1_ras_top,
    output wire [29:0]     f1_ibtc_target,
    output wire [3:0]      f1_ras_sp_post,

    // Branch Checkpoint Save (at RN)
    input  wire            chk_save_v,
    input  wire [CHKW-1:0] chk_save_id,
    input  wire [43:0]     chk_save_ghr,
    input  wire [15:0]     chk_save_path,
    input  wire [3:0]      chk_save_ras_sp,

    // EX Branch Resolution & Training + Trap/Sys Flush
    input  wire            ex_upd_v,
    input  wire            ex_is_cond,
    input  wire            ex_is_ind_jalr,
    input  wire            ex_taken,
    input  wire            ex_mispred,
    input  wire [CHKW-1:0] ex_chk_id,
    input  wire [29:0]     ex_pc_w,
    input  wire [29:0]     ex_target_w,
    input  wire [2:0]      ex_tage_prov,
    input  wire [2:0]      ex_prov_ctr,
    input  wire [1:0]      ex_prov_u,
    input  wire [1:0]      ex_bim_ctr,
    input  wire            ex_alt_pred,
    input  wire [3:0]      ex_u0_mask,
    input  wire            trap_flush,
    input  wire            sys_redirect
);
    wire global_flush = trap_flush || sys_redirect;

    function [13:0] fold30;
        input [29:0] pc;
        fold30 = pc[13:0] ^ pc[27:14] ^ {12'd0, pc[29:28]};
    endfunction

    wire [13:0] f0_pcf = fold30(f0_pc_w);
    wire [13:0] ex_pcf = fold30(ex_pc_w);

    // ---- Speculative GHR (44-bit) + Path History (16-bit) + 16x30b RAS ----
    reg [43:0] ghr_q, f0_ghr_q;
    reg [15:0] path_q, f0_path_q;
    (* ram_style = "distributed" *) reg [29:0] ras_ram         [0:15];
    reg [3:0]  ras_sp_q;
    reg [3:0]  use_alt_q;

    (* ram_style = "distributed" *) reg [63:0] chk_bp_hist_ram [0:NCHK-1];
    wire [63:0] chk_rd_entry = chk_bp_hist_ram[ex_chk_id];
    wire [43:0] chk_rd_ghr   = chk_rd_entry[43:0];
    wire [15:0] chk_rd_path  = chk_rd_entry[59:44];
    wire [3:0]  chk_rd_rasp  = chk_rd_entry[63:60];

    assign f1_ras_top     = ras_ram[ras_sp_q - 4'd1];
    assign f1_ras_sp_post = f1_is_call ? (ras_sp_q + 4'd1) :
                            f1_is_ret  ? (ras_sp_q - 4'd1) : ras_sp_q;

    reg [29:0] f1_pc_q;
    wire f1_ok = f1_valid && !global_flush && !(ex_upd_v && ex_mispred);

    wire f1_ind_sh = f1_ok && f1_uncond_is_ind;
    wire [43:0] ghr_f0  = (f1_ok && f1_has_cond_br) ? {ghr_q[42:0], f1_cond_taken} :
                          f1_ind_sh                 ? {ghr_q[39:0], f1_uncond_target[3:0]} : ghr_q;
    wire [15:0] path_f0 = (f1_ok && f1_has_cond_br) ? {path_q[14:0], f1_pc_q[0]} :
                          f1_ind_sh                 ? {path_q[11:0], f1_uncond_target[3:0]} : path_q;

    wire [43:0] ghr_next = global_flush ? ghr_q :
                           (ex_upd_v && ex_mispred)
                           ? (ex_is_cond     ? {chk_rd_ghr[42:0], ex_taken} :
                              ex_is_ind_jalr ? {chk_rd_ghr[39:0], ex_target_w[3:0]} : chk_rd_ghr)
                           : ghr_f0;
    wire [15:0] path_next = global_flush ? path_q :
                            (ex_upd_v && ex_mispred)
                            ? (ex_is_cond     ? {chk_rd_path[14:0], ex_pc_w[0]} :
                               ex_is_ind_jalr ? {chk_rd_path[11:0], ex_target_w[3:0]} : chk_rd_path)
                            : path_f0;

    // ---- F0: 128-Entry 30b uBTB (9b folded tag -> 43b) + bim2 + 256x2b F0 gshare ----
    reg        ubtb_init_done_q;
    reg  [6:0] ubtb_init_cnt_q;
    (* ram_style = "distributed" *) reg [42:0] ubtb_ram       [0:127];
    (* ram_style = "distributed" *) reg [3:0]  ubtb_ntlen_ram [0:127]; // {bim2[3:2], ntlen[1:0]}
    (* ram_style = "distributed" *) reg [1:0]  f0_gsh_ram     [0:255]; // 256x2b saturating (8 RAM64M!)

    // ---- Ultra-Lean 4-Entry Loop Predictor (RAM32M past/ecur/conf + 2 Shared-CE FDRE banks = 2 CtrlSets!) ----
    wire [11:0] lp_tag_q  [0:3];
    wire [7:0]  lp_curr_q [0:3];
    wire [3:0]  lp_exit_q;
    reg  [3:0]  lp_dir_q, lp_v_q, lp_ok_q;
    (* ram_style = "distributed" *) reg [18:0] lp_ex_ram [0:3];
    wire [1:0]  f0_li      = f0_pcf[1:0];
    wire        f0_ltag_eq = (lp_tag_q[f0_li] == f0_pcf[13:2]);
    wire        f0_lhit    = lp_ok_q[f0_li] && f0_ltag_eq;
    wire        f0_ldir    = lp_exit_q[f0_li] ? ~lp_dir_q[f0_li] : lp_dir_q[f0_li];

    wire [6:0]  f0_uidx    = f0_pc_w[6:0];
    wire [8:0]  f0_utag    = f0_pc_w[15:7] ^ f0_pc_w[24:16] ^ {4'd0, f0_pc_w[29:25]};
    wire [42:0] f0_uentry  = ubtb_ram[f0_uidx];
    wire [3:0]  f0_aux     = ubtb_ntlen_ram[f0_uidx];
    wire [1:0]  f0_ntlen   = f0_aux[1:0];
    wire [1:0]  f0_bim2    = f0_aux[3:2];
    wire        f0_uhit    = ubtb_init_done_q && f0_uentry[41] && (f0_uentry[38:30] == f0_utag);
    wire        f0_ret_hit = f0_uhit && f0_uentry[40];
    wire        f0_ind_hit = f0_uhit && f0_uentry[42];
    wire        f0_did_sh  = f0_uhit && !f0_uentry[39];
    wire [7:0]  f0_gidx    = f0_pc_w[7:0] ^ f0_ghr_q[7:0];
    wire [1:0]  f0_gsh_c   = f0_gsh_ram[f0_gidx];
    wire        f0_cdir    = f0_lhit ? f0_ldir :
                             ((f0_bim2 == 2'b11) ? 1'b1 : (f0_bim2 == 2'b00) ? 1'b0 : f0_gsh_c[1]);

    wire        f0_tk_br   = f0_uhit && (f0_uentry[39] ? 1'b1 : f0_cdir);
    wire        f0_nt_cut  = f0_uhit && !f0_uentry[39] && !f0_cdir && (f0_ntlen != 2'd0);

    assign f0_pred_taken   = f0_tk_br || f0_nt_cut;
    assign f0_pred_target  = f0_tk_br ? (f0_ret_hit ? f1_ras_top : f0_uentry[29:0])
                                      : (f0_pc_w + {28'd0, f0_ntlen});
    assign f0_ubtb_tgt     = f0_uentry[29:0];
    assign f0_tk_br_o      = f0_tk_br;
    assign f0_nt_cut_o     = f0_nt_cut;
    assign f0_ntlen_o      = f0_ntlen;

    /* verilator lint_off UNUSEDSIGNAL */
    function [10:0] f_idx1; input [13:0] pc; input [43:0] g; input [15:0] ph;
        f_idx1 = pc[10:0] ^ {6'd0, g[4:0]} ^ {6'd0, ph[4:0]};
    endfunction
    function [9:0] f_tag1; input [13:0] pc; input [43:0] g;
        f_tag1 = pc[9:0] ^ {5'd0, g[4:0]} ^ {4'd0, g[4:0], 1'b0} ^ {pc[13:10], 6'd0};
    endfunction
    function [10:0] f_idx2; input [13:0] pc; input [43:0] g; input [15:0] ph;
        f_idx2 = pc[10:0] ^ {pc[13:11], 8'd0} ^ g[10:0] ^ ph[10:0];
    endfunction
    function [9:0] f_tag2; input [13:0] pc; input [43:0] g;
        f_tag2 = pc[9:0] ^ g[9:0] ^ {g[9:1], g[10]} ^ {pc[13:10], 6'd0};
    endfunction
    function [10:0] f_idx3; input [13:0] pc; input [43:0] g; input [15:0] ph;
        f_idx3 = pc[10:0] ^ g[10:0] ^ g[21:11] ^ ph[10:0] ^ {6'd0, ph[15:11]};
    endfunction
    function [9:0] f_tag3; input [13:0] pc; input [43:0] g;
        f_tag3 = pc[9:0] ^ g[9:0] ^ g[19:10] ^ {g[21:20], g[18:11]} ^ {pc[13:10], 6'd0};
    endfunction
    function [10:0] f_idx4; input [13:0] pc; input [43:0] g; input [15:0] ph;
        f_idx4 = pc[10:0] ^ g[10:0] ^ g[21:11] ^ g[32:22] ^ g[43:33] ^ ph[10:0];
    endfunction
    function [9:0] f_tag4; input [13:0] pc; input [43:0] g;
        f_tag4 = pc[9:0] ^ g[9:0] ^ g[20:11] ^ g[31:22] ^ g[42:33] ^ {9'd0, g[43]};
    endfunction
    function [8:0] fi_idx1; input [13:0] pc; input [43:0] g; input [15:0] ph;
        fi_idx1 = pc[8:0] ^ g[8:0] ^ g[17:9] ^ ph[8:0];
    endfunction
    function [8:0] fi_tag1; input [13:0] pc; input [43:0] g;
        fi_tag1 = pc[8:0] ^ {pc[13:9], 4'd0} ^ g[8:0] ^ g[17:9];
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */

    wire [10:0] f0_bi     = f0_pcf[10:0];
    wire [10:0] f0_i1     = f_idx1(f0_pcf, f0_ghr_q, f0_path_q);
    wire [10:0] f0_i2     = f_idx2(f0_pcf, f0_ghr_q, f0_path_q);
    wire [10:0] f0_i3     = f_idx3(f0_pcf, f0_ghr_q, f0_path_q);
    wire [10:0] f0_i4     = f_idx4(f0_pcf, f0_ghr_q, f0_path_q);
    wire [9:0]  f0_tg1    = f_tag1(f0_pcf, f0_ghr_q);
    wire [9:0]  f0_tg2    = f_tag2(f0_pcf, f0_ghr_q);
    wire [9:0]  f0_tg3    = f_tag3(f0_pcf, f0_ghr_q);
    wire [9:0]  f0_tg4    = f_tag4(f0_pcf, f0_ghr_q);

    wire [8:0]  f0_it0_i  = f0_pcf[8:0];
    wire [8:0]  f0_it1_i  = fi_idx1(f0_pcf, f0_ghr_q, f0_path_q);
    wire [8:0]  f0_it1_tg = fi_tag1(f0_pcf, f0_ghr_q);

    wire [10:0] ex_bi     = ex_pcf[10:0];
    wire [10:0] ex_i1     = f_idx1(ex_pcf, chk_rd_ghr, chk_rd_path);
    wire [9:0]  ex_tg1    = f_tag1(ex_pcf, chk_rd_ghr);
    wire [10:0] ex_i2     = f_idx2(ex_pcf, chk_rd_ghr, chk_rd_path);
    wire [9:0]  ex_tg2    = f_tag2(ex_pcf, chk_rd_ghr);
    wire [10:0] ex_i3     = f_idx3(ex_pcf, chk_rd_ghr, chk_rd_path);
    wire [9:0]  ex_tg3    = f_tag3(ex_pcf, chk_rd_ghr);
    wire [10:0] ex_i4     = f_idx4(ex_pcf, chk_rd_ghr, chk_rd_path);
    wire [9:0]  ex_tg4    = f_tag4(ex_pcf, chk_rd_ghr);
    wire [8:0]  ex_it0_i  = ex_pcf[8:0];
    wire [8:0]  ex_it1_i  = fi_idx1(ex_pcf, chk_rd_ghr, chk_rd_path);
    wire [8:0]  ex_it1_tg = fi_tag1(ex_pcf, chk_rd_ghr);

    function [1:0] sat2; input [1:0] c; input inc;
        sat2 = inc ? ((c == 2'd3) ? 2'd3 : (c + 2'd1)) : ((c == 2'd0) ? 2'd0 : (c - 2'd1));
    endfunction
    function [2:0] sat3s; input [2:0] c; input inc;
        sat3s = inc ? ((c == 3'd3) ? 3'd3 : (c + 3'd1)) : ((c == 3'd4) ? 3'd4 : (c - 3'd1));
    endfunction

    wire ex_prov_dir = ~ex_prov_ctr[2];
    wire ex_prov_ok  = (ex_prov_dir == ex_taken);
    wire ex_alt_diff = (ex_prov_dir != ex_alt_pred);
    wire [2:0] ex_ctr_upd = sat3s(ex_prov_ctr, ex_taken);
    wire [1:0] ex_bim_upd = sat2(ex_bim_ctr, ex_taken);
    wire [1:0] ex_u_upd   = ex_alt_diff ? sat2(ex_prov_u, ex_prov_ok) : ex_prov_u;

    wire alloc_t1 = ex_mispred && (ex_tage_prov == 3'd0) && (ex_u0_mask[0] || !(|ex_u0_mask[3:1]));
    wire alloc_t2 = ex_mispred && (ex_tage_prov < 3'd2) && !alloc_t1 &&
                    (ex_u0_mask[1] || (ex_tage_prov == 3'd1 && !(|ex_u0_mask[3:2])));
    wire alloc_t3 = ex_mispred && (ex_tage_prov < 3'd3) && !alloc_t1 && !alloc_t2 &&
                    (ex_u0_mask[2] || (ex_tage_prov == 3'd2 && !ex_u0_mask[3]));
    wire alloc_t4 = ex_mispred && (ex_tage_prov < 3'd4) && !alloc_t1 && !alloc_t2 && !alloc_t3;

    wire        bim_we = ex_upd_v && ex_is_cond && (ex_tage_prov == 3'd0);
    wire        t1_we  = ex_upd_v && ex_is_cond && ((ex_tage_prov == 3'd1) || alloc_t1);
    wire        t2_we  = ex_upd_v && ex_is_cond && ((ex_tage_prov == 3'd2) || alloc_t2);
    wire        t3_we  = ex_upd_v && ex_is_cond && ((ex_tage_prov == 3'd3) || alloc_t3);
    wire        t4_we  = ex_upd_v && ex_is_cond && ((ex_tage_prov == 3'd4) || alloc_t4);
    wire [15:0] t1_wd  = alloc_t1 ? {1'b1, 2'd0, (ex_taken ? 3'd0 : 3'd7), ex_tg1} : {1'b1, ex_u_upd, ex_ctr_upd, ex_tg1};
    wire [15:0] t2_wd  = alloc_t2 ? {1'b1, 2'd0, (ex_taken ? 3'd0 : 3'd7), ex_tg2} : {1'b1, ex_u_upd, ex_ctr_upd, ex_tg2};
    wire [15:0] t3_wd  = alloc_t3 ? {1'b1, 2'd0, (ex_taken ? 3'd0 : 3'd7), ex_tg3} : {1'b1, ex_u_upd, ex_ctr_upd, ex_tg3};
    wire [15:0] t4_wd  = alloc_t4 ? {1'b1, 2'd0, (ex_taken ? 3'd0 : 3'd7), ex_tg4} : {1'b1, ex_u_upd, ex_ctr_upd, ex_tg4};

    wire        it0_we = ex_upd_v && ex_is_ind_jalr;
    wire        it1_we = ex_upd_v && ex_is_ind_jalr;

    // ---- Explicit clk_2x BRAMs (pure-FF 3-lev f0_rd_en -> <= 5 lev clk_2x EN/REGCE!) ----
    wire bp_rden = rst_2x_n && ph0_2x && f0_rd_en;
    wire bp_regc = ph1_2x && f0_rd_en;

    wire [15:0] bim_do_raw, t1_do, t2_do, t3_do, t4_do;
    wire [31:0] it0_do_raw;
    wire [63:0] it1_do_raw;

    wire [1:0] u_bim_pa, u_bim_pb; wire [15:0] u_bim_db;
    RAMB18E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(9), .WRITE_WIDTH_A(9), .READ_WIDTH_B(9), .WRITE_WIDTH_B(9),
               .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")) u_bim_bram (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
        .ENARDEN(bp_rden), .ENBWREN(rst_2x_n && ph1_2x && bim_we),
        .REGCEAREGCE(bp_regc), .REGCEB(1'b0),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({f0_bi, 3'b000}), .ADDRBWRADDR({ex_bi, 3'b000}),
        .DIADI(16'd0), .DIPADIP(2'd0), .DIBDI({14'd0, ex_bim_upd ^ 2'b01}), .DIPBDIP(2'd0),
        .WEA(2'b00), .WEBWE({3'b000, bim_we}),
        .DOADO(bim_do_raw), .DOPADOP(u_bim_pa), .DOBDO(u_bim_db), .DOPBDOP(u_bim_pb)
    );
    wire [1:0] f1_bim_q = bim_do_raw[1:0] ^ 2'b01;

    wire [15:0] u_t1_ha, u_t2_ha, u_t3_ha, u_t4_ha;
    wire [31:0] u_t1_db, u_t2_db, u_t3_db, u_t4_db;
    wire [3:0]  u_t1_pa, u_t1_pb, u_t2_pa, u_t2_pb, u_t3_pa, u_t3_pb, u_t4_pa, u_t4_pb;
    RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(18), .WRITE_WIDTH_A(18), .READ_WIDTH_B(18), .WRITE_WIDTH_B(18),
               .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")) u_t1_bram (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x), .ENARDEN(bp_rden), .ENBWREN(rst_2x_n && ph1_2x && t1_we),
        .REGCEAREGCE(bp_regc), .REGCEB(1'b0), .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({1'b0, f0_i1, 4'b0000}), .ADDRBWRADDR({1'b0, ex_i1, 4'b0000}),
        .DIADI(32'd0), .DIPADIP(4'd0), .DIBDI({16'd0, t1_wd}), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({6'd0, {2{t1_we}}}),
        .DOADO({u_t1_ha, t1_do}), .DOPADOP(u_t1_pa), .DOBDO(u_t1_db), .DOPBDOP(u_t1_pb)
    );
    RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(18), .WRITE_WIDTH_A(18), .READ_WIDTH_B(18), .WRITE_WIDTH_B(18),
               .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")) u_t2_bram (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x), .ENARDEN(bp_rden), .ENBWREN(rst_2x_n && ph1_2x && t2_we),
        .REGCEAREGCE(bp_regc), .REGCEB(1'b0), .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({1'b0, f0_i2, 4'b0000}), .ADDRBWRADDR({1'b0, ex_i2, 4'b0000}),
        .DIADI(32'd0), .DIPADIP(4'd0), .DIBDI({16'd0, t2_wd}), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({6'd0, {2{t2_we}}}),
        .DOADO({u_t2_ha, t2_do}), .DOPADOP(u_t2_pa), .DOBDO(u_t2_db), .DOPBDOP(u_t2_pb)
    );
    RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(18), .WRITE_WIDTH_A(18), .READ_WIDTH_B(18), .WRITE_WIDTH_B(18),
               .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")) u_t3_bram (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x), .ENARDEN(bp_rden), .ENBWREN(rst_2x_n && ph1_2x && t3_we),
        .REGCEAREGCE(bp_regc), .REGCEB(1'b0), .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({1'b0, f0_i3, 4'b0000}), .ADDRBWRADDR({1'b0, ex_i3, 4'b0000}),
        .DIADI(32'd0), .DIPADIP(4'd0), .DIBDI({16'd0, t3_wd}), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({6'd0, {2{t3_we}}}),
        .DOADO({u_t3_ha, t3_do}), .DOPADOP(u_t3_pa), .DOBDO(u_t3_db), .DOPBDOP(u_t3_pb)
    );
    RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(18), .WRITE_WIDTH_A(18), .READ_WIDTH_B(18), .WRITE_WIDTH_B(18),
               .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")) u_t4_bram (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x), .ENARDEN(bp_rden), .ENBWREN(rst_2x_n && ph1_2x && t4_we),
        .REGCEAREGCE(bp_regc), .REGCEB(1'b0), .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({1'b0, f0_i4, 4'b0000}), .ADDRBWRADDR({1'b0, ex_i4, 4'b0000}),
        .DIADI(32'd0), .DIPADIP(4'd0), .DIBDI({16'd0, t4_wd}), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({6'd0, {2{t4_we}}}),
        .DOADO({u_t4_ha, t4_do}), .DOPADOP(u_t4_pa), .DOBDO(u_t4_db), .DOPBDOP(u_t4_pb)
    );

    wire [1:0] u_it0_pa, u_it0_pb;
    wire [3:0] u_it1_pa, u_it1_pb;
    RAMB18E1 #(.RAM_MODE("SDP"), .READ_WIDTH_A(36), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(36),
               .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")) u_it0_bram (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x), .ENARDEN(bp_rden), .ENBWREN(rst_2x_n && ph1_2x && it0_we),
        .REGCEAREGCE(bp_regc), .REGCEB(bp_regc),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({f0_it0_i, 5'b00000}), .ADDRBWRADDR({ex_it0_i, 5'b00000}),
        .DIADI(ex_target_w[15:0]), .DIPADIP(2'd0), .DIBDI({2'd0, ex_target_w[29:16]}), .DIPBDIP(2'd0),
        .WEA(2'b00), .WEBWE({4{it0_we}}),
        .DOADO(it0_do_raw[15:0]), .DOPADOP(u_it0_pa), .DOBDO(it0_do_raw[31:16]), .DOPBDOP(u_it0_pb)
    );
    RAMB36E1 #(.RAM_MODE("SDP"), .READ_WIDTH_A(72), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(72),
               .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")) u_it1_bram (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x), .ENARDEN(bp_rden), .ENBWREN(rst_2x_n && ph1_2x && it1_we),
        .REGCEAREGCE(bp_regc), .REGCEB(bp_regc),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({1'b0, f0_it1_i, 6'b000000}), .ADDRBWRADDR({1'b0, ex_it1_i, 6'b000000}),
        .DIADI({ex_it1_tg[1:0], ex_target_w[29:0]}), .DIPADIP(4'd0),
        .DIBDI({24'd0, 1'b1, ex_it1_tg[8:2]}), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({8{it1_we}}),
        .DOADO(it1_do_raw[31:0]), .DOPADOP(u_it1_pa), .DOBDO(it1_do_raw[63:32]), .DOPBDOP(u_it1_pb)
    );

    reg [9:0]  f1_tg1_q, f1_tg2_q, f1_tg3_q, f1_tg4_q;
    reg [8:0]  f1_it1_tg_q;
    reg [43:0] f1_ghr_q;
    reg [15:0] f1_path_q;
    reg        f1_f0_sh_q, f1_f0_dir_q, f1_f0_ind_q, f1_f0_uhit_q, f1_ltag_eq_q;
    reg [1:0]  f1_f0_bim2_q, f1_f0_gsh_q, f1_li_q;

    // Explicit 2-LUT 10-bit TAGE tag match + 2-level parallel direction tree (cuts F1 depth!)
    wire [3:0] tage_m;
    wire [3:0] tage_v_in = {t4_do[15], t3_do[15], t2_do[15], t1_do[15]};
    wire [9:0] tage_a_in [0:3], tage_b_in [0:3];
    assign tage_a_in[0] = t1_do[9:0]; assign tage_b_in[0] = f1_tg1_q;
    assign tage_a_in[1] = t2_do[9:0]; assign tage_b_in[1] = f1_tg2_q;
    assign tage_a_in[2] = t3_do[9:0]; assign tage_b_in[2] = f1_tg3_q;
    assign tage_a_in[3] = t4_do[9:0]; assign tage_b_in[3] = f1_tg4_q;
    genvar gt;
    generate
        for (gt = 0; gt < 4; gt = gt + 1) begin : g_tm
            wire [9:0] ta = tage_a_in[gt], tb = tage_b_in[gt];
            wire e0, e1, e2, e3;
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_te0 (.I0(ta[0]), .I1(tb[0]), .I2(ta[1]), .I3(tb[1]), .I4(ta[2]), .I5(tb[2]), .O(e0));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_te1 (.I0(ta[3]), .I1(tb[3]), .I2(ta[4]), .I3(tb[4]), .I4(ta[5]), .I5(tb[5]), .O(e1));
            LUT4 #(.INIT(16'h9009))                u_te2 (.I0(ta[6]), .I1(tb[6]), .I2(ta[7]), .I3(tb[7]), .O(e2));
            LUT4 #(.INIT(16'h9009))                u_te3 (.I0(ta[8]), .I1(tb[8]), .I2(ta[9]), .I3(tb[9]), .O(e3));
            LUT5 #(.INIT(32'h8000_0000))           u_tm  (.I0(tage_v_in[gt]), .I1(e0), .I2(e1), .I3(e2), .I4(e3), .O(tage_m[gt]));
`else
            assign e0 = (ta[2:0] == tb[2:0]); assign e1 = (ta[5:3] == tb[5:3]);
            assign e2 = (ta[7:6] == tb[7:6]); assign e3 = (ta[9:8] == tb[9:8]);
            assign tage_m[gt] = tage_v_in[gt] & e0 & e1 & e2 & e3;
`endif
        end
    endgenerate
    wire m1 = tage_m[0], m2 = tage_m[1], m3 = tage_m[2], m4 = tage_m[3];

    wire wk1 = use_alt_q[3] && (t1_do[14:13] == 2'd0) && ((t1_do[12:10] == 3'd0) || (t1_do[12:10] == 3'd7));
    wire wk2 = use_alt_q[3] && (t2_do[14:13] == 2'd0) && ((t2_do[12:10] == 3'd0) || (t2_do[12:10] == 3'd7));
    wire wk3 = use_alt_q[3] && (t3_do[14:13] == 2'd0) && ((t3_do[12:10] == 3'd0) || (t3_do[12:10] == 3'd7));
    wire wk4 = use_alt_q[3] && (t4_do[14:13] == 2'd0) && ((t4_do[12:10] == 3'd0) || (t4_do[12:10] == 3'd7));

    wire p_bim = f1_bim_q[1];
    wire p_t1 = ~t1_do[12], p_t2 = ~t2_do[12], p_t3 = ~t3_do[12], p_t4 = ~t4_do[12];

    wire [2:0] s1_tage_prov = m4 ? 3'd4 : (m3 ? 3'd3 : (m2 ? 3'd2 : (m1 ? 3'd1 : 3'd0)));
    wire [2:0] s1_prov_ctr  = m4 ? t4_do[12:10] : (m3 ? t3_do[12:10] : (m2 ? t2_do[12:10] : (m1 ? t1_do[12:10] : 3'd0)));
    wire [1:0] s1_prov_u    = m4 ? t4_do[14:13] : (m3 ? t3_do[14:13] : (m2 ? t2_do[14:13] : (m1 ? t1_do[14:13] : 2'd0)));
    wire alt1 = p_bim;
    wire alt2 = m1 ? p_t1 : p_bim;
    wire alt3 = m2 ? p_t2 : alt2;
    wire alt4 = m3 ? p_t3 : alt3;
    wire s1_alt_pred = m4 ? alt4 : (m3 ? alt3 : (m2 ? alt2 : alt1));

    wire e1 = m1 && !wk1, e2 = m2 && !wk2, e3 = m3 && !wk3, e4 = m4 && !wk4;
    wire d_01 = e1 ? p_t1 : p_bim;
    wire a_01 = m1 ? p_t1 : p_bim;
    wire d_02 = m2 ? (e2 ? p_t2 : a_01) : d_01;
    wire a_02 = m2 ? p_t2 : a_01;
    wire d_3  = e3 ? p_t3 : a_02;
    wire d_4  = e4 ? p_t4 : (m3 ? p_t3 : a_02);

    wire       s1_pred_dir;
`ifdef SYNTHESIS
    LUT5 #(.INIT(32'hF0F0_CCAA)) u_tdir_l5 (.I0(d_02), .I1(d_3), .I2(d_4), .I3(m3), .I4(m4), .O(s1_pred_dir));
`else
    assign s1_pred_dir = m4 ? d_4 : (m3 ? d_3 : d_02);
`endif

    wire [3:0] s1_u0_mask = {(!t4_do[15] || t4_do[14:13] == 2'd0),
                             (!t3_do[15] || t3_do[14:13] == 2'd0),
                             (!t2_do[15] || t2_do[14:13] == 2'd0),
                             (!t1_do[15] || t1_do[14:13] == 2'd0)};

    wire im1 = it1_do_raw[39] && (it1_do_raw[38:30] == f1_it1_tg_q);
    wire [29:0] s1_ittage_tgt = im1 ? it1_do_raw[29:0] : it0_do_raw[29:0];

    wire       s1_lhit = lp_ok_q[f1_li_q] && f1_ltag_eq_q;
    wire       s1_ldir = lp_exit_q[f1_li_q] ? ~lp_dir_q[f1_li_q] : lp_dir_q[f1_li_q];

    assign f1_tage_prov    = s1_tage_prov;
    assign f1_prov_ctr     = s1_prov_ctr;
    assign f1_prov_u       = s1_prov_u;
    assign f1_bim_ctr      = f1_bim_q;
    assign f1_alt_pred     = s1_alt_pred;
    assign f1_u0_mask      = s1_u0_mask;
    assign f1_pred_dir     = s1_lhit ? s1_ldir : s1_pred_dir;
    assign f1_ibtc_target  = s1_ittage_tgt;
    assign f1_ghr_snap     = f1_ghr_q;
    assign f1_path_snap    = f1_path_q;

    assign f1_ghr_mismatch = (f1_f0_sh_q != f1_has_cond_br) ||
                             (f1_f0_sh_q && (f1_f0_dir_q != f1_cond_taken)) ||
                             (f1_f0_ind_q != f1_uncond_is_ind);

    always @(posedge clk) begin
        if (f0_adv_en) begin
            f1_tg1_q     <= f0_tg1;
            f1_tg2_q     <= f0_tg2;
            f1_tg3_q     <= f0_tg3;
            f1_tg4_q     <= f0_tg4;
            f1_it1_tg_q  <= f0_it1_tg;
            f1_pc_q      <= f0_pc_w;
            f1_ghr_q     <= f0_ghr_q;
            f1_path_q    <= f0_path_q;
            f1_f0_sh_q   <= f0_did_sh;
            f1_f0_dir_q  <= f0_cdir;
            f1_f0_ind_q  <= f0_ind_hit;
            f1_f0_uhit_q <= f0_uhit;
            f1_f0_bim2_q <= f0_bim2;
            f1_f0_gsh_q  <= f0_gsh_c;
            f1_li_q      <= f0_li;
            f1_ltag_eq_q <= f0_ltag_eq;
        end
    end

    // Distributed LUTRAM writes (256x2b gshare + 128x4b {bim2, ntlen} + 128x43b uBTB + 4x19b LoopPred)
    wire        gsh_ex_w = ex_upd_v && ex_is_cond && ex_mispred;
    wire        gsh_we   = gsh_ex_w || (f1_ok && f1_has_cond_br);
    wire [7:0]  gsh_wa   = gsh_ex_w ? (ex_pc_w[7:0] ^ chk_rd_ghr[7:0])
                                    : (f1_pc_q[7:0] ^ f1_ghr_q[7:0]);
    wire [1:0]  gsh_wd   = gsh_ex_w ? (ex_taken ? 2'b10 : 2'b01)
                                    : sat2(f1_f0_gsh_q, f1_cond_taken);

    wire [8:0]  ex_utag  = ex_pc_w[15:7] ^ ex_pc_w[24:16] ^ {4'd0, ex_pc_w[29:25]};
    wire [8:0]  f1_utag  = f1_pc_q[15:7] ^ f1_pc_q[24:16] ^ {4'd0, f1_pc_q[29:25]};
    wire ubtb_we_ex  = ex_upd_v && ex_is_ind_jalr;
    wire ubtb_we_unc = !ubtb_we_ex && f1_ok && f1_uncond_train;
    wire ubtb_we_cnd = !ubtb_we_ex && !ubtb_we_unc && f1_ok && f1_has_cond_br;
    wire ubtb_we_any = !ubtb_init_done_q || ubtb_we_ex || ubtb_we_unc || ubtb_we_cnd;
    wire [6:0]  ubtb_wa = !ubtb_init_done_q ? ubtb_init_cnt_q : (ubtb_we_ex ? ex_pc_w[6:0] : f1_pc_q[6:0]);
    wire [42:0] ubtb_wd = !ubtb_init_done_q ? 43'd0 :
                          ubtb_we_ex  ? {1'b1, 1'b1, 1'b0, 1'b1, ex_utag, ex_target_w} :
                          ubtb_we_unc ? {f1_uncond_is_ind, 1'b1, f1_uncond_is_ret, 1'b1, f1_utag, f1_uncond_target} :
                                        {1'b0, 1'b1, 1'b0, 1'b0, f1_utag, f1_cond_target};

    wire [1:0]  f1_bim2_upd = f1_f0_uhit_q ? sat2(f1_f0_bim2_q, f1_cond_taken) : (f1_cond_taken ? 2'b10 : 2'b01);
    wire        ntlen_we = !ubtb_init_done_q || gsh_ex_w || (f1_ok && (f1_has_cond_br || f1_uncond_train));
    wire [6:0]  ntlen_wa = !ubtb_init_done_q ? ubtb_init_cnt_q : (gsh_ex_w ? ex_pc_w[6:0] : f1_pc_q[6:0]);
    wire [3:0]  ntlen_d  = !ubtb_init_done_q ? 4'h4 :
                           gsh_ex_w          ? {(ex_taken ? 2'b10 : 2'b01), 2'd0} :
                                               {f1_bim2_upd, ((f1_has_cond_br && f1_cond_has_cf1) ? f1_cond_nt_len : 2'd0)};

    wire [63:0] chk_hist_wd = {chk_save_ras_sp, chk_save_path, chk_save_ghr};

    // ---- 4-Entry Loop Predictor Training + Shared-CE FDRE Banks (2 CtrlSets total!) ----
    wire [1:0]  ex_li        = ex_pcf[1:0];
    wire [18:0] lp_ex_rd     = lp_ex_ram[ex_li];
    wire [7:0]  lp_ex_past   = lp_ex_rd[18:11];
    wire [7:0]  lp_ex_ecur   = lp_ex_rd[10:3];
    wire [2:0]  lp_ex_conf   = lp_ex_rd[2:0];
    wire [18:0] lp_f1_rd     = lp_ex_ram[f1_li_q];
    wire [7:0]  lp_f1_past   = lp_f1_rd[18:11];
    wire        ex_lp_match  = lp_v_q[ex_li] && (lp_tag_q[ex_li] == ex_pcf[13:2]);
    wire [7:0]  ex_lp_next_c = ex_lp_match ? ((ex_taken == lp_dir_q[ex_li]) ? (lp_ex_ecur + 8'd1) : 8'd0) : 8'd0;
    wire        lp_ex_we     = ex_upd_v && ex_is_cond && (ex_lp_match || ex_mispred);
    wire        lp_same_dir  = (ex_taken == lp_dir_q[ex_li]);
    wire        lp_ovf       = (lp_ex_past != 8'd0) && (lp_ex_ecur >= lp_ex_past);
    wire        lp_exact     = (lp_ex_ecur == lp_ex_past) && (lp_ex_past != 8'd0);
    wire [7:0]  lp_past_n    = !ex_lp_match ? 8'd0 :
                               lp_same_dir  ? (lp_ovf ? 8'd0 : lp_ex_past) :
                               lp_exact     ? lp_ex_past : lp_ex_ecur;
    wire [7:0]  lp_ecur_n    = !ex_lp_match ? 8'd0 :
                               lp_same_dir  ? (lp_ex_ecur + 8'd1) : 8'd0;
    wire [2:0]  lp_conf_n    = !ex_lp_match ? 3'd0 :
                               lp_same_dir  ? (lp_ovf ? 3'd0 : lp_ex_conf) :
                               lp_exact     ? ((lp_ex_conf == 3'd7) ? 3'd7 : (lp_ex_conf + 3'd1)) : 3'd1;
    wire [18:0] lp_ex_wd     = {lp_past_n, lp_ecur_n, lp_conf_n};

    wire lp_tag_ce  = ex_upd_v && ex_is_cond && !ex_lp_match && ex_mispred;
    wire lp_curr_ce = global_flush || (ex_upd_v && ex_mispred) || (f1_ok && f1_has_cond_br);
    genvar glp;
`ifdef SYNTHESIS
    genvar glpb;
`endif
    generate
        for (glp = 0; glp < 4; glp = glp + 1) begin : g_lp_ff
            wire [11:0] lt_d = (ex_li == glp[1:0]) ? ex_pcf[13:2] : lp_tag_q[glp];
            wire [7:0]  lc_d = global_flush ? 8'd0 :
                               (ex_upd_v && ex_mispred) ? ((ex_is_cond && (ex_li == glp[1:0])) ? ex_lp_next_c : 8'd0) :
                               (lp_v_q[glp] && (f1_li_q == glp[1:0]) && f1_ltag_eq_q)
                                 ? ((f1_cond_taken == lp_dir_q[glp]) ? (lp_curr_q[glp] + 8'd1) : 8'd0)
                                 : lp_curr_q[glp];
            wire        le_d = global_flush ? 1'b0 :
                               (ex_upd_v && ex_mispred)
                                 ? ((ex_is_cond && (ex_li == glp[1:0])) ? ((ex_lp_next_c == lp_ex_past) && (lp_ex_past != 8'd0)) : 1'b0) :
                               (lp_v_q[glp] && (f1_li_q == glp[1:0]) && f1_ltag_eq_q)
                                 ? ((f1_cond_taken == lp_dir_q[glp]) && ((lp_curr_q[glp] + 8'd1) == lp_f1_past) && (lp_f1_past != 8'd0))
                                 : lp_exit_q[glp];
`ifdef SYNTHESIS
            for (glpb = 0; glpb < 12; glpb = glpb + 1) begin : g_lt
                FDRE #(.INIT(1'b0)) u_lt (.C(clk), .CE(lp_tag_ce), .R(1'b0), .D(lt_d[glpb]), .Q(lp_tag_q[glp][glpb]));
            end
            for (glpb = 0; glpb < 8; glpb = glpb + 1) begin : g_lc
                FDRE #(.INIT(1'b0)) u_lc (.C(clk), .CE(lp_curr_ce), .R(1'b0), .D(lc_d[glpb]), .Q(lp_curr_q[glp][glpb]));
            end
            FDRE #(.INIT(1'b0)) u_le (.C(clk), .CE(lp_curr_ce), .R(1'b0), .D(le_d), .Q(lp_exit_q[glp]));
`else
            reg [11:0] lt_r; reg [7:0] lc_r; reg le_r;
            initial begin lt_r = 12'd0; lc_r = 8'd0; le_r = 1'b0; end
            always @(posedge clk) begin
                if (!rst_n)          le_r <= 1'b0;
                else if (lp_curr_ce) le_r <= le_d;
                if (lp_tag_ce)       lt_r <= lt_d;
                if (lp_curr_ce)      lc_r <= lc_d;
            end
            assign lp_tag_q[glp]  = lt_r;
            assign lp_curr_q[glp] = lc_r;
            assign lp_exit_q[glp] = le_r;
`endif
        end
    endgenerate

`ifndef SYNTHESIS
    integer init_i;
    initial begin
        for (init_i = 0; init_i < 256; init_i = init_i + 1) f0_gsh_ram[init_i] = 2'b01;
        for (init_i = 0; init_i < 128; init_i = init_i + 1) begin
            ubtb_ram[init_i] = 43'd0;
            ubtb_ntlen_ram[init_i] = 4'h4;
        end
        for (init_i = 0; init_i < 16; init_i = init_i + 1) ras_ram[init_i] = 30'd0;
        for (init_i = 0; init_i < NCHK; init_i = init_i + 1) chk_bp_hist_ram[init_i] = 64'd0;
        for (init_i = 0; init_i < 4; init_i = init_i + 1) lp_ex_ram[init_i] = 19'd0;
    end
`endif

    always @(posedge clk) begin
        if (gsh_we)      f0_gsh_ram[gsh_wa]           <= gsh_wd;
        if (ubtb_we_any) ubtb_ram[ubtb_wa]            <= ubtb_wd;
        if (ntlen_we)    ubtb_ntlen_ram[ntlen_wa]     <= ntlen_d;
        if (chk_save_v)  chk_bp_hist_ram[chk_save_id] <= chk_hist_wd;
        if (lp_ex_we)    lp_ex_ram[ex_li]             <= lp_ex_wd;
        if (f1_ok && f1_is_call && !(ex_upd_v && ex_mispred)) ras_ram[ras_sp_q] <= f1_call_ret_pc;
    end

    wire ex_weak_na = (ex_tage_prov != 3'd0) && (ex_prov_u == 2'd0) &&
                      ((ex_prov_ctr == 3'd0) || (ex_prov_ctr == 3'd7)) && ex_alt_diff;

    wire f0_load_ghr_next = global_flush || (ex_upd_v && ex_mispred) || (f1_override && !f1_miss_replay);

    always @(posedge clk) begin
        if (!rst_n) begin
            ghr_q            <= 44'd0;
            path_q           <= 16'd0;
            f0_ghr_q         <= 44'd0;
            f0_path_q        <= 16'd0;
            ras_sp_q         <= 4'd0;
            use_alt_q        <= 4'd8;
            ubtb_init_done_q <= 1'b0;
            ubtb_init_cnt_q  <= 7'd0;
            lp_v_q           <= 4'd0;
            lp_ok_q          <= 4'd0;
            lp_dir_q         <= 4'd0;
        end else begin
            if (!ubtb_init_done_q) begin
                if (ubtb_init_cnt_q == 7'd127) ubtb_init_done_q <= 1'b1;
                else                           ubtb_init_cnt_q  <= ubtb_init_cnt_q + 7'd1;
            end
            if (ex_upd_v && ex_is_cond && ex_weak_na) begin
                if (ex_alt_pred == ex_taken)
                    use_alt_q <= (use_alt_q == 4'd15) ? 4'd15 : (use_alt_q + 4'd1);
                else
                    use_alt_q <= (use_alt_q == 4'd0)  ? 4'd0  : (use_alt_q - 4'd1);
            end
            if (ex_upd_v && ex_is_cond) begin
                if (!ex_lp_match) begin
                    if (ex_mispred) begin
                        lp_v_q[ex_li]   <= 1'b1;
                        lp_ok_q[ex_li]  <= 1'b0;
                        lp_dir_q[ex_li] <= ~ex_taken;
                    end
                end else if (lp_same_dir) begin
                    if (lp_ovf) lp_ok_q[ex_li] <= 1'b0;
                end else begin
                    if (lp_exact) lp_ok_q[ex_li] <= (lp_ex_conf >= 3'd2);
                    else          lp_ok_q[ex_li] <= 1'b0;
                end
            end

            ghr_q  <= ghr_next;
            path_q <= path_next;
            // Collapsed 4-way f0_ghr_q/f0_path_q mux (shares ghr_next across flush/mispred/override -> -180 Est.LCs, -2 lev!)
            if (f0_load_ghr_next) begin
                f0_ghr_q  <= ghr_next;
                f0_path_q <= path_next;
            end else if (f1_miss_replay) begin
                f0_ghr_q  <= f1_ghr_q;
                f0_path_q <= f1_path_q;
            end else if (f0_adv_en && f0_did_sh) begin
                f0_ghr_q  <= {f0_ghr_q[42:0],  f0_cdir};
                f0_path_q <= {f0_path_q[14:0], f0_pc_w[0]};
            end else if (f0_adv_en && f0_ind_hit) begin
                f0_ghr_q  <= {f0_ghr_q[39:0],  f0_uentry[3:0]};
                f0_path_q <= {f0_path_q[11:0], f0_uentry[3:0]};
            end

            if (!global_flush) begin
                if (ex_upd_v && ex_mispred) begin
                    ras_sp_q <= chk_rd_rasp;
                end else if (f1_ok) begin
                    if (f1_is_call)     ras_sp_q <= ras_sp_q + 4'd1;
                    else if (f1_is_ret) ras_sp_q <= ras_sp_q - 4'd1;
                end
            end
        end
    end

    wire unused_bp = |{bim_do_raw[15:2], u_bim_pa, u_bim_pb, u_bim_db,
                       u_t1_ha, u_t2_ha, u_t3_ha, u_t4_ha, u_t1_db, u_t2_db, u_t3_db, u_t4_db,
                       u_t1_pa, u_t1_pb, u_t2_pa, u_t2_pb, u_t3_pa, u_t3_pb, u_t4_pa, u_t4_pb,
                       it0_do_raw[31:30], u_it0_pa, u_it0_pb,
                       it1_do_raw[63:40], u_it1_pa, u_it1_pb, lp_f1_rd[10:0]};
endmodule
