// =============================================================================
// ZynqOoO-LinuxSoC Moonshot-Lite: Lean 4-Inst Window -> 2-Wide Physical / 4-Inst
//   Macro-Fusion Decoder (RV32IM_Zba_Zbb_Zbs_Zicond_Zicsr + RV32A + Priv Sv32)
//   - F2-IMM : OP-IMM (addi/slti/sltiu/xori/ori/andi) + BRANCH -> Pipe 1 (live rd exact!)
//   - L2c    : ADD/SHxADD + LOAD imm=0 (same rd, gated by cfg_l2_en = !satp[31]) -> LSU!
//   - Zero-cycle LI rd, 0 & NOP elimination!
//   - Balanced Pipe Steering: defaults flex -> IQ-A (Pipe 0) to balance Pipe 1's branches!
//   - Ultra-compact DECW = 114 bits (-22b vs S2b -> cuts ~500 Est.LCs + ~140 LUT6!)
// =============================================================================
`timescale 1ns/1ps

module decode_linux_2w #(
    parameter integer DECW = 114
)(
    input  wire            cfg_l2_en,   // 1 = enable L2c fusion (gated to 0 when Sv32 paging active!)
    input  wire [3:0]      fq_v,
    input  wire [3:0]      fq_seq,      // 1 = slot k+1 is sequential (pc_k + 1) and no taken CF at k
    input  wire [3:0]      fq_exc,      // 1 = slot k is a fetch page/access fault
    input  wire [31:0]     fq_i0, fq_i1, fq_i2, fq_i3,
    input  wire [29:0]     fq_pc0,
    input  wire [29:0]     fq_r0_pc, fq_r1_pc, fq_r2_pc, fq_r3_pc,
    input  wire [1:0]      fq_hrot1,
    input  wire [3:0]      fq_idx0, fq_idx1, fq_idx2, fq_idx3,

    output wire            u0_v, u1_v,
    output wire            u0_is_chk, u0_is_stop, u0_is_fused,
    output wire [DECW-1:0] u0_pack, u1_pack,
    output wire [2:0]      pop_cnt,     // 1..4 instructions popped from FQ when accepted
    output wire [3:0]      bp_fq_idx    // FQ index of branch/JALR (at most 1 per bundle!)
);
    localparam [5:0]
        ALU_ADD    = 6'd0,  ALU_SUB    = 6'd1,  ALU_SLL    = 6'd2,  ALU_SLT    = 6'd3,
        ALU_SLTU   = 6'd4,  ALU_XOR    = 6'd5,  ALU_SRL    = 6'd6,  ALU_SRA    = 6'd7,
        ALU_OR     = 6'd8,  ALU_AND    = 6'd9,  ALU_SH1ADD = 6'd10, ALU_SH2ADD = 6'd11,
        ALU_SH3ADD = 6'd12, ALU_CZEQZ  = 6'd13, ALU_CZNEZ  = 6'd14, ALU_ANDN   = 6'd15,
        ALU_ORN    = 6'd16, ALU_XNOR   = 6'd17, ALU_MIN    = 6'd18, ALU_MAX    = 6'd19,
        ALU_MINU   = 6'd20, ALU_MAXU   = 6'd21, ALU_SEXTB  = 6'd22, ALU_SEXTH  = 6'd23,
        ALU_ZEXTH  = 6'd24, ALU_ROL    = 6'd25, ALU_ROR    = 6'd26, ALU_REV8   = 6'd27,
        ALU_ORCB   = 6'd28, ALU_BSET   = 6'd29, ALU_BCLR   = 6'd30, ALU_BINV   = 6'd31,
        ALU_BEXT   = 6'd32, ALU_CLZ    = 6'd33, ALU_CTZ    = 6'd34, ALU_CPOP   = 6'd35;

    wire [31:0] sl_i  [0:3];
    assign sl_i[0]  = fq_i0;  assign sl_i[1]  = fq_i1;  assign sl_i[2]  = fq_i2;  assign sl_i[3] = fq_i3;

    // ---- 1. Lightweight Pre-Decode Metadata for Slots 0..2 (keeps pop_cnt/fq_v_q <= L14!) ----
    //         PLUS Only TWO Full Datapath Decoders (u0 = slot 0, u1 = u0_f ? slot 2 : slot 1 -> -280 Est.LCs, -125 LUT6!)
    wire [2:0]  d_p1f, d_must_a, d_f2h, d_f2rr_h, d_l2c_ok, d_zero, d_sys, d_mem;
    wire [3:0]  d_br, d_ld, d_ld_z0;
    wire [2:0]  d_jalr;

    genvar k;
    generate
        for (k = 0; k < 3; k = k + 1) begin : g_pre
            wire [31:0] ins = sl_i[k];
            wire [6:0]  op  = ins[6:0];
            wire [2:0]  f3  = ins[14:12];
            wire [6:0]  f7  = ins[31:25];
            wire [4:0]  w_rs1 = ins[19:15];
            wire [4:0]  w_rd  = ins[11:7];
            wire        exc   = fq_exc[k];

            wire is_lui    = !exc && (op == 7'b0110111);
            wire is_auipc  = !exc && (op == 7'b0010111);
            wire is_jal    = !exc && (op == 7'b1101111);
            wire is_jalr   = !exc && (op == 7'b1100111);
            wire is_br     = !exc && (op == 7'b1100011);
            wire is_ld     = !exc && (op == 7'b0000011);
            wire is_st     = !exc && (op == 7'b0100011);
            wire is_opimm  = !exc && (op == 7'b0010011);
            wire is_op     = !exc && (op == 7'b0110011);
            wire is_amo    = !exc && (op == 7'b0101111) && (f3 == 3'b010);
            wire is_sys_op = !exc && (op == 7'b1110011);
            wire is_fence  = !exc && (op == 7'b0001111) && (f3 == 3'b000);
            wire is_fencei = !exc && (op == 7'b0001111) && (f3 == 3'b001);
            wire is_muldiv = is_op && (f7 == 7'b0000001);

            wire is_sys;
            if (k == 0) begin : g_ps0
                wire is_csr    = is_sys_op && (f3 != 3'b000);
                wire is_mret   = is_sys_op && (ins == 32'h3020_0073);
                wire is_sret   = is_sys_op && (ins == 32'h1020_0073);
                wire is_ecall  = is_sys_op && ((ins == 32'h0000_0073) || (ins == 32'h0010_0073));
                wire is_sfence = is_sys_op && (f3 == 3'b000) && (f7 == 7'b0001001);
                assign is_sys  = is_csr || is_mret || is_sret || is_ecall || is_sfence || is_fencei || is_amo;
            end else begin : g_psn
                assign is_sys  = is_sys_op || is_fencei || is_amo;
            end

            wire is_addi_li0 = is_opimm && (f3 == 3'b000) && (w_rs1 == 5'd0) && (ins[31:20] == 12'd0);
            wire is_lui_li0  = is_lui && (ins[31:12] == 20'd0);
            wire d_nop_k     = !exc && (is_fence || (is_sys_op && !is_sys) ||
                               ((op == 7'b0101111) && !is_amo) ||
                               ((w_rd == 5'd0) && !is_br && !is_st && !is_jalr && !is_sys && !is_ld));
            wire d_li0_k     = (w_rd != 5'd0) && (is_addi_li0 || is_lui_li0);

            wire opi_needs_p0 = is_opimm && ((f3 == 3'b001) || (f3 == 3'b101));
            wire op_needs_p0  = is_op && !is_muldiv && (
                                    (f3 == 3'b001) || (f3 == 3'b101) ||
                                    (f7 == 7'b0000101) || (f7 == 7'b0000100) ||
                                    (f7 == 7'b0110000) || (f7 == 7'b0010100) ||
                                    (f7 == 7'b0100100) || (f7 == 7'b0110100) || (f7 == 7'b0000111));
            wire is_shx = is_op && (f7 == 7'b0010000) && ((f3 == 3'b010) || (f3 == 3'b100) || (f3 == 3'b110));
            wire rd_nz  = (w_rd != 5'd0);

            assign d_br[k]     = is_br;
            assign d_jalr[k]   = is_jalr;
            assign d_ld[k]     = is_ld;
            assign d_ld_z0[k]  = is_ld && (ins[31:20] == 12'd0);
            assign d_mem[k]    = is_ld || is_st;
            assign d_sys[k]    = is_sys;
            assign d_zero[k]   = exc || d_li0_k || d_nop_k;
            assign d_p1f[k]    = is_br || is_jalr || ((k == 0) && is_sys) || is_muldiv || is_auipc || (is_jal && rd_nz);
            assign d_must_a[k] = opi_needs_p0 || op_needs_p0;
            assign d_l2c_ok[k] = rd_nz && ((is_op && (f7 == 7'b0000000) && (f3 == 3'b000)) || is_shx);
            assign d_f2h[k]    = rd_nz && is_opimm && ((f3 == 3'b000) || (f3 == 3'b010) || (f3 == 3'b011) || (f3 == 3'b100) || (f3 == 3'b110) || (f3 == 3'b111));
            assign d_f2rr_h[k] = rd_nz && is_op && !is_muldiv && (f3 != 3'b001) && (f3 != 3'b101) &&
                                 ((f7 == 7'b0000000) || ((f7 == 7'b0100000) && ((f3 == 3'b000) || (f3 == 3'b100) || (f3 == 3'b110) || (f3 == 3'b111))));
        end
    endgenerate

    // Ultra-Lean Slot-3 fusion tail ONLY (F2 + L2c!)
    wire [31:0] i3   = sl_i[3];
    wire [6:0]  op3  = i3[6:0];
    assign d_br[3]    = !fq_exc[3] && (op3 == 7'b1100011);
    assign d_ld[3]    = !fq_exc[3] && (op3 == 7'b0000011);
    assign d_ld_z0[3] = d_ld[3] && (i3[31:20] == 12'd0);

    // ---- 2. Pair-Fusion Checks (k = 0..2; strictly same 4 KiB page & non-faulting!) ----
    function eq5;
        input [4:0] a, b;
        eq5 = (a == b);
    endfunction

    wire [2:0] p_f2, p_f2_swp, p_f2_rr, p_f2_rr_swp, p_f2_any, p_l2c, p_any;
    wire [2:0] pr_must_a, pr_must_b, pr_chk, pr_stop;

    generate
        for (k = 0; k < 3; k = k + 1) begin : g_pair
            // fq_seq[k] is already gated by !(pc[9:0]==10'h3FF) at F1 push -> guarantees same 4 KiB page!
            wire both_v  = fq_v[k] && fq_v[k+1] && fq_seq[k] && !fq_exc[k] && !fq_exc[k+1];
            wire [4:0] rdk  = sl_i[k][11:7];
            wire [4:0] rdn  = sl_i[k+1][11:7];
            wire [4:0] rs1n = sl_i[k+1][19:15];
            wire [4:0] rs2n = sl_i[k+1][24:20];
            wire rd_nz  = |rdk;
            wire rd_eq  = rd_nz && eq5(rdk, rdn);
            wire m_rs1  = eq5(rs1n, rdk);
            wire m_rs2  = eq5(rs2n, rdk);
            wire z_rs1  = (rs1n == 5'd0);
            wire z_rs2  = (rs2n == 5'd0);

            assign p_f2[k]        = both_v && d_f2h[k] && d_br[k+1] && (m_rs1 ^ m_rs2);
            assign p_f2_swp[k]    = m_rs2 && !m_rs1;
            assign p_f2_rr[k]     = both_v && d_f2rr_h[k] && d_br[k+1] && ((m_rs1 && z_rs2) || (m_rs2 && z_rs1));
            assign p_f2_rr_swp[k] = m_rs2 && z_rs1 && !m_rs1;
            assign p_f2_any[k]    = p_f2[k] || p_f2_rr[k];
            assign p_l2c[k]       = cfg_l2_en && both_v && d_l2c_ok[k] && d_ld_z0[k+1] && rd_eq && m_rs1;
            assign p_any[k]       = p_f2_any[k] || p_l2c[k];

            wire zero_k = !p_any[k] && d_zero[k];
            wire mem_k  = d_mem[k] || p_l2c[k];
            assign pr_must_a[k] = !zero_k && !mem_k && d_must_a[k];
            assign pr_must_b[k] = !zero_k && !mem_k && (d_p1f[k] || p_f2_any[k]);
            assign pr_chk[k]    = d_br[k] || p_f2_any[k] || d_jalr[k];
            assign pr_stop[k]   = d_sys[k] || fq_exc[k];
        end
    endgenerate

    // ---- 3. Parallel 2-Wide Bundle Control (ready at L09 -> fq_v_q <= L14!) ----
    wire u0_f = p_any[0];
    wire u1_conf_1 = pr_stop[0] || pr_stop[1] || (pr_chk[0] && pr_chk[1]) ||
                     (pr_must_a[0] && pr_must_a[1]) || (pr_must_b[0] && pr_must_b[1]);
    wire u1_conf_2 = pr_stop[0] || pr_stop[2] || (pr_chk[0] && pr_chk[2]) ||
                     (pr_must_a[0] && pr_must_a[2]) || (pr_must_b[0] && pr_must_b[2]);
    wire u1_ok_1   = fq_v[1] && !u1_conf_1;
    wire u1_ok_2   = fq_v[2] && !u1_conf_2;

    assign u0_v        = fq_v[0];
    assign u1_v        = fq_v[0] && (u0_f ? u1_ok_2 : u1_ok_1);
    assign u0_is_chk   = pr_chk[0];
    assign u0_is_stop  = pr_stop[0];
    assign u0_is_fused = u0_f;

    wire [2:0] pop_if_f0 = !fq_v[0] ? 3'd0 : (!u1_ok_1 ? 3'd1 : (p_any[1] ? 3'd3 : 3'd2));
    wire [2:0] pop_if_f1 = !fq_v[0] ? 3'd0 : (!u1_ok_2 ? 3'd2 : (p_any[2] ? 3'd4 : 3'd3));
    assign pop_cnt = u0_f ? pop_if_f1 : pop_if_f0;

    wire [3:0] bp_fqi_1 = pr_chk[0] ? fq_idx0 : (p_f2_any[1] ? fq_idx2 : fq_idx1);
    wire [3:0] bp_fqi_2 = pr_chk[0] ? (p_f2_any[0] ? fq_idx1 : fq_idx0) : (p_f2_any[2] ? fq_idx3 : fq_idx2);
    assign bp_fq_idx = u0_f ? bp_fqi_2 : bp_fqi_1;

    // ---- 4. Only TWO Full RV32IM_Zba_Zbb_Zbs_Zicond Datapath Decoders (u0 & post-mux u1 -> -280 Est.LCs, -125 LUT6!) ----
    function [1:0] f_shadd;
        input [5:0] op_i;
        begin
            case (op_i)
                ALU_SH1ADD: f_shadd = 2'd1; ALU_SH2ADD: f_shadd = 2'd2; ALU_SH3ADD: f_shadd = 2'd3;
                default:    f_shadd = 2'd0;
            endcase
        end
    endfunction

    wire [31:0] ln_ins   [0:1];
    wire [31:0] ln_nxt   [0:1];
    wire [29:0] ln_pc    [0:1];
    wire [1:0]  ln_exc, ln_f2, ln_f2_swp, ln_f2_rr, ln_f2_rr_swp, ln_l2c, ln_zero, ln_sys_pre, ln_ma_pre, ln_mb_pre;

    wire [1:0]  u1_pc_rot = fq_hrot1 + {1'b0, u0_f};
    wire [29:0] u1_pc_mux = (u1_pc_rot == 2'd0) ? fq_r1_pc :
                            (u1_pc_rot == 2'd1) ? fq_r2_pc :
                            (u1_pc_rot == 2'd2) ? fq_r3_pc : fq_r0_pc;

    assign ln_ins[0]       = sl_i[0];                      assign ln_ins[1]       = u0_f ? sl_i[2]        : sl_i[1];
    assign ln_nxt[0]       = sl_i[1];                      assign ln_nxt[1]       = u0_f ? sl_i[3]        : sl_i[2];
    assign ln_pc[0]        = fq_pc0;                       assign ln_pc[1]        = u1_pc_mux;
    assign ln_exc[0]       = fq_exc[0];                    assign ln_exc[1]       = u0_f ? fq_exc[2]      : fq_exc[1];
    assign ln_f2[0]        = p_f2[0];                      assign ln_f2[1]        = u0_f ? p_f2[2]        : p_f2[1];
    assign ln_f2_swp[0]    = p_f2_swp[0];                  assign ln_f2_swp[1]    = u0_f ? p_f2_swp[2]    : p_f2_swp[1];
    assign ln_f2_rr[0]     = p_f2_rr[0];                   assign ln_f2_rr[1]     = u0_f ? p_f2_rr[2]     : p_f2_rr[1];
    assign ln_f2_rr_swp[0] = p_f2_rr_swp[0];               assign ln_f2_rr_swp[1] = u0_f ? p_f2_rr_swp[2] : p_f2_rr_swp[1];
    assign ln_l2c[0]       = p_l2c[0];                     assign ln_l2c[1]       = u0_f ? p_l2c[2]       : p_l2c[1];
    assign ln_zero[0]      = d_zero[0];                    assign ln_zero[1]      = u0_f ? d_zero[2]      : d_zero[1];
    assign ln_sys_pre[0]   = d_sys[0];                     assign ln_sys_pre[1]   = 1'b0;
    assign ln_ma_pre[0]    = pr_must_a[0];                 assign ln_ma_pre[1]    = u0_f ? pr_must_a[2]   : pr_must_a[1];
    assign ln_mb_pre[0]    = pr_must_b[0];                 assign ln_mb_pre[1]    = u0_f ? pr_must_b[2]   : pr_must_b[1];

    wire [DECW-1:0] pk_lane [0:1];
    genvar ln;
    generate
        for (ln = 0; ln < 2; ln = ln + 1) begin : g_dec2
            wire [31:0] ins   = ln_ins[ln];
            /* verilator lint_off UNUSEDSIGNAL */
            wire [31:0] insn  = ln_nxt[ln];
            /* verilator lint_on UNUSEDSIGNAL */
            wire [6:0]  op    = ins[6:0];
            wire [2:0]  f3    = ins[14:12];
            wire [6:0]  f7    = ins[31:25];
            wire [4:0]  w_rs1 = ins[19:15];
            wire [4:0]  w_rs2 = ins[24:20];
            wire [4:0]  w_rd  = ins[11:7];
            wire        exc   = ln_exc[ln];

            wire is_lui    = !exc && (op == 7'b0110111);
            wire is_auipc  = !exc && (op == 7'b0010111);
            wire is_jal    = !exc && (op == 7'b1101111);
            wire is_jalr   = !exc && (op == 7'b1100111);
            wire is_br     = !exc && (op == 7'b1100011);
            wire is_ld     = !exc && (op == 7'b0000011);
            wire is_st     = !exc && (op == 7'b0100011);
            wire is_opimm  = !exc && (op == 7'b0010011);
            wire is_op     = !exc && (op == 7'b0110011);
            wire is_fence  = !exc && (op == 7'b0001111) && (f3 == 3'b000);
            wire is_muldiv = is_op && (f7 == 7'b0000001);
            wire is_mul    = is_muldiv && !f3[2];
            wire is_div    = is_muldiv &&  f3[2];

            wire [31:0] imm_i = {{20{ins[31]}}, ins[31:20]};
            wire [31:0] imm_s = {{20{ins[31]}}, ins[31:25], ins[11:7]};
            wire [31:0] imm_b = {{19{ins[31]}}, ins[31], ins[7], ins[30:25], ins[11:8], 1'b0};
            wire [31:0] imm_u = {ins[31:12], 12'd0};

            wire [4:0]  rs1_raw, rs2_raw, rd_raw;
            wire [2:0]  sysk_raw;
            wire [31:0] imm_raw;
            if (ln == 0) begin : g_d0_sys
                wire is_amo    = !exc && (op == 7'b0101111) && (f3 == 3'b010);
                wire is_sys_op = !exc && (op == 7'b1110011);
                wire is_fencei = !exc && (op == 7'b0001111) && (f3 == 3'b001);
                wire is_csr    = is_sys_op && (f3 != 3'b000);
                wire is_mret   = is_sys_op && (ins == 32'h3020_0073);
                wire is_sret   = is_sys_op && (ins == 32'h1020_0073);
                wire is_ecall  = is_sys_op && ((ins == 32'h0000_0073) || (ins == 32'h0010_0073));
                wire is_sfence = is_sys_op && (f3 == 3'b000) && (f7 == 7'b0001001);
                assign sysk_raw = is_csr    ? 3'd0 : is_mret   ? 3'd1 : is_ecall  ? 3'd2 :
                                  is_sfence ? 3'd3 : is_fencei ? 3'd4 : is_amo    ? 3'd5 :
                                  is_sret   ? 3'd6 : 3'd7;
                assign rs1_raw  = (exc || is_lui || is_auipc || is_jal || is_mret || is_sret || is_ecall || is_fence || is_fencei || (is_csr && f3[2])) ? 5'd0 : w_rs1;
                assign rs2_raw  = exc ? 5'd0 :
                                  (is_op || is_br || is_st || is_sfence) ? w_rs2 :
                                  (is_amo && (ins[31:27] != 5'b00010))   ? w_rs2 : 5'd0;
                assign rd_raw   = (exc || is_br || is_st || is_mret || is_sret || is_ecall || is_sfence || is_fence || is_fencei) ? 5'd0 : w_rd;
                assign imm_raw  = is_csr    ? {15'd0, w_rs1, ins[31:20]} :
                                  is_sfence ? {22'd0, w_rs2, w_rs1} :
                                  is_amo    ? {27'd0, ins[31:27]} :
                                  (is_lui || is_auipc) ? imm_u : is_st ? imm_s : is_br ? imm_b : imm_i;
            end else begin : g_d1_nosys
                assign sysk_raw = 3'd0;
                assign rs1_raw  = (exc || is_lui || is_auipc || is_jal || is_fence) ? 5'd0 : w_rs1;
                assign rs2_raw  = (!exc && (is_op || is_br || is_st)) ? w_rs2 : 5'd0;
                assign rd_raw   = (exc || is_br || is_st || is_fence) ? 5'd0 : w_rd;
                assign imm_raw  = (is_lui || is_auipc) ? imm_u : is_st ? imm_s : is_br ? imm_b : imm_i;
            end

            reg [5:0] alu_c;
            always @(*) begin
                alu_c = ALU_ADD;
                if (is_opimm) begin
                    case (f3)
                        3'b000: alu_c = ALU_ADD;  3'b010: alu_c = ALU_SLT;
                        3'b011: alu_c = ALU_SLTU; 3'b100: alu_c = ALU_XOR;
                        3'b110: alu_c = ALU_OR;   3'b111: alu_c = ALU_AND;
                        3'b001: begin
                            if (f7 == 7'b0110000)      alu_c = (w_rs2 == 5'd0) ? ALU_CLZ : (w_rs2 == 5'd1) ? ALU_CTZ : (w_rs2 == 5'd2) ? ALU_CPOP : (w_rs2 == 5'd4) ? ALU_SEXTB : ALU_SEXTH;
                            else if (f7 == 7'b0010100) alu_c = ALU_BSET;
                            else if (f7 == 7'b0100100) alu_c = ALU_BCLR;
                            else if (f7 == 7'b0110100) alu_c = ALU_BINV;
                            else                       alu_c = ALU_SLL;
                        end
                        3'b101: begin
                            if (ins[31:20] == 12'h287)      alu_c = ALU_ORCB;
                            else if (ins[31:20] == 12'h698) alu_c = ALU_REV8;
                            else if (f7 == 7'b0110000)      alu_c = ALU_ROR;
                            else if (f7 == 7'b0100100)      alu_c = ALU_BEXT;
                            else                            alu_c = ins[30] ? ALU_SRA : ALU_SRL;
                        end
                    endcase
                end else if (is_op && !is_muldiv) begin
                    if (f7 == 7'b0010000)      alu_c = (f3 == 3'b010) ? ALU_SH1ADD : (f3 == 3'b100) ? ALU_SH2ADD : ALU_SH3ADD;
                    else if (f7 == 7'b0000111) alu_c = (f3 == 3'b101) ? ALU_CZEQZ : ALU_CZNEZ;
                    else if (f7 == 7'b0000101) alu_c = (f3 == 3'b100) ? ALU_MIN : (f3 == 3'b101) ? ALU_MINU : (f3 == 3'b110) ? ALU_MAX : ALU_MAXU;
                    else if (f7 == 7'b0000100 && f3 == 3'b100) alu_c = ALU_ZEXTH;
                    else if (f7 == 7'b0110000) alu_c = (f3 == 3'b001) ? ALU_ROL : ALU_ROR;
                    else if (f7 == 7'b0010100) alu_c = ALU_BSET;
                    else if (f7 == 7'b0100100) alu_c = (f3 == 3'b001) ? ALU_BCLR : ALU_BEXT;
                    else if (f7 == 7'b0110100) alu_c = ALU_BINV;
                    else if (f7 == 7'b0100000) begin
                        case (f3)
                            3'b000: alu_c = ALU_SUB;  3'b101: alu_c = ALU_SRA;
                            3'b111: alu_c = ALU_ANDN; 3'b110: alu_c = ALU_ORN;
                            3'b100: alu_c = ALU_XNOR; default: alu_c = ALU_ADD;
                        endcase
                    end else begin
                        case (f3)
                            3'b000: alu_c = ALU_ADD;  3'b001: alu_c = ALU_SLL;
                            3'b010: alu_c = ALU_SLT;  3'b011: alu_c = ALU_SLTU;
                            3'b100: alu_c = ALU_XOR;  3'b101: alu_c = ALU_SRL;
                            3'b110: alu_c = ALU_OR;   3'b111: alu_c = ALU_AND;
                        endcase
                    end
                end
            end

            wire f_f2    = ln_f2[ln];
            wire f_f2_rr = ln_f2_rr[ln];
            wire f_f2a   = f_f2 || f_f2_rr;
            wire f_l2c   = ln_l2c[ln];
            wire f_any   = f_f2a || f_l2c;

            wire [10:0] nxt_broff = {insn[31], insn[7], insn[30:25], insn[11:9]};
            wire [1:0]  l2_sh     = f_l2c ? f_shadd(alu_c) : 2'd0;
            wire [4:0]  rs2_k     = f_f2 ? (ln_f2_swp[ln] ? insn[19:15] : insn[24:20]) : rs2_raw;
            wire [2:0]  f3_k      = (f_f2a || f_l2c) ? insn[14:12] : f3;
            wire        uimm_raw  = is_opimm || is_lui || is_auipc || is_ld || is_st || is_jalr || ln_sys_pre[ln];
            wire        uimm_k    = f_f2 ? 1'b1 : f_f2_rr ? 1'b0 : (uimm_raw || is_jal);
            wire        lui_k     = !f_any && is_lui;
            wire        auipc_k   = !f_any && is_auipc;
            wire [31:0] imm_k     = f_f2    ? {nxt_broff, 9'd0, imm_raw[11:0]} :
                                    f_f2_rr ? {nxt_broff, 21'd0} :
                                    f_l2c   ? 32'd0 : imm_raw;
            wire        ld_k      = is_ld || f_l2c;
            wire        br_k      = is_br || f_f2a;
            wire        is_addi_li0 = is_opimm && (f3 == 3'b000) && (w_rs1 == 5'd0) && (ins[31:20] == 12'd0);
            wire        is_lui_li0  = is_lui && (ins[31:12] == 20'd0);
            wire        li0_k     = !f_any && (w_rd != 5'd0) && (is_addi_li0 || is_lui_li0);
            wire        zero_k    = !f_any && ln_zero[ln];
            wire [1:0]  shadd_k   = f_l2c ? 2'd0 : f_shadd(alu_c);
            wire        chk_k     = br_k || is_jalr;
            wire        swp_k     = (f_f2 && ln_f2_swp[ln]) || (f_f2_rr && ln_f2_rr_swp[ln]);
            wire        mem_k     = ld_k || is_st;
            wire [1:0]  dst_k     = zero_k ? 2'd0 : mem_k ? 2'd3 : ln_mb_pre[ln] ? 2'd2 : 2'd1;
            wire        flex_k    = !zero_k && !mem_k && !ln_ma_pre[ln] && !ln_mb_pre[ln];

            assign pk_lane[ln] = {
                dst_k, exc, f_l2c, l2_sh, auipc_k, is_jal, f_any, swp_k,
                ln_pc[ln], rs1_raw, rs2_k, rd_raw, alu_c, f3_k, sysk_raw,
                uimm_k, lui_k, imm_k,
                ld_k, is_st, br_k, is_jalr, is_mul, is_div, ln_sys_pre[ln], chk_k, li0_k, zero_k, shadd_k, flex_k
            };
        end
    endgenerate

    assign u0_pack = pk_lane[0];
    assign u1_pack = pk_lane[1];

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_d = |{fq_seq[3], i3, ln_nxt[0], ln_nxt[1], d_ld_z0[0], d_ld};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
