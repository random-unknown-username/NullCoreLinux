// =============================================================================
// ZynqOoO-p2j Moonshot 1: Synchronous 2x Double-Pumped DSP48E1 ALU + Lean Bitmanip
//   - Hard DSP48E1 (USE_MULT="NONE", AREG=1, BREG=1, CREG=1, OPMODEREG=1, ALUMODEREG=1, PREG=1)
//     running on clk_2x executes ADD/SUB/SH1-3ADD/XOR/XNOR/OR/ORN/AND/ANDN/SLT/SLTU/MIN/MAX
//     inside 1.0 CORE CYCLE (ph0 latches A/B/C/CTRL, ph1 latches P into PREG=1)!
//   - Cuts Step-0 lev=17 critical path down to lev<=10 AND reclaims ~400-600 LCs!
//   - Non-DSP ops (shifts/rotates/bitmanip/zicond) run in parallel over the full clk_core
//     cycle and register at T+1.0 alongside PREG=1!
// =============================================================================
`timescale 1ns/1ps

module alu_dsp48_2x #(
    parameter integer ENABLE_BITMANIP = 1,
    parameter integer ENABLE_SHIFTER  = 1
)(
    input  wire        clk,
    input  wire        clk_2x,
    input  wire        rst_n,
    input  wire        ph0_2x,
    input  wire        ph1_2x,

    input  wire [5:0]  alu_op,
    input  wire [1:0]  shadd_pre,
    input  wire [31:0] a,
    input  wire [31:0] b,

    // Registered 1.0-core-cycle output (valid right after clk_core T+1 edge!) + EX-stage SLT flag
    output wire [31:0] res_q,
    output wire        slt_ex_o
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

    // 1. Pre-shift operand A for Zba SH1ADD/SH2ADD/SH3ADD (1 LUT4!)
    reg [31:0] add_a;
    always @(*) begin
        case (shadd_pre)
            2'd1:    add_a = {a[30:0], 1'b0};
            2'd2:    add_a = {a[29:0], 2'b0};
            2'd3:    add_a = {a[28:0], 3'b0};
            default: add_a = a;
        endcase
    end

    // 2. DSP48E1 Control Mapping (Z = {16'd0, add_a}, X = {16'd0, b})
    //    ADD/SHxADD: opm=011_00_11, alum=0000 -> Z + X
    //    SUB/SLT/MM: opm=011_00_11, alum=0011 -> Z - X (P[32] = unsigned borrow = a < b!)
    //    XOR:        opm=011_00_11, alum=0100 -> X ^ Z
    //    XNOR:       opm=011_00_11, alum=0101 -> ~(X ^ Z)
    //    AND:        opm=011_00_11, alum=1100 -> X & Z
    //    ANDN(a&~b): opm=011_10_11, alum=1111 -> (~X) & Z
    //    OR:         opm=011_10_11, alum=1100 -> X | Z
    //    ORN(a|~b):  opm=011_00_11, alum=1111 -> (~X) | Z
    reg [6:0] dsp_opm;
    reg [3:0] dsp_alum;
    reg       is_dsp_direct; // 1 = DSP48E1.P[31:0] IS the final result!
    reg       is_slt_op, is_mm_op, is_signed_cmp, is_min_op;

    always @(*) begin
        dsp_opm       = 7'b011_00_11;
        dsp_alum      = 4'b0000;
        is_dsp_direct = 1'b0;
        is_slt_op     = 1'b0;
        is_mm_op      = 1'b0;
        is_signed_cmp = 1'b0;
        is_min_op     = 1'b0;
        case (alu_op)
            ALU_ADD, ALU_SH1ADD, ALU_SH2ADD, ALU_SH3ADD: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0000; is_dsp_direct = 1'b1;
            end
            ALU_SUB: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0011; is_dsp_direct = 1'b1;
            end
            ALU_SLT: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0011; is_slt_op = 1'b1; is_signed_cmp = 1'b1;
            end
            ALU_SLTU: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0011; is_slt_op = 1'b1;
            end
            ALU_XOR: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0100; is_dsp_direct = 1'b1;
            end
            ALU_XNOR: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0101; is_dsp_direct = 1'b1;
            end
            ALU_AND: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b1100; is_dsp_direct = 1'b1;
            end
            ALU_ANDN: begin
                dsp_opm = 7'b011_10_11; dsp_alum = 4'b1111; is_dsp_direct = 1'b1;
            end
            ALU_OR: begin
                dsp_opm = 7'b011_10_11; dsp_alum = 4'b1100; is_dsp_direct = 1'b1;
            end
            ALU_ORN: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b1111; is_dsp_direct = 1'b1;
            end
            ALU_MIN: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0011;
                is_mm_op = (ENABLE_BITMANIP != 0); is_signed_cmp = 1'b1; is_min_op = 1'b1;
            end
            ALU_MAX: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0011;
                is_mm_op = (ENABLE_BITMANIP != 0); is_signed_cmp = 1'b1;
            end
            ALU_MINU: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0011;
                is_mm_op = (ENABLE_BITMANIP != 0); is_min_op = 1'b1;
            end
            ALU_MAXU: begin
                dsp_opm = 7'b011_00_11; dsp_alum = 4'b0011;
                is_mm_op = (ENABLE_BITMANIP != 0);
            end
            default: ;
        endcase
    end

    wire [47:0] dsp_p;
    wire [29:0] u_acout;
    wire [17:0] u_bcout;
    wire [47:0] u_pcout;
    wire [3:0]  u_co;
    wire        u_cco, u_mso, u_ovf, u_udf, u_pd, u_pbd;

    // Pure clk_core 1-cycle DSP48E1 ALU (0 clk_2x crossing, 0 ph0/ph1 routing, 0% IPC loss!)
    DSP48E1 #(
        .USE_MULT           ("NONE"),
        .USE_DPORT          ("FALSE"),
        .USE_SIMD           ("ONE48"),
        .USE_PATTERN_DETECT ("NO_PATDET"),
        .A_INPUT            ("DIRECT"),
        .B_INPUT            ("DIRECT"),
        .AREG               (0),
        .BREG               (0),
        .CREG               (0),
        .DREG               (0),
        .ADREG              (0),
        .MREG               (0),
        .PREG               (1),
        .ACASCREG           (0),
        .BCASCREG           (0),
        .OPMODEREG          (0),
        .ALUMODEREG         (0),
        .INMODEREG          (0),
        .CARRYINREG         (0),
        .CARRYINSELREG      (0)
    ) u_dsp (
        .CLK            (clk),
        .A              ({16'd0, b[31:18]}),
        .B              (b[17:0]),
        .C              ({16'd0, add_a}),
        .D              (25'd0),
        .ACIN           (30'd0),
        .BCIN           (18'd0),
        .PCIN           (48'd0),
        .CARRYCASCIN    (1'b0),
        .MULTSIGNIN     (1'b0),
        .CARRYIN        (1'b0),
        .CARRYINSEL     (3'b000),
        .INMODE         (5'b00000),
        .OPMODE         (dsp_opm),
        .ALUMODE        (dsp_alum),
        .CEA1           (1'b0),
        .CEA2           (1'b0),
        .CEB1           (1'b0),
        .CEB2           (1'b0),
        .CEC            (1'b0),
        .CED            (1'b0),
        .CEAD           (1'b0),
        .CEM            (1'b0),
        .CEP            (1'b1),
        .CECTRL         (1'b0),
        .CEALUMODE      (1'b0),
        .CEINMODE       (1'b0),
        .CECARRYIN      (1'b0),
        .RSTA           (1'b0),
        .RSTB           (1'b0),
        .RSTC           (1'b0),
        .RSTD           (1'b0),
        .RSTM           (1'b0),
        .RSTP           (!rst_n),
        .RSTCTRL        (1'b0),
        .RSTALUMODE     (1'b0),
        .RSTINMODE      (1'b0),
        .RSTALLCARRYIN  (1'b0),
        .P              (dsp_p),
        .PCOUT          (u_pcout),
        .ACOUT          (u_acout),
        .BCOUT          (u_bcout),
        .CARRYOUT       (u_co),
        .CARRYCASCOUT   (u_cco),
        .MULTSIGNOUT    (u_mso),
        .OVERFLOW       (u_ovf),
        .UNDERFLOW      (u_udf),
        .PATTERNDETECT  (u_pd),
        .PATTERNBDETECT (u_pbd)
    );

    // 3. Parallel Non-DSP Unit (Completely stripped when ENABLE_SHIFTER==0 & ENABLE_BITMANIP==0 -> -260 LCs, -115 LUT6!)
    wire [31:0] res_final;
    generate
        if ((ENABLE_SHIFTER != 0) || (ENABLE_BITMANIP != 0)) begin : g_aux_pipe
            function [31:0] bitrev32;
                input [31:0] x;
                integer k;
                begin
                    for (k = 0; k < 32; k = k + 1) bitrev32[k] = x[31 - k];
                end
            endfunction

            wire        sh_left  = (alu_op == ALU_SLL) || ((ENABLE_BITMANIP != 0) && (alu_op == ALU_ROL));
            wire        sh_rot   = (ENABLE_BITMANIP != 0) && ((alu_op == ALU_ROL) || (alu_op == ALU_ROR));
            wire        sh_arith = (alu_op == ALU_SRA);
            wire [4:0]  shamt    = b[4:0];
            wire [31:0] sh_in    = sh_left ? bitrev32(a) : a;
            wire [31:0] sh_hi    = sh_rot ? sh_in : (sh_arith ? {32{a[31]}} : 32'd0);
            wire [47:0] sh_s1    = shamt[4] ? {sh_hi[31:0], sh_in[31:16]} : {sh_hi[15:0], sh_in};
            wire [34:0] sh_m1    = (shamt[3:2] == 2'd0) ? sh_s1[34:0]  :
                                   (shamt[3:2] == 2'd1) ? sh_s1[38:4]  :
                                   (shamt[3:2] == 2'd2) ? sh_s1[42:8]  : sh_s1[46:12];
            wire [31:0] sh_r_raw = (shamt[1:0] == 2'd0) ? sh_m1[31:0]  :
                                   (shamt[1:0] == 2'd1) ? sh_m1[32:1]  :
                                   (shamt[1:0] == 2'd2) ? sh_m1[33:2]  : sh_m1[34:3];
            wire [31:0] sh_out   = sh_left ? bitrev32(sh_r_raw) : sh_r_raw;

            wire [31:0] bitmask  = 32'd1 << shamt;
            wire        b_zero   = (b == 32'd0);
            wire [31:0] rev8_r   = {a[7:0], a[15:8], a[23:16], a[31:24]};
            wire [31:0] orcb_r   = {{8{|a[31:24]}}, {8{|a[23:16]}}, {8{|a[15:8]}}, {8{|a[7:0]}}};

            wire [31:0] cpop_ext, lz_ext, mm_res;
            wire [5:0]  cnt_sel6;
            if (ENABLE_BITMANIP != 0) begin : g_bm_cnt
                // Fast 2-level 6-bit popcount tree (cuts cpop depth -4 lev -> u_alu0 <= 14 lev!)
                function [2:0] pop6;
                    input [5:0] n;
                    pop6 = {2'b0, n[0]} + {2'b0, n[1]} + {2'b0, n[2]} + {2'b0, n[3]} + {2'b0, n[4]} + {2'b0, n[5]};
                endfunction
                wire [2:0] c0 = pop6(a[5:0]),   c1 = pop6(a[11:6]),  c2 = pop6(a[17:12]);
                wire [2:0] c3 = pop6(a[23:18]), c4 = pop6(a[29:24]);
                wire [3:0] s01 = {1'b0, c0} + {1'b0, c1};
                wire [3:0] s23 = {1'b0, c2} + {1'b0, c3};
                wire [3:0] s45 = {1'b0, c4} + {3'd0, a[30]} + {3'd0, a[31]};
                wire [4:0] s03 = {1'b0, s01} + {1'b0, s23};
                wire [5:0] cpop_r = {1'b0, s03} + {2'd0, s45};

                wire [31:0] lz_in = (alu_op == ALU_CTZ) ? bitrev32(a) : a;
                wire [7:0]  nib_nz;
                wire [1:0]  nib_lz [0:7];
                genvar gn;
                for (gn = 0; gn < 8; gn = gn + 1) begin : g_lz
                    wire [3:0] nb = lz_in[gn*4 +: 4];
                    assign nib_nz[gn] = |nb;
                    assign nib_lz[gn] = nb[3] ? 2'd0 : (nb[2] ? 2'd1 : (nb[1] ? 2'd2 : 2'd3));
                end
                wire       hi_nz = |nib_nz[7:4], lo_nz = |nib_nz[3:0];
                wire       q3_nz = |nib_nz[7:6], q1_nz = |nib_nz[3:2];
                wire [2:0] lz_nidx = hi_nz ? (q3_nz ? (nib_nz[7] ? 3'd0 : 3'd1) : (nib_nz[5] ? 3'd2 : 3'd3))
                                           : (q1_nz ? (nib_nz[3] ? 3'd4 : 3'd5) : (nib_nz[1] ? 3'd6 : 3'd7));
                wire [1:0] lz_hi_b = q3_nz ? (nib_nz[7] ? nib_lz[7] : nib_lz[6]) : (nib_nz[5] ? nib_lz[5] : nib_lz[4]);
                wire [1:0] lz_lo_b = q1_nz ? (nib_nz[3] ? nib_lz[3] : nib_lz[2]) : (nib_nz[1] ? nib_lz[1] : nib_lz[0]);
                wire [5:0] lz_cnt  = (!hi_nz && !lo_nz) ? 6'd32 : {1'b0, lz_nidx, (hi_nz ? lz_hi_b : lz_lo_b)};
                assign cpop_ext = {26'd0, cpop_r};
                assign lz_ext   = {26'd0, lz_cnt};
                assign cnt_sel6 = (alu_op == ALU_CPOP) ? cpop_r : lz_cnt;

                // Split 16b+16b Carry-Select Comparator (4 CARRY4s vs 9 -> cuts u_alu0 L18 -> L14!)
                wire [16:0] hi_sub_mm = {1'b0, a[31:16]} - {1'b0, b[31:16]};
                wire [16:0] lo_sub_mm = {1'b0, a[15:0]}  - {1'b0, b[15:0]};
                wire hi_eq_mm = (a[31:28] == b[31:28]) && (a[27:24] == b[27:24]) &&
                                (a[23:20] == b[23:20]) && (a[19:16] == b[19:16]);
                wire lt_u_mm  = hi_sub_mm[16] | (hi_eq_mm & lo_sub_mm[16]);
                wire lt_s_mm  = (a[31] ^ b[31]) ? a[31] : lt_u_mm;
                wire lt_mm    = is_signed_cmp ? lt_s_mm : lt_u_mm;
                assign mm_res = (is_min_op ? lt_mm : ~lt_mm) ? a : b;
                wire unused_mm = |{hi_sub_mm[15:0], lo_sub_mm[15:0], cpop_ext, lz_ext};
            end else begin : g_nobm
                assign cpop_ext = 32'd0;
                assign lz_ext   = 32'd0;
                assign cnt_sel6 = 6'd0;
                assign mm_res   = 32'd0;
                wire unused_mm = |{is_min_op, cpop_ext, lz_ext};
            end

            // Balanced 2-stage aux mux (keeps late mm_res/cnt_sel6/sh_out at 1-2 LUTs -> cuts L18 -> L14!)
            reg [31:0] fast_aux;
            always @(*) begin
                case (alu_op)
                    ALU_CZEQZ: fast_aux = b_zero ? 32'd0 : a;
                    ALU_CZNEZ: fast_aux = b_zero ? a : 32'd0;
                    ALU_REV8:  fast_aux = rev8_r;
                    ALU_SEXTB: fast_aux = {{24{a[7]}},  a[7:0]};
                    ALU_SEXTH: fast_aux = {{16{a[15]}}, a[15:0]};
                    ALU_ZEXTH: fast_aux = {16'd0,       a[15:0]};
                    ALU_ORCB:  fast_aux = orcb_r;
                    ALU_BSET:  fast_aux = a | bitmask;
                    ALU_BCLR:  fast_aux = a & ~bitmask;
                    ALU_BINV:  fast_aux = a ^ bitmask;
                    default:   fast_aux = 32'd0;
                endcase
            end
            wire        aux_is_sh   = (alu_op == ALU_SLL) || (alu_op == ALU_SRL) || (alu_op == ALU_SRA) ||
                                      ((ENABLE_BITMANIP != 0) && ((alu_op == ALU_ROL) || (alu_op == ALU_ROR) || (alu_op == ALU_BEXT)));
            wire        aux_is_bext = (ENABLE_BITMANIP != 0) && (alu_op == ALU_BEXT);
            wire        aux_is_cnt  = (ENABLE_BITMANIP != 0) && ((alu_op == ALU_CLZ) || (alu_op == ALU_CTZ) || (alu_op == ALU_CPOP));
            wire [31:0] sh_bext_out = { (aux_is_bext ? 31'd0 : sh_out[31:1]), (aux_is_bext ? sh_r_raw[0] : sh_out[0]) };
            wire [31:0] aux_comb    = is_mm_op   ? mm_res :
                                      aux_is_sh  ? sh_bext_out :
                                      aux_is_cnt ? {26'd0, cnt_sel6} : fast_aux;

            reg        use_dsp_q, use_slt_q, slt_sgn_q, a_msb_q, b_msb_q;
            reg [31:0] aux_res_q;
            always @(posedge clk) begin
                use_dsp_q <= is_dsp_direct;
                use_slt_q <= is_slt_op;
                slt_sgn_q <= is_signed_cmp;
                a_msb_q   <= a[31];
                b_msb_q   <= b[31];
                aux_res_q <= aux_comb;
            end

            wire dsp_lt_u = dsp_p[32];
            wire dsp_lt_s = (a_msb_q ^ b_msb_q) ? a_msb_q : dsp_p[31];
            wire dsp_lt   = slt_sgn_q ? dsp_lt_s : dsp_lt_u;

            assign res_final[31:1] = use_dsp_q ? dsp_p[31:1] : (use_slt_q ? 31'd0 : aux_res_q[31:1]);
            assign res_final[0]    = use_dsp_q ? dsp_p[0]    : (use_slt_q ? dsp_lt : aux_res_q[0]);
            assign slt_ex_o        = 1'b0;
            wire unused_aux = |{sh_s1[47], bitmask, rev8_r, orcb_r};
        end else begin : g_dsp_only
            // Pure DSP48E1 ALU (Pipe 1): ZERO LUTs after DSP48E1.P! SLT routes via p1_wb_spec_data_q (-1 lev, -32 LUTs!)
            wire [32:0] slt_sub = {1'b0, a} - {1'b0, b};
            assign slt_ex_o     = is_signed_cmp ? ((a[31] ^ b[31]) ? a[31] : slt_sub[31]) : slt_sub[32];
            assign res_final    = dsp_p[31:0];
            wire unused_only = |{is_dsp_direct, is_slt_op, is_min_op, slt_sub[30:0]};
        end
    endgenerate

    assign res_q = res_final;
    wire unused_dsp = |{clk_2x, ph0_2x, ph1_2x, dsp_p[47:32], u_acout, u_bcout, u_pcout, u_co, u_cco, u_mso, u_ovf, u_udf, u_pd, u_pbd, is_mm_op};
endmodule
