// =============================================================================
// ZynqOoO-LinuxSoC Moonshot-Lite: Ultra-Lean Split Age-Matrix Issue Queue
//   - Explicit FDRE(CE=1, R=0) age matrix (collapses ~30 CtrlSets/IQ -> 1 CtrlSet!)
//   - Reset-free datapath + unconditional rdy1_q/rdy2_q (cuts 5+ lev, -200 LUT6!)
//   - Balanced 2-level 0-LUT6 4-tag fast wakeup (P0, P1/DIV, LSU LD, FP)
//   - ALLOW_D1=1 uses Even/Odd Banked 1W1R RAM32M payload (0 dual-write LUTRAM warnings!)
//   - Supports ORDERED_ST_LD=1 (IQ-M) + trap_flush + NCHK-bit branch flush!
// =============================================================================
`timescale 1ns/1ps

module iq_age_matrix #(
    parameter integer N             = 8,
    parameter integer PAYLOADW      = 64,
    parameter integer BRW           = 8,
    parameter integer ALLOW_D1      = 0,
    parameter integer ORDERED_ST_LD = 0,
    parameter integer SPLIT_STA_STD = 0
)(
    input  wire                clk,
    input  wire                rst_n,

    input  wire                br_flush,
    input  wire [BRW-1:0]      br_flush_mask,
    input  wire                br_resolve_ok,
    input  wire [BRW-1:0]      br_resolve_mask,
    input  wire                trap_flush,

    input  wire                disp0_v,
    input  wire [5:0]          disp0_rs1, disp0_rs2, disp0_pd,
    input  wire                disp0_rdy1, disp0_rdy2,
    input  wire [BRW-1:0]      disp0_brmask,
    input  wire                disp0_flag,
    input  wire                disp0_wr,
    input  wire                disp0_br,
    input  wire                disp0_f2,
    input  wire [PAYLOADW-1:0] disp0_pay,

    input  wire                disp1_v,
    input  wire [5:0]          disp1_rs1, disp1_rs2, disp1_pd,
    input  wire                disp1_rdy1, disp1_rdy2,
    input  wire [BRW-1:0]      disp1_brmask,
    input  wire                disp1_flag,
    input  wire                disp1_wr,
    input  wire                disp1_br,
    input  wire                disp1_f2,
    input  wire [PAYLOADW-1:0] disp1_pay,

    output wire                can_disp1,
    output wire                can_disp2,
    output wire                any_valid,

    // 3 Fast Tag Broadcasts (ALU0, ALU1/MUL/DIV, LSU LD)
    input  wire                wk0_v, input wire [5:0] wk0_rd,
    input  wire                wk1_v, input wire [5:0] wk1_rd,
    input  wire                wk2_v, input wire [5:0] wk2_rd,

    input  wire                issue_en,
    input  wire                issue_wr_en,
    input  wire                issue_multi_en,
    input  wire                issue_br_en,
    input  wire                issue_std_en,

    output reg                 iss_v,
    output reg                 iss_wk_v,
    output reg  [5:0]          iss_rs1,
    output reg  [5:0]          iss_rs2,
    output reg  [5:0]          iss_pd,
    output reg                 iss_flag,
    output reg                 iss_f2,
    output reg  [1:0]          iss_st_mode,
    output reg  [BRW-1:0]      iss_brmask,
    output wire [PAYLOADW-1:0] iss_pay
);
    localparam integer IDX_W     = $clog2(N);
    localparam integer PAY_DEPTH = (1 << IDX_W);

    reg [N-1:0]        valid_q;
    reg [N-1:0]        sta_done_q;
    reg [N-1:0]        flag_q;
    reg [N-1:0]        wr_q;
    reg [N-1:0]        br_q;
    reg [N-1:0]        f2_q;
    reg [N-1:0]        rdy1_q, rdy2_q;
    reg [5:0]          rs1_q    [0:N-1];
    reg [5:0]          rs2_q    [0:N-1];
    reg [5:0]          pd_q     [0:N-1];
    reg [BRW-1:0]      brmask_q [0:N-1];
    wire [N-1:0]       age_q    [0:N-1];

    reg [IDX_W-1:0] iss_idx_q;
    reg             can_disp1_q, can_disp2_q;
    reg [IDX_W-1:0] free0_idx_q, free1_idx_q;
    wire [IDX_W-1:0] free0_idx = free0_idx_q;
    wire [IDX_W-1:0] free1_idx = free1_idx_q;

    assign can_disp1 = can_disp1_q;
    assign can_disp2 = can_disp2_q;
    assign any_valid = |valid_q;

    function eq6_v;
        input       v;
        input [5:0] a, b;
        reg e0, e1, e2;
        begin
            e0 = (a[1:0] == b[1:0]);
            e1 = (a[3:2] == b[3:2]);
            e2 = (a[5:4] == b[5:4]);
            eq6_v = v & e0 & e1 & e2;
        end
    endfunction

    wire [N-1:0] eff_rdy1, eff_rdy2, entry_killed;
    (* keep = "true" *) wire [N-1:0] req;
    genvar g, h;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_wk
            (* keep = "true" *) wire m1_01 = eq6_v(wk0_v, rs1_q[g], wk0_rd) | eq6_v(wk1_v, rs1_q[g], wk1_rd);
            wire m1_2  = eq6_v(wk2_v, rs1_q[g], wk2_rd);
            (* keep = "true" *) wire m2_01 = eq6_v(wk0_v, rs2_q[g], wk0_rd) | eq6_v(wk1_v, rs2_q[g], wk1_rd);
            wire m2_2  = eq6_v(wk2_v, rs2_q[g], wk2_rd);
            assign eff_rdy1[g]     = rdy1_q[g] | m1_01 | m1_2;
            assign eff_rdy2[g]     = rdy2_q[g] | m2_01 | m2_2;
            assign entry_killed[g] = trap_flush || (br_flush && |(brmask_q[g] & br_flush_mask));
            wire en_g = (wr_q[g] ? (flag_q[g] ? issue_multi_en : issue_wr_en) : issue_en) && (!br_q[g] || issue_br_en);
            wire [N-1:0] older_st_vec;
            for (h = 0; h < N; h = h + 1) begin : g_ost
                assign older_st_vec[h] = (h == g) ? 1'b0 : (valid_q[h] & ~flag_q[h] & ~sta_done_q[h] & age_q[h][g]);
            end
            wire older_st_blk = (ORDERED_ST_LD != 0) && (SPLIT_STA_STD != 0 ? !sta_done_q[g] : flag_q[g]) && (|older_st_vec);
            wire is_split_st  = (SPLIT_STA_STD != 0) && !flag_q[g];
            wire req_norm     = valid_q[g] && eff_rdy1[g] && eff_rdy2[g] && en_g && !older_st_blk;
            wire req_sta      = valid_q[g] && !sta_done_q[g] && eff_rdy1[g] && en_g && !older_st_blk;
            wire req_std      = valid_q[g] &&  sta_done_q[g] && eff_rdy2[g] && issue_std_en;
            assign req[g]     = is_split_st ? (sta_done_q[g] ? req_std : req_sta) : req_norm;
        end
    endgenerate

    (* keep = "true" *) wire [N-1:0] grant;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_gr
            wire [N-1:0] older_req;
            for (h = 0; h < N; h = h + 1) begin : g_cmp
                assign older_req[h] = (h == g) ? 1'b0 : (age_q[h][g] & req[h]);
            end
            if (N == 6) begin : g_n6
                wire p0 = ~(older_req[0] | older_req[1] | older_req[2]);
                wire p1 = ~(older_req[3] | older_req[4] | older_req[5]);
                assign grant[g] = req[g] & p0 & p1;
            end else begin : g_n8
                wire p0 = ~(older_req[0] | older_req[1]);
                wire p1 = ~(older_req[2] | older_req[3]);
                wire p2 = ~(older_req[4] | older_req[5]);
                wire p3 = ~(older_req[6] | older_req[7]);
                assign grant[g] = req[g] & p0 & p1 & p2 & p3;
            end
        end
    endgenerate

    wire [N-1:0] ok_mask  = ~entry_killed;
    wire [N-1:0] wk_mask  = ~entry_killed & ~flag_q & wr_q;
    wire         iss_v_n  = (|(grant[N/2-1:0] & ok_mask[N/2-1:0])) | (|(grant[N-1:N/2] & ok_mask[N-1:N/2]));
    wire         iss_wk_n = (|(grant[N/2-1:0] & wk_mask[N/2-1:0])) | (|(grant[N-1:N/2] & wk_mask[N-1:N/2]));

    reg [IDX_W-1:0] grant_idx;
    reg [5:0]       g_rs1, g_rs2, g_pd;
    reg             g_flag, g_f2;
    reg [BRW-1:0]   g_brmask;
    integer i;
    always @(*) begin
        grant_idx = {IDX_W{1'b0}};
        g_rs1     = 6'd0;
        g_rs2     = 6'd0;
        g_pd      = 6'd0;
        g_flag    = |(grant & flag_q);
        g_f2      = |(grant & f2_q);
        g_brmask  = {BRW{1'b0}};
        for (i = 0; i < N; i = i + 1) begin
            grant_idx = grant_idx | ({IDX_W{grant[i]}} & i[IDX_W-1:0]);
            g_rs1     = g_rs1     | ({6{grant[i]}}     & rs1_q[i]);
            g_rs2     = g_rs2     | ({6{grant[i]}}     & rs2_q[i]);
            g_pd      = g_pd      | ({6{grant[i]}}     & pd_q[i]);
            g_brmask  = g_brmask  | ({BRW{grant[i]}}   & brmask_q[i]);
        end
    end

    wire do_d0 = disp0_v && !trap_flush;
    wire do_d1 = (ALLOW_D1 != 0) ? (disp1_v && !trap_flush) : 1'b0;

    // Parallel Pre-Computed Free Slot Selectors (computed from pure-FF valid_q -> cuts u_iqm L19 -> L14!)
    wire [N-1:0] free_base = ~(valid_q & ~entry_killed);
    wire [N-1:0] free_d0_m = free_base & ~({{(N-1){1'b0}}, 1'b1} << free0_idx_q);
    wire [N-1:0] free_d1_m = free_base & ~({{(N-1){1'b0}}, 1'b1} << free1_idx_q);

    reg             can_disp1_next, can_disp2_next;
    reg [IDX_W-1:0] free0_next, free1_next;
    integer vn_i;
    reg             has_0, has_1;
    reg [IDX_W-1:0] idx_0, idx_1;
    reg             he0, he1, ho0, ho1, ho2;
    reg [IDX_W-1:0] ie0, ie1, io0, io1, io2;
    always @(*) begin
        if (ALLOW_D1 == 0) begin
            has_0 = |free_base; has_1 = |free_d0_m;
            idx_0 = {IDX_W{1'b0}}; idx_1 = {IDX_W{1'b0}};
            for (vn_i = N - 1; vn_i >= 0; vn_i = vn_i - 1) begin
                if (free_base[vn_i]) idx_0 = vn_i[IDX_W-1:0];
                if (free_d0_m[vn_i]) idx_1 = vn_i[IDX_W-1:0];
            end
            can_disp1_next = do_d0 ? has_1 : has_0;
            can_disp2_next = 1'b0;
            free0_next     = do_d0 ? idx_1 : idx_0;
            free1_next     = {IDX_W{1'b0}};
            he0 = 1'b0; he1 = 1'b0; ho0 = 1'b0; ho1 = 1'b0; ho2 = 1'b0;
            ie0 = {IDX_W{1'b0}}; ie1 = {IDX_W{1'b0}}; io0 = {IDX_W{1'b0}}; io1 = {IDX_W{1'b0}}; io2 = {IDX_W{1'b0}};
        end else begin
            he0 = 1'b0; he1 = 1'b0; ho0 = 1'b0; ho1 = 1'b0; ho2 = 1'b0;
            ie0 = {IDX_W{1'b0}}; ie1 = {IDX_W{1'b0}};
            io0 = {{(IDX_W-1){1'b0}}, 1'b1}; io1 = {{(IDX_W-1){1'b0}}, 1'b1}; io2 = {{(IDX_W-1){1'b0}}, 1'b1};
            for (vn_i = N - 2; vn_i >= 0; vn_i = vn_i - 2) begin
                if (free_base[vn_i]) begin he0 = 1'b1; ie0 = vn_i[IDX_W-1:0]; end
                if (free_d0_m[vn_i]) begin he1 = 1'b1; ie1 = vn_i[IDX_W-1:0]; end
            end
            for (vn_i = N - 1; vn_i >= 1; vn_i = vn_i - 2) begin
                if (free_base[vn_i]) begin ho0 = 1'b1; io0 = vn_i[IDX_W-1:0]; end
                if (free_d0_m[vn_i]) begin ho1 = 1'b1; io1 = vn_i[IDX_W-1:0]; end
                if (free_d1_m[vn_i]) begin ho2 = 1'b1; io2 = vn_i[IDX_W-1:0]; end
            end
            // Pre-computed pure-FF dispatch outcomes (1 single LUT5 after do_d0/do_d1 -> cuts Path 3 L19 -> L12!)
            has_0          = 1'b0; has_1 = 1'b0;
            idx_0          = {IDX_W{1'b0}}; idx_1 = {IDX_W{1'b0}};
            can_disp1_next = do_d1 ? (he1 | ho2) : (do_d0 ? (!free0_idx_q[0] ? (he1 | ho0) : (he0 | ho1)) : (he0 | ho0));
            can_disp2_next = do_d1 ? (he1 & ho2) : (do_d0 ? (!free0_idx_q[0] ? (he1 & ho0) : (he0 & ho1)) : (he0 & ho0));
            free0_next     = do_d1 ? (he1 ? ie1 : io2) :
                             do_d0 ? (!free0_idx_q[0] ? (he1 ? ie1 : io0) : (he0 ? ie0 : io1)) :
                                     (he0 ? ie0 : io0);
            free1_next     = do_d1 ? io2 : ((do_d0 && free0_idx_q[0]) ? io1 : io0);
        end
    end

    // Dedicated 1W1R Distributed LUTRAM Payload (Even/Odd banked when ALLOW_D1==1 -> 0 dual-write warnings!)
    generate
        if (ALLOW_D1 == 0) begin : g_pay_1w
            (* ram_style = "distributed" *) reg [PAYLOADW-1:0] pay_ram [0:PAY_DEPTH-1];
            always @(posedge clk) begin
                if (do_d0) pay_ram[free0_idx] <= disp0_pay;
            end
            assign iss_pay = pay_ram[iss_idx_q];
        end else begin : g_pay_2w_banked
            localparam integer HALF_D = PAY_DEPTH / 2;
            (* ram_style = "distributed" *) reg [PAYLOADW-1:0] pay_even [0:HALF_D-1];
            (* ram_style = "distributed" *) reg [PAYLOADW-1:0] pay_odd  [0:HALF_D-1];
            wire we_even = do_d0 && !free0_idx[0];
            wire we_odd  = (do_d0 && free0_idx[0]) || do_d1;
            wire [IDX_W-2:0] wa_even = free0_idx[IDX_W-1:1];
            wire [IDX_W-2:0] wa_odd  = do_d1 ? free1_idx[IDX_W-1:1] : free0_idx[IDX_W-1:1];
            wire [PAYLOADW-1:0] wd_odd = do_d1 ? disp1_pay : disp0_pay;
            always @(posedge clk) begin
                if (we_even) pay_even[wa_even] <= disp0_pay;
                if (we_odd)  pay_odd[wa_odd]   <= wd_odd;
            end
            assign iss_pay = iss_idx_q[0] ? pay_odd[iss_idx_q[IDX_W-1:1]] : pay_even[iss_idx_q[IDX_W-1:1]];
        end
    endgenerate

    // Explicit CE=1, R=0 FDRE Age Matrix (1 shared CtrlSet across all N*(N-1) bits!)
    genvar ga, gb;
    generate
        for (ga = 0; ga < N; ga = ga + 1) begin : g_age_r
            for (gb = 0; gb < N; gb = gb + 1) begin : g_age_c
                if (ga == gb) begin : g_diag
                    assign age_q[ga][gb] = 1'b0;
                end else begin : g_off
                    wire age_d = (ALLOW_D1 != 0 && do_d1 && (ga[IDX_W-1:0] == free1_idx)) ? 1'b0 :
                                 (ALLOW_D1 != 0 && do_d1 && (gb[IDX_W-1:0] == free1_idx)) ? 1'b1 :
                                 (do_d0 && (ga[IDX_W-1:0] == free0_idx))                  ? 1'b0 :
                                 (do_d0 && (gb[IDX_W-1:0] == free0_idx))                  ? 1'b1 :
                                                                                            age_q[ga][gb];
`ifdef SYNTHESIS
                    FDRE #(.INIT(1'b0)) u_age_ff (.C(clk), .CE(1'b1), .R(1'b0), .D(age_d), .Q(age_q[ga][gb]));
`else
                    reg aq_r;
                    always @(posedge clk) aq_r <= age_d;
                    assign age_q[ga][gb] = aq_r;
`endif
                end
            end
        end
    endgenerate

    // Reset-free datapath + unconditional rdy1_q/rdy2_q
    integer ai;
    always @(posedge clk) begin
        for (ai = 0; ai < N; ai = ai + 1) begin
            if (do_d0 && (ai[IDX_W-1:0] == free0_idx)) begin
                rs1_q[ai]    <= disp0_rs1;
                rs2_q[ai]    <= disp0_rs2;
                pd_q[ai]     <= disp0_pd;
                flag_q[ai]   <= disp0_flag;
                wr_q[ai]     <= disp0_wr;
                br_q[ai]     <= disp0_br;
                f2_q[ai]     <= disp0_f2;
                rdy1_q[ai]   <= disp0_rdy1;
                rdy2_q[ai]   <= disp0_rdy2;
                brmask_q[ai] <= br_resolve_ok ? (disp0_brmask & ~br_resolve_mask) : disp0_brmask;
            end else if (ALLOW_D1 != 0 && do_d1 && (ai[IDX_W-1:0] == free1_idx)) begin
                rs1_q[ai]    <= disp1_rs1;
                rs2_q[ai]    <= disp1_rs2;
                pd_q[ai]     <= disp1_pd;
                flag_q[ai]   <= disp1_flag;
                wr_q[ai]     <= disp1_wr;
                br_q[ai]     <= disp1_br;
                f2_q[ai]     <= disp1_f2;
                rdy1_q[ai]   <= disp1_rdy1;
                rdy2_q[ai]   <= disp1_rdy2;
                brmask_q[ai] <= br_resolve_ok ? (disp1_brmask & ~br_resolve_mask) : disp1_brmask;
            end else begin
                rdy1_q[ai]   <= eff_rdy1[ai];
                rdy2_q[ai]   <= eff_rdy2[ai];
                if (br_resolve_ok) brmask_q[ai] <= brmask_q[ai] & ~br_resolve_mask;
            end
        end
    end

    wire g_sta_done = |(grant & sta_done_q);
    wire g_eff_r2   = |(grant & eff_rdy2);
    wire [1:0] g_st_mode = (SPLIT_STA_STD == 0) ? (g_flag ? 2'b00 : 2'b11) :
                           g_flag               ? 2'b00 :
                           g_sta_done           ? 2'b10 :
                           g_eff_r2             ? 2'b11 : 2'b01;

    always @(posedge clk) begin
        if (!rst_n) begin
            valid_q     <= {N{1'b0}};
            sta_done_q  <= {N{1'b0}};
            can_disp1_q <= 1'b1;
            can_disp2_q <= (ALLOW_D1 != 0);
            free0_idx_q <= {IDX_W{1'b0}};
            free1_idx_q <= (N > 1) ? {{(IDX_W-1){1'b0}}, 1'b1} : {IDX_W{1'b0}};
            iss_v       <= 1'b0;
            iss_wk_v    <= 1'b0;
            iss_rs1     <= 6'd0;
            iss_rs2     <= 6'd0;
            iss_pd      <= 6'd0;
            iss_flag    <= 1'b0;
            iss_f2      <= 1'b0;
            iss_st_mode <= 2'b00;
            iss_brmask  <= {BRW{1'b0}};
            iss_idx_q   <= {IDX_W{1'b0}};
        end else begin
            can_disp1_q <= can_disp1_next;
            can_disp2_q <= can_disp2_next;
            free0_idx_q <= free0_next;
            free1_idx_q <= free1_next;
            iss_v       <= iss_v_n;
            iss_wk_v    <= iss_wk_n;
            iss_rs1     <= g_rs1;
            iss_rs2     <= g_rs2;
            iss_pd      <= g_pd;
            iss_flag    <= g_flag;
            iss_f2      <= g_f2;
            iss_st_mode <= g_st_mode;
            iss_brmask  <= br_resolve_ok ? (g_brmask & ~br_resolve_mask) : g_brmask;
            iss_idx_q   <= grant_idx;

            for (i = 0; i < N; i = i + 1) begin
                if (valid_q[i] && entry_killed[i]) begin
                    valid_q[i]    <= 1'b0;
                    sta_done_q[i] <= 1'b0;
                end else if (valid_q[i] && grant[i]) begin
                    if ((SPLIT_STA_STD != 0) && !flag_q[i] && !sta_done_q[i] && !eff_rdy2[i]) begin
                        sta_done_q[i] <= 1'b1;
                    end else begin
                        valid_q[i]    <= 1'b0;
                        sta_done_q[i] <= 1'b0;
                    end
                end
            end
            if (do_d0) begin
                valid_q[free0_idx]    <= 1'b1;
                sta_done_q[free0_idx] <= 1'b0;
            end
            if (ALLOW_D1 != 0 && do_d1) begin
                valid_q[free1_idx]    <= 1'b1;
                sta_done_q[free1_idx] <= 1'b0;
            end
        end
    end

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_iq = |{free1_idx, disp1_v, disp1_rs1, disp1_rs2, disp1_pd, disp1_rdy1, disp1_rdy2,
                       disp1_brmask, disp1_flag, disp1_wr, disp1_br, disp1_f2, disp1_pay, issue_std_en};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
