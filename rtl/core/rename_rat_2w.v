// =============================================================================
// ZynqOoO-LinuxSoC Moonshot-Lite: Ultra-Lean 2-Wide Rename (2-Bank RAM32M RAT!)
//   - 2-Write, 6-Read 32x6b RAT in 12 x RAM32M + 31-FF explicit FDRE(CE=1) 1-bit LVT!
//       * Deletes 3.0 RAMB36E1s + rat_q/arat_q FFs -> saves ~900 Est. LCs & ~370 FFs!
//       * 2-Wide ROB Unwind handles BOTH br_mispred AND precise Sv32 trap_flush cleanly!
//   - 64-Entry Even/Odd Banked RAM32M Free List w/ exact 1-cycle restore + cm_fl_head_q
//   - Shared 3-bit Hi/Lo Pre-Decoded 3-Tag Ready Scoreboard + balanced LUT6 64:1 mux
// =============================================================================
`timescale 1ns/1ps

/* verilator lint_off DECLFILENAME */
module soc_ram32m_32x6_3r1w (
    input  wire       clk,
    input  wire       we,
    input  wire [4:0] waddr,
    input  wire [5:0] wdata,
    input  wire [4:0] raddr0, output wire [5:0] rdata0,
    input  wire [4:0] raddr1, output wire [5:0] rdata1,
    input  wire [4:0] raddr2, output wire [5:0] rdata2
);
`ifdef SYNTHESIS
    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : g_r32
            wire [1:0] dod_nc;
            wire       unused_dod = |dod_nc;
            RAM32M u_ram (
                .WCLK  (clk),
                .WE    (we),
                .ADDRA (raddr0), .DOA (rdata0[g*2 +: 2]), .DIA (wdata[g*2 +: 2]),
                .ADDRB (raddr1), .DOB (rdata1[g*2 +: 2]), .DIB (wdata[g*2 +: 2]),
                .ADDRC (raddr2), .DOC (rdata2[g*2 +: 2]), .DIC (wdata[g*2 +: 2]),
                .ADDRD (waddr),  .DOD (dod_nc),           .DID (wdata[g*2 +: 2])
            );
        end
    endgenerate
`else
    reg [5:0] mem [0:31];
    integer i;
    initial for (i = 0; i < 32; i = i + 1) mem[i] = i[5:0];
    always @(posedge clk) if (we) mem[waddr] <= wdata;
    assign rdata0 = mem[raddr0];
    assign rdata1 = mem[raddr1];
    assign rdata2 = mem[raddr2];
`endif
endmodule
/* verilator lint_on DECLFILENAME */

module rename_rat_2w #(
    parameter integer NCHK = 8,
    parameter integer CHKW = 3
)(
    input  wire            clk,
    input  wire            rst_n,

    // 2 Incoming Decoded Uops (at most 1 branch checkpoint per cycle!)
    input  wire            u0_v,
    input  wire [4:0]      u0_rs1, u0_rs2, u0_rd,
    input  wire            u0_is_li0,
    input  wire            u0_is_br,

    input  wire            u1_v,
    input  wire [4:0]      u1_rs1, u1_rs2, u1_rd,
    input  wire            u1_is_li0,
    input  wire            u1_is_br,

    input  wire            disp0_en,
    input  wire            disp1_en,
    output wire            fl_can1,
    output wire            fl_can2,
    output wire            chk_can1,
    output wire            rn_ready,

    // Renamed Physical Registers + Old Physical Regs (for ROB free-on-commit & unwind)
    output wire [5:0]      u0_ps1, u0_ps2, u0_pd, u0_old_pd,
    output wire            u0_alloc_pd,
    output wire [NCHK-1:0] u0_brmask,
    output wire [CHKW-1:0] u0_chk_id,

    output wire [5:0]      u1_ps1, u1_ps2, u1_pd, u1_old_pd,
    output wire            u1_alloc_pd,
    output wire [NCHK-1:0] u1_brmask,
    output wire [CHKW-1:0] u1_chk_id,

    // 3 Fast Wakeup Broadcasts (P0 ALU0, P1 ALU1/MUL/DIV, P2 LSU LD)
    input  wire            wk0_v, input wire [5:0] wk0_rd,
    input  wire            wk1_v, input wire [5:0] wk1_rd,
    input  wire            wk2_v, input wire [5:0] wk2_rd,
    output wire            u0_rdy1, u0_rdy2,
    output wire            u1_rdy1, u1_rdy2,

    // ROB Commit Free & Architectural Free-List Head Update Ports (up to 2/cycle)
    input  wire            cm0_v,
    input  wire            cm0_alloc_pd,
    input  wire            cm0_free_v,
    input  wire [5:0]      cm0_old_pd,
    input  wire            cm1_v,
    input  wire            cm1_alloc_pd,
    input  wire            cm1_free_v,
    input  wire [5:0]      cm1_old_pd,

    // 2-Wide ROB Unwind Inputs (uw0=tail-1 younger, uw1=tail-2 older -> uw1 wins on rd match!)
    input  wire            uw_active,
    input  wire            uw_busy_q,
    input  wire            uw0_v, input wire [4:0] uw0_rd, input wire [5:0] uw0_old_pd,
    input  wire            uw1_v, input wire [4:0] uw1_rd, input wire [5:0] uw1_old_pd,

    // Branch Resolution, Checkpoint Restore & Precise Trap/Replay Flush
    input  wire            br_resolve_ok,
    input  wire [CHKW-1:0] br_resolve_id,
    input  wire            br_mispred,
    input  wire [CHKW-1:0] br_mispred_id,
    input  wire            trap_flush
);
    // ---- 32-Cycle Warm-Reset Auto-Init for RAT Bank 0 & Even/Odd Free List ----
    reg       init_done_q;
    reg [4:0] init_cnt_q;
    reg       fl_refill_q;

    // ---- 2-Write, 6-Read 32x6b RAM32M RAT (12 x RAM32M) + 31-FF 1-Bit FDRE(CE=1) LVT ----
    // Both forward rename (u1 younger than u0) AND backward unwind (uw1 older than uw0)
    // give write priority to Port 1 (rw1) over Port 0 (rw0)!
    wire       rw0_we = !init_done_q ? 1'b1 :
                        uw_active    ? (uw0_v && (uw0_rd != 5'd0)) :
                                       (disp0_en && (u0_rd != 5'd0));
    wire [4:0] rw0_ra = !init_done_q ? init_cnt_q         : (uw_active ? uw0_rd     : u0_rd);
    wire [5:0] rw0_pd = !init_done_q ? {1'b0, init_cnt_q} : (uw_active ? uw0_old_pd : u0_pd);

    wire       rw1_we = init_done_q && (uw_active ? (uw1_v && (uw1_rd != 5'd0))
                                                  : (disp1_en && (u1_rd != 5'd0)));
    wire [4:0] rw1_ra = uw_active ? uw1_rd     : u1_rd;
    wire [5:0] rw1_pd = uw_active ? uw1_old_pd : u1_pd;

    // Explicit CE=1, R=!rst_n FDRE LVT (31 FFs, 1 shared CtrlSet!)
    wire [31:0] lvt_q;
    assign lvt_q[0] = 1'b0;
    genvar gl;
    generate
        for (gl = 1; gl < 32; gl = gl + 1) begin : g_lvt
            wire h1 = rw1_we && (rw1_ra == gl[4:0]);
            wire h0 = rw0_we && (rw0_ra == gl[4:0]);
            wire lvt_d = h1 ? 1'b1 : (h0 ? 1'b0 : lvt_q[gl]);
`ifdef SYNTHESIS
            FDRE #(.INIT(1'b0)) u_lvt (.C(clk), .CE(1'b1), .R(!rst_n), .D(lvt_d), .Q(lvt_q[gl]));
`else
            reg lq_r;
            always @(posedge clk) if (!rst_n) lq_r <= 1'b0; else lq_r <= lvt_d;
            assign lvt_q[gl] = lq_r;
`endif
        end
    endgenerate

    wire [4:0] rp [0:5];
    assign rp[0] = u0_rs1; assign rp[1] = u0_rs2; assign rp[2] = u0_rd;
    assign rp[3] = u1_rs1; assign rp[4] = u1_rs2; assign rp[5] = u1_rd;

    wire [5:0] b0_r [0:5], b1_r [0:5];
    (* keep = "true" *) wire [5:0] rat_rd [0:5];
    genvar gg, gm_l;
    generate
        for (gg = 0; gg < 2; gg = gg + 1) begin : g_rat_grp
            soc_ram32m_32x6_3r1w u_b0 (
                .clk(clk), .we(rw0_we), .waddr(rw0_ra), .wdata(rw0_pd),
                .raddr0(rp[gg*3+0]), .rdata0(b0_r[gg*3+0]),
                .raddr1(rp[gg*3+1]), .rdata1(b0_r[gg*3+1]),
                .raddr2(rp[gg*3+2]), .rdata2(b0_r[gg*3+2])
            );
            soc_ram32m_32x6_3r1w u_b1 (
                .clk(clk), .we(rw1_we), .waddr(rw1_ra), .wdata(rw1_pd),
                .raddr0(rp[gg*3+0]), .rdata0(b1_r[gg*3+0]),
                .raddr1(rp[gg*3+1]), .rdata1(b1_r[gg*3+1]),
                .raddr2(rp[gg*3+2]), .rdata2(b1_r[gg*3+2])
            );
        end
        for (gg = 0; gg < 6; gg = gg + 1) begin : g_rat_mux
            wire [4:0] rs = rp[gg];
            wire [7:0] l1;
            wire [1:0] l2;
            for (gm_l = 0; gm_l < 8; gm_l = gm_l + 1) begin : g_ll1
                assign l1[gm_l] = lvt_q[{gm_l[2:0], rs[1:0]}];
            end
            for (gm_l = 0; gm_l < 2; gm_l = gm_l + 1) begin : g_ll2
`ifdef SYNTHESIS
                LUT6 #(.INIT(64'hFF00_F0F0_CCCC_AAAA)) u_rl2 (
                    .I0(l1[gm_l*4+0]), .I1(l1[gm_l*4+1]),
                    .I2(l1[gm_l*4+2]), .I3(l1[gm_l*4+3]),
                    .I4(rs[2]), .I5(rs[3]), .O(l2[gm_l])
                );
`else
                assign l2[gm_l] = l1[{gm_l[0], rs[3:2]}];
`endif
            end
            wire sel = rs[4] ? l2[1] : l2[0];
            assign rat_rd[gg] = sel ? b1_r[gg] : b0_r[gg];
        end
    endgenerate

    // ---- 64-Entry Even/Odd Banked LUTRAM Free List + Checkpoints ----
    (* ram_style = "distributed" *) reg [5:0] fl_even [0:31];
    (* ram_style = "distributed" *) reg [5:0] fl_odd  [0:31];
    (* ram_style = "distributed" *) reg [6:0] chk_flh_q [0:NCHK-1];
    wire [NCHK-1:0] chk_mask_q [0:NCHK-1];
    reg  [NCHK-1:0] active_chk_q;
    reg  [6:0]      fl_head_q, fl_tail_q, cm_fl_head_q;
    reg  [5:0]      fl_head0_q, fl_head1_q;

    wire [4:0] fl_row0  = fl_head_q[5:1];
    wire [4:0] fl_row1  = fl_head_q[5:1] + 5'd1;
    wire [4:0] fl_row2  = fl_head_q[5:1] + 5'd2;
    wire [4:0] fl_e0_ra = fl_head_q[0] ? fl_row1 : fl_row0;
    wire [4:0] fl_e1_ra = fl_head_q[0] ? fl_row2 : fl_row1;
    wire [4:0] fl_o0_ra = fl_row0;
    wire [4:0] fl_o1_ra = fl_row1;
    wire [5:0] fl_e0_d  = fl_even[fl_e0_ra];
    wire [5:0] fl_e1_d  = fl_even[fl_e1_ra];
    wire [5:0] fl_o0_d  = fl_odd[fl_o0_ra];
    wire [5:0] fl_o1_d  = fl_odd[fl_o1_ra];
    wire [5:0] fl_p0    = fl_head_q[0] ? fl_o0_d : fl_e0_d;
    wire [5:0] fl_p1    = fl_head_q[0] ? fl_e0_d : fl_o0_d;
    wire [5:0] fl_p2    = fl_head_q[0] ? fl_o1_d : fl_e1_d;
    wire [5:0] fl_p3    = fl_head_q[0] ? fl_e1_d : fl_o1_d;

    wire need_p0_cand = u0_v && (u0_rd != 5'd0) && !u0_is_li0;
    wire need_p1_cand = u1_v && (u1_rd != 5'd0) && !u1_is_li0;
    wire need_p0      = disp0_en && (u0_rd != 5'd0) && !u0_is_li0;
    wire need_p1      = disp1_en && (u1_rd != 5'd0) && !u1_is_li0;
    wire [1:0] need_p_cnt = {1'b0, need_p0} + {1'b0, need_p1};

    wire [5:0] fl_head0_n = fl_refill_q ? fl_p0 :
                            (need_p_cnt == 2'd0) ? fl_head0_q :
                            (need_p_cnt == 2'd1) ? fl_head1_q : fl_p2;
    wire [5:0] fl_head1_n = fl_refill_q ? fl_p1 :
                            (need_p_cnt == 2'd0) ? fl_head1_q :
                            (need_p_cnt == 2'd1) ? fl_p2      : fl_p3;

    wire fl_init_we = !init_done_q && !init_cnt_q[4];
    wire fl_even_cm_we = init_done_q && (
        (cm0_free_v && !fl_tail_q[0]) ||
        (cm0_free_v && cm1_free_v && fl_tail_q[0]) ||
        (!cm0_free_v && cm1_free_v && !fl_tail_q[0])
    );
    wire [4:0] fl_even_wa = fl_init_we ? {1'b0, init_cnt_q[3:0]} :
                            (cm0_free_v && fl_tail_q[0]) ? (fl_tail_q[5:1] + 5'd1) : fl_tail_q[5:1];
    wire [5:0] fl_even_wd = fl_init_we ? (6'd32 + {1'b0, init_cnt_q[3:0], 1'b0}) :
                            (cm0_free_v && !fl_tail_q[0]) ? cm0_old_pd : cm1_old_pd;

    wire fl_odd_cm_we = init_done_q && (
        (cm0_free_v && fl_tail_q[0]) ||
        (cm0_free_v && cm1_free_v && !fl_tail_q[0]) ||
        (!cm0_free_v && cm1_free_v && fl_tail_q[0])
    );
    wire [4:0] fl_odd_wa = fl_init_we ? {1'b0, init_cnt_q[3:0]} : fl_tail_q[5:1];
    wire [5:0] fl_odd_wd = fl_init_we ? (6'd32 + {1'b0, init_cnt_q[3:0], 1'b1}) :
                           (cm0_free_v && fl_tail_q[0]) ? cm0_old_pd : cm1_old_pd;

    always @(posedge clk) begin
        if (fl_init_we || fl_even_cm_we) fl_even[fl_even_wa] <= fl_even_wd;
        if (fl_init_we || fl_odd_cm_we)  fl_odd[fl_odd_wa]   <= fl_odd_wd;
    end

    // ---- 64-Bit Global Ready Scoreboard + Shared 3-Tag Pre-Decode ----
    reg [63:0]      prf_rdy_q;
    reg [CHKW-1:0]  free_c0_q;
    (* keep = "true" *) reg [CHKW-1:0] free_c0_ext_q;
    reg             has_c0_q;

    wire need_c0_cand = u0_v && u0_is_br;
    wire need_c0      = disp0_en && u0_is_br;
    wire need_c1      = disp1_en && u1_is_br && !need_c0;
    wire need_any_c   = need_c0 || need_c1;

    reg fl_can1_q, fl_can2_q;
    assign rn_ready = init_done_q && !fl_refill_q && !uw_busy_q;
    assign fl_can1  = fl_can1_q;
    assign fl_can2  = fl_can2_q;
    assign chk_can1 = init_done_q && has_c0_q;

    wire [5:0] alloc_p0 = fl_head0_q;
    wire [5:0] alloc_p1 = need_p0_cand ? fl_head1_q : fl_head0_q;

    // RAT x0 is always 6'd0 -> zero rs==0 muxes!
    wire [NCHK-1:0] chk_bit_c0    = ({{(NCHK-1){1'b0}}, 1'b1} << free_c0_q);
    wire [NCHK-1:0] mask_after_u0 = need_c0_cand ? (active_chk_q | chk_bit_c0) : active_chk_q;
    wire u0_wr_cand = u0_v && (u0_rd != 5'd0);

    assign u0_ps1      = rat_rd[0];
    assign u0_ps2      = rat_rd[1];
    assign u0_alloc_pd = need_p0_cand;
    assign u0_pd       = (u0_rd == 5'd0 || u0_is_li0) ? 6'd0 : alloc_p0;
    assign u0_old_pd   = rat_rd[2];
    assign u0_chk_id   = free_c0_ext_q;
    assign u0_brmask   = active_chk_q;

    wire u1_raw1 = u0_wr_cand && (u1_rs1 == u0_rd);
    wire u1_raw2 = u0_wr_cand && (u1_rs2 == u0_rd);
    assign u1_ps1      = u1_raw1 ? u0_pd : rat_rd[3];
    assign u1_ps2      = u1_raw2 ? u0_pd : rat_rd[4];
    assign u1_alloc_pd = need_p1_cand;
    assign u1_pd       = (u1_rd == 5'd0 || u1_is_li0) ? 6'd0 : alloc_p1;
    assign u1_old_pd   = (u0_wr_cand && (u1_rd == u0_rd)) ? u0_pd : rat_rd[5];
    assign u1_chk_id   = free_c0_ext_q;
    assign u1_brmask   = mask_after_u0;

    // Shared 3-bit Hi/Lo Pre-Decoded 3-Tag Ready Scoreboard (LOCAL to prf_rdy_q FFs inside u_rn!)
    wire [7:0] w0_l = 8'd1 << wk0_rd[2:0]; wire [7:0] w0_h = wk0_v ? (8'd1 << wk0_rd[5:3]) : 8'd0;
    wire [7:0] w1_l = 8'd1 << wk1_rd[2:0]; wire [7:0] w1_h = wk1_v ? (8'd1 << wk1_rd[5:3]) : 8'd0;
    wire [7:0] w2_l = 8'd1 << wk2_rd[2:0]; wire [7:0] w2_h = wk2_v ? (8'd1 << wk2_rd[5:3]) : 8'd0;
    wire [63:0] rdy_eff;
    genvar gj;
    generate
        for (gj = 0; gj < 64; gj = gj + 1) begin : g_reff
            if (gj == 0) begin : g_r0
                assign rdy_eff[0] = 1'b1;
            end else begin : g_rj
                wire ra;
`ifdef SYNTHESIS
                LUT5 #(.INIT(32'hFFEA_EAEA)) u_ra_l5 (
                    .I0(prf_rdy_q[gj]), .I1(w0_l[gj[2:0]]), .I2(w0_h[gj[5:3]]),
                    .I3(w1_l[gj[2:0]]), .I4(w1_h[gj[5:3]]), .O(ra)
                );
`else
                assign ra = prf_rdy_q[gj] | (w0_l[gj[2:0]] & w0_h[gj[5:3]]) | (w1_l[gj[2:0]] & w1_h[gj[5:3]]);
`endif
                assign rdy_eff[gj] = ra | (w2_l[gj[2:0]] & w2_h[gj[5:3]]);
            end
        end
    endgenerate

    // Decoupled 64:1 Pure-FF prf_rdy_q Lookup IN PARALLEL with Direct 6-Bit Wakeup Bypass!
    // Severs ld_wb_pd -> rdy_eff[0..63] -> 64:1 mux -> u_iqb.rdy2_q (20.7ns -> ~7ns, 0 IPC loss!)
    wire [5:0] rdy_sel [0:3];
    assign rdy_sel[0] = rat_rd[0]; assign rdy_sel[1] = rat_rd[1];
    assign rdy_sel[2] = rat_rd[3]; assign rdy_sel[3] = rat_rd[4];
    (* keep = "true" *) wire [3:0] rdy_lu_ff;
    wire [3:0] rdy_lu;
    genvar gm, mi;
    generate
        for (gm = 0; gm < 4; gm = gm + 1) begin : g_m64
            wire [5:0]  s  = rdy_sel[gm];
            wire [15:0] l1;
            (* keep = "true" *) wire [3:0] l2;
            for (mi = 0; mi < 16; mi = mi + 1) begin : g_l1
                assign l1[mi] = prf_rdy_q[{mi[3:0], s[1:0]}];
            end
            for (mi = 0; mi < 4; mi = mi + 1) begin : g_l2
                assign l2[mi] = l1[{mi[1:0], s[3:2]}];
            end
            assign rdy_lu_ff[gm] = l2[s[5:4]];

            wire w0_lo, w0_hi, w1_lo, w1_hi, w2_lo, w2_hi, w01_eq;
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_w0l (.I0(s[0]), .I1(wk0_rd[0]), .I2(s[1]), .I3(wk0_rd[1]), .I4(s[2]), .I5(wk0_rd[2]), .O(w0_lo));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_w0h (.I0(s[3]), .I1(wk0_rd[3]), .I2(s[4]), .I3(wk0_rd[4]), .I4(s[5]), .I5(wk0_rd[5]), .O(w0_hi));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_w1l (.I0(s[0]), .I1(wk1_rd[0]), .I2(s[1]), .I3(wk1_rd[1]), .I4(s[2]), .I5(wk1_rd[2]), .O(w1_lo));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_w1h (.I0(s[3]), .I1(wk1_rd[3]), .I2(s[4]), .I3(wk1_rd[4]), .I4(s[5]), .I5(wk1_rd[5]), .O(w1_hi));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_w2l (.I0(s[0]), .I1(wk2_rd[0]), .I2(s[1]), .I3(wk2_rd[1]), .I4(s[2]), .I5(wk2_rd[2]), .O(w2_lo));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_w2h (.I0(s[3]), .I1(wk2_rd[3]), .I2(s[4]), .I3(wk2_rd[4]), .I4(s[5]), .I5(wk2_rd[5]), .O(w2_hi));
            LUT6 #(.INIT(64'hFF80_8080_8080_8080)) u_w01e (.I0(wk0_v), .I1(w0_lo), .I2(w0_hi), .I3(wk1_v), .I4(w1_lo), .I5(w1_hi), .O(w01_eq));
            LUT5 #(.INIT(32'hFEEE_EEEE))           u_rlu  (.I0(rdy_lu_ff[gm]), .I1(w01_eq), .I2(wk2_v), .I3(w2_lo), .I4(w2_hi), .O(rdy_lu[gm]));
`else
            assign w0_lo = (s[2:0] == wk0_rd[2:0]); assign w0_hi = (s[5:3] == wk0_rd[5:3]);
            assign w1_lo = (s[2:0] == wk1_rd[2:0]); assign w1_hi = (s[5:3] == wk1_rd[5:3]);
            assign w2_lo = (s[2:0] == wk2_rd[2:0]); assign w2_hi = (s[5:3] == wk2_rd[5:3]);
            assign w01_eq = (wk0_v & w0_lo & w0_hi) | (wk1_v & w1_lo & w1_hi);
            assign rdy_lu[gm] = rdy_lu_ff[gm] | w01_eq | (wk2_v & w2_lo & w2_hi);
`endif
        end
    endgenerate

    assign u0_rdy1 = rdy_lu[0];
    assign u0_rdy2 = rdy_lu[1];
    assign u1_rdy1 = u1_raw1 ? !need_p0_cand : rdy_lu[2];
    assign u1_rdy2 = u1_raw2 ? !need_p0_cand : rdy_lu[3];

    // Pre-decoded 2-port prefix alloc clear mask (allocated regs are ALWAYS prefix of fl_head0/1_q!)
    wire [7:0] a0_l = 8'd1 << fl_head0_q[2:0], a0_h = (need_p_cnt >= 2'd1) ? (8'd1 << fl_head0_q[5:3]) : 8'd0;
    wire [7:0] a1_l = 8'd1 << fl_head1_q[2:0], a1_h = (need_p_cnt == 2'd2) ? (8'd1 << fl_head1_q[5:3]) : 8'd0;
    wire [63:0] alloc_clr_mask;
    genvar ga_c;
    generate
        for (ga_c = 0; ga_c < 64; ga_c = ga_c + 1) begin : g_aclr
            assign alloc_clr_mask[ga_c] = (a0_l[ga_c[2:0]] & a0_h[ga_c[5:3]]) |
                                          (a1_l[ga_c[2:0]] & a1_h[ga_c[5:3]]);
        end
    endgenerate

    // ---- Checkpoint Active Mask & Shared-CE FDRE chk_mask_q (1 CtrlSet!) ----
    wire [NCHK-1:0] clear_ok_mask = br_resolve_ok ? ({{(NCHK-1){1'b0}}, 1'b1} << br_resolve_id) : {NCHK{1'b0}};
    wire [NCHK-1:0] active_chk_next = (!init_done_q || trap_flush) ? {NCHK{1'b0}} :
                                      br_mispred   ? (chk_mask_q[br_mispred_id] & ~clear_ok_mask) :
                                      disp0_en     ? ((need_any_c ? (active_chk_q | chk_bit_c0) : active_chk_q) & ~clear_ok_mask) :
                                      br_resolve_ok ? (active_chk_q & ~clear_ok_mask) : active_chk_q;
    wire [NCHK-1:0] free_chk_next = ~active_chk_next;
    reg  [CHKW-1:0] free_c0_next;
    reg             has_c0_next;
    integer k;
    always @(*) begin
        has_c0_next = 1'b0; free_c0_next = {CHKW{1'b0}};
        for (k = NCHK - 1; k >= 0; k = k - 1) if (free_chk_next[k]) begin has_c0_next = 1'b1; free_c0_next = k[CHKW-1:0]; end
    end

    wire chk_fl_we = init_done_q && !br_mispred && !trap_flush && need_any_c;
    always @(posedge clk) begin
        if (chk_fl_we)
            chk_flh_q[free_c0_q] <= fl_head_q + (need_c0 ? {6'd0, need_p0} : {5'd0, need_p_cnt});
    end

    wire chkm_ce = !rst_n || (init_done_q && !trap_flush && !br_mispred && (br_resolve_ok || (disp0_en && need_any_c)));
    genvar gc;
`ifdef SYNTHESIS
    genvar gb;
`endif
    generate
        for (gc = 0; gc < NCHK; gc = gc + 1) begin : g_chkm_ff
            wire [NCHK-1:0] chkm_d = (disp0_en && need_any_c && (free_c0_q == gc[CHKW-1:0]))
                                     ? (active_chk_q & ~clear_ok_mask)
                                     : (br_resolve_ok ? (chk_mask_q[gc] & ~clear_ok_mask) : chk_mask_q[gc]);
`ifdef SYNTHESIS
            for (gb = 0; gb < NCHK; gb = gb + 1) begin : g_cb
                FDRE #(.INIT(1'b0)) u_cm (.C(clk), .CE(chkm_ce), .R(!rst_n), .D(chkm_d[gb]), .Q(chk_mask_q[gc][gb]));
            end
`else
            reg [NCHK-1:0] chkm_r;
            always @(posedge clk) begin
                if (!rst_n)       chkm_r <= {NCHK{1'b0}};
                else if (chkm_ce) chkm_r <= chkm_d;
            end
            assign chk_mask_q[gc] = chkm_r;
`endif
        end
    endgenerate

    wire [6:0] fl_head_next = trap_flush ? cm_fl_head_q :
                              br_mispred ? chk_flh_q[br_mispred_id] :
                              disp0_en   ? (fl_head_q + {5'd0, need_p_cnt}) : fl_head_q;
    wire [6:0] fl_tail_next = fl_tail_q + {6'd0, cm0_free_v} + {6'd0, cm1_free_v};
    // Pure-FF free-list availability (severs disp0_en/fe_redirect -> fl_can1/2_q, cuts L24 -> L04!)
    wire [6:0] fl_avail_now = fl_tail_q - fl_head_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            init_done_q   <= 1'b0;
            init_cnt_q    <= 5'd0;
            fl_refill_q   <= 1'b0;
            fl_head_q     <= 7'd0;
            cm_fl_head_q  <= 7'd0;
            fl_tail_q     <= 7'd32;
            fl_head0_q    <= 6'd32;
            fl_head1_q    <= 6'd33;
            fl_can1_q     <= 1'b0;
            fl_can2_q     <= 1'b0;
            active_chk_q  <= {NCHK{1'b0}};
            free_c0_q     <= {CHKW{1'b0}};
            free_c0_ext_q <= {CHKW{1'b0}};
            has_c0_q      <= 1'b1;
            prf_rdy_q     <= 64'hFFFF_FFFF_FFFF_FFFF;
        end else if (!init_done_q) begin
            free_c0_q     <= {CHKW{1'b0}};
            free_c0_ext_q <= {CHKW{1'b0}};
            has_c0_q      <= 1'b1;
            fl_can1_q     <= (init_cnt_q == 5'd31);
            fl_can2_q     <= (init_cnt_q == 5'd31);
            fl_head0_q    <= 6'd32;
            fl_head1_q    <= 6'd33;
            if (init_cnt_q == 5'd31) begin
                init_done_q <= 1'b1;
                fl_refill_q <= 1'b1;
            end else begin
                init_cnt_q  <= init_cnt_q + 5'd1;
            end
        end else begin
            active_chk_q  <= active_chk_next;
            free_c0_q     <= free_c0_next;
            free_c0_ext_q <= free_c0_next;
            has_c0_q      <= has_c0_next;

            fl_refill_q   <= br_mispred || trap_flush;
            fl_head_q     <= fl_head_next;
            fl_tail_q     <= fl_tail_next;
            fl_head0_q    <= fl_head0_n;
            fl_head1_q    <= fl_head1_n;
            fl_can1_q     <= (fl_avail_now >= 7'd5);
            fl_can2_q     <= (fl_avail_now >= 7'd6);

            cm_fl_head_q  <= cm_fl_head_q + {6'd0, (cm0_v && cm0_alloc_pd)} + {6'd0, (cm1_v && cm1_alloc_pd)};

            if (trap_flush)
                prf_rdy_q <= 64'hFFFF_FFFF_FFFF_FFFF;
            else
                prf_rdy_q <= (rdy_eff & ~alloc_clr_mask) | 64'd1;
        end
    end

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_rn = |prf_rdy_q[0];
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
