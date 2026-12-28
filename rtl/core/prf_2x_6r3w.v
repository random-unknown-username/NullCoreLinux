// =============================================================================
// ZynqOoO-LinuxSoC Moonshot-Lite: Ultra-Lean 2x Double-Pumped 64x32 6R3W BRAM PRF
//   - 12 x RAMB18E1 SDP (6.0 BRAM36eq, DOA_REG=1, DOB_REG=1, EN_const1=0) on clk_2x!
//   - CRITICAL REAL-SILICON RULE: .REGCEB(ph1_2x) wired on EVERY 36b SDP RAMB18E1!
//   - True 3-Write (w0=P0, w1=P1, w3=LSU LD) & 3-Forward -> compact 2-LUT bypass!
//     * Bank 0: w0@ph0, w3@ph1 | Bank 1: w1@ph0 ONLY (0 write mux on Bank 1!)
//     * 3:1 t1_mux (1 LUT5/bit) + 3:1 base_v (1 LUT5/bit) + 4:1 op_arr (1 LUT6/bit)
//     * Cuts ~350-450 Est. LCs vs 4W version while keeping 2-LUT EX bypass depth!
// =============================================================================
`timescale 1ns/1ps

module prf_2x_6r3w (
    input  wire        clk,
    input  wire        clk_2x,
    input  wire        rst_n,
    input  wire        rst_2x_n,
    input  wire        ph0_2x,
    input  wire        ph1_2x,

    input  wire [5:0]  raddr0, raddr1,
    input  wire [5:0]  raddr2, raddr3,
    input  wire [5:0]  raddr4, raddr5,

    // 3 Collision-Free Pure-FF Write Ports (w0=P0, w1=P1, w3=LSU LD)
    input  wire        w0_v, input wire [5:0] w0_rd, input wire [31:0] w0_data,
    input  wire        w1_v, input wire [5:0] w1_rd, input wire [31:0] w1_data,
    input  wire        w3_v, input wire [5:0] w3_rd, input wire [31:0] w3_data,

    // 3 Live EX / M1 Forwarding Tags (ALL bypass data arrives from pure clk_core FFs next cycle!)
    input  wire        fwd_a0_v, input wire [5:0] fwd_a0_rd,
    input  wire        fwd_a1_v, input wire [5:0] fwd_a1_rd,
    input  wire        fwd_ld_v, input wire [5:0] fwd_ld_rd,

    output wire [31:0] op0, op1, op2, op3, op4, op5
);
    wire [5:0] ra [0:5];
    assign ra[0] = raddr0; assign ra[1] = raddr1;
    assign ra[2] = raddr2; assign ra[3] = raddr3;
    assign ra[4] = raddr4; assign ra[5] = raddr5;

    // 64 x 1-bit Explicit FDRE(CE=1, R=!rst_n) Live Value Table (0=Bank0, 1=Bank1 -> 1 CtrlSet!)
    wire [63:0] lvt_q;
    genvar gl;
    generate
        for (gl = 0; gl < 64; gl = gl + 1) begin : g_lvt
            if (gl == 0) begin : g_lvt0
                assign lvt_q[0] = 1'b0;
            end else begin : g_lvti
                wire set1  = w1_v && (w1_rd == gl[5:0]);
                wire set0  = (w0_v && (w0_rd == gl[5:0])) || (w3_v && (w3_rd == gl[5:0]));
                wire lvt_d = set1 ? 1'b1 : (set0 ? 1'b0 : lvt_q[gl]);
`ifdef SYNTHESIS
                FDRE #(.INIT(1'b0)) u_lvt_ff (.C(clk), .CE(1'b1), .R(!rst_n), .D(lvt_d), .Q(lvt_q[gl]));
`else
                reg lq_r;
                always @(posedge clk) if (!rst_n) lq_r <= 1'b0; else lq_r <= lvt_d;
                assign lvt_q[gl] = lq_r;
`endif
            end
        end
    endgenerate

    // Double-pumped BRAM write ports (Bank 0: w0@ph0, w3=ld@ph1; Bank 1: w1@ph0 ONLY!)
    wire        b0_we = rst_2x_n && ((ph0_2x && w0_v && (w0_rd != 6'd0)) || (ph1_2x && w3_v && (w3_rd != 6'd0)));
    wire [5:0]  b0_wa = ph0_2x ? w0_rd   : w3_rd;
    wire [31:0] b0_wd = ph0_2x ? w0_data : w3_data;

    wire        b1_we = rst_2x_n && ph0_2x && w1_v && (w1_rd != 6'd0);
    wire        rd_en_ph0 = rst_2x_n && ph0_2x;

    wire [31:0] b0_do [0:5];
    wire [31:0] b1_do [0:5];

    genvar gp;
    generate
        for (gp = 0; gp < 6; gp = gp + 1) begin : g_prf
            wire [1:0] u_pa0, u_pb0, u_pa1, u_pb1;
            /* verilator lint_off UNUSEDSIGNAL */
            wire       unused_p = |{u_pa0, u_pb0, u_pa1, u_pb1};
            /* verilator lint_on UNUSEDSIGNAL */

            RAMB18E1 #(
                .RAM_MODE("SDP"), .READ_WIDTH_A(36), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(36),
                .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
            ) u_b0 (
                .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
                .ENARDEN(rd_en_ph0), .ENBWREN(b0_we),
                .REGCEAREGCE(ph1_2x), .REGCEB(ph1_2x),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR({3'b000, ra[gp], 5'b00000}), .ADDRBWRADDR({3'b000, b0_wa, 5'b00000}),
                .DIADI(b0_wd[15:0]), .DIPADIP(2'b00), .DIBDI(b0_wd[31:16]), .DIPBDIP(2'b00),
                .WEA(2'b00), .WEBWE({4{b0_we}}),
                .DOADO(b0_do[gp][15:0]), .DOPADOP(u_pa0), .DOBDO(b0_do[gp][31:16]), .DOPBDOP(u_pb0)
            );

            RAMB18E1 #(
                .RAM_MODE("SDP"), .READ_WIDTH_A(36), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(36),
                .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
            ) u_b1 (
                .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
                .ENARDEN(rd_en_ph0), .ENBWREN(b1_we),
                .REGCEAREGCE(ph1_2x), .REGCEB(ph1_2x),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR({3'b000, ra[gp], 5'b00000}), .ADDRBWRADDR({3'b000, w1_rd, 5'b00000}),
                .DIADI(w1_data[15:0]), .DIPADIP(2'b00), .DIBDI(w1_data[31:16]), .DIPBDIP(2'b00),
                .WEA(2'b00), .WEBWE({4{b1_we}}),
                .DOADO(b1_do[gp][15:0]), .DOPADOP(u_pa1), .DOBDO(b1_do[gp][31:16]), .DOPBDOP(u_pb1)
            );
        end
    endgenerate

    // Lean 3:1 t1_mux (w0/w1/w3 -> 1 LUT5 per bit!)
    wire [5:0]  h_w0, h_w1, h_w3;
    wire [31:0] t1_mux [0:5];

    genvar gt;
    generate
        for (gt = 0; gt < 6; gt = gt + 1) begin : g_t1
            assign h_w0[gt] = w0_v && (ra[gt] == w0_rd);
            assign h_w1[gt] = w1_v && (ra[gt] == w1_rd);
            assign h_w3[gt] = w3_v && (ra[gt] == w3_rd);
            assign t1_mux[gt] = h_w0[gt] ? w0_data : (h_w1[gt] ? w1_data : w3_data);
        end
    endgenerate

    // Explicit FDRE(CE=1, R=0) bypass latches (2 CtrlSets total in u_prf!)
    wire [31:0] t1_byp_q   [0:5];
    wire [1:0]  base_sel_q [0:5];
    wire [1:0]  t2_sel_q   [0:5];

    genvar gff;
`ifdef SYNTHESIS
    genvar gb;
`endif
    generate
        for (gff = 0; gff < 6; gff = gff + 1) begin : g_byp_ff
            wire [1:0] bs_d = (ra[gff] == 6'd0)                        ? 2'd0 :
                              (h_w0[gff] || h_w1[gff] || h_w3[gff])    ? 2'd2 :
                              (lvt_q[ra[gff]] ? 2'd1 : 2'd0);
            wire [1:0] t2_d = (ra[gff] == 6'd0)                        ? 2'd0 :
                              (fwd_a0_v && (ra[gff] == fwd_a0_rd))     ? 2'd1 :
                              (fwd_a1_v && (ra[gff] == fwd_a1_rd))     ? 2'd2 :
                              (fwd_ld_v && (ra[gff] == fwd_ld_rd))     ? 2'd3 : 2'd0;
`ifdef SYNTHESIS
            for (gb = 0; gb < 32; gb = gb + 1) begin : g_t1b
                FDRE #(.INIT(1'b0)) u_t1 (.C(clk), .CE(1'b1), .R(1'b0), .D(t1_mux[gff][gb]), .Q(t1_byp_q[gff][gb]));
            end
            for (gb = 0; gb < 2; gb = gb + 1) begin : g_bs
                FDRE #(.INIT(1'b0)) u_bs (.C(clk), .CE(1'b1), .R(1'b0), .D(bs_d[gb]), .Q(base_sel_q[gff][gb]));
                FDRE #(.INIT(1'b0)) u_t2 (.C(clk), .CE(1'b1), .R(1'b0), .D(t2_d[gb]), .Q(t2_sel_q[gff][gb]));
            end
`else
            reg [31:0] t1_r; reg [1:0] bs_r, t2_r;
            always @(posedge clk) begin t1_r <= t1_mux[gff]; bs_r <= bs_d; t2_r <= t2_d; end
            assign t1_byp_q[gff]   = t1_r;
            assign base_sel_q[gff] = bs_r;
            assign t2_sel_q[gff]   = t2_r;
`endif
        end
    endgenerate

    // Clean 2-LUT Output Bypass: 3:1 base_v (1 LUT5) -> 4:1 op_arr (1 LUT6)
    wire [31:0] op_arr [0:5];
    genvar go;
    generate
        for (go = 0; go < 6; go = go + 1) begin : g_out
            (* keep = "true" *) wire [31:0] base_v = base_sel_q[go][1] ? t1_byp_q[go] :
                                                     (base_sel_q[go][0] ? b1_do[go] : b0_do[go]);
            assign op_arr[go] = (t2_sel_q[go] == 2'd0) ? base_v  :
                                (t2_sel_q[go] == 2'd1) ? w0_data :
                                (t2_sel_q[go] == 2'd2) ? w1_data : w3_data;
        end
    endgenerate

    assign op0 = op_arr[0];
    assign op1 = op_arr[1];
    assign op2 = op_arr[2];
    assign op3 = op_arr[3];
    assign op4 = op_arr[4];
    assign op5 = op_arr[5];
endmodule
