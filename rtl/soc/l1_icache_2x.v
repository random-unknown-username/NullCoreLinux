// =============================================================================
// ZynqOoO-LinuxSoC Moonshot-Lite: 1.0-Core-Cycle 128-Bit (4-Word) clk_2x L1 I-Cache
//   - 8 KiB = 2 ways x 128 sets x 32 B (2 x 128-bit half-lines per cache line)
//   - VIPT: VA[11:4] == PA[11:4] -> BRAM read starts in F0 IN PARALLEL w/ Sv32 ITLB!
//   - Explicit clk_2x hard BRAMs (5.0 BRAM36-eq total, DOA_REG=1, DOB_REG=1, EN_const1=0):
//       * 2x RAMB18E1 SDP (36b) Tags  ({valid[20], tag[19:0]}) w/ .REGCEB(ic_regc)!
//       * 4x RAMB36E1 SDP (72b) Data  (lo/hi 64b per way)      w/ .REGCEB(ic_regc)!
//       * 128x1b LRU in RAM128X1D (2 LUT6s)
//   - 64-bit AXI4 Read Master streams 4 beats directly into RAMB36E1 Port B on ph1_2x!
//   - 100% AXI4 protocol-safe on speculative redirect (never aborts live AR/R burst).
// =============================================================================
`timescale 1ns/1ps

module l1_icache_2x #(
    /* verilator lint_off UNUSEDPARAM */
    parameter integer CACHE_KB = 8
    /* verilator lint_on UNUSEDPARAM */
)(
    input  wire        clk,
    input  wire        clk_2x,
    input  wire        rst_n,
    input  wire        rst_2x_n,
    input  wire        ph0_2x,
    input  wire        ph1_2x,

    // ---- F0 VIPT Read Port (starts in parallel w/ ITLB!) ----
    input  wire        f0_en,         // 1 = advance F0 -> F1 (clock BRAM read + DOA_REG/DOB_REG!)
    input  wire [29:0] f0_pc_w,       // Virtual word PC [31:2]; [9:3]=set, [2]=half, [1:0]=word

    // ---- F1 Tag Compare & Hit/Miss Interface ----
    input  wire        f1_v,          // 1 = F1 holds a valid non-fault fetch request
    input  wire [19:0] f1_pa_tag,     // Physical tag PA[31:12] (latched at F0->F1 from ITLB)
    input  wire [6:0]  f1_set,        // Set index [11:5]
    input  wire [1:0]  f1_rot,        // Word offset [3:2] for parallel pre-way rotation!
    input  wire        fe_redirect,   // 1 = backend flush (suppresses starting new miss!)
    input  wire        ic_flush_v,    // 1 = FENCE.I full 128-set invalidation pulse

    output wire        ic_ready,      // 1 = init done AND not refilling AND not flushing
    output wire        f1_hit,        // 1 = F1 hit in L1 I$ (combinational from DOA_REG=1!)
    output wire        f1_miss,       // 1 = F1 missed in L1 I$ (triggers refill & F0 replay!)
    output wire [127:0] f1_line128,   // 4-word unrotated half-line (1x 128b mux -> -260 Est.LCs!)
    output wire [3:0]  f1_is_cf_o,    // Pre-decoded & pre-rotated control-flow bits (ready at L04!)
    output wire [3:0]  f1_is_br_o,    // Pre-decoded & pre-rotated cond-branch bits
    output wire [3:0]  f1_is_jal_o,   // Pre-decoded & pre-rotated JAL bits
    output wire [7:0]  f1_cf_sum_o,   // Pre-way {s0_is_jal, s0_is_br, s1[1:0], has_cf1, s0[1:0], has_cf0} (L04 -> cuts Path 1 -5 lev!)
    output wire [31:0] f1_s0_inst_o,  // Pre-way selected first CF instruction (L05!)
    output wire [18:0] f1_s0_off19_o, // Pre-way selected branch/JAL offset[19:1] (L06!)

    // ---- 64-Bit AXI4 Read-Only Master Interface ----
    output reg         m_axi_arvalid,
    input  wire        m_axi_arready,
    output wire [3:0]  m_axi_arid,
    output reg  [31:0] m_axi_araddr,
    output wire [7:0]  m_axi_arlen,
    output wire [2:0]  m_axi_arsize,
    output wire [1:0]  m_axi_arburst,

    input  wire        m_axi_rvalid,
    output wire        m_axi_rready,
    input  wire [3:0]  m_axi_rid,
    input  wire [63:0] m_axi_rdata,
    input  wire [1:0]  m_axi_rresp,
    input  wire        m_axi_rlast,

    // ---- Perf Counters ----
    output wire [31:0] perf_hits,
    output wire [31:0] perf_misses
);
    // Fixed 8 KiB = 2 ways x 128 sets x 32 B (2 x 128b half-lines per line)

    assign m_axi_arid    = 4'd0;
    assign m_axi_arlen   = 8'd3;   // 4 x 64-bit = 32 B cache line
    assign m_axi_arsize  = 3'd3;   // 8 bytes/beat
    assign m_axi_arburst = 2'b01;  // INCR
    assign m_axi_rready  = 1'b1;

    localparam [1:0]
        IC_IDLE = 2'd0,
        IC_AR   = 2'd1,
        IC_R    = 2'd2;

    reg        init_done_q;
    reg [6:0]  init_cnt_q;
    reg        flush_pend_q;
    reg [1:0]  st_q;
    reg [19:0] miss_tag_q;
    reg [6:0]  miss_set_q;
    reg        miss_way_q;
    reg [1:0]  beat_q;
`ifndef SYNTHESIS
    reg [31:0] perf_hits_q, perf_misses_q;
    assign perf_hits   = perf_hits_q;
    assign perf_misses = perf_misses_q;
`else
    assign perf_hits   = 32'd0;
    assign perf_misses = 32'd0;
`endif

    // 128 x 1b LRU in 1x RAM128X1D (2 LUT6s!)
    (* ram_style = "distributed" *) reg lru_ram [0:127];
    reg lru_f1_q;

    wire [6:0] f0_set  = f0_pc_w[9:3];
    wire       f0_half = f0_pc_w[2];

    assign ic_ready = init_done_q && !flush_pend_q && !ic_flush_v && (st_q == IC_IDLE);

    // Explicit clk_2x BRAM control (EN_const1 == 0, DOA_REG=1, DOB_REG=1, REGCEB wired!)
    wire ic_rden = rst_2x_n && ph0_2x && f0_en;
    wire ic_regc = ph1_2x && f0_en;

    wire r_fire   = (st_q == IC_R) && m_axi_rvalid;
    wire r_done   = r_fire && m_axi_rlast;

    wire tag_we0  = !init_done_q || (r_done && !miss_way_q);
    wire tag_we1  = !init_done_q || (r_done &&  miss_way_q);
    wire [6:0]  tag_wa = !init_done_q ? init_cnt_q : miss_set_q;
    wire [20:0] tag_wd = !init_done_q ? 21'd0      : {1'b1, miss_tag_q};

    wire w0_lo_we = r_fire && !miss_way_q && !beat_q[0];
    wire w0_hi_we = r_fire && !miss_way_q &&  beat_q[0];
    wire w1_lo_we = r_fire &&  miss_way_q && !beat_q[0];
    wire w1_hi_we = r_fire &&  miss_way_q &&  beat_q[0];
    wire [7:0] d_wa8 = {miss_set_q, beat_q[1]};
    wire [7:0] d_ra8 = {f0_set, f0_half};

    // ---- 2 x RAMB18E1 SDP (36b) Tags ----
    wire [31:0] t0_raw, t1_raw;
    wire [1:0]  u_t0pa, u_t0pb, u_t1pa, u_t1pb;
    RAMB18E1 #(
        .RAM_MODE("SDP"), .READ_WIDTH_A(36), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(36),
        .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
    ) u_tag_w0 (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
        .ENARDEN(ic_rden), .ENBWREN(rst_2x_n && ph1_2x && tag_we0),
        .REGCEAREGCE(ic_regc), .REGCEB(ic_regc),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({2'b00, f0_set, 5'b00000}), .ADDRBWRADDR({2'b00, tag_wa, 5'b00000}),
        .DIADI(tag_wd[15:0]), .DIPADIP(2'd0), .DIBDI({11'd0, tag_wd[20:16]}), .DIPBDIP(2'd0),
        .WEA(2'b00), .WEBWE({4{tag_we0}}),
        .DOADO(t0_raw[15:0]), .DOPADOP(u_t0pa), .DOBDO(t0_raw[31:16]), .DOPBDOP(u_t0pb)
    );
    RAMB18E1 #(
        .RAM_MODE("SDP"), .READ_WIDTH_A(36), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(36),
        .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
    ) u_tag_w1 (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
        .ENARDEN(ic_rden), .ENBWREN(rst_2x_n && ph1_2x && tag_we1),
        .REGCEAREGCE(ic_regc), .REGCEB(ic_regc),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({2'b00, f0_set, 5'b00000}), .ADDRBWRADDR({2'b00, tag_wa, 5'b00000}),
        .DIADI(tag_wd[15:0]), .DIPADIP(2'd0), .DIBDI({11'd0, tag_wd[20:16]}), .DIPBDIP(2'd0),
        .WEA(2'b00), .WEBWE({4{tag_we1}}),
        .DOADO(t1_raw[15:0]), .DOPADOP(u_t1pa), .DOBDO(t1_raw[31:16]), .DOPBDOP(u_t1pb)
    );

    // ---- 4 x RAMB36E1 SDP (72b) 128-bit Half-Line Data Arrays ----
    wire [63:0] d0_lo, d0_hi, d1_lo, d1_hi;
    wire [3:0]  u_d0lpa, u_d0lpb, u_d0hpa, u_d0hpb, u_d1lpa, u_d1lpb, u_d1hpa, u_d1hpb;
    RAMB36E1 #(
        .RAM_MODE("SDP"), .READ_WIDTH_A(72), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(72),
        .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
    ) u_data_w0_lo (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
        .ENARDEN(ic_rden), .ENBWREN(rst_2x_n && ph1_2x && w0_lo_we),
        .REGCEAREGCE(ic_regc), .REGCEB(ic_regc),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({2'b00, d_ra8, 6'b000000}), .ADDRBWRADDR({2'b00, d_wa8, 6'b000000}),
        .DIADI(m_axi_rdata[31:0]), .DIPADIP(4'd0), .DIBDI(m_axi_rdata[63:32]), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({8{w0_lo_we}}),
        .DOADO(d0_lo[31:0]), .DOPADOP(u_d0lpa), .DOBDO(d0_lo[63:32]), .DOPBDOP(u_d0lpb)
    );
    RAMB36E1 #(
        .RAM_MODE("SDP"), .READ_WIDTH_A(72), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(72),
        .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
    ) u_data_w0_hi (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
        .ENARDEN(ic_rden), .ENBWREN(rst_2x_n && ph1_2x && w0_hi_we),
        .REGCEAREGCE(ic_regc), .REGCEB(ic_regc),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({2'b00, d_ra8, 6'b000000}), .ADDRBWRADDR({2'b00, d_wa8, 6'b000000}),
        .DIADI(m_axi_rdata[31:0]), .DIPADIP(4'd0), .DIBDI(m_axi_rdata[63:32]), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({8{w0_hi_we}}),
        .DOADO(d0_hi[31:0]), .DOPADOP(u_d0hpa), .DOBDO(d0_hi[63:32]), .DOPBDOP(u_d0hpb)
    );
    RAMB36E1 #(
        .RAM_MODE("SDP"), .READ_WIDTH_A(72), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(72),
        .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
    ) u_data_w1_lo (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
        .ENARDEN(ic_rden), .ENBWREN(rst_2x_n && ph1_2x && w1_lo_we),
        .REGCEAREGCE(ic_regc), .REGCEB(ic_regc),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({2'b00, d_ra8, 6'b000000}), .ADDRBWRADDR({2'b00, d_wa8, 6'b000000}),
        .DIADI(m_axi_rdata[31:0]), .DIPADIP(4'd0), .DIBDI(m_axi_rdata[63:32]), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({8{w1_lo_we}}),
        .DOADO(d1_lo[31:0]), .DOPADOP(u_d1lpa), .DOBDO(d1_lo[63:32]), .DOPBDOP(u_d1lpb)
    );
    RAMB36E1 #(
        .RAM_MODE("SDP"), .READ_WIDTH_A(72), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(72),
        .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
    ) u_data_w1_hi (
        .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
        .ENARDEN(ic_rden), .ENBWREN(rst_2x_n && ph1_2x && w1_hi_we),
        .REGCEAREGCE(ic_regc), .REGCEB(ic_regc),
        .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR({2'b00, d_ra8, 6'b000000}), .ADDRBWRADDR({2'b00, d_wa8, 6'b000000}),
        .DIADI(m_axi_rdata[31:0]), .DIPADIP(4'd0), .DIBDI(m_axi_rdata[63:32]), .DIPBDIP(4'd0),
        .WEA(4'd0), .WEBWE({8{w1_hi_we}}),
        .DOADO(d1_hi[31:0]), .DOPADOP(u_d1hpa), .DOBDO(d1_hi[63:32]), .DOPBDOP(u_d1hpb)
    );

    // ---- F1 Combinational Hit Check (Explicit 2-Level LUT6+LUT6 21-Bit Tag+Valid Match!) ----
    wire [1:0] ic_way_p6, ic_way_e6;
    wire [20:0] ic_t_in [0:1];
    assign ic_t_in[0] = t0_raw[20:0];
    assign ic_t_in[1] = t1_raw[20:0];
    genvar gw;
    generate
        for (gw = 0; gw < 2; gw = gw + 1) begin : g_ictag
            wire [20:0] tw = ic_t_in[gw];
            wire e0, e1, e2, e3, e4, e5, e6;
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_e0 (.I0(tw[0]),  .I1(f1_pa_tag[0]),  .I2(tw[1]),  .I3(f1_pa_tag[1]),  .I4(tw[2]),  .I5(f1_pa_tag[2]),  .O(e0));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_e1 (.I0(tw[3]),  .I1(f1_pa_tag[3]),  .I2(tw[4]),  .I3(f1_pa_tag[4]),  .I4(tw[5]),  .I5(f1_pa_tag[5]),  .O(e1));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_e2 (.I0(tw[6]),  .I1(f1_pa_tag[6]),  .I2(tw[7]),  .I3(f1_pa_tag[7]),  .I4(tw[8]),  .I5(f1_pa_tag[8]),  .O(e2));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_e3 (.I0(tw[9]),  .I1(f1_pa_tag[9]),  .I2(tw[10]), .I3(f1_pa_tag[10]), .I4(tw[11]), .I5(f1_pa_tag[11]), .O(e3));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_e4 (.I0(tw[12]), .I1(f1_pa_tag[12]), .I2(tw[13]), .I3(f1_pa_tag[13]), .I4(tw[14]), .I5(f1_pa_tag[14]), .O(e4));
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_e5 (.I0(tw[15]), .I1(f1_pa_tag[15]), .I2(tw[16]), .I3(f1_pa_tag[16]), .I4(tw[17]), .I5(f1_pa_tag[17]), .O(e5));
            LUT5 #(.INIT(32'h8200_0082))           u_e6 (.I0(tw[20]), .I1(tw[18]), .I2(f1_pa_tag[18]), .I3(tw[19]), .I4(f1_pa_tag[19]), .O(e6));
            LUT6 #(.INIT(64'h8000_0000_0000_0000)) u_p6 (.I0(e0), .I1(e1), .I2(e2), .I3(e3), .I4(e4), .I5(e5), .O(ic_way_p6[gw]));
`else
            assign e0 = (tw[2:0]   == f1_pa_tag[2:0]);
            assign e1 = (tw[5:3]   == f1_pa_tag[5:3]);
            assign e2 = (tw[8:6]   == f1_pa_tag[8:6]);
            assign e3 = (tw[11:9]  == f1_pa_tag[11:9]);
            assign e4 = (tw[14:12] == f1_pa_tag[14:12]);
            assign e5 = (tw[17:15] == f1_pa_tag[17:15]);
            assign e6 = tw[20] && (tw[19:18] == f1_pa_tag[19:18]);
            assign ic_way_p6[gw] = e0 & e1 & e2 & e3 & e4 & e5;
`endif
            assign ic_way_e6[gw] = e6;
        end
    endgenerate
    wire hit_w0 = ic_way_p6[0] && ic_way_e6[0];
    wire hit_w1 = ic_way_p6[1] && ic_way_e6[1];
    assign f1_hit   = ic_ready && f1_v && (hit_w0 || hit_w1);
    assign f1_miss  = ic_ready && f1_v && !(hit_w0 || hit_w1);

    // Single 128b way mux (-260 Est.LCs vs 2x128b pre-way rotate) + 16-LUT Pre-Way CF Pre-Decode (ready at L04!)
    assign f1_line128 = hit_w0 ? {d0_hi, d0_lo} : {d1_hi, d1_lo};

    wire [6:0] w0_op [0:3], w1_op [0:3];
    assign w0_op[0] = d0_lo[6:0];   assign w0_op[1] = d0_lo[38:32]; assign w0_op[2] = d0_hi[6:0];   assign w0_op[3] = d0_hi[38:32];
    assign w1_op[0] = d1_lo[6:0];   assign w1_op[1] = d1_lo[38:32]; assign w1_op[2] = d1_hi[6:0];   assign w1_op[3] = d1_hi[38:32];
    wire [3:0] cf0_u, cf1_u, br0_u, br1_u, jl0_u, jl1_u;
    genvar gc;
    generate
        for (gc = 0; gc < 4; gc = gc + 1) begin : g_cf_pre
            wire cf0_hi, cf1_hi;
`ifdef SYNTHESIS
            LUT5 #(.INIT(32'h0B00_0000)) u_cf0 (.I0(w0_op[gc][2]), .I1(w0_op[gc][3]), .I2(w0_op[gc][4]), .I3(w0_op[gc][5]), .I4(w0_op[gc][6]), .O(cf0_hi));
            LUT5 #(.INIT(32'h0B00_0000)) u_cf1 (.I0(w1_op[gc][2]), .I1(w1_op[gc][3]), .I2(w1_op[gc][4]), .I3(w1_op[gc][5]), .I4(w1_op[gc][6]), .O(cf1_hi));
`else
            assign cf0_hi = (w0_op[gc][6:2] == 5'b11000) || (w0_op[gc][6:2] == 5'b11001) || (w0_op[gc][6:2] == 5'b11011);
            assign cf1_hi = (w1_op[gc][6:2] == 5'b11000) || (w1_op[gc][6:2] == 5'b11001) || (w1_op[gc][6:2] == 5'b11011);
`endif
            assign cf0_u[gc] = cf0_hi && w0_op[gc][1] && w0_op[gc][0];
            assign cf1_u[gc] = cf1_hi && w1_op[gc][1] && w1_op[gc][0];
            assign br0_u[gc] = cf0_u[gc] && !w0_op[gc][2];
            assign br1_u[gc] = cf1_u[gc] && !w1_op[gc][2];
            assign jl0_u[gc] = cf0_u[gc] &&  w0_op[gc][3];
            assign jl1_u[gc] = cf1_u[gc] &&  w1_op[gc][3];
        end
    endgenerate
    wire [3:0] cf0_r = (f1_rot == 2'd0) ? cf0_u : (f1_rot == 2'd1) ? {1'b0, cf0_u[3:1]} : (f1_rot == 2'd2) ? {2'b00, cf0_u[3:2]} : {3'b000, cf0_u[3]};
    wire [3:0] cf1_r = (f1_rot == 2'd0) ? cf1_u : (f1_rot == 2'd1) ? {1'b0, cf1_u[3:1]} : (f1_rot == 2'd2) ? {2'b00, cf1_u[3:2]} : {3'b000, cf1_u[3]};
    wire [3:0] br0_r = (f1_rot == 2'd0) ? br0_u : (f1_rot == 2'd1) ? {1'b0, br0_u[3:1]} : (f1_rot == 2'd2) ? {2'b00, br0_u[3:2]} : {3'b000, br0_u[3]};
    wire [3:0] br1_r = (f1_rot == 2'd0) ? br1_u : (f1_rot == 2'd1) ? {1'b0, br1_u[3:1]} : (f1_rot == 2'd2) ? {2'b00, br1_u[3:2]} : {3'b000, br1_u[3]};
    wire [3:0] jl0_r = (f1_rot == 2'd0) ? jl0_u : (f1_rot == 2'd1) ? {1'b0, jl0_u[3:1]} : (f1_rot == 2'd2) ? {2'b00, jl0_u[3:2]} : {3'b000, jl0_u[3]};
    wire [3:0] jl1_r = (f1_rot == 2'd0) ? jl1_u : (f1_rot == 2'd1) ? {1'b0, jl1_u[3:1]} : (f1_rot == 2'd2) ? {2'b00, jl1_u[3:2]} : {3'b000, jl1_u[3]};
    assign f1_is_cf_o  = hit_w0 ? cf0_r : cf1_r;
    assign f1_is_br_o  = hit_w0 ? br0_r : br1_r;
    assign f1_is_jal_o = hit_w0 ? jl0_r : jl1_r;

    // Parallel Pre-Way 8-Bit CF Summary ({s0_is_jal, s0_is_br, s1[1:0], has_cf1, s0[1:0], has_cf0})
    // Computed IN PARALLEL w/ tag compare -> cuts fq_can_push4 / u_bp.lp_exit_q / ubtb_ntlen L20 -> L14!
    wire       w0_hcf0 = |cf0_r;
    wire       w1_hcf0 = |cf1_r;
    wire [1:0] w0_s0_c = cf0_r[0] ? 2'd0 : (cf0_r[1] ? 2'd1 : (cf0_r[2] ? 2'd2 : 2'd3));
    wire [1:0] w1_s0_c = cf1_r[0] ? 2'd0 : (cf1_r[1] ? 2'd1 : (cf1_r[2] ? 2'd2 : 2'd3));
    wire [3:0] w0_cfa  = (w0_s0_c == 2'd0) ? {cf0_r[3:1], 1'b0} : (w0_s0_c == 2'd1) ? {cf0_r[3:2], 2'b0} : (w0_s0_c == 2'd2) ? {cf0_r[3], 3'b0} : 4'b0;
    wire [3:0] w1_cfa  = (w1_s0_c == 2'd0) ? {cf1_r[3:1], 1'b0} : (w1_s0_c == 2'd1) ? {cf1_r[3:2], 2'b0} : (w1_s0_c == 2'd2) ? {cf1_r[3], 3'b0} : 4'b0;
    wire       w0_hcf1 = |w0_cfa;
    wire       w1_hcf1 = |w1_cfa;
    wire [1:0] w0_s1_c = w0_cfa[1] ? 2'd1 : (w0_cfa[2] ? 2'd2 : 2'd3);
    wire [1:0] w1_s1_c = w1_cfa[1] ? 2'd1 : (w1_cfa[2] ? 2'd2 : 2'd3);
    wire       w0_s0_br = br0_r[w0_s0_c];
    wire       w1_s0_br = br1_r[w1_s0_c];

    // Single-LUT6 Direct Pre-Way First-CF Word Index + 1-LUT6 4:1 Inst Mux (cuts f1_s0_off19 L13 -> L06 -> Cone 2 L21 -> L14!)
    wire [1:0]  w0_widx, w1_widx;
    wire        w0_is_jal, w1_is_jal;
    wire [31:0] w0_s0_inst, w1_s0_inst;
`ifdef SYNTHESIS
    LUT6 #(.INIT(64'hFF00_0F0F_CFCC_4545)) u_w0x0 (.I0(cf0_u[0]), .I1(cf0_u[1]), .I2(cf0_u[2]), .I3(cf0_u[3]), .I4(f1_rot[0]), .I5(f1_rot[1]), .O(w0_widx[0]));
    LUT6 #(.INIT(64'hFFFF_FFF0_3330_1111)) u_w0x1 (.I0(cf0_u[0]), .I1(cf0_u[1]), .I2(cf0_u[2]), .I3(cf0_u[3]), .I4(f1_rot[0]), .I5(f1_rot[1]), .O(w0_widx[1]));
    LUT6 #(.INIT(64'hFF00_0F0F_CFCC_4545)) u_w1x0 (.I0(cf1_u[0]), .I1(cf1_u[1]), .I2(cf1_u[2]), .I3(cf1_u[3]), .I4(f1_rot[0]), .I5(f1_rot[1]), .O(w1_widx[0]));
    LUT6 #(.INIT(64'hFFFF_FFF0_3330_1111)) u_w1x1 (.I0(cf1_u[0]), .I1(cf1_u[1]), .I2(cf1_u[2]), .I3(cf1_u[3]), .I4(f1_rot[0]), .I5(f1_rot[1]), .O(w1_widx[1]));
    LUT6 #(.INIT(64'hFEDC_BA98_7654_3210)) u_w0jl (.I0(w0_widx[0]), .I1(w0_widx[1]), .I2(jl0_u[0]), .I3(jl0_u[1]), .I4(jl0_u[2]), .I5(jl0_u[3]), .O(w0_is_jal));
    LUT6 #(.INIT(64'hFEDC_BA98_7654_3210)) u_w1jl (.I0(w1_widx[0]), .I1(w1_widx[1]), .I2(jl1_u[0]), .I3(jl1_u[1]), .I4(jl1_u[2]), .I5(jl1_u[3]), .O(w1_is_jal));
`else
    assign w0_widx    = f1_rot + w0_s0_c;
    assign w1_widx    = f1_rot + w1_s0_c;
    assign w0_is_jal  = jl0_u[w0_widx];
    assign w1_is_jal  = jl1_u[w1_widx];
`endif
    assign f1_cf_sum_o = hit_w0 ? {w0_is_jal, w0_s0_br, w0_s1_c, w0_hcf1, w0_s0_c, w0_hcf0}
                                : {w1_is_jal, w1_s0_br, w1_s1_c, w1_hcf1, w1_s0_c, w1_hcf0};
    genvar gb;
    generate
        for (gb = 0; gb < 32; gb = gb + 1) begin : g_s0_m4
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'hFEDC_BA98_7654_3210)) u_m0 (.I0(w0_widx[0]), .I1(w0_widx[1]), .I2(d0_lo[gb]), .I3(d0_lo[gb+32]), .I4(d0_hi[gb]), .I5(d0_hi[gb+32]), .O(w0_s0_inst[gb]));
            LUT6 #(.INIT(64'hFEDC_BA98_7654_3210)) u_m1 (.I0(w1_widx[0]), .I1(w1_widx[1]), .I2(d1_lo[gb]), .I3(d1_lo[gb+32]), .I4(d1_hi[gb]), .I5(d1_hi[gb+32]), .O(w1_s0_inst[gb]));
`else
            assign w0_s0_inst[gb] = (w0_widx == 2'd0) ? d0_lo[gb] : (w0_widx == 2'd1) ? d0_lo[gb+32] : (w0_widx == 2'd2) ? d0_hi[gb] : d0_hi[gb+32];
            assign w1_s0_inst[gb] = (w1_widx == 2'd0) ? d1_lo[gb] : (w1_widx == 2'd1) ? d1_lo[gb+32] : (w1_widx == 2'd2) ? d1_hi[gb] : d1_hi[gb+32];
`endif
        end
    endgenerate
    wire [18:0] w0_immb19  = {{8{w0_s0_inst[31]}}, w0_s0_inst[31], w0_s0_inst[7], w0_s0_inst[30:25], w0_s0_inst[11:9]};
    wire [18:0] w0_immj19  = {w0_s0_inst[31], w0_s0_inst[19:12], w0_s0_inst[20], w0_s0_inst[30:22]};
    wire [18:0] w1_immb19  = {{8{w1_s0_inst[31]}}, w1_s0_inst[31], w1_s0_inst[7], w1_s0_inst[30:25], w1_s0_inst[11:9]};
    wire [18:0] w1_immj19  = {w1_s0_inst[31], w1_s0_inst[19:12], w1_s0_inst[20], w1_s0_inst[30:22]};
    wire [18:0] w0_off19   = w0_is_jal ? w0_immj19 : w0_immb19;
    wire [18:0] w1_off19   = w1_is_jal ? w1_immj19 : w1_immb19;
    assign f1_s0_inst_o    = hit_w0 ? w0_s0_inst : w1_s0_inst;
    assign f1_s0_off19_o   = hit_w0 ? w0_off19   : w1_off19;

    wire lru_we = init_done_q && ((f1_hit && !fe_redirect) || r_done);
    wire [6:0] lru_wa = r_done ? miss_set_q : f1_set;
    wire       lru_wd = r_done ? ~miss_way_q : hit_w0;

`ifndef SYNTHESIS
    integer li;
    initial for (li = 0; li < 128; li = li + 1) lru_ram[li] = 1'b0;
`endif

    always @(posedge clk) begin
        if (f0_en)  lru_f1_q       <= lru_ram[f0_set];
        if (lru_we) lru_ram[lru_wa] <= lru_wd;
    end

    // Reset-free miss payload registers (saves CtrlSets!)
    always @(posedge clk) begin
        if (init_done_q && (st_q == IC_IDLE) && f1_miss && !fe_redirect && !ic_flush_v && !flush_pend_q) begin
            miss_tag_q   <= f1_pa_tag;
            miss_set_q   <= f1_set;
            miss_way_q   <= !t0_raw[20] ? 1'b0 : (!t1_raw[20] ? 1'b1 : lru_f1_q);
            m_axi_araddr <= {f1_pa_tag, f1_set, 5'b00000};
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            init_done_q   <= 1'b0;
            init_cnt_q    <= 7'd0;
            flush_pend_q  <= 1'b0;
            st_q          <= IC_IDLE;
            beat_q        <= 2'd0;
            m_axi_arvalid <= 1'b0;
`ifndef SYNTHESIS
            perf_hits_q   <= 32'd0;
            perf_misses_q <= 32'd0;
`endif
        end else if (!init_done_q) begin
            if (ic_flush_v) flush_pend_q <= 1'b1;
            if (init_cnt_q == 7'd127) begin
                if (flush_pend_q) begin
                    init_cnt_q   <= 7'd0;
                    flush_pend_q <= 1'b0;
                end else begin
                    init_done_q <= 1'b1;
                end
            end else begin
                init_cnt_q <= init_cnt_q + 7'd1;
            end
        end else begin
            if (ic_flush_v && (st_q != IC_IDLE)) flush_pend_q <= 1'b1;
            case (st_q)
                IC_IDLE: begin
                    if (ic_flush_v || flush_pend_q) begin
                        init_done_q  <= 1'b0;
                        init_cnt_q   <= 7'd0;
                        flush_pend_q <= 1'b0;
                    end else if (f1_hit && !fe_redirect) begin
`ifndef SYNTHESIS
                        perf_hits_q <= perf_hits_q + 32'd1;
`endif
                    end else if (f1_miss && !fe_redirect) begin
`ifndef SYNTHESIS
                        perf_misses_q <= perf_misses_q + 32'd1;
`endif
                        beat_q        <= 2'd0;
                        m_axi_arvalid <= 1'b1;
                        st_q          <= IC_AR;
                    end
                end
                IC_AR: begin
                    if (m_axi_arvalid && m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        st_q          <= IC_R;
                    end
                end
                IC_R: begin
                    if (m_axi_rvalid) begin
                        beat_q <= beat_q + 2'd1;
                        if (m_axi_rlast) begin
                            st_q <= IC_IDLE;
                            if (ic_flush_v || flush_pend_q) begin
                                init_done_q  <= 1'b0;
                                init_cnt_q   <= 7'd0;
                                flush_pend_q <= 1'b0;
                            end
                        end
                    end
                end
                default: st_q <= IC_IDLE;
            endcase
        end
    end

    wire unused_ic = |{f0_pc_w[29:10], f0_pc_w[1:0], m_axi_rid, m_axi_rresp,
                       t0_raw[31:21], t1_raw[31:21], u_t0pa, u_t0pb, u_t1pa, u_t1pb,
                       u_d0lpa, u_d0lpb, u_d0hpa, u_d0hpb, u_d1lpa, u_d1lpb, u_d1hpa, u_d1hpb,
                       w0_cfa[0], w1_cfa[0]};
endmodule
