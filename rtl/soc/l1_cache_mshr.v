// ============================================================================
// l1_cache_mshr.v — XC7Z010-Ultra-Compact Streaming-Port-B 8 KiB VIPT L1$
// ============================================================================
// Target: Zynq-7010 (XC7Z010) Pillar 4B "ZynqOoO-LinuxSoC"
// Area  :
//   - D$ (IS_ICACHE=0, N_MSHR=2 default): ~1,000-1,250 Est. LCs, ~480 FFs, 3.0 BRAMs!
//   - I$ (IS_ICACHE=1, lean read-only)  : ~350-450 Est. LCs, ~180 FFs, 3.0 BRAMs!
//   - Stub (FEAT_L1_AXI=0)              : 0 LCs!
//
// Key XC7Z010 Physical-Fit Optimizations:
//   1. ZERO valid/dirty/lru FF arrays (-640 FFs, -2,000 LUTs!):
//        * {valid, dirty, tag[19:0]} (22b) packed directly inside existing
//          tag_w0/tag_w1 RAMB18E1 SDP BRAMs (512x36b -> 0 extra BRAMs!) with
//          128-cycle post-reset auto-clear (init_done_q)!
//        * 128x1b lru_ram in 1x RAM128X1D (2 LUT6s total!).
//   2. Streaming 64-bit SDP RAMB36E1 Data Arrays (2.0 BRAMs) + Tags (1.0 BRAM) = 3.0 BRAMs:
//        * AXI4 64-bit R beats stream DIRECTLY into RAMB36E1 Port B on arrival!
//        * Dirty victims stream 4x64-bit beats DIRECTLY from RAMB36E1 onto AXI4 W!
//        * CPU partial byte writes use native RAMB36E1 8-bit byte write enables!
//   3. Lean N_MSHR=2 default (N_MSHR=4 selectable!) w/ 1W1R RAM32M coalescing queue
//      + strict M1->M2 registered miss allocation + optional 16e RAM32M stride prefetcher!
//   4. Dedicated generate-stripped Read-Only L1 I$ (IS_ICACHE=1): single-miss
//      streaming refill FSM, 0 MSHR CAMs, 0 dirty/WB/store/byte-enable logic!
// ============================================================================
`timescale 1ns/1ps

module l1_cache_mshr #(
    parameter integer FEAT_L1_AXI        = 1,
    parameter integer IS_ICACHE          = 0,  // 0 = Non-blocking D$, 1 = Ultra-lean read-only I$
    parameter integer CACHE_KB           = 16, // 16 KiB = 4 ways x 128 sets x 32 B (4 KiB/way = 0 Sv32 VIPT alias!)
    parameter integer WAYS               = 4,
    parameter integer LINE_B             = 32, // 4 x 64-bit AXI4 beats
    parameter integer N_MSHR             = 2,  // 2 (XC7Z010 default) or 4 (big)
    parameter integer ENABLE_PREFETCH    = 1,
    /* verilator lint_off UNUSEDPARAM */
    parameter integer FEAT_STREAM_REFILL = 1
    /* verilator lint_on UNUSEDPARAM */
)(
    input  wire        clk,
    input  wire        clk_2x,
    input  wire        rst_n,
    input  wire        rst_2x_n,
    input  wire        ph0_2x,
    input  wire        ph1_2x,

    // ---- CPU / LSU / IFU Request Interface (VIPT M0 -> M1 Hit, M1->M2 Registered Miss Alloc) ----
    input  wire        req_v,
    output wire        req_rdy,
    input  wire        req_we,
    input  wire        req_is_vipt,
    input  wire [31:0] req_addr,
    input  wire [31:0] req_wdata,
    input  wire [3:0]  req_wstrb,
    input  wire [3:0]  req_id,
    input  wire [19:0] m1_pa_tag_i,
    input  wire        m1_cancel_i,
    input  wire        m1_no_alloc_i, // Spectre-v1 fence: pure-FF! Blocks speculative miss alloc & PLRU mutation (0 comb loop!)

    // ---- CPU Response Interface (1-cyc Combinational M1 Hit + Registered Compat!) ----
    output reg         rsp_v,
    output reg  [3:0]  rsp_id,
    output reg  [31:0] rsp_rdata,
    output reg  [63:0] rsp_rdata64,
    output reg         rsp_is_miss_fill,
    output wire        rsp_comb_v,
    output wire [3:0]  rsp_comb_id,
    output wire [31:0] rsp_comb_rdata,
    output wire        m1_hit_o,
    output wire        m1_ld_miss_o,
    output wire        st_hit_o,
    output wire        ld_drain_v_o,
    output wire [3:0]  ld_drain_id_o,
    output wire [31:0] m1_rdata_o,
    output wire [31:0] dr_rdata_o,
    output wire        mshr_idle_o,

    // ---- Coherence Snoop / FENCE.I Dirty-Clean Flush Port ----
    input  wire        flush_all_v,
    output wire        flush_all_busy,
    input  wire        snoop_req_v,
    input  wire        snoop_invalidate,
    input  wire [31:0] snoop_addr,
    output reg         snoop_ack_v,
    output reg         snoop_dirty_wb,

    // ---- AXI4 64-Bit HP0 DDR3 Master Interface ----
    output reg         m_axi_arvalid,
    input  wire        m_axi_arready,
    output reg  [3:0]  m_axi_arid,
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

    output reg         m_axi_awvalid,
    input  wire        m_axi_awready,
    output wire [3:0]  m_axi_awid,
    output reg  [31:0] m_axi_awaddr,
    output wire [7:0]  m_axi_awlen,
    output wire [2:0]  m_axi_awsize,
    output wire [1:0]  m_axi_awburst,

    output reg         m_axi_wvalid,
    input  wire        m_axi_wready,
    output reg  [63:0] m_axi_wdata,
    output wire [7:0]  m_axi_wstrb,
    output reg         m_axi_wlast,

    input  wire        m_axi_bvalid,
    output wire        m_axi_bready,
    input  wire [3:0]  m_axi_bid,
    input  wire [1:0]  m_axi_bresp,

    // ---- Performance Counters ----
    output wire [31:0] perf_hits,
    output wire [31:0] perf_misses,
    output wire [31:0] perf_coalesces,
    output wire [31:0] perf_writebacks,
    output wire [31:0] perf_prefetches
);
    localparam integer SETS    = (CACHE_KB * 1024) / (WAYS * LINE_B); // 128
    localparam integer SET_W   = $clog2(SETS);                         // 7
    localparam integer OFF_W   = $clog2(LINE_B);                       // 5
    localparam integer TAG_W   = 32 - SET_W - OFF_W;                   // 20
    localparam integer BEATS   = SETS * 4;                             // 512 x 64-bit beats/way
    localparam integer BEAT_AW = SET_W + 2;                            // 9 bits

    assign m_axi_arlen   = 8'd3;   // 4 x 64-bit = 32 B cache line
    assign m_axi_arsize  = 3'd3;   // 8 bytes/beat
    assign m_axi_arburst = 2'b01;  // INCR
    assign m_axi_awid    = 4'd0;
    assign m_axi_awlen   = 8'd3;
    assign m_axi_awsize  = 3'd3;
    assign m_axi_awburst = 2'b01;
    assign m_axi_wstrb   = 8'hFF;
    assign m_axi_bready  = 1'b1;

generate
if (FEAT_L1_AXI == 0) begin : g_stub
    // =========================================================================
    // PERSONALITY 0: Zero-LUT Passthrough Stub
    // =========================================================================
    assign req_rdy        = 1'b1;
    assign m_axi_rready   = 1'b1;
    assign rsp_comb_v     = 1'b0;
    assign rsp_comb_id    = 4'd0;
    assign rsp_comb_rdata = 32'd0;
    assign m1_hit_o       = 1'b0;
    assign m1_ld_miss_o   = 1'b0;
    assign st_hit_o       = 1'b0;
    assign ld_drain_v_o   = 1'b0;
    assign ld_drain_id_o  = 4'd0;
    assign m1_rdata_o     = 32'd0;
    assign dr_rdata_o     = 32'd0;
    assign mshr_idle_o    = 1'b1;
    assign flush_all_busy = 1'b0;
    assign perf_hits       = 32'd0;
    assign perf_misses     = 32'd0;
    assign perf_coalesces  = 32'd0;
    assign perf_writebacks = 32'd0;
    assign perf_prefetches = 32'd0;
    always @(posedge clk) begin
        if (!rst_n) begin
            rsp_v <= 1'b0; rsp_id <= 4'd0; rsp_rdata <= 32'd0; rsp_rdata64 <= 64'd0; rsp_is_miss_fill <= 1'b0;
            snoop_ack_v <= 1'b0; snoop_dirty_wb <= 1'b0;
            m_axi_arvalid <= 1'b0; m_axi_arid <= 4'd0; m_axi_araddr <= 32'd0;
            m_axi_awvalid <= 1'b0; m_axi_awaddr <= 32'd0;
            m_axi_wvalid  <= 1'b0; m_axi_wdata <= 64'd0; m_axi_wlast <= 1'b0;
        end else begin
            rsp_v <= req_v; rsp_id <= req_id; rsp_rdata <= 32'd0;
            snoop_ack_v <= snoop_req_v; snoop_dirty_wb <= 1'b0;
        end
    end

end else if (IS_ICACHE != 0) begin : g_icache_lean
    // =========================================================================
    // PERSONALITY 1: Ultra-Lean Read-Only 8 KiB L1 I-Cache (~350-450 Est. LCs, 3.0 BRAMs!)
    //   - ZERO MSHR CAMs, ZERO dirty/WB/store/byte-enable logic!
    //   - {valid, tag[19:0]} packed in RAMB18E1 + 128x1b lru_ram in 1x RAM128X1D!
    // =========================================================================
    (* ram_style = "block" *) reg [TAG_W:0]  ic_tag_w0  [0:SETS-1];  // {valid, tag}
    (* ram_style = "block" *) reg [TAG_W:0]  ic_tag_w1  [0:SETS-1];
    (* ram_style = "block" *) reg [63:0]     ic_data_w0 [0:BEATS-1]; // 512x64 SDP RAMB36E1
    (* ram_style = "block" *) reg [63:0]     ic_data_w1 [0:BEATS-1];
    (* ram_style = "distributed" *) reg      ic_lru_ram [0:SETS-1];  // 1x RAM128X1D = 2 LUTs!

    reg              ic_init_done_q;
    reg [SET_W-1:0]  ic_init_cnt_q;

    localparam [1:0]
        IC_IDLE = 2'd0,
        IC_AR   = 2'd1,
        IC_R    = 2'd2,
        IC_SNP  = 2'd3;

    reg [1:0]        ic_st_q;
    reg              ic_m1_v_q;
    reg [31:0]       ic_m1_addr_q;
    reg [3:0]        ic_m1_id_q;
    reg              ic_way_q;
    reg [1:0]        ic_beat_q;
    reg              ic_snp_pend_q, ic_snp_inv_q;
    reg [31:0]       ic_snp_addr_q;

    reg [TAG_W:0]    ic_t0_q, ic_t1_q;
    reg [63:0]       ic_d0_q, ic_d1_q;
    reg              ic_lru_q;

    wire [SET_W-1:0] ic_m1_set = ic_m1_addr_q[SET_W+OFF_W-1:OFF_W];
    wire [TAG_W-1:0] ic_m1_tag = ic_m1_addr_q[31:SET_W+OFF_W];
    wire             ic_hit_w0 = ic_t0_q[TAG_W] && (ic_t0_q[TAG_W-1:0] == ic_m1_tag);
    wire             ic_hit_w1 = ic_t1_q[TAG_W] && (ic_t1_q[TAG_W-1:0] == ic_m1_tag);
    wire             ic_hit    = (ic_st_q == IC_IDLE) && ic_m1_v_q && (ic_hit_w0 || ic_hit_w1);
    wire             ic_miss   = (ic_st_q == IC_IDLE) && ic_m1_v_q && !ic_hit;

    wire ic_snp_go = ic_init_done_q && (ic_st_q == IC_IDLE) && !ic_m1_v_q && ic_snp_pend_q;
    assign req_rdy        = ic_init_done_q && (ic_st_q == IC_IDLE) && !ic_miss && !ic_snp_pend_q && !snoop_req_v;
    assign m_axi_rready   = 1'b1;
    assign rsp_comb_v     = 1'b0;
    assign rsp_comb_id    = 4'd0;
    assign rsp_comb_rdata = 32'd0;
    assign m1_hit_o       = 1'b0;
    assign m1_ld_miss_o   = 1'b0;
    assign st_hit_o       = 1'b0;
    assign ld_drain_v_o   = 1'b0;
    assign ld_drain_id_o  = 4'd0;
    assign m1_rdata_o     = 32'd0;
    assign dr_rdata_o     = 32'd0;
    assign mshr_idle_o    = 1'b1;
    assign flush_all_busy = 1'b0;

    wire [SET_W-1:0] ic_t_ra = ic_snp_go ? ic_snp_addr_q[SET_W+OFF_W-1:OFF_W] : req_addr[SET_W+OFF_W-1:OFF_W];
    wire [BEAT_AW-1:0] ic_d_ra = {req_addr[SET_W+OFF_W-1:OFF_W], req_addr[4:3]};

    wire ic_r_fire   = (ic_st_q == IC_R) && m_axi_rvalid;
    wire ic_r_done   = ic_r_fire && m_axi_rlast;
    wire ic_snp_h0   = (ic_st_q == IC_SNP) && ic_snp_inv_q && ic_t0_q[TAG_W] && (ic_t0_q[TAG_W-1:0] == ic_snp_addr_q[31:SET_W+OFF_W]);
    wire ic_snp_h1   = (ic_st_q == IC_SNP) && ic_snp_inv_q && ic_t1_q[TAG_W] && (ic_t1_q[TAG_W-1:0] == ic_snp_addr_q[31:SET_W+OFF_W]);

    wire ic_tag_we0  = !ic_init_done_q || (ic_r_done && !ic_way_q) || ic_snp_h0;
    wire ic_tag_we1  = !ic_init_done_q || (ic_r_done &&  ic_way_q) || ic_snp_h1;
    wire [SET_W-1:0] ic_tag_wa = !ic_init_done_q ? ic_init_cnt_q :
                                 (ic_st_q == IC_SNP) ? ic_snp_addr_q[SET_W+OFF_W-1:OFF_W] : ic_m1_set;
    wire [TAG_W:0]   ic_tag_wd = (!ic_init_done_q || (ic_st_q == IC_SNP)) ? {(TAG_W+1){1'b0}} : {1'b1, ic_m1_tag};

    wire ic_lru_we   = ic_init_done_q && (ic_hit || ic_r_done);
    wire ic_lru_wd   = ic_hit ? ic_hit_w0 : ~ic_way_q;

    always @(posedge clk) begin
        ic_t0_q  <= ic_tag_w0[ic_t_ra];
        ic_t1_q  <= ic_tag_w1[ic_t_ra];
        ic_d0_q  <= ic_data_w0[ic_d_ra];
        ic_d1_q  <= ic_data_w1[ic_d_ra];
        ic_lru_q <= ic_lru_ram[ic_t_ra];

        if (ic_tag_we0) ic_tag_w0[ic_tag_wa] <= ic_tag_wd;
        if (ic_tag_we1) ic_tag_w1[ic_tag_wa] <= ic_tag_wd;
        if (ic_r_fire && !ic_way_q) ic_data_w0[{ic_m1_set, ic_beat_q}] <= m_axi_rdata;
        if (ic_r_fire &&  ic_way_q) ic_data_w1[{ic_m1_set, ic_beat_q}] <= m_axi_rdata;
        if (ic_lru_we)  ic_lru_ram[ic_m1_set] <= ic_lru_wd;
    end

    wire [63:0] ic_hit_d64 = ic_hit_w0 ? ic_d0_q : ic_d1_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            ic_init_done_q <= 1'b0; ic_init_cnt_q <= {SET_W{1'b0}};
            ic_st_q <= IC_IDLE; ic_m1_v_q <= 1'b0; ic_m1_addr_q <= 32'd0; ic_m1_id_q <= 4'd0;
            ic_way_q <= 1'b0; ic_beat_q <= 2'd0;
            ic_snp_pend_q <= 1'b0; ic_snp_inv_q <= 1'b0; ic_snp_addr_q <= 32'd0;
            rsp_v <= 1'b0; rsp_id <= 4'd0; rsp_rdata <= 32'd0; rsp_rdata64 <= 64'd0; rsp_is_miss_fill <= 1'b0;
            snoop_ack_v <= 1'b0; snoop_dirty_wb <= 1'b0;
            m_axi_arvalid <= 1'b0; m_axi_arid <= 4'd0; m_axi_araddr <= 32'd0;
            m_axi_awvalid <= 1'b0; m_axi_awaddr <= 32'd0;
            m_axi_wvalid  <= 1'b0; m_axi_wdata <= 64'd0; m_axi_wlast <= 1'b0;
            perf_hits <= 32'd0; perf_misses <= 32'd0; perf_coalesces <= 32'd0;
            perf_writebacks <= 32'd0; perf_prefetches <= 32'd0;
        end else begin
            rsp_v <= 1'b0; rsp_is_miss_fill <= 1'b0;
            snoop_ack_v <= 1'b0; snoop_dirty_wb <= 1'b0;

            if (!ic_init_done_q) begin
                if (ic_init_cnt_q == (SETS[SET_W-1:0] - {{(SET_W-1){1'b0}}, 1'b1})) ic_init_done_q <= 1'b1;
                else ic_init_cnt_q <= ic_init_cnt_q + {{(SET_W-1){1'b0}}, 1'b1};
            end else begin
                if (snoop_req_v && !ic_snp_pend_q) begin
                    ic_snp_pend_q <= 1'b1;
                    ic_snp_inv_q  <= snoop_invalidate;
                    ic_snp_addr_q <= snoop_addr;
                end

                case (ic_st_q)
                    IC_IDLE: begin
                        if (ic_hit) begin
                            perf_hits   <= perf_hits + 32'd1;
                            rsp_v       <= 1'b1;
                            rsp_id      <= ic_m1_id_q;
                            rsp_rdata   <= ic_m1_addr_q[2] ? ic_hit_d64[63:32] : ic_hit_d64[31:0];
                            rsp_rdata64 <= ic_hit_d64;
                        end
                        if (ic_miss) begin
                            perf_misses   <= perf_misses + 32'd1;
                            ic_way_q      <= !ic_t0_q[TAG_W] ? 1'b0 : (!ic_t1_q[TAG_W] ? 1'b1 : ic_lru_q);
                            ic_beat_q     <= 2'd0;
                            m_axi_arvalid <= 1'b1;
                            m_axi_arid    <= 4'd0;
                            m_axi_araddr  <= {ic_m1_addr_q[31:OFF_W], {OFF_W{1'b0}}};
                            ic_st_q       <= IC_AR;
                        end else if (ic_snp_go) begin
                            ic_m1_v_q <= 1'b0;
                            ic_st_q   <= IC_SNP;
                        end else if (req_v && req_rdy) begin
                            ic_m1_v_q    <= 1'b1;
                            ic_m1_addr_q <= req_addr;
                            ic_m1_id_q   <= req_id;
                        end else begin
                            ic_m1_v_q <= 1'b0;
                        end
                    end

                    IC_AR: begin
                        if (m_axi_arvalid && m_axi_arready) begin
                            m_axi_arvalid <= 1'b0;
                            ic_st_q       <= IC_R;
                        end
                    end

                    IC_R: begin
                        if (m_axi_rvalid) begin
                            if (ic_beat_q == ic_m1_addr_q[4:3]) begin
                                rsp_v            <= 1'b1;
                                rsp_id           <= ic_m1_id_q;
                                rsp_rdata        <= ic_m1_addr_q[2] ? m_axi_rdata[63:32] : m_axi_rdata[31:0];
                                rsp_rdata64      <= m_axi_rdata;
                                rsp_is_miss_fill <= 1'b1;
                            end
                            ic_beat_q <= ic_beat_q + 2'd1;
                            if (m_axi_rlast) begin
                                ic_m1_v_q <= 1'b0;
                                ic_st_q   <= IC_IDLE;
                            end
                        end
                    end

                    IC_SNP: begin
                        snoop_ack_v    <= 1'b1;
                        snoop_dirty_wb <= 1'b0;
                        ic_snp_pend_q  <= 1'b0;
                        ic_st_q        <= IC_IDLE;
                    end
                endcase
            end
        end
    end

end else begin : g_l1_dcache
    // =========================================================================
    // PERSONALITY 2: 16 KiB 4-Way VIPT Non-Blocking Streaming-Port-B D-Cache
    //   - 4 ways x 128 sets x 32 B = 16 KiB (4 KiB/way -> ZERO Sv32 VIPT aliasing!)
    //   - {valid, dirty, tag[19:0]} packed in 4x RAMB18E1 tag BRAMs + 4x RAMB36E1 data = 6.0 BRAM36-eq!
    //   - 128 x 3b Tree-PLRU in 3x RAM128X1D (6 LUT6s total!)
    //   - Lean N_MSHR=2 default (N_MSHR=4 selectable!)
    // =========================================================================
    localparam integer SUB_MAX = 4;
    localparam integer MW      = (N_MSHR <= 2) ? 1 : 2;
    localparam integer SUB_SZ  = N_MSHR * SUB_MAX;
    localparam integer SUB_AW  = MW + 2;

    // 128 x 3b Tree-PLRU in 3x RAM128X1D (6 LUT6s!)
    (* ram_style = "distributed" *) reg [2:0]  plru_ram [0:SETS-1];

    // 1R1W Coalesced Sub-Request Queue in RAM32M: {we(1), wrd(3), id(4), wstrb(4), wdata(32)} = 44b!
    (* ram_style = "distributed" *) reg [43:0] sub_ram [0:SUB_SZ-1];

    // Post-reset 128-cycle Tag BRAM Auto-Clear
    reg              init_done_q;
    reg [SET_W-1:0]  init_cnt_q;

    // Compact N_MSHR-Entry MSHR Metadata Table (ZERO 256-bit line buffers!)
    localparam [2:0]
        MS_IDLE    = 3'd0,
        MS_WAIT_WB = 3'd1,
        MS_WAIT_AR = 3'd2,
        MS_WAIT_R  = 3'd3,
        MS_READY   = 3'd4,
        MS_DRAIN   = 3'd5;

    reg [2:0]      mshr_st    [0:N_MSHR-1];
    reg [31:OFF_W] mshr_laddr [0:N_MSHR-1];
    reg [1:0]      mshr_way   [0:N_MSHR-1];
    reg [1:0]      mshr_rbeat [0:N_MSHR-1];
    reg            mshr_dirty [0:N_MSHR-1];
    reg [2:0]      mshr_scnt  [0:N_MSHR-1];
    reg [1:0]      mshr_sidx  [0:N_MSHR-1];

    // Streaming Dirty Victim Writeback FSM (ZERO 256-bit wb_line_q!)
    localparam [1:0]
        WB_IDLE  = 2'd0,
        WB_RD    = 2'd1,
        WB_SEND  = 2'd2,
        WB_WAITB = 2'd3;

    reg [1:0]      wb_st_q;
    reg [31:OFF_W] wb_laddr_q;
    reg [1:0]      wb_way_q;
    reg [1:0]      wb_beat_q;
    reg            wb_is_snoop_q;
    reg [MW-1:0]   wb_mshr_q;

    // Pipeline & Control State (Strict M1 -> M2 Register Cut!)
    reg        m1_v_q, m1_we_q, m1_is_vipt_q, m1_saved_miss_q;
    reg [31:0] m1_addr_q, m1_wdata_q;
    reg [3:0]  m1_wstrb_q, m1_id_q;

    wire [TAG_W+1:0] bram_t_q  [0:3];
    wire [63:0]      bram_d_q  [0:3];
    reg  [2:0]       bram_plru_q;

    wire [3:0]       bram_v_q  = {bram_t_q[3][TAG_W+1], bram_t_q[2][TAG_W+1], bram_t_q[1][TAG_W+1], bram_t_q[0][TAG_W+1]};
    wire [3:0]       bram_dr_q = {bram_t_q[3][TAG_W],   bram_t_q[2][TAG_W],   bram_t_q[1][TAG_W],   bram_t_q[0][TAG_W]};
    wire [TAG_W-1:0] bram_tg_q [0:3];
    assign bram_tg_q[0] = bram_t_q[0][TAG_W-1:0];
    assign bram_tg_q[1] = bram_t_q[1][TAG_W-1:0];
    assign bram_tg_q[2] = bram_t_q[2][TAG_W-1:0];
    assign bram_tg_q[3] = bram_t_q[3][TAG_W-1:0];

    reg        m2_miss_v_q, m2_miss_we_q;
    reg [31:0] m2_miss_addr_q, m2_miss_wdata_q;
    reg [3:0]  m2_miss_wstrb_q, m2_miss_id_q;

    localparam [2:0]
        CTL_NORMAL   = 3'd0,
        CTL_ALLOC_WK = 3'd1,
        CTL_DRAIN_RD = 3'd2,
        CTL_SNP_RD   = 3'd3,
        CTL_SNP_WB   = 3'd4,
        CTL_PF_CHK   = 3'd5,
        CTL_FL_RD    = 3'd6,
        CTL_FL_CHK   = 3'd7;

    reg [2:0]    ctl_st_q;
    reg [MW-1:0] alloc_mshr_q;
    reg [MW-1:0] drain_mshr_q;
    reg [3:0]    drain_id_q;
    reg          drain_whi_q;
    reg [1:0]    drain_way_q;
    reg          snoop_pend_q, snoop_inv_q;
    reg [31:0]   snoop_addr_q;
    reg          flush_act_q, wb_is_flush_q;
    reg [1:0]    flush_way_q;
    reg [SET_W-1:0] flush_set_q;

    // 4-Way Tree-PLRU Victim & Update Helpers
    function automatic [1:0] pick_way4(input [3:0] resv, input [3:0] val, input [2:0] plru);
        reg [1:0] pv;
        begin
            pv = {plru[0], plru[0] ? plru[2] : plru[1]};
            if      (!val[0] && !resv[0]) pick_way4 = 2'd0;
            else if (!val[1] && !resv[1]) pick_way4 = 2'd1;
            else if (!val[2] && !resv[2]) pick_way4 = 2'd2;
            else if (!val[3] && !resv[3]) pick_way4 = 2'd3;
            else if (!resv[pv])           pick_way4 = pv;
            else if (!resv[0])            pick_way4 = 2'd0;
            else if (!resv[1])            pick_way4 = 2'd1;
            else if (!resv[2])            pick_way4 = 2'd2;
            else                          pick_way4 = 2'd3;
        end
    endfunction

    function automatic [2:0] upd_plru4(input [1:0] p21, input [1:0] w);
        begin
            upd_plru4[0] = ~w[1];
            upd_plru4[1] = (!w[1]) ? ~w[0] : p21[0];
            upd_plru4[2] = ( w[1]) ? ~w[0] : p21[1];
        end
    endfunction

    // ---- Combinational Hit / MSHR / Arbitration Lookups (VIPT M1 Tag + Cancel!) ----
    wire [TAG_W-1:0] m1_tag    = m1_is_vipt_q ? m1_pa_tag_i : m1_addr_q[31:SET_W+OFF_W];
    wire [SET_W-1:0] m1_set    = m1_addr_q[SET_W+OFF_W-1:OFF_W];
    wire [2:0]       m1_wrd    = m1_addr_q[4:2];
    wire [TAG_W-1:0] m1_st_tag = m1_addr_q[31:SET_W+OFF_W];

    // Fast 2-level 3-bit LUT6 20-bit tag compare across all 4 ways!
    wire [3:0] m1_hit_w;
    wire [3:0] st_wh;
    genvar gw, gt2;
    for (gw = 0; gw < 4; gw = gw + 1) begin : g_dc_way_cmp
        wire [6:0] we;
        wire       wp0;
        for (gt2 = 0; gt2 < 6; gt2 = gt2 + 1) begin : g_dc_tcmp
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_we (
                .I0(bram_tg_q[gw][gt2*3+0]), .I1(m1_tag[gt2*3+0]),
                .I2(bram_tg_q[gw][gt2*3+1]), .I3(m1_tag[gt2*3+1]),
                .I4(bram_tg_q[gw][gt2*3+2]), .I5(m1_tag[gt2*3+2]), .O(we[gt2])
            );
`else
            assign we[gt2] = (bram_tg_q[gw][gt2*3 +: 3] == m1_tag[gt2*3 +: 3]);
`endif
        end
`ifdef SYNTHESIS
        LUT5 #(.INIT(32'h8200_0082))           u_we6 (.I0(bram_v_q[gw]), .I1(bram_tg_q[gw][18]), .I2(m1_tag[18]), .I3(bram_tg_q[gw][19]), .I4(m1_tag[19]), .O(we[6]));
        LUT6 #(.INIT(64'h8000_0000_0000_0000)) u_wp0 (.I0(we[0]), .I1(we[1]), .I2(we[2]), .I3(we[3]), .I4(we[4]), .I5(we[5]), .O(wp0));
`else
        assign we[6] = bram_v_q[gw] && (bram_tg_q[gw][19:18] == m1_tag[19:18]);
        assign wp0   = &we[5:0];
`endif
        assign m1_hit_w[gw] = wp0 & we[6];
        // Pure-FF Store Hit Check (ZERO VIPT m1_pa_tag_i dep!)
        assign st_wh[gw]    = bram_v_q[gw] && (bram_tg_q[gw] == m1_st_tag);
    end
    wire       m1_hit_either = |m1_hit_w;
    wire [1:0] m1_hit_way    = {m1_hit_w[2] | m1_hit_w[3], m1_hit_w[1] | m1_hit_w[3]};
`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && init_done_q && m1_v_eff && ((m1_hit_w & (m1_hit_w - 4'd1)) != 4'd0)) begin
            $display("FATAL [l1_cache_mshr]: DUPLICATE TAG HIT! hitw=%b set=%h tag=%h", m1_hit_w, m1_set, m1_tag);
            $finish;
        end
    end
`endif

    wire [N_MSHR-1:0] m1_mshr_hit_v, m1_st_mshr_v;
    genvar gm1, gmc;
    for (gm1 = 0; gm1 < N_MSHR; gm1 = gm1 + 1) begin : g_m1_mshr
        wire m_set_eq = (mshr_st[gm1] != MS_IDLE) && (mshr_laddr[gm1][SET_W+OFF_W-1:OFF_W] == m1_set);
        wire [6:0] mc_e;
        wire       mc_p6;
        for (gmc = 0; gmc < 6; gmc = gmc + 1) begin : g_mc3
`ifdef SYNTHESIS
            LUT6 #(.INIT(64'h9009_0000_0000_9009)) u_mce (
                .I0(mshr_laddr[gm1][SET_W+OFF_W+gmc*3+0]), .I1(m1_tag[gmc*3+0]),
                .I2(mshr_laddr[gm1][SET_W+OFF_W+gmc*3+1]), .I3(m1_tag[gmc*3+1]),
                .I4(mshr_laddr[gm1][SET_W+OFF_W+gmc*3+2]), .I5(m1_tag[gmc*3+2]), .O(mc_e[gmc])
            );
`else
            assign mc_e[gmc] = (mshr_laddr[gm1][SET_W+OFF_W+gmc*3 +: 3] == m1_tag[gmc*3 +: 3]);
`endif
        end
`ifdef SYNTHESIS
        LUT5 #(.INIT(32'h8200_0082))           u_mce6 (.I0(m_set_eq), .I1(mshr_laddr[gm1][SET_W+OFF_W+18]), .I2(m1_tag[18]), .I3(mshr_laddr[gm1][SET_W+OFF_W+19]), .I4(m1_tag[19]), .O(mc_e[6]));
        LUT6 #(.INIT(64'h8000_0000_0000_0000)) u_mcp6 (.I0(mc_e[0]), .I1(mc_e[1]), .I2(mc_e[2]), .I3(mc_e[3]), .I4(mc_e[4]), .I5(mc_e[5]), .O(mc_p6));
`else
        assign mc_e[6] = m_set_eq && (mshr_laddr[gm1][31:SET_W+OFF_W+18] == m1_tag[19:18]);
        assign mc_p6   = &mc_e[5:0];
`endif
        assign m1_mshr_hit_v[gm1] = mc_p6 & mc_e[6];
        assign m1_st_mshr_v[gm1]  = m_set_eq && (mshr_laddr[gm1][31:SET_W+OFF_W] == m1_st_tag);
    end
    wire m1_in_mshr    = |m1_mshr_hit_v;
    wire m1_st_in_mshr = |m1_st_mshr_v;
    integer k_m2, k_ctl, k_ar;

    wire m1_v_eff      = m1_v_q && !m1_saved_miss_q && !(m1_is_vipt_q && m1_cancel_i);
    wire m1_hit        = m1_v_eff && m1_hit_either && !m1_in_mshr;
    wire m1_miss_now   = m1_v_eff && !m1_hit && !(m1_is_vipt_q && m1_no_alloc_i);
    wire m1_miss       = m1_saved_miss_q || m1_miss_now;
    wire m1_nonvipt_ok = (|st_wh) && !m1_st_in_mshr;
    wire m1_st_hit_ff  = m1_v_q && !m1_saved_miss_q && m1_we_q && !m1_is_vipt_q && m1_nonvipt_ok;
    wire m1_nv_miss_ff = m1_v_q && !m1_saved_miss_q && !m1_is_vipt_q && !m1_nonvipt_ok;
    assign m1_hit_o     = init_done_q && m1_hit      && !m1_we_q;
    assign m1_ld_miss_o = init_done_q && m1_miss_now && !m1_we_q;
    assign st_hit_o     = init_done_q && m1_st_hit_ff && (m1_id_q == 4'hE);

    // M2 Lookup (Coalesce vs New MSHR Allocate)
    wire [31:OFF_W]  m2_laddr = m2_miss_addr_q[31:OFF_W];
    wire [SET_W-1:0] m2_set   = m2_miss_addr_q[SET_W+OFF_W-1:OFF_W];
    reg          m2_match_v, m2_match_full, m2_free_v, m2_wb_hazard;
    reg [3:0]    m2_set_resv;
    reg [MW-1:0] m2_match_idx, m2_free_idx;
    always @(*) begin
        m2_match_v    = 1'b0; m2_match_full = 1'b0; m2_match_idx = {MW{1'b0}};
        m2_free_v     = 1'b0; m2_free_idx   = {MW{1'b0}};
        m2_set_resv   = 4'b0000;
        m2_wb_hazard  = (wb_st_q != WB_IDLE) && (wb_laddr_q == m2_laddr);
        for (k_m2 = N_MSHR - 1; k_m2 >= 0; k_m2 = k_m2 - 1) begin
            if (mshr_st[k_m2] == MS_IDLE) begin
                m2_free_v   = 1'b1;
                m2_free_idx = k_m2[MW-1:0];
            end
        end
        for (k_m2 = 0; k_m2 < N_MSHR; k_m2 = k_m2 + 1) begin
            if (mshr_st[k_m2] != MS_IDLE) begin
                if (mshr_laddr[k_m2][SET_W+OFF_W-1:OFF_W] == m2_set) begin
                    m2_set_resv[mshr_way[k_m2]] = 1'b1;
                end
                if (mshr_laddr[k_m2] == m2_laddr) begin
                    m2_match_v   = 1'b1;
                    m2_match_idx = k_m2[MW-1:0];
                    if ((mshr_st[k_m2] == MS_DRAIN) || (mshr_scnt[k_m2] >= SUB_MAX[2:0]))
                        m2_match_full = 1'b1;
                end
            end
        end
    end

    wire m2_set_all_resv  = &m2_set_resv;
    wire m2_can_coalesce  = init_done_q && m2_miss_v_q && m2_match_v && !m2_match_full;
    wire m2_can_alloc     = init_done_q && m2_miss_v_q && !m2_match_v && m2_free_v && !m2_wb_hazard && !m2_set_all_resv &&
                            (wb_st_q == WB_IDLE) && (ctl_st_q == CTL_NORMAL) && !any_mshr_drain && !any_mshr_ready && (!m1_v_q || m1_saved_miss_q);
    wire m2_want_alloc    = m2_miss_v_q && !m2_match_v;
    wire m2_stall         = m2_miss_v_q && !(m2_can_coalesce || m2_can_alloc);

    // Ready-to-drain / Active-drain / Snoop-hazard scan
    reg          any_mshr_ready, any_mshr_drain, any_mshr_snoop_hit, all_mshr_idle;
    reg [MW-1:0] ready_mshr_idx, drain_mshr_idx;
    always @(*) begin
        any_mshr_ready = 1'b0; ready_mshr_idx = {MW{1'b0}};
        any_mshr_drain = 1'b0; drain_mshr_idx = {MW{1'b0}};
        any_mshr_snoop_hit = 1'b0;
        all_mshr_idle  = 1'b1;
        for (k_ctl = N_MSHR - 1; k_ctl >= 0; k_ctl = k_ctl - 1) begin
            if (mshr_st[k_ctl] != MS_IDLE) all_mshr_idle = 1'b0;
            if ((mshr_st[k_ctl] != MS_IDLE) && (mshr_laddr[k_ctl] == snoop_addr_q[31:OFF_W]))
                any_mshr_snoop_hit = 1'b1;
            if (mshr_st[k_ctl] == MS_READY) begin
                any_mshr_ready = 1'b1;
                ready_mshr_idx = k_ctl[MW-1:0];
            end
            if (mshr_st[k_ctl] == MS_DRAIN) begin
                any_mshr_drain = 1'b1;
                drain_mshr_idx = k_ctl[MW-1:0];
            end
        end
    end
    assign mshr_idle_o    = init_done_q && all_mshr_idle && !m2_miss_v_q && !m1_v_q && (ctl_st_q == CTL_NORMAL) && (wb_st_q == WB_IDLE);
    // Pure-FF flush_all_busy (fencei_pend_q & flush_act_q latch together on sys_is_fnci -> severs 13 ns br->f0_itlb_hit path!)
    assign flush_all_busy = flush_act_q || (wb_st_q != WB_IDLE);

    // AXI4 AR selector
    reg          ar_cand_v;
    reg [MW-1:0] ar_cand_idx;
    always @(*) begin
        ar_cand_v = 1'b0; ar_cand_idx = {MW{1'b0}};
        for (k_ar = N_MSHR - 1; k_ar >= 0; k_ar = k_ar - 1) begin
            if (mshr_st[k_ar] == MS_WAIT_AR) begin
                ar_cand_v   = 1'b1;
                ar_cand_idx = k_ar[MW-1:0];
            end
        end
    end

    // Optional 16-Entry RAM32M Stride Prefetcher (cleanly stripped when ENABLE_PREFETCH==0!)
    wire             pf_req_v_w, pf_dup_w;
    wire [3:0]       pf_resv_w;
    wire [31:OFF_W]  pf_req_laddr_w;
    wire [SET_W-1:0] pf_req_set_w = pf_req_laddr_w[SET_W+OFF_W-1:OFF_W];
    wire             pf_can_start;

    if (ENABLE_PREFETCH != 0) begin : g_pf
        wire             pf_clr_req   = pf_can_start || (pf_req_v_w && pf_dup_w);
        (* ram_style = "distributed" *) reg [25:0] pf_ram [0:15];
        reg [15:0]     pf_valid_q;
        reg            pf_req_v_q;
        reg [31:OFF_W] pf_req_laddr_q;

        wire [3:0]  pf_idx    = m2_miss_addr_q[10:7];
        wire [25:0] pf_entry  = pf_valid_q[pf_idx] ? pf_ram[pf_idx] : 26'd0;
        wire [15:0] pf_last   = pf_entry[15:0];
        wire [7:0]  pf_stride = pf_entry[23:16];
        wire [1:0]  pf_conf   = pf_entry[25:24];
        wire [15:0] pf_delta  = m2_laddr[15+OFF_W:OFF_W] - pf_last;
        wire        pf_in_rng = pf_valid_q[pf_idx] && (pf_delta[15:7] == 9'd0 || pf_delta[15:7] == 9'h1FF) && (pf_delta[7:0] != 8'd0);
        wire        pf_match  = pf_in_rng && (pf_delta[7:0] == pf_stride);

        wire [25:0] pf_ram_wd = pf_match
                                ? {(pf_conf == 2'd3 ? 2'd3 : (pf_conf + 2'd1)), pf_stride, m2_laddr[15+OFF_W:OFF_W]}
                                : {2'd1, (pf_in_rng ? pf_delta[7:0] : 8'd0), m2_laddr[15+OFF_W:OFF_W]};
        always @(posedge clk) begin
            if (rst_n && m2_can_alloc) pf_ram[pf_idx] <= pf_ram_wd;
        end

        always @(posedge clk) begin
            if (!rst_n) begin
                pf_valid_q <= 16'd0; pf_req_v_q <= 1'b0; pf_req_laddr_q <= {(32-OFF_W){1'b0}};
            end else begin
                if (m2_can_alloc) begin
                    pf_valid_q[pf_idx] <= 1'b1;
                    if (pf_match && (pf_conf >= 2'd1)) begin
                        pf_req_v_q     <= 1'b1;
                        pf_req_laddr_q <= m2_laddr + {{(32-OFF_W-8){pf_stride[7]}}, pf_stride};
                    end
                end else if (pf_clr_req && (ctl_st_q == CTL_NORMAL)) begin
                    pf_req_v_q <= 1'b0;
                end
            end
        end

        integer k_pf;
        reg       pf_dup_r;
        reg [3:0] pf_resv_r;
        always @(*) begin
            pf_dup_r  = (wb_st_q != WB_IDLE) && (wb_laddr_q == pf_req_laddr_q);
            pf_resv_r = 4'b0000;
            for (k_pf = 0; k_pf < N_MSHR; k_pf = k_pf + 1) begin
                if (mshr_st[k_pf] != MS_IDLE) begin
                    if (mshr_laddr[k_pf] == pf_req_laddr_q) pf_dup_r = 1'b1;
                    if (mshr_laddr[k_pf][SET_W+OFF_W-1:OFF_W] == pf_req_laddr_q[SET_W+OFF_W-1:OFF_W])
                        pf_resv_r[mshr_way[k_pf]] = 1'b1;
                end
            end
        end
        assign pf_req_v_w     = pf_req_v_q;
        assign pf_req_laddr_w = pf_req_laddr_q;
        assign pf_dup_w       = pf_dup_r;
        assign pf_resv_w      = pf_resv_r;
    end else begin : g_no_pf
        assign pf_req_v_w     = 1'b0;
        assign pf_req_laddr_w = {(32-OFF_W){1'b0}};
        assign pf_dup_w       = 1'b0;
        assign pf_resv_w      = 4'b0000;
    end

    // Sub-Request Queue 1R1W Access
    wire [SUB_AW-1:0] sub_ra   = {drain_mshr_idx, mshr_sidx[drain_mshr_idx]};
    wire [43:0]       sub_rd   = sub_ram[sub_ra];
    wire              sub_r_we = sub_rd[43];
    wire [2:0]        sub_r_wr = sub_rd[42:40];
    wire [3:0]        sub_r_id = sub_rd[39:36];
    wire [3:0]        sub_r_st = sub_rd[35:32];
    wire [31:0]       sub_r_wd = sub_rd[31:0];

    wire              sub_we_c = rst_n && (m2_can_coalesce || m2_can_alloc);
    wire [SUB_AW-1:0] sub_wa_c = m2_can_coalesce ? {m2_match_idx, mshr_scnt[m2_match_idx][1:0]}
                                                 : {m2_free_idx,  2'd0};
    wire [43:0]       sub_wd_c = {m2_miss_we_q, m2_miss_addr_q[4:2], m2_miss_id_q, m2_miss_wstrb_q, m2_miss_wdata_q};

    always @(posedge clk) begin
        if (sub_we_c) sub_ram[sub_wa_c] <= sub_wd_c;
    end

    // Control Action Flags (Mutually Exclusive BRAM Read/Write Port Sharing!)
    wire m1_bram_free    = !m1_v_q || m1_saved_miss_q;
    wire wb_needs_rd     = (wb_st_q == WB_RD);
    wire drain_step_v    = init_done_q && (ctl_st_q == CTL_NORMAL) && any_mshr_drain && m1_bram_free && !wb_needs_rd;
    wire drain_is_store  = drain_step_v && sub_r_we;
    wire drain_is_load   = drain_step_v && !sub_r_we;
    wire start_drain     = init_done_q && (ctl_st_q == CTL_NORMAL) && !any_mshr_drain && any_mshr_ready && m1_bram_free && !wb_needs_rd &&
                           !(m2_can_coalesce && (m2_match_idx == ready_mshr_idx));
    wire snoop_can_start = init_done_q && (ctl_st_q == CTL_NORMAL) && !any_mshr_drain && !any_mshr_ready && !m2_want_alloc &&
                           snoop_pend_q && !m1_v_q && !m2_miss_v_q && (wb_st_q == WB_IDLE) && !any_mshr_snoop_hit;
    wire flush_can_start = init_done_q && (ctl_st_q == CTL_NORMAL) && !any_mshr_drain && !any_mshr_ready && !m2_want_alloc &&
                           !snoop_pend_q && flush_act_q && !m1_v_q && !m2_miss_v_q && (wb_st_q == WB_IDLE) && all_mshr_idle;
    assign pf_can_start  = (ENABLE_PREFETCH != 0) && init_done_q && (ctl_st_q == CTL_NORMAL) && !any_mshr_drain && !any_mshr_ready &&
                           !snoop_pend_q && !flush_act_q && !req_v && !m1_v_q && !m2_miss_v_q && (wb_st_q == WB_IDLE) &&
                           pf_req_v_w && (mshr_st[N_MSHR-1] == MS_IDLE) && !pf_dup_w && !(&pf_resv_w);

    wire bg_busy = !init_done_q || wb_needs_rd || (ctl_st_q != CTL_NORMAL) || any_mshr_drain || any_mshr_ready ||
                   snoop_req_v || snoop_pend_q || flush_all_v || flush_act_q || m2_want_alloc;

    wire m1_wr_same_beat = m1_v_q && !m1_saved_miss_q && m1_we_q && !req_is_vipt && !req_we;
    assign req_rdy = !m2_stall && !m1_saved_miss_q && !m1_nv_miss_ff && !bg_busy && !m1_wr_same_beat;

    // ---- Clean 4-Way Single-Read, Single-Write 64-Bit SDP RAMB36E1 + RAMB18E1 Block ----
    wire [3:0] m1_wr_hit_w = m1_st_hit_ff ? st_wh : 4'b0000;
    wire [3:0] drain_wr_w  = drain_is_store ? (4'b0001 << mshr_way[drain_mshr_idx]) : 4'b0000;

    assign m_axi_rready = !((|m1_wr_hit_w) || (|drain_wr_w));
    wire          axi_r_fire  = m_axi_rvalid && m_axi_rready;
    wire [MW-1:0] axi_r_m     = m_axi_rid[MW-1:0];
    wire          axi_r_ok    = axi_r_fire && (mshr_st[axi_r_m] == MS_WAIT_R);
    wire [3:0]    axi_r_wr_w  = axi_r_ok ? (4'b0001 << mshr_way[axi_r_m]) : 4'b0000;

    // Single Shared Read Address (Tag set + PLRU + 64-bit Data beat)
    wire rd_cpu_c = req_v && req_rdy;
    wire fl_rd_c  = flush_can_start || (ctl_st_q == CTL_FL_RD) || (ctl_st_q == CTL_FL_CHK);
    wire [SET_W-1:0] bram_t_ra =
        wb_needs_rd     ? wb_laddr_q[SET_W+OFF_W-1:OFF_W] :
        rd_cpu_c        ? req_addr[SET_W+OFF_W-1:OFF_W]   :
        m2_can_alloc    ? m2_set                          :
        drain_is_load   ? mshr_laddr[drain_mshr_idx][SET_W+OFF_W-1:OFF_W] :
        snoop_can_start ? snoop_addr_q[SET_W+OFF_W-1:OFF_W] :
        fl_rd_c         ? flush_set_q :
                          pf_req_set_w;

    wire [1:0] bram_beat_ra =
        wb_needs_rd   ? wb_beat_q     :
        rd_cpu_c      ? req_addr[4:3] :
        drain_is_load ? sub_r_wr[2:1] : 2'd0;

    wire [BEAT_AW-1:0] bram_d_ra = {bram_t_ra, bram_beat_ra};

    // Single Write Port for Data Ways 0..3 (native RAMB36E1 8-bit byte write enables!)
    wire [7:0]  m1_bwe    = m1_wrd[0] ? {m1_wstrb_q, 4'b0000} : {4'b0000, m1_wstrb_q};
    wire [63:0] m1_wdat64 = {m1_wdata_q, m1_wdata_q};
    wire [7:0]  dr_bwe    = sub_r_wr[0] ? {sub_r_st, 4'b0000} : {4'b0000, sub_r_st};
    wire [63:0] dr_wdat64 = {sub_r_wd, sub_r_wd};

    wire [BEAT_AW-1:0] d_wa_c =
        (|m1_wr_hit_w) ? {m1_set, m1_wrd[2:1]} :
        (|drain_wr_w)  ? {mshr_laddr[drain_mshr_idx][SET_W+OFF_W-1:OFF_W], sub_r_wr[2:1]} :
                         {mshr_laddr[axi_r_m][SET_W+OFF_W-1:OFF_W], mshr_rbeat[axi_r_m]};
    wire [63:0] d_wd_c =
        (|m1_wr_hit_w) ? m1_wdat64 :
        (|drain_wr_w)  ? dr_wdat64 : m_axi_rdata;
    wire [7:0] d_bwe_w [0:3];
    for (gw = 0; gw < 4; gw = gw + 1) begin : g_dbwe
        assign d_bwe_w[gw] = !rst_n          ? 8'h00 :
                             m1_wr_hit_w[gw] ? m1_bwe :
                             drain_wr_w[gw]  ? dr_bwe :
                             axi_r_wr_w[gw]  ? 8'hFF  : 8'h00;
    end

    // Victim / Snoop / Prefetch Combinational Resolution (drives 4-Way tag write ports!)
    integer k_wk;
    reg [3:0] wk_resv;
    wire [SET_W-1:0] alloc_set = mshr_laddr[alloc_mshr_q][SET_W+OFF_W-1:OFF_W];
    always @(*) begin
        wk_resv = 4'b0000;
        for (k_wk = 0; k_wk < N_MSHR; k_wk = k_wk + 1) begin
            if ((k_wk[MW-1:0] != alloc_mshr_q) && (mshr_st[k_wk] != MS_IDLE) &&
                (mshr_laddr[k_wk][SET_W+OFF_W-1:OFF_W] == alloc_set)) begin
                wk_resv[mshr_way[k_wk]] = 1'b1;
            end
        end
    end

    wire [3:0] alloc_hit_w;
    for (gw = 0; gw < 4; gw = gw + 1) begin : g_alloc_hit
        assign alloc_hit_w[gw] = bram_v_q[gw] && (bram_tg_q[gw] == mshr_laddr[alloc_mshr_q][31:SET_W+OFF_W]);
    end
    wire       alloc_hit_c   = |alloc_hit_w;
    wire [1:0] alloc_hit_way = {alloc_hit_w[2] | alloc_hit_w[3], alloc_hit_w[1] | alloc_hit_w[3]};
    wire [1:0] alloc_way_c   = pick_way4(wk_resv, bram_v_q, bram_plru_q);
    wire [1:0] alloc_way_eff = alloc_hit_c ? alloc_hit_way : alloc_way_c;
    wire [3:0] pf_hit_w;
    wire [3:0] snp_h;
    for (gw = 0; gw < 4; gw = gw + 1) begin : g_pf_snp
        assign pf_hit_w[gw] = bram_v_q[gw] && (bram_tg_q[gw] == pf_req_laddr_w[31:SET_W+OFF_W]);
        assign snp_h[gw]    = bram_v_q[gw] && (bram_tg_q[gw] == snoop_addr_q[31:SET_W+OFF_W]);
    end
    wire       pf_hit_c  = |pf_hit_w;
    wire [1:0] pf_way_c  = pick_way4(pf_resv_w, bram_v_q, bram_plru_q);
    wire       snp_hit_c = |snp_h;
    wire [1:0] snp_way_c = {snp_h[2] | snp_h[3], snp_h[1] | snp_h[3]};

    wire finish_pf_zero = start_drain && (mshr_scnt[ready_mshr_idx] == 3'd0);
    wire finish_st_last = drain_is_store && ({1'b0, mshr_sidx[drain_mshr_idx]} + 3'd1 >= mshr_scnt[drain_mshr_idx]);
    wire finish_ld_last = (ctl_st_q == CTL_DRAIN_RD) && ({1'b0, mshr_sidx[drain_mshr_q]} + 3'd1 >= mshr_scnt[drain_mshr_q]);
    wire tag_inst_fire  = init_done_q && (finish_pf_zero || finish_st_last || finish_ld_last);
    wire [MW-1:0]    tag_inst_m  = finish_pf_zero ? ready_mshr_idx : (finish_st_last ? drain_mshr_idx : drain_mshr_q);
    wire [SET_W-1:0] tag_inst_sa = mshr_laddr[tag_inst_m][SET_W+OFF_W-1:OFF_W];
    wire [TAG_W-1:0] tag_inst_tg = mshr_laddr[tag_inst_m][31:SET_W+OFF_W];
    wire             tag_inst_dr = finish_st_last ? 1'b1 : (finish_ld_last ? mshr_dirty[drain_mshr_q] : 1'b0);

    wire ctl_alloc_v = init_done_q && (ctl_st_q == CTL_ALLOC_WK);
    wire ctl_pf_go_v = (ENABLE_PREFETCH != 0) && init_done_q && (ctl_st_q == CTL_PF_CHK) && !pf_hit_c;
    wire ctl_snp_v   = init_done_q && (ctl_st_q == CTL_SNP_RD);
    wire fl_dirty_c  = bram_v_q[flush_way_q] && bram_dr_q[flush_way_q];
    wire [TAG_W-1:0] fl_tag_c = bram_tg_q[flush_way_q];
    wire ctl_fl_cln  = init_done_q && (ctl_st_q == CTL_FL_CHK) && fl_dirty_c;

    wire [3:0] tag_we;
    for (gw = 0; gw < 4; gw = gw + 1) begin : g_tag_we
        assign tag_we[gw] = rst_n && (
            !init_done_q ||
            m1_wr_hit_w[gw] ||
            (tag_inst_fire && (mshr_way[tag_inst_m] == gw[1:0])) ||
            (ctl_alloc_v   && (alloc_way_eff == gw[1:0])) ||
            (ctl_pf_go_v   && (pf_way_c == gw[1:0])) ||
            (ctl_snp_v     &&  snp_h[gw]) ||
            (ctl_fl_cln    && (flush_way_q == gw[1:0]))
        );
    end
    wire [SET_W-1:0] tag_wa_c =
        !init_done_q  ? init_cnt_q :
        m1_st_hit_ff  ? m1_set :
        tag_inst_fire ? tag_inst_sa :
        ctl_alloc_v   ? alloc_set :
        ctl_pf_go_v   ? pf_req_set_w :
        ctl_fl_cln    ? flush_set_q :
                        snoop_addr_q[SET_W+OFF_W-1:OFF_W];
    wire [TAG_W+1:0] tag_wd_c =
        !init_done_q  ? {(TAG_W+2){1'b0}} :
        m1_st_hit_ff  ? {1'b1, 1'b1, m1_st_tag} :
        tag_inst_fire ? {1'b1, tag_inst_dr, tag_inst_tg} :
        ctl_fl_cln    ? {1'b1, 1'b0, fl_tag_c} :
        ctl_snp_v     ? {~snoop_inv_q, 1'b0, snoop_addr_q[31:SET_W+OFF_W]} :
                        {(TAG_W+2){1'b0}}; // invalidate evicted slot immediately!

    // Single Write Port for 3x RAM128X1D plru_ram! (Spectre fence suppresses speculative PLRU perturbation!)
    wire             plru_we_c  = rst_n && init_done_q && ((m1_hit && !(m1_is_vipt_q && m1_no_alloc_i)) || tag_inst_fire);
    wire [SET_W-1:0] plru_wa_c  = m1_hit ? m1_set : tag_inst_sa;
    wire [1:0]       plru_way_c = m1_hit ? m1_hit_way : mshr_way[tag_inst_m];
    wire [2:0]       plru_wd_c  = upd_plru4(bram_plru_q[2:1], plru_way_c);

    // Explicit 4-Way 1R1W clk_2x SDP BRAMs (4x RAMB36E1 Data + 4x RAMB18E1 Tag = 6.0 BRAM36-eq!)
    // ph0_2x: Port A array read | ph1_2x: DOA_REG/DOB_REG latch + Port B write (EN_const1=0, REGCEB=ph1_2x!)
    wire dc_rd_en = rst_2x_n && ph0_2x;
    wire [3:0] unused_bram_p;
    for (gw = 0; gw < 4; gw = gw + 1) begin : g_dc_bram
        wire [31:0] t_do_raw;
        wire [1:0]  u_tpa, u_tpb;
        wire [3:0]  u_dpa, u_dpb;

        RAMB18E1 #(
            .RAM_MODE("SDP"), .READ_WIDTH_A(36), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(36),
            .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
        ) u_dc_tag (
            .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
            .ENARDEN(dc_rd_en), .ENBWREN(rst_2x_n && ph1_2x && tag_we[gw]),
            .REGCEAREGCE(ph1_2x), .REGCEB(ph1_2x),
            .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
            .ADDRARDADDR({2'b00, bram_t_ra, 5'b00000}), .ADDRBWRADDR({2'b00, tag_wa_c, 5'b00000}),
            .DIADI(tag_wd_c[15:0]), .DIPADIP(2'd0), .DIBDI({10'd0, tag_wd_c[21:16]}), .DIPBDIP(2'd0),
            .WEA(2'b00), .WEBWE({4{tag_we[gw]}}),
            .DOADO(t_do_raw[15:0]), .DOPADOP(u_tpa), .DOBDO(t_do_raw[31:16]), .DOPBDOP(u_tpb)
        );
        assign bram_t_q[gw] = t_do_raw[TAG_W+1:0];

        RAMB36E1 #(
            .RAM_MODE("SDP"), .READ_WIDTH_A(72), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(72),
            .DOA_REG(1), .DOB_REG(1), .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST")
        ) u_dc_data (
            .CLKARDCLK(clk_2x), .CLKBWRCLK(clk_2x),
            .ENARDEN(dc_rd_en), .ENBWREN(rst_2x_n && ph1_2x && (|d_bwe_w[gw])),
            .REGCEAREGCE(ph1_2x), .REGCEB(ph1_2x),
            .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
            .ADDRARDADDR({1'b0, bram_d_ra, 6'b000000}), .ADDRBWRADDR({1'b0, d_wa_c, 6'b000000}),
            .DIADI(d_wd_c[31:0]), .DIPADIP(4'd0), .DIBDI(d_wd_c[63:32]), .DIPBDIP(4'd0),
            .WEA(4'd0), .WEBWE(d_bwe_w[gw]),
            .DOADO(bram_d_q[gw][31:0]), .DOPADOP(u_dpa), .DOBDO(bram_d_q[gw][63:32]), .DOPBDOP(u_dpb)
        );
        assign unused_bram_p[gw] = |{t_do_raw[31:22], u_tpa, u_tpb, u_dpa, u_dpb};
    end

    // Single Shared 32-Bit Data Read Mux across M1 Hit, MSHR Drain, and Reg Rsp!
    wire             alloc_vic_v_c   = bram_v_q[alloc_way_c];
    wire             alloc_vic_dr_c  = bram_dr_q[alloc_way_c];
    wire [TAG_W-1:0] alloc_vic_tag_c = bram_tg_q[alloc_way_c];
    wire             snp_vic_dr_c    = bram_dr_q[snp_way_c];
    wire             pf_vic_v_c      = bram_v_q[pf_way_c];
    wire             pf_vic_dr_c     = bram_dr_q[pf_way_c];
    wire [TAG_W-1:0] pf_vic_tag_c    = bram_tg_q[pf_way_c];
    wire             dr_st_rsp_c     = (ctl_st_q == CTL_NORMAL) && drain_is_store;
    wire             dr_ld_rsp_c     = (ctl_st_q == CTL_DRAIN_RD);
    wire [1:0]       rd_way_s        = dr_ld_rsp_c ? drain_way_q : m1_hit_way;
    wire             rd_hi_s         = dr_ld_rsp_c ? drain_whi_q : m1_wrd[0];
    wire [63:0]      rd_d64          = bram_d_q[rd_way_s];
    wire [31:0]      dc_rd_word      = rd_hi_s ? rd_d64[63:32] : rd_d64[31:0];

    assign ld_drain_v_o   = init_done_q && dr_ld_rsp_c;
    assign ld_drain_id_o  = drain_id_q;
    assign m1_rdata_o     = dc_rd_word;
    assign dr_rdata_o     = dc_rd_word;
    assign rsp_comb_v     = 1'b0;
    assign rsp_comb_id    = 4'd0;
    assign rsp_comb_rdata = 32'd0;

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_dc_p = |{unused_bram_p, dr_st_rsp_c,
                         m_axi_rid[3:1], m_axi_rresp, m_axi_bid, m_axi_bresp,
                         m2_miss_addr_q[1:0], snoop_addr_q[4:0]};
    /* verilator lint_on UNUSEDSIGNAL */

    always @(posedge clk) begin
        bram_plru_q <= plru_ram[bram_t_ra];
        if (!init_done_q)   plru_ram[init_cnt_q] <= 3'd0;
        else if (plru_we_c) plru_ram[plru_wa_c]  <= plru_wd_c;
    end

    // ---- Explicit CE-Gated FDRE for 64b AXI WDATA & 32b Reg RDATA ----
    wire        wb_wdata_ce  = init_done_q && (wb_st_q == WB_SEND) && !m_axi_wvalid;
    wire [63:0] wb_wdata_mux = bram_d_q[wb_way_q];
    wire        rsp_rd_ce    = init_done_q && ((m1_hit && !m1_we_q && !m1_is_vipt_q) || dr_ld_rsp_c);
    wire [31:0] rsp_rd_mux   = dc_rd_word;
`ifdef SYNTHESIS
    wire [63:0] axi_wdata_q;
    wire [31:0] rsp_rdata_q;
    genvar gwd;
    for (gwd = 0; gwd < 64; gwd = gwd + 1) begin : g_wd_ff
        FDRE #(.INIT(1'b0)) u_wd (.C(clk), .CE(wb_wdata_ce), .R(1'b0), .D(wb_wdata_mux[gwd]), .Q(axi_wdata_q[gwd]));
    end
    for (gwd = 0; gwd < 32; gwd = gwd + 1) begin : g_rd_ff
        FDRE #(.INIT(1'b0)) u_rd (.C(clk), .CE(rsp_rd_ce), .R(1'b0), .D(rsp_rd_mux[gwd]), .Q(rsp_rdata_q[gwd]));
    end
    always @(*) begin
        m_axi_wdata = axi_wdata_q;
        rsp_rdata   = rsp_rdata_q;
    end
`else
    always @(posedge clk) begin
        if (wb_wdata_ce) m_axi_wdata <= wb_wdata_mux;
        if (rsp_rd_ce)   rsp_rdata   <= rsp_rd_mux;
    end
`endif

    // ---- Reset-Free Payload Registers (slashes D$ CtrlSets 17 -> ~5!) ----
    always @(posedge clk) begin
        if (init_done_q) begin
            if (snoop_req_v && !snoop_pend_q) begin
                snoop_inv_q  <= snoop_invalidate;
                snoop_addr_q <= snoop_addr;
            end
            if (req_v && req_rdy) begin
                m1_we_q      <= req_we;
                m1_is_vipt_q <= req_is_vipt;
                m1_addr_q    <= req_addr;
                m1_wdata_q   <= req_wdata;
                m1_wstrb_q   <= req_wstrb;
                m1_id_q      <= req_id;
            end else if (m1_miss_now && m2_miss_v_q) begin
                m1_is_vipt_q              <= 1'b0;
                m1_addr_q[31:SET_W+OFF_W] <= m1_tag;
            end
            if (m1_hit) begin
                rsp_id <= m1_id_q;
            end else if ((ctl_st_q == CTL_NORMAL) && drain_step_v && drain_is_store) begin
                rsp_id <= sub_r_id;
            end else if (ctl_st_q == CTL_DRAIN_RD) begin
                rsp_id <= drain_id_q;
            end
            if (m1_miss && !m2_miss_v_q) begin
                m2_miss_we_q    <= m1_we_q;
                m2_miss_addr_q  <= {m1_tag, m1_addr_q[SET_W+OFF_W-1:0]};
                m2_miss_wdata_q <= m1_wdata_q;
                m2_miss_wstrb_q <= m1_wstrb_q;
                m2_miss_id_q    <= m1_id_q;
            end
            if (!m2_can_coalesce && m2_can_alloc) begin
                mshr_laddr[m2_free_idx] <= m2_laddr;
                alloc_mshr_q            <= m2_free_idx;
            end else if ((ctl_st_q == CTL_PF_CHK) && (ENABLE_PREFETCH != 0) && !pf_hit_c) begin
                mshr_laddr[N_MSHR-1] <= pf_req_laddr_w;
                mshr_way[N_MSHR-1]   <= pf_way_c;
            end
            if (ctl_st_q == CTL_ALLOC_WK) begin
                mshr_way[alloc_mshr_q] <= alloc_way_eff;
            end
            if (!m_axi_arvalid && ar_cand_v) begin
                m_axi_arid   <= {{(4-MW){1'b0}}, ar_cand_idx};
                m_axi_araddr <= {mshr_laddr[ar_cand_idx], {OFF_W{1'b0}}};
            end
            if ((ctl_st_q == CTL_NORMAL) && drain_step_v && !drain_is_store) begin
                drain_mshr_q <= drain_mshr_idx;
                drain_id_q   <= sub_r_id;
                drain_whi_q  <= sub_r_wr[0];
                drain_way_q  <= mshr_way[drain_mshr_idx];
            end
            if ((ctl_st_q == CTL_ALLOC_WK) && !alloc_hit_c && alloc_vic_v_c && alloc_vic_dr_c) begin
                wb_laddr_q    <= {alloc_vic_tag_c, alloc_set};
                wb_way_q      <= alloc_way_c;
                wb_mshr_q     <= alloc_mshr_q;
                m_axi_awaddr  <= {alloc_vic_tag_c, alloc_set, {OFF_W{1'b0}}};
            end else if ((ctl_st_q == CTL_SNP_RD) && snp_hit_c && snp_vic_dr_c) begin
                wb_laddr_q    <= snoop_addr_q[31:OFF_W];
                wb_way_q      <= snp_way_c;
                m_axi_awaddr  <= {snoop_addr_q[31:OFF_W], {OFF_W{1'b0}}};
            end else if ((ctl_st_q == CTL_FL_CHK) && fl_dirty_c) begin
                wb_laddr_q    <= {fl_tag_c, flush_set_q};
                wb_way_q      <= flush_way_q;
                m_axi_awaddr  <= {fl_tag_c, flush_set_q, {OFF_W{1'b0}}};
            end else if ((ctl_st_q == CTL_PF_CHK) && (ENABLE_PREFETCH != 0) && !pf_hit_c && pf_vic_v_c && pf_vic_dr_c) begin
                wb_laddr_q    <= {pf_vic_tag_c, pf_req_set_w};
                wb_way_q      <= pf_way_c;
                wb_mshr_q     <= N_MSHR[MW-1:0] - {{(MW-1){1'b0}}, 1'b1};
                m_axi_awaddr  <= {pf_vic_tag_c, pf_req_set_w, {OFF_W{1'b0}}};
            end
        end
    end

    // ---- Main Sequential Control FSMs (Minimal Reset FFs!) ----
`ifndef SYNTHESIS
    reg [31:0] perf_hits_q, perf_misses_q, perf_coalesces_q, perf_writebacks_q, perf_prefetches_q;
    assign perf_hits       = perf_hits_q;
    assign perf_misses     = perf_misses_q;
    assign perf_coalesces  = perf_coalesces_q;
    assign perf_writebacks = perf_writebacks_q;
    assign perf_prefetches = perf_prefetches_q;
`else
    assign perf_hits       = 32'd0;
    assign perf_misses     = 32'd0;
    assign perf_coalesces  = 32'd0;
    assign perf_writebacks = 32'd0;
    assign perf_prefetches = 32'd0;
`endif
    integer ii;

    always @(posedge clk) begin
        if (!rst_n) begin
            init_done_q <= 1'b0; init_cnt_q <= {SET_W{1'b0}};
            for (ii = 0; ii < N_MSHR; ii = ii + 1) begin
                mshr_st[ii]    <= MS_IDLE;
                mshr_rbeat[ii] <= 2'd0;
                mshr_dirty[ii] <= 1'b0;
                mshr_scnt[ii]  <= 3'd0;
                mshr_sidx[ii]  <= 2'd0;
            end
            wb_st_q <= WB_IDLE; wb_beat_q <= 2'd0; wb_is_snoop_q <= 1'b0; wb_is_flush_q <= 1'b0;
            m1_v_q <= 1'b0; m1_saved_miss_q <= 1'b0; m2_miss_v_q <= 1'b0;
            ctl_st_q <= CTL_NORMAL; snoop_pend_q <= 1'b0;
            flush_act_q <= 1'b0; flush_set_q <= {SET_W{1'b0}}; flush_way_q <= 2'd0;
            rsp_v <= 1'b0; rsp_rdata64 <= 64'd0; rsp_is_miss_fill <= 1'b0;
            snoop_ack_v <= 1'b0; snoop_dirty_wb <= 1'b0;
            m_axi_arvalid <= 1'b0; m_axi_awvalid <= 1'b0; m_axi_wvalid <= 1'b0; m_axi_wlast <= 1'b0;
`ifndef SYNTHESIS
            perf_hits_q <= 32'd0; perf_misses_q <= 32'd0; perf_coalesces_q <= 32'd0;
            perf_writebacks_q <= 32'd0; perf_prefetches_q <= 32'd0;
`endif
        end else if (!init_done_q) begin
            if (init_cnt_q == (SETS[SET_W-1:0] - {{(SET_W-1){1'b0}}, 1'b1})) init_done_q <= 1'b1;
            else init_cnt_q <= init_cnt_q + {{(SET_W-1){1'b0}}, 1'b1};
        end else begin
            rsp_v <= 1'b0; rsp_is_miss_fill <= 1'b0;
            snoop_ack_v <= 1'b0; snoop_dirty_wb <= 1'b0;

            if (snoop_req_v && !snoop_pend_q) snoop_pend_q <= 1'b1;
            if (flush_all_v && !flush_act_q) begin
                flush_act_q <= 1'b1;
                flush_set_q <= {SET_W{1'b0}};
                flush_way_q <= 2'd0;
            end

            // A. M0 -> M1 Hit / Miss Pipeline (decoupled from req_rdy via 1-bit m1_saved_miss_q!)
            if (req_v && req_rdy) begin
                m1_v_q          <= 1'b1;
                m1_saved_miss_q <= 1'b0;
            end else if (m1_miss && m2_miss_v_q) begin
                m1_v_q          <= 1'b1;
                m1_saved_miss_q <= 1'b1;
            end else begin
                m1_v_q          <= 1'b0;
                m1_saved_miss_q <= 1'b0;
            end

            if (m1_hit) begin
`ifndef SYNTHESIS
                perf_hits_q      <= perf_hits_q + 32'd1;
`endif
                if (!(m1_we_q && !m1_is_vipt_q && (m1_id_q == 4'hE))) begin
                    rsp_v            <= 1'b1;
                    rsp_is_miss_fill <= 1'b0;
                end
            end

            if (m1_miss && !m2_miss_v_q) begin
                m2_miss_v_q <= 1'b1;
            end

            // B. M2 Stage: Coalesce OR Allocate MSHR
            if (m2_can_coalesce) begin
                m2_miss_v_q <= 1'b0;
`ifndef SYNTHESIS
                perf_coalesces_q <= perf_coalesces_q + 32'd1;
`endif
                mshr_scnt[m2_match_idx] <= mshr_scnt[m2_match_idx] + 3'd1;
            end else if (m2_can_alloc) begin
                m2_miss_v_q <= 1'b0;
`ifndef SYNTHESIS
                perf_misses_q <= perf_misses_q + 32'd1;
`endif
                mshr_st[m2_free_idx]    <= MS_WAIT_WB;
                mshr_rbeat[m2_free_idx] <= 2'd0;
                mshr_dirty[m2_free_idx] <= 1'b0;
                mshr_scnt[m2_free_idx]  <= 3'd1;
                mshr_sidx[m2_free_idx]  <= 2'd0;
                ctl_st_q                <= CTL_ALLOC_WK;
            end

            // C. AXI4 64-Bit Read Channel (Streams R Beats Straight Into RAMB36E1!)
            if (!m_axi_arvalid && ar_cand_v) begin
                m_axi_arvalid        <= 1'b1;
                mshr_st[ar_cand_idx] <= MS_WAIT_R;
            end else if (m_axi_arvalid && m_axi_arready) begin
                m_axi_arvalid <= 1'b0;
            end

            if (axi_r_fire && (mshr_st[axi_r_m] == MS_WAIT_R)) begin
                mshr_rbeat[axi_r_m] <= mshr_rbeat[axi_r_m] + 2'd1;
                if (m_axi_rlast) mshr_st[axi_r_m] <= MS_READY;
            end

            // D. Streaming Dirty Victim Writeback FSM
            case (wb_st_q)
                WB_IDLE: ;
                WB_RD: begin
                    if (m_axi_awvalid && m_axi_awready) m_axi_awvalid <= 1'b0;
                    wb_st_q <= WB_SEND;
                end
                WB_SEND: begin
                    if (m_axi_awvalid && m_axi_awready) m_axi_awvalid <= 1'b0;
                    if (!m_axi_wvalid) begin
                        m_axi_wvalid <= 1'b1;
                        m_axi_wlast  <= (wb_beat_q == 2'd3);
                    end else if (m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                        m_axi_wlast  <= 1'b0;
                        if (wb_beat_q == 2'd3) begin
                            wb_st_q <= WB_WAITB;
                        end else begin
                            wb_beat_q <= wb_beat_q + 2'd1;
                            wb_st_q   <= WB_RD;
                        end
                    end
                end
                WB_WAITB: begin
                    if (m_axi_awvalid && m_axi_awready) m_axi_awvalid <= 1'b0;
                    if (m_axi_bvalid && m_axi_bready) begin
                        wb_st_q <= WB_IDLE;
                        if (wb_is_snoop_q) begin
                            snoop_ack_v    <= 1'b1;
                            snoop_dirty_wb <= 1'b1;
                            snoop_pend_q   <= 1'b0;
                            wb_is_snoop_q  <= 1'b0;
                            ctl_st_q       <= CTL_NORMAL;
                        end else if (wb_is_flush_q) begin
                            wb_is_flush_q <= 1'b0;
                            if (flush_way_q != 2'd3) begin
                                flush_way_q <= flush_way_q + 2'd1;
                                ctl_st_q    <= CTL_FL_RD;
                            end else if (flush_set_q == (SETS[SET_W-1:0] - {{(SET_W-1){1'b0}}, 1'b1})) begin
                                flush_act_q <= 1'b0;
                                ctl_st_q    <= CTL_NORMAL;
                            end else begin
                                flush_set_q <= flush_set_q + {{(SET_W-1){1'b0}}, 1'b1};
                                flush_way_q <= 2'd0;
                                ctl_st_q    <= CTL_FL_RD;
                            end
                        end else begin
                            mshr_st[wb_mshr_q] <= MS_WAIT_AR;
                        end
                    end
                end
                default: wb_st_q <= WB_IDLE;
            endcase

            // E. Victim-Alloc, Coalesced Drain, Snoop, FENCE.I Dirty-Clean, and Prefetch FSM
            case (ctl_st_q)
                CTL_NORMAL: begin
                    if (drain_step_v) begin
                        if (drain_is_store) begin
                            mshr_dirty[drain_mshr_idx] <= 1'b1;
                            rsp_v            <= 1'b1;
                            rsp_is_miss_fill <= 1'b1;
                            if (finish_st_last) mshr_st[drain_mshr_idx] <= MS_IDLE;
                            else                mshr_sidx[drain_mshr_idx] <= mshr_sidx[drain_mshr_idx] + 2'd1;
                        end else begin
                            ctl_st_q <= CTL_DRAIN_RD;
                        end
                    end else if (start_drain) begin
                        if (mshr_scnt[ready_mshr_idx] == 3'd0) mshr_st[ready_mshr_idx] <= MS_IDLE;
                        else                                   mshr_st[ready_mshr_idx] <= MS_DRAIN;
                    end else if (snoop_can_start) begin
                        ctl_st_q <= CTL_SNP_RD;
                    end else if (flush_can_start) begin
                        ctl_st_q <= CTL_FL_CHK;
                    end else if (pf_can_start) begin
                        ctl_st_q <= CTL_PF_CHK;
                    end
                end

                CTL_ALLOC_WK: begin
                    if (alloc_hit_c) begin
                        // Line already installed in cache (e.g., older MSHR finished draining while M2 waited):
                        // reuse existing way in-place (preserving dirty bit!) -> 0 duplicate tags, 0 lost dirty data!
                        mshr_dirty[alloc_mshr_q] <= bram_dr_q[alloc_hit_way];
                        mshr_st[alloc_mshr_q]    <= MS_READY;
                    end else if (alloc_vic_v_c && alloc_vic_dr_c) begin
                        wb_st_q         <= WB_RD;
                        wb_beat_q       <= 2'd0;
                        wb_is_snoop_q   <= 1'b0;
                        wb_is_flush_q   <= 1'b0;
                        m_axi_awvalid   <= 1'b1;
`ifndef SYNTHESIS
                        perf_writebacks_q <= perf_writebacks_q + 32'd1;
`endif
                    end else begin
                        mshr_st[alloc_mshr_q] <= MS_WAIT_AR;
                    end
                    ctl_st_q <= CTL_NORMAL;
                end

                CTL_DRAIN_RD: begin
                    rsp_v            <= 1'b1;
                    rsp_is_miss_fill <= 1'b1;
                    if (finish_ld_last) mshr_st[drain_mshr_q]   <= MS_IDLE;
                    else                mshr_sidx[drain_mshr_q] <= mshr_sidx[drain_mshr_q] + 2'd1;
                    ctl_st_q <= CTL_NORMAL;
                end

                CTL_SNP_RD: begin
                    if (snp_hit_c) begin
                        if (snp_vic_dr_c) begin
                            wb_st_q         <= WB_RD;
                            wb_beat_q       <= 2'd0;
                            wb_is_snoop_q   <= 1'b1;
                            wb_is_flush_q   <= 1'b0;
                            m_axi_awvalid   <= 1'b1;
`ifndef SYNTHESIS
                            perf_writebacks_q <= perf_writebacks_q + 32'd1;
`endif
                            ctl_st_q        <= CTL_SNP_WB;
                        end else begin
                            snoop_ack_v    <= 1'b1;
                            snoop_dirty_wb <= 1'b0;
                            snoop_pend_q   <= 1'b0;
                            ctl_st_q       <= CTL_NORMAL;
                        end
                    end else begin
                        snoop_ack_v    <= 1'b1;
                        snoop_dirty_wb <= 1'b0;
                        snoop_pend_q   <= 1'b0;
                        ctl_st_q       <= CTL_NORMAL;
                    end
                end

                CTL_SNP_WB: ;

                CTL_FL_RD: begin
                    ctl_st_q <= CTL_FL_CHK;
                end

                CTL_FL_CHK: begin
                    if (fl_dirty_c) begin
                        wb_st_q         <= WB_RD;
                        wb_beat_q       <= 2'd0;
                        wb_is_snoop_q   <= 1'b0;
                        wb_is_flush_q   <= 1'b1;
                        m_axi_awvalid   <= 1'b1;
`ifndef SYNTHESIS
                        perf_writebacks_q <= perf_writebacks_q + 32'd1;
`endif
                        ctl_st_q        <= CTL_SNP_WB;
                    end else if (flush_way_q != 2'd3) begin
                        flush_way_q <= flush_way_q + 2'd1;
                    end else if (flush_set_q == (SETS[SET_W-1:0] - {{(SET_W-1){1'b0}}, 1'b1})) begin
                        flush_act_q <= 1'b0;
                        ctl_st_q    <= CTL_NORMAL;
                    end else begin
                        flush_set_q <= flush_set_q + {{(SET_W-1){1'b0}}, 1'b1};
                        flush_way_q <= 2'd0;
                        ctl_st_q    <= CTL_FL_RD;
                    end
                end

                CTL_PF_CHK: begin
                    if (ENABLE_PREFETCH == 0 || pf_hit_c) begin
                        ctl_st_q <= CTL_NORMAL;
                    end else begin
                        mshr_rbeat[N_MSHR-1] <= 2'd0;
                        mshr_dirty[N_MSHR-1] <= 1'b0;
                        mshr_scnt[N_MSHR-1]  <= 3'd0;
                        mshr_sidx[N_MSHR-1]  <= 2'd0;
`ifndef SYNTHESIS
                        perf_prefetches_q    <= perf_prefetches_q + 32'd1;
`endif

                        if (pf_vic_v_c && pf_vic_dr_c) begin
                            mshr_st[N_MSHR-1] <= MS_WAIT_WB;
                            wb_st_q           <= WB_RD;
                            wb_beat_q         <= 2'd0;
                            wb_is_snoop_q     <= 1'b0;
                            wb_is_flush_q     <= 1'b0;
                            m_axi_awvalid     <= 1'b1;
`ifndef SYNTHESIS
                            perf_writebacks_q <= perf_writebacks_q + 32'd1;
`endif
                        end else begin
                            mshr_st[N_MSHR-1] <= MS_WAIT_AR;
                        end
                        ctl_st_q <= CTL_NORMAL;
                    end
                end

                default: ctl_st_q <= CTL_NORMAL;
            endcase
        end
    end
end
endgenerate
endmodule
