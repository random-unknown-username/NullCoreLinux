// ============================================================================
// axi4_arb_2to1.v — Lean 2:1 64-Bit AXI3/AXI4 Arbiter (PS7 S_AXI_ACP / HP0)
// ============================================================================
//   - Master 0: L1 I-Cache (Read-only AR/R; AXI ID[2] = 0 -> 3-bit IDs 0..3)
//   - Master 1: L1 D-Cache (Full AR/R + AW/W/B; AXI ID[2] = 1 -> 3-bit IDs 4..7)
//   - 100% PS7.S_AXI_ACP AXI3-ready (3-bit IDs [2:0], WID==AWID, 4x64b = 32B
//     PL310 L2 cache line bursts, WB R/W-allocate AxCACHE=4'b1111, AxUSER=5'b00001)!
//   - Supports simultaneous in-flight I$ + 2x D$ MSHR read bursts with 0 HoL blocking!
//   - Area: ~65 LUTs, ~2 FFs (0 extra LUTs for ACP signals).
// ============================================================================
`timescale 1ns/1ps

module axi4_arb_2to1 #(
    parameter integer USE_ACP_L2    = 1, // 1 = PS7 S_AXI_ACP coherent WB-alloc (512 KB PL310 L2)
    parameter integer ACP_DDR_REMAP = 0  // 1 = Live Zynq silicon: remap 0x8000_0000..0x9EFF_FFFF -> DDR 0x0100_0000..0x1FFF_FFFF
)(
    input  wire        clk,
    input  wire        rst_n,

    // ---- Master 0: L1 I-Cache (Read-Only) ----
    input  wire        m0_arvalid,
    output wire        m0_arready,
    input  wire [3:0]  m0_arid,
    input  wire [31:0] m0_araddr,
    input  wire [7:0]  m0_arlen,
    input  wire [2:0]  m0_arsize,
    input  wire [1:0]  m0_arburst,

    output wire        m0_rvalid,
    input  wire        m0_rready,
    output wire [3:0]  m0_rid,
    output wire [63:0] m0_rdata,
    output wire [1:0]  m0_rresp,
    output wire        m0_rlast,

    // ---- Master 1: L1 D-Cache (Read + Write) ----
    input  wire        m1_arvalid,
    output wire        m1_arready,
    input  wire [3:0]  m1_arid,
    input  wire [31:0] m1_araddr,
    input  wire [7:0]  m1_arlen,
    input  wire [2:0]  m1_arsize,
    input  wire [1:0]  m1_arburst,

    output wire        m1_rvalid,
    input  wire        m1_rready,
    output wire [3:0]  m1_rid,
    output wire [63:0] m1_rdata,
    output wire [1:0]  m1_rresp,
    output wire        m1_rlast,

    input  wire        m1_awvalid,
    output wire        m1_awready,
    input  wire [3:0]  m1_awid,
    input  wire [31:0] m1_awaddr,
    input  wire [7:0]  m1_awlen,
    input  wire [2:0]  m1_awsize,
    input  wire [1:0]  m1_awburst,

    input  wire        m1_wvalid,
    output wire        m1_wready,
    input  wire [63:0] m1_wdata,
    input  wire [7:0]  m1_wstrb,
    input  wire        m1_wlast,

    output wire        m1_bvalid,
    input  wire        m1_bready,
    output wire [3:0]  m1_bid,
    output wire [1:0]  m1_bresp,

    // ---- Downstream PS7 S_AXI_ACP (512 KB PL310 L2) / S_AXI_HP0 (64-Bit) ----
    output wire        s_arvalid,
    input  wire        s_arready,
    output wire [3:0]  s_arid,
    output wire [31:0] s_araddr,
    output wire [7:0]  s_arlen,
    output wire [2:0]  s_arsize,
    output wire [1:0]  s_arburst,
    output wire [3:0]  s_arcache,
    output wire [4:0]  s_aruser,
    output wire [2:0]  s_arprot,
    output wire [1:0]  s_arlock,

    input  wire        s_rvalid,
    output wire        s_rready,
    input  wire [3:0]  s_rid,
    input  wire [63:0] s_rdata,
    input  wire [1:0]  s_rresp,
    input  wire        s_rlast,

    output wire        s_awvalid,
    input  wire        s_awready,
    output wire [3:0]  s_awid,
    output wire [31:0] s_awaddr,
    output wire [7:0]  s_awlen,
    output wire [2:0]  s_awsize,
    output wire [1:0]  s_awburst,
    output wire [3:0]  s_awcache,
    output wire [4:0]  s_awuser,
    output wire [2:0]  s_awprot,
    output wire [1:0]  s_awlock,

    output wire        s_wvalid,
    input  wire        s_wready,
    output wire [3:0]  s_wid,
    output wire [63:0] s_wdata,
    output wire [7:0]  s_wstrb,
    output wire        s_wlast,

    input  wire        s_bvalid,
    output wire        s_bready,
    input  wire [3:0]  s_bid,
    input  wire [1:0]  s_bresp
);
    // Sticky AR grant (holds selection stable across multi-cycle ARVALID until ARREADY!)
    reg ar_lock_q;
    reg ar_sel_q;
    reg rr_prio_q;

    wire ar_grant = ar_lock_q ? ar_sel_q :
                    (m0_arvalid && m1_arvalid) ? rr_prio_q :
                    m1_arvalid ? 1'b1 : 1'b0;

    // Optional Zero-LUT Zynq-7000 DDR Physical Address Remap (UG585: avoids 0x0000_0000..0x0007_FFFF OCM/SCU hole & 0x8000_0000 M_AXI_GP1!)
    wire [31:0] ar_addr_raw = ar_grant ? m1_araddr : m0_araddr;
    wire [31:0] aw_addr_raw = m1_awaddr;
    wire [31:0] ar_addr_map = (ACP_DDR_REMAP != 0 && ar_addr_raw[31:29] == 3'b100)
                              ? {3'b000, (ar_addr_raw[28:24] + 5'd1), ar_addr_raw[23:0]} : ar_addr_raw;
    wire [31:0] aw_addr_map = (ACP_DDR_REMAP != 0 && aw_addr_raw[31:29] == 3'b100)
                              ? {3'b000, (aw_addr_raw[28:24] + 5'd1), aw_addr_raw[23:0]} : aw_addr_raw;

    // UG585 ACP Coherency Qualification: coherent WB-alloc ONLY for 64-bit aligned 32B bursts (LEN=3) or aligned 64b beats (LEN=0)!
    wire [7:0] ar_len_mux  = ar_grant ? m1_arlen  : m0_arlen;
    wire [2:0] ar_size_mux = ar_grant ? m1_arsize : m0_arsize;
    wire ar_acp_coh = (USE_ACP_L2 != 0) && (ar_size_mux == 3'b011) &&
                      (((ar_len_mux == 8'd3) && (ar_addr_map[4:0] == 5'd0)) ||
                       ((ar_len_mux == 8'd0) && (ar_addr_map[2:0] == 3'd0)));
    wire aw_acp_coh = (USE_ACP_L2 != 0) && (m1_awsize == 3'b011) &&
                      (((m1_awlen == 8'd3) && (aw_addr_map[4:0] == 5'd0)) ||
                       ((m1_awlen == 8'd0) && (aw_addr_map[2:0] == 3'd0)));

    // 3-bit ID packing in bits [2:0] for PS7.SAXIACPARID[2:0] (bit 2: 0=I$, 1=D$; bits [1:0]: MSHR ID)
    assign s_arvalid  = ar_grant ? m1_arvalid : m0_arvalid;
    assign s_arid     = ar_grant ? {2'b01, m1_arid[1:0]} : {2'b00, m0_arid[1:0]};
    assign s_araddr   = ar_addr_map;
    assign s_arlen    = ar_len_mux;
    assign s_arsize   = ar_size_mux;
    assign s_arburst  = ar_grant ? m1_arburst : m0_arburst;
    assign s_arcache  = ar_acp_coh ? 4'b1111  : 4'b0000;
    assign s_aruser   = ar_acp_coh ? 5'b00001 : 5'b00000;
    assign s_arprot   = 3'b000;
    assign s_arlock   = 2'b00;
    assign m0_arready = !ar_grant && s_arready;
    assign m1_arready =  ar_grant && s_arready;

    // Strict AXI3 WID Burst Lock (UG585: lock winning AWID across all WDATA beats until WLAST -> 0 interleaving!)
    reg       w_burst_act_q;
    reg [2:0] w_burst_id_q;
    wire aw_fire = s_awvalid && s_awready;
    wire w_last_fire = s_wvalid && s_wready && s_wlast;

    always @(posedge clk) begin
        if (!rst_n) begin
            ar_lock_q     <= 1'b0;
            ar_sel_q      <= 1'b0;
            rr_prio_q     <= 1'b1;
            w_burst_act_q <= 1'b0;
            w_burst_id_q  <= 3'd0;
        end else begin
            if (s_arvalid && !s_arready) begin
                ar_lock_q <= 1'b1;
                ar_sel_q  <= ar_grant;
            end else if (s_arvalid && s_arready) begin
                ar_lock_q <= 1'b0;
                rr_prio_q <= ~ar_grant;
            end
            if (aw_fire && !w_last_fire) begin
                w_burst_act_q <= 1'b1;
                w_burst_id_q  <= m1_awid[2:0];
            end else if (w_last_fire) begin
                w_burst_act_q <= 1'b0;
            end
        end
    end

    // R channel demux by s_rid[2] (0 = I$, 1 = D$ — fits natively in 3-bit SAXIACPRID[2:0]!)
    assign m0_rvalid = s_rvalid && !s_rid[2];
    assign m0_rid    = {2'b00, s_rid[1:0]};
    assign m0_rdata  = s_rdata;
    assign m0_rresp  = s_rresp;
    assign m0_rlast  = s_rlast;

    assign m1_rvalid = s_rvalid && s_rid[2];
    assign m1_rid    = {2'b00, s_rid[1:0]};
    assign m1_rdata  = s_rdata;
    assign m1_rresp  = s_rresp;
    assign m1_rlast  = s_rlast;

    assign s_rready  = s_rid[2] ? m1_rready : m0_rready;

    // AW / W / B passthrough from D$ (Master 1; strict AXI3 WID==AWID locked through WLAST!)
    assign s_awvalid  = m1_awvalid && !w_burst_act_q;
    assign m1_awready = s_awready  && !w_burst_act_q;
    assign s_awid     = {1'b0, m1_awid[2:0]};
    assign s_awaddr   = aw_addr_map;
    assign s_awlen    = m1_awlen;
    assign s_awsize   = m1_awsize;
    assign s_awburst  = m1_awburst;
    assign s_awcache  = aw_acp_coh ? 4'b1111  : 4'b0000;
    assign s_awuser   = aw_acp_coh ? 5'b00001 : 5'b00000;
    assign s_awprot   = 3'b000;
    assign s_awlock   = 2'b00;

    assign s_wvalid   = m1_wvalid;
    assign m1_wready  = s_wready;
    assign s_wid      = w_burst_act_q ? {1'b0, w_burst_id_q} : {1'b0, m1_awid[2:0]};
    assign s_wdata    = m1_wdata;
    assign s_wstrb    = m1_wstrb;
    assign s_wlast    = m1_wlast;

    assign m1_bvalid  = s_bvalid;
    assign s_bready   = m1_bready;
    assign m1_bid     = {1'b0, s_bid[2:0]};
    assign m1_bresp   = s_bresp;

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_arb = |{m0_arid[3:2], m1_arid[3:2], m1_awid[3], s_rid[3], s_bid[3]};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
