// =============================================================================
// HLT-ZYNQ_ZERO Board Top-Level for ZynqOoO-LinuxSoC Moonshot-Lite (openXC7)
//   - Hard Zynq-7000 PS7 S_AXI_ACP (64-bit AXI3 -> ARM A9 SCU -> 512 KB PL310 L2!)
//   - 50 MHz PL oscillator (K17) -> MMCME2_BASE (VCO=1000 MHz, ALL EVEN M/D0/D1!):
//       CLKOUT0 -> BUFG -> clk_core (CORE_MHZ=50 MHz, DIV=20)
//       CLKOUT1 -> BUFG -> clk_2x   (2*CORE_MHZ=100 MHz, DIV=10, 0 deg aligned!)
//   - RV32 core defaults HELD IN RESET on bitstream load (cmd[16]=0) so PS7 /
//     OpenOCD can initialize SLCR+SCU+PL310 and load ELF/OpenSBI/Linux into Zynq
//     DDR at 0x0100_0000 (mapped from RV32 PA 0x8000_0000 via ACP_DDR_REMAP=1),
//     then write JTAG USER1 cmd[16]=1 to release RV32 reset & stream UART TX!
//   - Explicit RAMB18E1 2 KiB streaming UART TX ring buffer (DOA_REG=1, DOB_REG=1, EN_const1=0)
// =============================================================================
`timescale 1ns/1ps

module hlt_zynq_zero_linuxsoc_top #(
    parameter integer CORE_MHZ = 50 // VCO=1000 MHz -> clk_core=50 MHz (DIV=20), clk_2x=100 MHz (DIV=10) — ALL EVEN!
)(
    input  wire       clk,
    input  wire       key1,
    output wire [3:0] led
);
    // ---- MMCME2_BASE Phase-Locked 1x + 2x Clocks (50 MHz * 20 = 1000 MHz VCO; EVEN M/D0/D1 for openXC7!) ----
    wire clk_fb, clk_core_raw, clk_2x_raw, clk_core, clk_2x, mmcm_locked;
    localparam real    DIV_OUT    = 1000.0 / CORE_MHZ;
    localparam integer DIV_OUT_2X = (1000 / CORE_MHZ) / 2;

    /* verilator lint_off PINMISSING */
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (20.0),
        .CLKFBOUT_MULT_F  (20.0),
        .CLKOUT0_DIVIDE_F (DIV_OUT),
        .CLKOUT0_PHASE    (0.0),
        .CLKOUT1_DIVIDE   (DIV_OUT_2X),
        .CLKOUT1_PHASE    (0.0),
        .DIVCLK_DIVIDE    (1)
    ) u_mmcm (
        .CLKIN1   (clk),
        .CLKFBIN  (clk_fb),
        .CLKFBOUT (clk_fb),
        .CLKOUT0  (clk_core_raw),
        .CLKOUT1  (clk_2x_raw),
        .LOCKED   (mmcm_locked),
        .PWRDWN   (1'b0),
        .RST      (1'b0)
    );
    /* verilator lint_on PINMISSING */
    BUFG u_bufg_1x (.I(clk_core_raw), .O(clk_core));
    BUFG u_bufg_2x (.I(clk_2x_raw),   .O(clk_2x));

    // ---- Xilinx BSCANE2 (JTAG USER1) Control, Status, & Streaming UART Tap ----
    // Command word (shifted in via JTAG USER1 DR[17:0]):
    //   [10:0]  uart_rd_addr : byte offset into 2 KiB UART TX ring buffer
    //   [15:12] mux_sel      : 0=ID/MHz, 1=Status+TxCnt+Byte, 2/3=mcycle, 4/5=minstret,
    //                          6/7=roi_cyc, 8/9=roi_ins, 10=exit_code, 11=last_pc,
    //                          12=acp_ar_cnt, 13=acp_aw_cnt, 14=axi_live, 15=0xAC70CAFE
    //   [16]    rv32_run     : 0=hold RV32 in reset (power-up default!), 1=run RV32!
    //   [17]    uart_clr     : 1=clear UART TX count & ROI/exit latches
    wire b_capture, b_drck, b_reset, b_sel, b_shift, b_tdi, b_update;
    wire b_runtest, b_tck, b_tms;
    reg [31:0] jtag_sh_q;
    reg [31:0] jtag_resp_q;

    BSCANE2 #(.JTAG_CHAIN(1)) u_bscan (
        .CAPTURE (b_capture),
        .DRCK    (b_drck),
        .RESET   (b_reset),
        .RUNTEST (b_runtest),
        .SEL     (b_sel),
        .SHIFT   (b_shift),
        .TCK     (b_tck),
        .TDI     (b_tdi),
        .TMS     (b_tms),
        .UPDATE  (b_update),
        .TDO     (jtag_sh_q[0])
    );

    always @(posedge b_drck) begin
        if (b_capture)    jtag_sh_q <= jtag_resp_q;
        else if (b_shift) jtag_sh_q <= {b_tdi, jtag_sh_q[31:1]};
    end

    reg [2:0]  upd_s_q;
    reg [17:0] cmd_s1_q;
    reg [1:0]  key1_s_q;
    always @(posedge clk_core) begin
        if (!mmcm_locked) begin
            upd_s_q  <= 3'b000;
            cmd_s1_q <= 18'd0; // rv32_run=0 -> RV32 safely held in reset at power-up!
            key1_s_q <= 2'b11;
        end else begin
            upd_s_q  <= {upd_s_q[1:0], (b_update && b_sel)};
            if (upd_s_q[1] && !upd_s_q[2]) cmd_s1_q <= jtag_sh_q[17:0];
            key1_s_q <= {key1_s_q[0], key1};
        end
    end
    wire [10:0] uart_rd_addr = cmd_s1_q[10:0];
    wire [3:0]  mux_sel      = cmd_s1_q[15:12];
    wire        rv32_run     = cmd_s1_q[16];
    wire        uart_clr     = cmd_s1_q[17];

    // Board telemetry reset releases as soon as MMCM locks; RV32 core reset releases only when rv32_run==1!
    reg [15:0] brd_rst_q;
    reg [15:0] core_rst_q;
    always @(posedge clk_core) begin
        if (!mmcm_locked || !key1_s_q[1]) brd_rst_q  <= 16'h0000;
        else                              brd_rst_q  <= {brd_rst_q[14:0], 1'b1};
        if (!mmcm_locked || !key1_s_q[1] || !rv32_run) core_rst_q <= 16'h0000;
        else                                           core_rst_q <= {core_rst_q[14:0], 1'b1};
    end

    wire core_rst_n, board_rst_n;
`ifdef SYNTHESIS
    (* keep = "true", dont_touch = "true" *) FDRE #(.INIT(1'b0)) u_rst_core  (.C(clk_core), .CE(1'b1), .R(1'b0), .D(core_rst_q[14]), .Q(core_rst_n));
    (* keep = "true", dont_touch = "true" *) FDRE #(.INIT(1'b0)) u_rst_board (.C(clk_core), .CE(1'b1), .R(1'b0), .D(brd_rst_q[14]),  .Q(board_rst_n));
`else
    assign core_rst_n  = core_rst_q[15];
    assign board_rst_n = brd_rst_q[15];
`endif

    // ---- 64-Bit AXI3 Bus: RV32 Core <-> Zynq-7000 PS7.S_AXI_ACP (512 KB PL310 L2) ----
    wire        m_axi_arvalid, m_axi_arready, m_axi_rvalid, m_axi_rready, m_axi_rlast;
    wire [3:0]  m_axi_arid, m_axi_arcache, m_axi_awcache, m_axi_awid, m_axi_wid;
    wire [31:0] m_axi_araddr, m_axi_awaddr;
    wire [7:0]  m_axi_arlen, m_axi_awlen, m_axi_wstrb;
    wire [2:0]  m_axi_arsize, m_axi_awsize, m_axi_arprot, m_axi_awprot;
    wire [1:0]  m_axi_arburst, m_axi_awburst, m_axi_arlock, m_axi_awlock, m_axi_rresp, m_axi_bresp;
    wire [4:0]  m_axi_aruser, m_axi_awuser;
    wire [63:0] m_axi_rdata, m_axi_wdata;
    wire        m_axi_awvalid, m_axi_awready, m_axi_wvalid, m_axi_wready, m_axi_wlast, m_axi_bvalid, m_axi_bready;

    wire [2:0]  ps7_rid, ps7_bid;
    wire        ps7_acp_aresetn;
    wire [3:0]  ps7_fclk_resetn;
    wire [3:0]  m_axi_rid = {1'b0, ps7_rid};
    wire [3:0]  m_axi_bid = {1'b0, ps7_bid};

    /* verilator lint_off PINMISSING */
    PS7 u_ps7 (
        .SAXIACPACLK    (clk_core),
        .SAXIACPARESETN (ps7_acp_aresetn),
        .FCLKRESETN     (ps7_fclk_resetn),

        .SAXIACPARVALID (m_axi_arvalid),
        .SAXIACPARREADY (m_axi_arready),
        .SAXIACPARID    (m_axi_arid[2:0]),
        .SAXIACPARADDR  (m_axi_araddr),
        .SAXIACPARLEN   (m_axi_arlen[3:0]),
        .SAXIACPARSIZE  (m_axi_arsize[1:0]),
        .SAXIACPARBURST (m_axi_arburst),
        .SAXIACPARLOCK  (m_axi_arlock),
        .SAXIACPARCACHE (m_axi_arcache),
        .SAXIACPARPROT  (m_axi_arprot),
        .SAXIACPARUSER  (m_axi_aruser),
        .SAXIACPARQOS   (4'h0),

        .SAXIACPRVALID  (m_axi_rvalid),
        .SAXIACPRREADY  (m_axi_rready),
        .SAXIACPRID     (ps7_rid),
        .SAXIACPRDATA   (m_axi_rdata),
        .SAXIACPRRESP   (m_axi_rresp),
        .SAXIACPRLAST   (m_axi_rlast),

        .SAXIACPAWVALID (m_axi_awvalid),
        .SAXIACPAWREADY (m_axi_awready),
        .SAXIACPAWID    (m_axi_awid[2:0]),
        .SAXIACPAWADDR  (m_axi_awaddr),
        .SAXIACPAWLEN   (m_axi_awlen[3:0]),
        .SAXIACPAWSIZE  (m_axi_awsize[1:0]),
        .SAXIACPAWBURST (m_axi_awburst),
        .SAXIACPAWLOCK  (m_axi_awlock),
        .SAXIACPAWCACHE (m_axi_awcache),
        .SAXIACPAWPROT  (m_axi_awprot),
        .SAXIACPAWUSER  (m_axi_awuser),
        .SAXIACPAWQOS   (4'h0),

        .SAXIACPWVALID  (m_axi_wvalid),
        .SAXIACPWREADY  (m_axi_wready),
        .SAXIACPWID     (m_axi_wid[2:0]),
        .SAXIACPWDATA   (m_axi_wdata),
        .SAXIACPWSTRB   (m_axi_wstrb),
        .SAXIACPWLAST   (m_axi_wlast),

        .SAXIACPBVALID  (m_axi_bvalid),
        .SAXIACPBREADY  (m_axi_bready),
        .SAXIACPBID     (ps7_bid),
        .SAXIACPBRESP   (m_axi_bresp)
    );
    /* verilator lint_on PINMISSING */

    // ---- ZynqOoO-LinuxSoC 2-Wide Moonshot-Lite Core (ACP_DDR_REMAP=1 -> 0x8000_0000 -> DDR 0x0100_0000!) ----
    wire        mmio_tx_v, mmio_exit_v, mmio_roi_v;
    wire [7:0]  mmio_tx_byte;
    wire [31:0] mmio_exit_code, mmio_roi_val;
    wire [63:0] mcycle_o, minstret_o;
    wire [31:0] u_p0, u_p1, u_p2, u_p3, u_p4, u_p5, u_p6, u_p7, u_p8, u_p9, u_p10;
    wire        dbg_cm0_v, dbg_cm1_v;
    wire [31:0] dbg_cm0_pc, dbg_cm0_data, dbg_cm1_pc, dbg_cm1_data;
    wire [4:0]  dbg_cm0_rd, dbg_cm1_rd;

    zynqooo_linuxsoc_top #(
        .FEAT_MMU_CACHE   (1),
        .FEAT_FPU         (0),
        .FEAT_LINUX_READY (1),
        .USE_ACP_L2       (1),
        .ACP_DDR_REMAP    (1)
    ) u_core (
        .clk                (clk_core),
        .clk_2x             (clk_2x),
        .rst_n              (core_rst_n),
        .reset_pc_i         (32'h8000_0000),

        .m_axi_arvalid      (m_axi_arvalid),
        .m_axi_arready      (m_axi_arready),
        .m_axi_arid         (m_axi_arid),
        .m_axi_araddr       (m_axi_araddr),
        .m_axi_arlen        (m_axi_arlen),
        .m_axi_arsize       (m_axi_arsize),
        .m_axi_arburst      (m_axi_arburst),
        .m_axi_arcache      (m_axi_arcache),
        .m_axi_aruser       (m_axi_aruser),
        .m_axi_arprot       (m_axi_arprot),
        .m_axi_arlock       (m_axi_arlock),

        .m_axi_rvalid       (m_axi_rvalid),
        .m_axi_rready       (m_axi_rready),
        .m_axi_rid          (m_axi_rid),
        .m_axi_rdata        (m_axi_rdata),
        .m_axi_rresp        (m_axi_rresp),
        .m_axi_rlast        (m_axi_rlast),

        .m_axi_awvalid      (m_axi_awvalid),
        .m_axi_awready      (m_axi_awready),
        .m_axi_awid         (m_axi_awid),
        .m_axi_awaddr       (m_axi_awaddr),
        .m_axi_awlen        (m_axi_awlen),
        .m_axi_awsize       (m_axi_awsize),
        .m_axi_awburst      (m_axi_awburst),
        .m_axi_awcache      (m_axi_awcache),
        .m_axi_awuser       (m_axi_awuser),
        .m_axi_awprot       (m_axi_awprot),
        .m_axi_awlock       (m_axi_awlock),

        .m_axi_wvalid       (m_axi_wvalid),
        .m_axi_wready       (m_axi_wready),
        .m_axi_wid          (m_axi_wid),
        .m_axi_wdata        (m_axi_wdata),
        .m_axi_wstrb        (m_axi_wstrb),
        .m_axi_wlast        (m_axi_wlast),

        .m_axi_bvalid       (m_axi_bvalid),
        .m_axi_bready       (m_axi_bready),
        .m_axi_bid          (m_axi_bid),
        .m_axi_bresp        (m_axi_bresp),

        .mmio_tx_v          (mmio_tx_v),
        .mmio_tx_byte       (mmio_tx_byte),
        .mmio_exit_v        (mmio_exit_v),
        .mmio_exit_code     (mmio_exit_code),
        .mmio_roi_v         (mmio_roi_v),
        .mmio_roi_val       (mmio_roi_val),

        .mcycle_o           (mcycle_o),
        .minstret_o         (minstret_o),
        .perf_ic_hits       (u_p0),
        .perf_ic_misses     (u_p1),
        .perf_dc_hits       (u_p2),
        .perf_dc_misses     (u_p3),
        .perf_dc_coalesces  (u_p4),
        .perf_dc_writebacks (u_p5),
        .perf_dc_prefetches (u_p6),
        .perf_itlb_hits     (u_p7),
        .perf_itlb_misses   (u_p8),
        .perf_dtlb_hits     (u_p9),
        .perf_dtlb_misses   (u_p10),

        .dbg_cm0_v          (dbg_cm0_v),
        .dbg_cm0_pc         (dbg_cm0_pc),
        .dbg_cm0_rd         (dbg_cm0_rd),
        .dbg_cm0_data       (dbg_cm0_data),
        .dbg_cm1_v          (dbg_cm1_v),
        .dbg_cm1_pc         (dbg_cm1_pc),
        .dbg_cm1_rd         (dbg_cm1_rd),
        .dbg_cm1_data       (dbg_cm1_data)
    );

    // ---- 2 KiB Streaming UART TX Ring Buffer (Explicit RAMB18E1, DOA_REG=1, DOB_REG=1, EN_const1=0!) ----
    reg  [15:0] uart_tx_cnt_q;
    wire        uart_we = core_rst_n && mmio_tx_v;
    wire [15:0] uart_do_a, uart_do_b;
    wire [1:0]  uart_pa, uart_pb;
    RAMB18E1 #(
        .RAM_MODE      ("TDP"),
        .READ_WIDTH_A  (9),  .WRITE_WIDTH_A (9),
        .READ_WIDTH_B  (9),  .WRITE_WIDTH_B (9),
        .DOA_REG       (1),  .DOB_REG       (1),
        .WRITE_MODE_A  ("READ_FIRST"),
        .WRITE_MODE_B  ("READ_FIRST")
    ) u_uart_buf (
        .CLKARDCLK     (clk_core),
        .CLKBWRCLK     (clk_core),
        .ENARDEN       (board_rst_n),
        .ENBWREN       (uart_we),
        .REGCEAREGCE   (board_rst_n),
        .REGCEB        (1'b0),
        .RSTRAMARSTRAM (1'b0), .RSTRAMB(1'b0),
        .RSTREGARSTREG (1'b0), .RSTREGB(1'b0),
        .ADDRARDADDR   ({uart_rd_addr, 3'b000}),
        .ADDRBWRADDR   ({uart_tx_cnt_q[10:0], 3'b000}),
        .DIADI         (16'd0), .DIPADIP(2'd0),
        .DIBDI         ({8'd0, mmio_tx_byte}), .DIPBDIP(2'd0),
        .WEA           (2'b00),
        .WEBWE         ({3'b000, uart_we}),
        .DOADO         (uart_do_a), .DOPADOP(uart_pa),
        .DOBDO         (uart_do_b), .DOPBDOP(uart_pb)
    );
    wire [7:0] uart_rd_byte_q = uart_do_a[7:0];

    // ---- Latched Hardware Telemetry, ACP Traffic Counters & Last-PC Debug ----
    reg        roi_q, exited_q, pass_q;
    reg [31:0] exit_code_q, dbg_last_pc_q, acp_ar_cnt_q, acp_aw_cnt_q;
    reg [63:0] roi_start_cyc_q, roi_start_ins_q;
    reg [63:0] roi_cycles_q, roi_instret_q;
    reg [7:0]  tx_xor_q;
    reg [25:0] hb_q;

    wire tele_clr = !board_rst_n || uart_clr;
    always @(posedge clk_core) begin
        if (!board_rst_n) hb_q <= 26'd0;
        else              hb_q <= hb_q + 26'd1;

        if (tele_clr) begin
            uart_tx_cnt_q   <= 16'd0;
            roi_q           <= 1'b0;
            exited_q        <= 1'b0;
            pass_q          <= 1'b0;
            exit_code_q     <= 32'hFFFF_FFFF;
            roi_start_cyc_q <= 64'd0;
            roi_start_ins_q <= 64'd0;
            roi_cycles_q    <= 64'd0;
            roi_instret_q   <= 64'd0;
            tx_xor_q        <= 8'h00;
            dbg_last_pc_q   <= 32'h8000_0000;
            acp_ar_cnt_q    <= 32'd0;
            acp_aw_cnt_q    <= 32'd0;
        end else if (core_rst_n) begin
            if (mmio_tx_v) begin
                tx_xor_q      <= tx_xor_q ^ mmio_tx_byte;
                uart_tx_cnt_q <= uart_tx_cnt_q + 16'd1;
            end
            if (mmio_roi_v) begin
                roi_q <= mmio_roi_val[0];
                if (mmio_roi_val[0]) begin
                    roi_start_cyc_q <= mcycle_o;
                    roi_start_ins_q <= minstret_o;
                end else begin
                    roi_cycles_q  <= mcycle_o - roi_start_cyc_q;
                    roi_instret_q <= minstret_o - roi_start_ins_q;
                end
            end
            if (mmio_exit_v) begin
                exited_q    <= 1'b1;
                exit_code_q <= mmio_exit_code;
                pass_q      <= (mmio_exit_code == 32'd0);
            end
            if (dbg_cm1_v)      dbg_last_pc_q <= dbg_cm1_pc;
            else if (dbg_cm0_v) dbg_last_pc_q <= dbg_cm0_pc;
            if (m_axi_arvalid && m_axi_arready) acp_ar_cnt_q <= acp_ar_cnt_q + 32'd1;
            if (m_axi_awvalid && m_axi_awready) acp_aw_cnt_q <= acp_aw_cnt_q + 32'd1;
        end
    end

    always @(posedge clk_core) begin
        case (mux_sel)
            4'd0:  jtag_resp_q <= {16'hAC70, CORE_MHZ[15:0]};
            4'd1:  jtag_resp_q <= {pass_q, exited_q, roi_q, mmcm_locked, core_rst_n, ps7_acp_aresetn, 2'b00, uart_tx_cnt_q, uart_rd_byte_q};
            4'd2:  jtag_resp_q <= mcycle_o[31:0];
            4'd3:  jtag_resp_q <= mcycle_o[63:32];
            4'd4:  jtag_resp_q <= minstret_o[31:0];
            4'd5:  jtag_resp_q <= minstret_o[63:32];
            4'd6:  jtag_resp_q <= roi_cycles_q[31:0];
            4'd7:  jtag_resp_q <= roi_cycles_q[63:32];
            4'd8:  jtag_resp_q <= roi_instret_q[31:0];
            4'd9:  jtag_resp_q <= roi_instret_q[63:32];
            4'd10: jtag_resp_q <= exit_code_q;
            4'd11: jtag_resp_q <= dbg_last_pc_q;
            4'd12: jtag_resp_q <= acp_ar_cnt_q;
            4'd13: jtag_resp_q <= acp_aw_cnt_q;
            4'd14: jtag_resp_q <= {16'd0, ps7_fclk_resetn, 8'd0, m_axi_arvalid, m_axi_arready, m_axi_rvalid, m_axi_awvalid};
            default: jtag_resp_q <= 32'hAC70_CAFE;
        endcase
    end

    assign led[0] = hb_q[25];
    assign led[1] = core_rst_n;
    assign led[2] = pass_q;
    assign led[3] = ^tx_xor_q;

    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_brd = |{b_reset, b_runtest, b_tck, b_tms, cmd_s1_q[11], brd_rst_q[15], core_rst_q[15],
                         m_axi_arid[3], m_axi_arlen[7:4], m_axi_arsize[2],
                         m_axi_awid[3], m_axi_awlen[7:4], m_axi_awsize[2], m_axi_wid[3],
                         mmio_roi_val[31:1], uart_do_a[15:8], uart_do_b, uart_pa, uart_pb,
                         u_p0, u_p1, u_p2, u_p3, u_p4, u_p5, u_p6, u_p7, u_p8, u_p9, u_p10,
                         dbg_cm0_rd, dbg_cm0_data, dbg_cm1_rd, dbg_cm1_data};
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
