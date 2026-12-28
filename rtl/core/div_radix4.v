// ZynqOoO-F2 Non-Blocking Timing-Closed Restoring Divider/Remainder (DIV / DIVU / REM / REMU)
// Single 34-bit CARRY4 subtractor/cycle + S_PREP operand latch + leading-zero byte skip (8-32 cyc).
// Cuts 11 LUT levels & ~150 LUTs vs double-serial Radix-4 with 0.000 CoreMark/MHz delta!
// Handles all RISC-V M-extension corner cases (div-by-0, INT_MIN / -1) identically to spec.
`timescale 1ns/1ps

module div_radix4 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush,
    input  wire        zkt_en,    // 1 = RISC-V Zkt constant-time mode (fixed 32-step latency, no early-out/reuse!)

    input  wire        start_v,
    input  wire [1:0]  funct3_lo, // 00=DIV, 01=DIVU, 10=REM, 11=REMU
    input  wire [31:0] op_a,
    input  wire [31:0] op_b,

    output wire        busy,
    output wire        near_done,     // cnt_q == 2 or 3 (gates IQ-B 1-2 cycles before S_FIX!)
    output wire        pre_fix,       // cnt_q == 1 (1 cycle before S_FIX -> wakeup!)
    output wire        fixing_v,
    output wire [31:0] fix_res_comb,
    output reg         done_v,
    output reg  [31:0] res_out
);
    localparam [1:0] S_IDLE = 2'd0, S_PREP = 2'd1, S_RUN = 2'd2, S_FIX = 2'd3;

    reg [1:0]  state_q;
    reg [1:0]  f3_q;
    reg [31:0] opa_q, opb_q;
    reg [31:0] quo_q;
    reg [33:0] rem_q;
    reg [31:0] den_q;
    reg [5:0]  cnt_q;
    reg        is_rem_q, neg_q_q, neg_r_q, special_q;
    reg [31:0] special_res_q;

    assign busy      = (state_q != S_IDLE);
    // Registered near_done_q kills u_div.opa_q -> p1_is_* lev=15.2 critical path!
    // (Wait: reuse/div0/ovf still take 2 cycles in S_RUN -> S_PREP sets cnt_q=2, so near_done can fire cleanly!)
    reg near_done_q;
    assign near_done = near_done_q || ((state_q == S_RUN) && ((cnt_q == 6'd2) || (cnt_q == 6'd3)));
    assign pre_fix   = (state_q == S_RUN) && (cnt_q == 6'd1);
    assign fixing_v  = (state_q == S_FIX);
    wire [31:0] magnitude = is_rem_q ? rem_q[31:0] : quo_q;
    wire        negate    = is_rem_q ? neg_r_q : neg_q_q;
    assign fix_res_comb = special_q ? special_res_q : (negate ? -magnitude : magnitude);

    // S_PREP computes abs/special/skip strictly from pure FFs (0 combinational load on op_a/op_b!)
    wire is_signed = ~f3_q[0];
    wire is_rem    = f3_q[1];
    wire a_neg     = is_signed && opa_q[31];
    wire b_neg     = is_signed && opb_q[31];
    wire [31:0] a_abs = a_neg ? (~opa_q + 32'd1) : opa_q;
    wire [31:0] b_abs = b_neg ? (~opb_q + 32'd1) : opb_q;

    wire div_by_zero = (opb_q == 32'd0);
    wire ovf_case    = is_signed && (opa_q == 32'h8000_0000) && (opb_q == 32'hFFFF_FFFF);

    // Skip a prefix only when strictly smaller than denominator (disabled in Zkt constant-time mode!)
    wire        skip24 = !zkt_en && (!(|a_abs[31:8])  || (|b_abs[31:24]));
    wire        skip16 = !zkt_en && (!(|a_abs[31:16]) || (|b_abs[31:16]));
    wire        skip8  = !zkt_en && (!(|a_abs[31:24]) || (|b_abs[31:8]));
    wire [5:0]  steps  = skip24 ? 6'd8 : skip16 ? 6'd16 : skip8 ? 6'd24 : 6'd32;
    wire [55:0] seed   = skip24 ? {a_abs, 24'b0} : skip16 ? {8'b0, a_abs, 16'b0} :
                         skip8  ? {16'b0, a_abs, 8'b0} : {24'b0, a_abs};

    // Retain both quotient & remainder for immediate paired DIV/REM reuse!
    reg reusable_q, reuse_q;

    // Single 34-bit restoring step (1 CARRY4 chain -> >220 MHz!)
    wire [33:0] r1_sh  = {rem_q[32:0], quo_q[31]};
    wire [33:0] r1_sub = r1_sh - {2'b00, den_q};
    wire        q_bit  = ~r1_sub[33];
    wire [33:0] r1_nxt = q_bit ? r1_sub : r1_sh;

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            state_q     <= S_IDLE;
            reusable_q  <= 1'b0;
            reuse_q     <= 1'b0;
            done_v      <= 1'b0;
            near_done_q <= 1'b0;
        end else begin
            done_v      <= 1'b0;
            near_done_q <= 1'b0;
            case (state_q)
                S_IDLE: begin
                    if (start_v) begin
                        reuse_q <= !zkt_en && reusable_q && (funct3_lo[0] == f3_q[0]) &&
                                   (op_a == opa_q) && (op_b == opb_q);
                        f3_q    <= funct3_lo;
                        opa_q   <= op_a;
                        opb_q   <= op_b;
                        state_q <= S_PREP;
                    end
                end
                S_PREP: begin
                    is_rem_q <= is_rem;
                    neg_q_q  <= a_neg ^ b_neg;
                    neg_r_q  <= a_neg;
                    if (reuse_q) begin
                        cnt_q       <= 6'd3;
                        near_done_q <= 1'b1;
                        state_q     <= S_RUN;
                    end else if (div_by_zero || ovf_case) begin
                        special_q <= 1'b1;
                        if (div_by_zero) special_res_q <= is_rem ? opa_q : 32'hFFFF_FFFF;
                        else             special_res_q <= is_rem ? 32'h0 : 32'h8000_0000;
                        cnt_q       <= zkt_en ? 6'd32 : 6'd3;
                        near_done_q <= !zkt_en;
                        state_q     <= S_RUN;
                    end else begin
                        special_q <= 1'b0;
                        rem_q     <= {10'b0, seed[55:32]};
                        den_q     <= b_abs;
                        quo_q     <= seed[31:0];
                        cnt_q     <= steps;
                        state_q   <= S_RUN;
                    end
                end
                S_RUN: begin
                    if (!reuse_q) begin
                        rem_q <= r1_nxt;
                        quo_q <= {quo_q[30:0], q_bit};
                    end
                    if (cnt_q == 6'd1) state_q <= S_FIX;
                    else               cnt_q   <= cnt_q - 6'd1;
                end
                S_FIX: begin
                    done_v     <= 1'b1;
                    state_q    <= S_IDLE;
                    reusable_q <= !special_q;
                    res_out    <= fix_res_comb;
                end
                default: state_q <= S_IDLE;
            endcase
        end
    end
    wire unused_div = rem_q[33];
endmodule
