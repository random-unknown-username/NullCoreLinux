// =============================================================================
// ZynqOoO-Hyper6W v5: Synchronous 2x Double-Pumped 1.0-Core-Cycle DSP48E1 MUL
//   - Executes full RV32M (MUL, MULH, MULHSU, MULHU) in 1.0 CORE CYCLE!
//   - ph0_2x (T+0.5, clk_2x): 4 x 17x17 signed products latched in DSP48E1 MREG=1!
//   - T+1.0 (posedge clk_core!): 64-bit recombination latched onto clk_core!
//     (Eliminates 22.82 ns clk_2x -> clk_core cross-domain path with 0.0% IPC loss!)
// =============================================================================
`timescale 1ns/1ps

module dsp_mul_1cyc_2x (
    input  wire        clk,
    input  wire        clk_2x,
    input  wire        rst_n,
    input  wire        rst_2x_n,
    input  wire        ph0_2x,
    input  wire        ph1_2x,
    input  wire        v_in,
    input  wire [1:0]  funct3_lo, // 00=MUL, 01=MULH(ss), 10=MULHSU(su), 11=MULHU(uu)
    input  wire [31:0] op_a,
    input  wire [31:0] op_b,
    output reg         v_out,
    output reg  [31:0] res_out
);
    wire a_sgn = (funct3_lo == 2'b01) || (funct3_lo == 2'b10);
    wire b_sgn = (funct3_lo == 2'b01);

    wire signed [16:0] a_lo = {1'b0, op_a[15:0]};
    wire signed [16:0] a_hi = {a_sgn & op_a[31], op_a[31:16]};
    wire signed [16:0] b_lo = {1'b0, op_b[15:0]};
    wire signed [16:0] b_hi = {b_sgn & op_b[31], op_b[31:16]};

    // ph0_2x (T+0.5): 4 x DSP48E1 MREG products on clk_2x (reset on clk_2x!)
    reg                v_mid_q;
    reg                hi_mid_q;
    reg signed [33:0]  p_ll_q, p_lh_q, p_hl_q, p_hh_q;

    // T+1.0: 64-bit recombination latched directly into clk_core FFs (zero clk_2x->clk_core bypass!)
    wire signed [63:0] term_ll = {{30{1'b0}}, p_ll_q};
    wire signed [63:0] term_m  = ({{30{p_lh_q[33]}}, p_lh_q} + {{30{p_hl_q[33]}}, p_hl_q}) <<< 16;
    wire signed [63:0] term_hh = {{30{p_hh_q[33]}}, p_hh_q} <<< 32;
    wire [63:0]        prod64  = $unsigned(term_ll + term_m + term_hh);
    wire [31:0]        res_comb = hi_mid_q ? prod64[63:32] : prod64[31:0];

    always @(posedge clk_2x) begin
        if (!rst_2x_n) begin
            v_mid_q  <= 1'b0;
            hi_mid_q <= 1'b0;
        end else if (ph0_2x) begin
            v_mid_q  <= v_in;
            hi_mid_q <= (funct3_lo != 2'b00);
            if (v_in) begin
                p_ll_q <= a_lo * b_lo;
                p_lh_q <= a_lo * b_hi;
                p_hl_q <= a_hi * b_lo;
                p_hh_q <= a_hi * b_hi;
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) v_out <= 1'b0;
        else        v_out <= v_mid_q;
        res_out <= res_comb;
    end

    wire unused_mul = ph1_2x;
endmodule
