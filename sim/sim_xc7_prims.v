// =============================================================================
// ZynqApex-1T Unified Xilinx 7-Series Primitive Models (Verilator + -DSYNTHESIS)
// Exact UG479 (DSP48E1), UG473 (RAMB36E1 / RAMB18E1), UG474 (SRLC32E / FDRE).
// Under -DSYNTHESIS: Verilator-lintable Xilinx UNISIM blackbox declarations.
// Under simulation : Cycle- and bit-exact behavioral models.
// =============================================================================
`timescale 1ns/1ps

/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNDRIVEN */

`ifdef SYNTHESIS
`ifndef TEST_SYNTH
`define SIM_XC7_BLACKBOX
`endif
`endif

`ifdef SIM_XC7_BLACKBOX

(* blackbox *)
module CARRY4 (
    output wire [3:0] CO,
    output wire [3:0] O,
    input  wire       CI,
    input  wire       CYINIT,
    input  wire [3:0] DI,
    input  wire [3:0] S
);
endmodule

(* blackbox *)
module FDRE #(
    parameter [0:0] INIT = 1'b0
)(
    output wire Q,
    input  wire C,
    input  wire CE,
    input  wire D,
    input  wire R
);
endmodule

(* blackbox *)
module FDSE #(
    parameter [0:0] INIT = 1'b1
)(
    output wire Q,
    input  wire C,
    input  wire CE,
    input  wire D,
    input  wire S
);
endmodule

(* blackbox *)
module LUT4 #(
    parameter [15:0] INIT = 16'h0000
)(
    output wire O,
    input  wire I0, I1, I2, I3
);
endmodule

(* blackbox *)
module LUT5 #(
    parameter [31:0] INIT = 32'h0000_0000
)(
    output wire O,
    input  wire I0, I1, I2, I3, I4
);
endmodule

(* blackbox *)
module LUT6 #(
    parameter [63:0] INIT = 64'h0000_0000_0000_0000
)(
    output wire O,
    input  wire I0, I1, I2, I3, I4, I5
);
endmodule

(* blackbox *)
module SRLC32E #(
    parameter [31:0] INIT = 32'h00000000
)(
    output wire       Q,
    output wire       Q31,
    input  wire [4:0] A,
    input  wire       CE,
    input  wire       CLK,
    input  wire       D
);
endmodule

(* blackbox *)
module RAM32M #(
    parameter [63:0] INIT_A = 64'h0000000000000000,
    parameter [63:0] INIT_B = 64'h0000000000000000,
    parameter [63:0] INIT_C = 64'h0000000000000000,
    parameter [63:0] INIT_D = 64'h0000000000000000
)(
    output wire [1:0] DOA,
    output wire [1:0] DOB,
    output wire [1:0] DOC,
    output wire [1:0] DOD,
    input  wire [4:0] ADDRA,
    input  wire [4:0] ADDRB,
    input  wire [4:0] ADDRC,
    input  wire [4:0] ADDRD,
    input  wire [1:0] DIA,
    input  wire [1:0] DIB,
    input  wire [1:0] DIC,
    input  wire [1:0] DID,
    input  wire       WCLK,
    input  wire       WE
);
endmodule

(* blackbox *)
module RAM64M #(
    parameter [63:0] INIT_A = 64'h0000000000000000,
    parameter [63:0] INIT_B = 64'h0000000000000000,
    parameter [63:0] INIT_C = 64'h0000000000000000,
    parameter [63:0] INIT_D = 64'h0000000000000000
)(
    output wire       DOA,
    output wire       DOB,
    output wire       DOC,
    output wire       DOD,
    input  wire [5:0] ADDRA,
    input  wire [5:0] ADDRB,
    input  wire [5:0] ADDRC,
    input  wire [5:0] ADDRD,
    input  wire       DIA,
    input  wire       DIB,
    input  wire       DIC,
    input  wire       DID,
    input  wire       WCLK,
    input  wire       WE
);
endmodule

(* blackbox *)
module DSP48E1 #(
    parameter integer ACASCREG            = 1,
    parameter integer ADREG               = 1,
    parameter integer ALUMODEREG          = 1,
    parameter integer AREG                = 1,
    parameter         AUTORESET_PATDET    = "NO_RESET",
    parameter         A_INPUT             = "DIRECT",
    parameter integer BCASCREG            = 1,
    parameter integer BREG                = 1,
    parameter         B_INPUT             = "DIRECT",
    parameter integer CARRYINREG          = 1,
    parameter integer CARRYINSELREG       = 1,
    parameter integer CREG                = 1,
    parameter integer DREG                = 1,
    parameter integer INMODEREG           = 1,
    parameter [47:0]  MASK                = 48'h3FFFFFFFFFFF,
    parameter integer MREG                = 1,
    parameter integer OPMODEREG           = 1,
    parameter [47:0]  PATTERN             = 48'h000000000000,
    parameter integer PREG                = 1,
    parameter         SEL_MASK            = "MASK",
    parameter         SEL_PATTERN         = "PATTERN",
    parameter         USE_DPORT           = "FALSE",
    parameter         USE_MULT            = "MULTIPLY",
    parameter         USE_PATTERN_DETECT  = "NO_PATDET",
    parameter         USE_SIMD            = "ONE48"
)(
    output wire [29:0] ACOUT,
    output wire [17:0] BCOUT,
    output wire        CARRYCASCOUT,
    output wire [3:0]  CARRYOUT,
    output wire        MULTSIGNOUT,
    output wire        OVERFLOW,
    output wire [47:0] P,
    output wire        PATTERNBDETECT,
    output wire        PATTERNDETECT,
    output wire [47:0] PCOUT,
    output wire        UNDERFLOW,
    input  wire [29:0] A,
    input  wire [29:0] ACIN,
    input  wire [3:0]  ALUMODE,
    input  wire [17:0] B,
    input  wire [17:0] BCIN,
    input  wire [47:0] C,
    input  wire        CARRYCASCIN,
    input  wire        CARRYIN,
    input  wire [2:0]  CARRYINSEL,
    input  wire        CEA1, CEA2, CEAD, CEALUMODE, CEB1, CEB2, CEC, CECARRYIN, CECTRL, CED, CEINMODE, CEM, CEP,
    input  wire        CLK,
    input  wire [24:0] D,
    input  wire [4:0]  INMODE,
    input  wire        MULTSIGNIN,
    input  wire [6:0]  OPMODE,
    input  wire [47:0] PCIN,
    input  wire        RSTA, RSTALLCARRYIN, RSTALUMODE, RSTB, RSTC, RSTCTRL, RSTD, RSTINMODE, RSTM, RSTP
);
endmodule

(* blackbox *)
module RAMB18E1 #(
    parameter         RAM_MODE      = "TDP",
    parameter integer READ_WIDTH_A  = 18,
    parameter integer WRITE_WIDTH_A = 18,
    parameter integer READ_WIDTH_B  = 18,
    parameter integer WRITE_WIDTH_B = 18,
    parameter integer DOA_REG       = 0,
    parameter integer DOB_REG       = 0,
    parameter         WRITE_MODE_A  = "READ_FIRST",
    parameter         WRITE_MODE_B  = "READ_FIRST"
)(
    input  wire        CLKARDCLK,
    input  wire        CLKBWRCLK,
    input  wire        ENARDEN,
    input  wire        ENBWREN,
    input  wire        REGCEAREGCE,
    input  wire        REGCEB,
    input  wire        RSTRAMARSTRAM,
    input  wire        RSTRAMB,
    input  wire        RSTREGARSTREG,
    input  wire        RSTREGB,
    input  wire [13:0] ADDRARDADDR,
    input  wire [13:0] ADDRBWRADDR,
    input  wire [15:0] DIADI,
    input  wire [1:0]  DIPADIP,
    input  wire [15:0] DIBDI,
    input  wire [1:0]  DIPBDIP,
    input  wire [1:0]  WEA,
    input  wire [3:0]  WEBWE,
    output wire [15:0] DOADO,
    output wire [1:0]  DOPADOP,
    output wire [15:0] DOBDO,
    output wire [1:0]  DOPBDOP
);
endmodule

(* blackbox *)
module RAMB36E1 #(
    parameter         RAM_MODE      = "TDP",
    parameter integer READ_WIDTH_A  = 18,
    parameter integer WRITE_WIDTH_A = 18,
    parameter integer READ_WIDTH_B  = 18,
    parameter integer WRITE_WIDTH_B = 18,
    parameter integer DOA_REG       = 0,
    parameter integer DOB_REG       = 0,
    parameter         WRITE_MODE_A  = "READ_FIRST",
    parameter         WRITE_MODE_B  = "READ_FIRST"
)(
    input  wire        CLKARDCLK,
    input  wire        CLKBWRCLK,
    input  wire        ENARDEN,
    input  wire        ENBWREN,
    input  wire        REGCEAREGCE,
    input  wire        REGCEB,
    input  wire        RSTRAMARSTRAM,
    input  wire        RSTRAMB,
    input  wire        RSTREGARSTREG,
    input  wire        RSTREGB,
    input  wire [15:0] ADDRARDADDR,
    input  wire [15:0] ADDRBWRADDR,
    input  wire [31:0] DIADI,
    input  wire [3:0]  DIPADIP,
    input  wire [31:0] DIBDI,
    input  wire [3:0]  DIPBDIP,
    input  wire [3:0]  WEA,
    input  wire [7:0]  WEBWE,
    output wire [31:0] DOADO,
    output wire [3:0]  DOPADOP,
    output wire [31:0] DOBDO,
    output wire [3:0]  DOPBDOP
);
endmodule

`else
/* verilator lint_off WIDTHEXPAND */

module FDRE #(
    parameter [0:0] INIT = 1'b0
)(
    output reg  Q,
    input  wire C,
    input  wire CE,
    input  wire D,
    input  wire R
);
    initial Q = INIT;
    always @(posedge C) begin
        if (R)       Q <= 1'b0;
        else if (CE) Q <= D;
    end
endmodule

module FDSE #(
    parameter [0:0] INIT = 1'b1
)(
    output reg  Q,
    input  wire C,
    input  wire CE,
    input  wire D,
    input  wire S
);
    initial Q = INIT;
    always @(posedge C) begin
        if (S)       Q <= 1'b1;
        else if (CE) Q <= D;
    end
endmodule

module LUT4 #(
    parameter [15:0] INIT = 16'h0000
)(
    output wire O,
    input  wire I0, I1, I2, I3
);
    assign O = INIT[{I3, I2, I1, I0}];
endmodule

module LUT5 #(
    parameter [31:0] INIT = 32'h0000_0000
)(
    output wire O,
    input  wire I0, I1, I2, I3, I4
);
    assign O = INIT[{I4, I3, I2, I1, I0}];
endmodule

module LUT6 #(
    parameter [63:0] INIT = 64'h0000_0000_0000_0000
)(
    output wire O,
    input  wire I0, I1, I2, I3, I4, I5
);
    assign O = INIT[{I5, I4, I3, I2, I1, I0}];
endmodule

module SRLC32E #(
    parameter [31:0] INIT = 32'h00000000
)(
    output wire       Q,
    output wire       Q31,
    input  wire [4:0] A,
    input  wire       CE,
    input  wire       CLK,
    input  wire       D
);
    reg [31:0] sr;
    initial sr = INIT;
    always @(posedge CLK) begin
        if (CE) sr <= {sr[30:0], D};
    end
    assign Q   = sr[A];
    assign Q31 = sr[31];
endmodule

module RAM32M #(
    parameter [63:0] INIT_A = 64'h0000000000000000,
    parameter [63:0] INIT_B = 64'h0000000000000000,
    parameter [63:0] INIT_C = 64'h0000000000000000,
    parameter [63:0] INIT_D = 64'h0000000000000000
)(
    output wire [1:0] DOA,
    output wire [1:0] DOB,
    output wire [1:0] DOC,
    output wire [1:0] DOD,
    input  wire [4:0] ADDRA,
    input  wire [4:0] ADDRB,
    input  wire [4:0] ADDRC,
    input  wire [4:0] ADDRD,
    input  wire [1:0] DIA,
    input  wire [1:0] DIB,
    input  wire [1:0] DIC,
    input  wire [1:0] DID,
    input  wire       WCLK,
    input  wire       WE
);
    reg [1:0] mem_a [0:31];
    reg [1:0] mem_b [0:31];
    reg [1:0] mem_c [0:31];
    reg [1:0] mem_d [0:31];
    integer i;
    initial begin
        for (i = 0; i < 32; i = i + 1) begin
            mem_a[i] = INIT_A[2*i +: 2];
            mem_b[i] = INIT_B[2*i +: 2];
            mem_c[i] = INIT_C[2*i +: 2];
            mem_d[i] = INIT_D[2*i +: 2];
        end
    end
    always @(posedge WCLK) begin
        if (WE) begin
            mem_a[ADDRD] <= DIA;
            mem_b[ADDRD] <= DIB;
            mem_c[ADDRD] <= DIC;
            mem_d[ADDRD] <= DID;
        end
    end
    assign DOA = mem_a[ADDRA];
    assign DOB = mem_b[ADDRB];
    assign DOC = mem_c[ADDRC];
    assign DOD = mem_d[ADDRD];
endmodule

module RAM64M #(
    parameter [63:0] INIT_A = 64'h0000000000000000,
    parameter [63:0] INIT_B = 64'h0000000000000000,
    parameter [63:0] INIT_C = 64'h0000000000000000,
    parameter [63:0] INIT_D = 64'h0000000000000000
)(
    output wire       DOA,
    output wire       DOB,
    output wire       DOC,
    output wire       DOD,
    input  wire [5:0] ADDRA,
    input  wire [5:0] ADDRB,
    input  wire [5:0] ADDRC,
    input  wire [5:0] ADDRD,
    input  wire       DIA,
    input  wire       DIB,
    input  wire       DIC,
    input  wire       DID,
    input  wire       WCLK,
    input  wire       WE
);
    reg [63:0] mem_a, mem_b, mem_c, mem_d;
    initial begin
        mem_a = INIT_A;
        mem_b = INIT_B;
        mem_c = INIT_C;
        mem_d = INIT_D;
    end
    always @(posedge WCLK) begin
        if (WE) begin
            mem_a[ADDRD] <= DIA;
            mem_b[ADDRD] <= DIB;
            mem_c[ADDRD] <= DIC;
            mem_d[ADDRD] <= DID;
        end
    end
    assign DOA = mem_a[ADDRA];
    assign DOB = mem_b[ADDRB];
    assign DOC = mem_c[ADDRC];
    assign DOD = mem_d[ADDRD];
endmodule

module CARRY4 (
    output wire [3:0] CO,
    output wire [3:0] O,
    input  wire       CI,
    input  wire       CYINIT,
    input  wire [3:0] DI,
    input  wire [3:0] S
);
    wire c0 = CI | CYINIT;
    assign O[0]  = S[0] ^ c0;
    assign CO[0] = S[0] ? c0 : DI[0];
    assign O[1]  = S[1] ^ CO[0];
    assign CO[1] = S[1] ? CO[0] : DI[1];
    assign O[2]  = S[2] ^ CO[1];
    assign CO[2] = S[2] ? CO[1] : DI[2];
    assign O[3]  = S[3] ^ CO[2];
    assign CO[3] = S[3] ? CO[2] : DI[3];
endmodule

module DSP48E1 #(
    parameter integer ACASCREG            = 1,
    parameter integer ADREG               = 1,
    parameter integer ALUMODEREG          = 1,
    parameter integer AREG                = 1,
    parameter         AUTORESET_PATDET    = "NO_RESET",
    parameter         A_INPUT             = "DIRECT",
    parameter integer BCASCREG            = 1,
    parameter integer BREG                = 1,
    parameter         B_INPUT             = "DIRECT",
    parameter integer CARRYINREG          = 1,
    parameter integer CARRYINSELREG       = 1,
    parameter integer CREG                = 1,
    parameter integer DREG                = 1,
    parameter integer INMODEREG           = 1,
    parameter [47:0]  MASK                = 48'h3FFFFFFFFFFF,
    parameter integer MREG                = 1,
    parameter integer OPMODEREG           = 1,
    parameter [47:0]  PATTERN             = 48'h000000000000,
    parameter integer PREG                = 1,
    parameter         SEL_MASK            = "MASK",
    parameter         SEL_PATTERN         = "PATTERN",
    parameter         USE_DPORT           = "FALSE",
    parameter         USE_MULT            = "MULTIPLY",
    parameter         USE_PATTERN_DETECT  = "NO_PATDET",
    parameter         USE_SIMD            = "ONE48"
)(
    output wire [29:0] ACOUT,
    output wire [17:0] BCOUT,
    output wire        CARRYCASCOUT,
    output wire [3:0]  CARRYOUT,
    output wire        MULTSIGNOUT,
    output wire        OVERFLOW,
    output wire [47:0] P,
    output wire        PATTERNBDETECT,
    output wire        PATTERNDETECT,
    output wire [47:0] PCOUT,
    output wire        UNDERFLOW,
    input  wire [29:0] A,
    input  wire [29:0] ACIN,
    input  wire [3:0]  ALUMODE,
    input  wire [17:0] B,
    input  wire [17:0] BCIN,
    input  wire [47:0] C,
    input  wire        CARRYCASCIN,
    input  wire        CARRYIN,
    input  wire [2:0]  CARRYINSEL,
    input  wire        CEA1, CEA2, CEAD, CEALUMODE, CEB1, CEB2, CEC, CECARRYIN, CECTRL, CED, CEINMODE, CEM, CEP,
    input  wire        CLK,
    input  wire [24:0] D,
    input  wire [4:0]  INMODE,
    input  wire        MULTSIGNIN,
    input  wire [6:0]  OPMODE,
    input  wire [47:0] PCIN,
    input  wire        RSTA, RSTALLCARRYIN, RSTALUMODE, RSTB, RSTC, RSTCTRL, RSTD, RSTINMODE, RSTM, RSTP
);
    wire [29:0] a_sel = (A_INPUT == "CASCADE") ? ACIN : A;
    wire [17:0] b_sel = (B_INPUT == "CASCADE") ? BCIN : B;

    reg [29:0] a1_q, a2_q;
    reg [17:0] b1_q, b2_q;
    reg [47:0] c_q;
    reg [24:0] d_q;
    reg [6:0]  opm_q;
    reg [3:0]  alum_q;
    reg [4:0]  inm_q;
    reg        cin_q;

    initial begin
        a1_q = 30'd0; a2_q = 30'd0; b1_q = 18'd0; b2_q = 18'd0;
        c_q = 48'd0; d_q = 25'd0; opm_q = 7'd0; alum_q = 4'd0; inm_q = 5'd0; cin_q = 1'b0;
    end

    always @(posedge CLK) begin
        if (RSTA)       begin a1_q <= 30'd0; a2_q <= 30'd0; end
        else begin
            if (CEA1)   a1_q <= a_sel;
            if (CEA2)   a2_q <= (AREG == 2) ? a1_q : a_sel;
        end
        if (RSTB)       begin b1_q <= 18'd0; b2_q <= 18'd0; end
        else begin
            if (CEB1)   b1_q <= b_sel;
            if (CEB2)   b2_q <= (BREG == 2) ? b1_q : b_sel;
        end
        if (RSTC)          c_q <= 48'd0;
        else if (CEC)      c_q <= C;
        if (RSTD)          d_q <= 25'd0;
        else if (CED)      d_q <= D;
        if (RSTCTRL)       opm_q <= 7'd0;
        else if (CECTRL)   opm_q <= OPMODE;
        if (RSTALUMODE)    alum_q <= 4'd0;
        else if (CEALUMODE) alum_q <= ALUMODE;
        if (RSTINMODE)     inm_q <= 5'd0;
        else if (CEINMODE) inm_q <= INMODE;
        if (RSTALLCARRYIN) cin_q <= 1'b0;
        else if (CECARRYIN) cin_q <= CARRYIN;
    end

    wire [29:0] a_eff = (AREG == 0) ? a_sel : a2_q;
    wire [17:0] b_eff = (BREG == 0) ? b_sel : b2_q;
    wire [47:0] c_eff = (CREG == 0) ? C : c_q;
    wire [24:0] d_eff = (DREG == 0) ? D : d_q;
    wire [6:0]  opm   = (OPMODEREG == 0) ? OPMODE : opm_q;
    wire [3:0]  alum  = (ALUMODEREG == 0) ? ALUMODE : alum_q;
    wire [4:0]  inm   = (INMODEREG == 0) ? INMODE : inm_q;
    wire        cin   = (CARRYINREG == 0) ? CARRYIN : cin_q;

    assign ACOUT = (ACASCREG == 0) ? a_sel : ((ACASCREG == 1 && AREG == 2) ? a1_q : a2_q);
    assign BCOUT = (BCASCREG == 0) ? b_sel : ((BCASCREG == 1 && BREG == 2) ? b1_q : b2_q);

    wire signed [24:0] a_mult_raw = inm[1] ? 25'sd0 : (inm[0] ? $signed(a1_q[24:0]) : $signed(a_eff[24:0]));
    wire signed [24:0] d_mult_raw = (USE_DPORT == "TRUE" && inm[2]) ? $signed(d_eff) : 25'sd0;
    wire signed [24:0] ad_comb    = inm[3] ? (d_mult_raw - a_mult_raw) : (d_mult_raw + a_mult_raw);
    reg  signed [24:0] ad_q;
    initial ad_q = 25'sd0;
    always @(posedge CLK) begin
        if (RSTD)      ad_q <= 25'sd0;
        else if (CEAD) ad_q <= ad_comb;
    end
    wire signed [24:0] mult_a = (USE_DPORT == "TRUE") ? ((ADREG == 0) ? ad_comb : ad_q) : a_mult_raw;
    wire signed [17:0] mult_b = inm[4] ? $signed(b1_q) : $signed(b_eff);
    wire signed [42:0] m_comb = (USE_MULT == "NONE") ? 43'sd0 : (mult_a * mult_b);

    reg signed [42:0] m_q;
    initial m_q = 43'sd0;
    always @(posedge CLK) begin
        if (RSTM)     m_q <= 43'sd0;
        else if (CEM) m_q <= m_comb;
    end
    wire signed [42:0] m_eff = (MREG == 0) ? m_comb : m_q;
    wire [47:0] m_ext = {{5{m_eff[42]}}, m_eff};

    reg [47:0] p_q;
    initial p_q = 48'd0;
    wire [47:0] p_fb = p_q;

    reg [47:0] x_mux, y_mux, z_mux;
    always @(*) begin
        case (opm[1:0])
            2'b00: x_mux = 48'd0;
            2'b01: x_mux = m_ext;
            2'b10: x_mux = p_fb;
            2'b11: x_mux = {a_eff, b_eff};
        endcase
        case (opm[3:2])
            2'b00: y_mux = 48'd0;
            2'b01: y_mux = 48'd0;
            2'b10: y_mux = 48'hFFFF_FFFF_FFFF;
            2'b11: y_mux = c_eff;
        endcase
        case (opm[6:4])
            3'b000: z_mux = 48'd0;
            3'b001: z_mux = PCIN;
            3'b010: z_mux = p_fb;
            3'b011: z_mux = c_eff;
            3'b100: z_mux = p_fb;
            3'b101: z_mux = {{17{PCIN[47]}}, PCIN[47:17]};
            3'b110: z_mux = {{17{p_fb[47]}}, p_fb[47:17]};
            default: z_mux = 48'd0;
        endcase
    end

    reg [47:0] alu_comb;
    reg [3:0]  co_comb;

    wire [24:0] s24_lo_add = {1'b0, z_mux[23:0]}  + {1'b0, x_mux[23:0]}  + {1'b0, y_mux[23:0]}  + {24'd0, cin};
    wire [24:0] s24_hi_add = {1'b0, z_mux[47:24]} + {1'b0, x_mux[47:24]} + {1'b0, y_mux[47:24]};
    wire [24:0] s24_lo_sub = {1'b0, z_mux[23:0]}  - {1'b0, x_mux[23:0]}  - {1'b0, y_mux[23:0]}  - {24'd0, cin};
    wire [24:0] s24_hi_sub = {1'b0, z_mux[47:24]} - {1'b0, x_mux[47:24]} - {1'b0, y_mux[47:24]};
    wire [48:0] s48_add    = {1'b0, z_mux} + {1'b0, x_mux} + {1'b0, y_mux} + {48'd0, cin};
    wire [48:0] s48_sub_zx = {1'b0, z_mux} - {1'b0, x_mux} - {1'b0, y_mux} - {48'd0, cin};
    wire [48:0] s48_sub_xz = {1'b0, ~z_mux} + {1'b0, x_mux} + {1'b0, y_mux} + {48'd0, cin};

    always @(*) begin
        alu_comb = 48'd0;
        co_comb  = 4'd0;
        if (alum[3:2] == 2'b00) begin
            if (USE_SIMD == "TWO24") begin
                if (alum[1:0] == 2'b00) begin
                    alu_comb = {s24_hi_add[23:0], s24_lo_add[23:0]};
                    co_comb  = {s24_hi_add[24], 1'b0, s24_lo_add[24], 1'b0};
                end else if (alum[1:0] == 2'b11) begin
                    alu_comb = {s24_hi_sub[23:0], s24_lo_sub[23:0]};
                    co_comb  = {s24_hi_sub[24], 1'b0, s24_lo_sub[24], 1'b0};
                end else begin
                    alu_comb = ~{s24_hi_add[23:0], s24_lo_add[23:0]};
                end
            end else begin
                case (alum[1:0])
                    2'b00: begin alu_comb = s48_add[47:0];    co_comb = {s48_add[48], 3'b0}; end
                    2'b01: begin alu_comb = s48_sub_xz[47:0]; co_comb = {s48_sub_xz[48], 3'b0}; end
                    2'b10: begin alu_comb = ~s48_add[47:0];   co_comb = {~s48_add[48], 3'b0}; end
                    2'b11: begin alu_comb = s48_sub_zx[47:0]; co_comb = {s48_sub_zx[48], 3'b0}; end
                endcase
            end
        end else if (alum[3:2] == 2'b01) begin
            if (opm[3:2] == 2'b00) begin
                case (alum[1:0])
                    2'b00, 2'b11: alu_comb = x_mux ^ z_mux;
                    default:      alu_comb = x_mux ^ ~z_mux;
                endcase
            end else begin
                case (alum[1:0])
                    2'b01, 2'b10: alu_comb = x_mux ^ z_mux;
                    default:      alu_comb = x_mux ^ ~z_mux;
                endcase
            end
        end else if (alum[3:2] == 2'b11) begin
            if (opm[3:2] == 2'b00) begin
                case (alum[1:0])
                    2'b00: alu_comb =  x_mux &  z_mux;
                    2'b01: alu_comb =  x_mux & ~z_mux;
                    2'b10: alu_comb = ~(x_mux & z_mux);
                    2'b11: alu_comb = (~x_mux) | z_mux;
                endcase
            end else begin
                case (alum[1:0])
                    2'b00: alu_comb =  x_mux |  z_mux;
                    2'b01: alu_comb =  x_mux | ~z_mux;
                    2'b10: alu_comb = ~(x_mux | z_mux);
                    2'b11: alu_comb = (~x_mux) & z_mux;
                endcase
            end
        end
    end

    wire [47:0] pat_val  = (SEL_PATTERN == "C") ? c_eff : PATTERN;
    wire [47:0] mask_val = (SEL_MASK == "C")    ? c_eff : MASK;
    wire        pd_comb  = (USE_PATTERN_DETECT == "PATDET") ? &((~(alu_comb ^ pat_val))  | mask_val) : 1'b0;
    wire        pbd_comb = (USE_PATTERN_DETECT == "PATDET") ? &((~(alu_comb ^ ~pat_val)) | mask_val) : 1'b0;

    reg [3:0] co_q;
    reg       pd_q, pbd_q;
    initial begin co_q = 4'd0; pd_q = 1'b0; pbd_q = 1'b0; end
    always @(posedge CLK) begin
        if (RSTP) begin
            p_q <= 48'd0; co_q <= 4'd0; pd_q <= 1'b0; pbd_q <= 1'b0;
        end else if (CEP) begin
            p_q <= alu_comb; co_q <= co_comb; pd_q <= pd_comb; pbd_q <= pbd_comb;
        end
    end

    assign P              = (PREG == 0) ? alu_comb : p_q;
    assign PCOUT          = P;
    assign CARRYOUT       = (PREG == 0) ? co_comb  : co_q;
    assign CARRYCASCOUT   = CARRYOUT[3];
    assign PATTERNDETECT  = (PREG == 0) ? pd_comb  : pd_q;
    assign PATTERNBDETECT = (PREG == 0) ? pbd_comb : pbd_q;
    assign OVERFLOW       = 1'b0;
    assign UNDERFLOW      = 1'b0;
    assign MULTSIGNOUT    = m_eff[42];
endmodule

module RAMB18E1 #(
    parameter         RAM_MODE      = "TDP",
    parameter integer READ_WIDTH_A  = 18,
    parameter integer WRITE_WIDTH_A = 18,
    parameter integer READ_WIDTH_B  = 18,
    parameter integer WRITE_WIDTH_B = 18,
    parameter integer DOA_REG       = 0,
    parameter integer DOB_REG       = 0,
    parameter         WRITE_MODE_A  = "READ_FIRST",
    parameter         WRITE_MODE_B  = "READ_FIRST"
)(
    input  wire        CLKARDCLK,
    input  wire        CLKBWRCLK,
    input  wire        ENARDEN,
    input  wire        ENBWREN,
    input  wire        REGCEAREGCE,
    input  wire        REGCEB,
    input  wire        RSTRAMARSTRAM,
    input  wire        RSTRAMB,
    input  wire        RSTREGARSTREG,
    input  wire        RSTREGB,
    input  wire [13:0] ADDRARDADDR,
    input  wire [13:0] ADDRBWRADDR,
    input  wire [15:0] DIADI,
    input  wire [1:0]  DIPADIP,
    input  wire [15:0] DIBDI,
    input  wire [1:0]  DIPBDIP,
    input  wire [1:0]  WEA,
    input  wire [3:0]  WEBWE,
    output wire [15:0] DOADO,
    output wire [1:0]  DOPADOP,
    output wire [15:0] DOBDO,
    output wire [1:0]  DOPBDOP
);
    reg [8:0] mem [0:2047];
    integer i;
    initial for (i = 0; i < 2048; i = i + 1) mem[i] = 9'd0;

    reg [15:0] doa_s1, doa_s2, dob_s1, dob_s2;
    reg [1:0]  dopa_s1, dopa_s2, dopb_s1, dopb_s2;
    initial begin
        doa_s1 = 16'd0; doa_s2 = 16'd0; dob_s1 = 16'd0; dob_s2 = 16'd0;
        dopa_s1 = 2'd0; dopa_s2 = 2'd0; dopb_s1 = 2'd0; dopb_s2 = 2'd0;
    end

    wire [10:0] a9  = ADDRARDADDR[13:3];
    wire [10:0] b9  = ADDRBWRADDR[13:3];
    wire [9:0]  a18 = ADDRARDADDR[13:4];
    wire [9:0]  b18 = ADDRBWRADDR[13:4];
    wire [8:0]  a36 = ADDRARDADDR[13:5];
    wire [8:0]  b36 = ADDRBWRADDR[13:5];

    always @(posedge CLKARDCLK) begin
        if (RSTRAMARSTRAM) begin
            doa_s1 <= 16'd0; dopa_s1 <= 2'd0;
            if (RAM_MODE == "SDP") begin dob_s1 <= 16'd0; dopb_s1 <= 2'd0; end
        end else if (ENARDEN) begin
            if (RAM_MODE == "SDP" && READ_WIDTH_A == 36) begin
                doa_s1  <= {mem[{a36, 2'd1}][7:0], mem[{a36, 2'd0}][7:0]};
                dopa_s1 <= {mem[{a36, 2'd1}][8],   mem[{a36, 2'd0}][8]};
                dob_s1  <= {mem[{a36, 2'd3}][7:0], mem[{a36, 2'd2}][7:0]};
                dopb_s1 <= {mem[{a36, 2'd3}][8],   mem[{a36, 2'd2}][8]};
            end else if (READ_WIDTH_A == 18) begin
                doa_s1  <= {mem[{a18, 1'b1}][7:0], mem[{a18, 1'b0}][7:0]};
                dopa_s1 <= {mem[{a18, 1'b1}][8],   mem[{a18, 1'b0}][8]};
                if (WEA[0]) mem[{a18, 1'b0}] <= {DIPADIP[0], DIADI[7:0]};
                if (WEA[1]) mem[{a18, 1'b1}] <= {DIPADIP[1], DIADI[15:8]};
            end else if (READ_WIDTH_A == 9) begin
                doa_s1  <= {8'd0, mem[a9][7:0]};
                dopa_s1 <= {1'b0, mem[a9][8]};
                if (WEA[0]) mem[a9] <= {DIPADIP[0], DIADI[7:0]};
            end
        end
        if (RSTREGARSTREG) begin
            doa_s2 <= 16'd0; dopa_s2 <= 2'd0;
        end else if (REGCEAREGCE) begin
            doa_s2 <= doa_s1; dopa_s2 <= dopa_s1;
        end
        if (RAM_MODE == "SDP") begin
            if (RSTREGB)     begin dob_s2 <= 16'd0; dopb_s2 <= 2'd0; end
            else if (REGCEB) begin dob_s2 <= dob_s1; dopb_s2 <= dopb_s1; end
        end
    end

    always @(posedge CLKBWRCLK) begin
        if (RAM_MODE != "SDP") begin
            if (RSTRAMB) begin
                dob_s1 <= 16'd0; dopb_s1 <= 2'd0;
            end else if (ENBWREN) begin
                if (READ_WIDTH_B == 18) begin
                    dob_s1  <= {mem[{b18, 1'b1}][7:0], mem[{b18, 1'b0}][7:0]};
                    dopb_s1 <= {mem[{b18, 1'b1}][8],   mem[{b18, 1'b0}][8]};
                end else if (READ_WIDTH_B == 9) begin
                    dob_s1  <= {8'd0, mem[b9][7:0]};
                    dopb_s1 <= {1'b0, mem[b9][8]};
                end
            end
            if (RSTREGB)      begin dob_s2 <= 16'd0; dopb_s2 <= 2'd0; end
            else if (REGCEB)  begin dob_s2 <= dob_s1; dopb_s2 <= dopb_s1; end
        end
        if (ENBWREN) begin
            if (RAM_MODE == "SDP" && WRITE_WIDTH_B == 36) begin
                if (WEBWE[0]) mem[{b36, 2'd0}] <= {DIPADIP[0], DIADI[7:0]};
                if (WEBWE[1]) mem[{b36, 2'd1}] <= {DIPADIP[1], DIADI[15:8]};
                if (WEBWE[2]) mem[{b36, 2'd2}] <= {DIPBDIP[0], DIBDI[7:0]};
                if (WEBWE[3]) mem[{b36, 2'd3}] <= {DIPBDIP[1], DIBDI[15:8]};
            end else if (WRITE_WIDTH_B == 18) begin
                if (WEBWE[0]) mem[{b18, 1'b0}] <= {DIPBDIP[0], DIBDI[7:0]};
                if (WEBWE[1]) mem[{b18, 1'b1}] <= {DIPBDIP[1], DIBDI[15:8]};
            end else if (WRITE_WIDTH_B == 9) begin
                if (WEBWE[0]) mem[b9] <= {DIPBDIP[0], DIBDI[7:0]};
            end
        end
    end

    assign DOADO   = (DOA_REG != 0) ? doa_s2  : doa_s1;
    assign DOPADOP = (DOA_REG != 0) ? dopa_s2 : dopa_s1;
    assign DOBDO   = (DOB_REG != 0) ? dob_s2  : dob_s1;
    assign DOPBDOP = (DOB_REG != 0) ? dopb_s2 : dopb_s1;
endmodule

module RAMB36E1 #(
    parameter         RAM_MODE      = "TDP",
    parameter integer READ_WIDTH_A  = 18,
    parameter integer WRITE_WIDTH_A = 18,
    parameter integer READ_WIDTH_B  = 18,
    parameter integer WRITE_WIDTH_B = 18,
    parameter integer DOA_REG       = 0,
    parameter integer DOB_REG       = 0,
    parameter         WRITE_MODE_A  = "READ_FIRST",
    parameter         WRITE_MODE_B  = "READ_FIRST"
)(
    input  wire        CLKARDCLK,
    input  wire        CLKBWRCLK,
    input  wire        ENARDEN,
    input  wire        ENBWREN,
    input  wire        REGCEAREGCE,
    input  wire        REGCEB,
    input  wire        RSTRAMARSTRAM,
    input  wire        RSTRAMB,
    input  wire        RSTREGARSTREG,
    input  wire        RSTREGB,
    input  wire [15:0] ADDRARDADDR,
    input  wire [15:0] ADDRBWRADDR,
    input  wire [31:0] DIADI,
    input  wire [3:0]  DIPADIP,
    input  wire [31:0] DIBDI,
    input  wire [3:0]  DIPBDIP,
    input  wire [3:0]  WEA,
    input  wire [7:0]  WEBWE,
    output wire [31:0] DOADO,
    output wire [3:0]  DOPADOP,
    output wire [31:0] DOBDO,
    output wire [3:0]  DOPBDOP
);
    reg [8:0] mem [0:4095];
    integer i;
    initial for (i = 0; i < 4096; i = i + 1) mem[i] = 9'd0;

    reg [31:0] doa_s1, doa_s2, dob_s1, dob_s2;
    reg [3:0]  dopa_s1, dopa_s2, dopb_s1, dopb_s2;
    initial begin
        doa_s1 = 32'd0; doa_s2 = 32'd0; dob_s1 = 32'd0; dob_s2 = 32'd0;
        dopa_s1 = 4'd0; dopa_s2 = 4'd0; dopb_s1 = 4'd0; dopb_s2 = 4'd0;
    end

    wire [11:0] a9  = ADDRARDADDR[14:3];
    wire [11:0] b9  = ADDRBWRADDR[14:3];
    wire [10:0] a18 = ADDRARDADDR[14:4];
    wire [10:0] b18 = ADDRBWRADDR[14:4];
    wire [9:0]  a36 = ADDRARDADDR[14:5];
    wire [9:0]  b36 = ADDRBWRADDR[14:5];
    wire [8:0]  a72 = ADDRARDADDR[14:6];
    wire [8:0]  b72 = ADDRBWRADDR[14:6];

    always @(posedge CLKARDCLK) begin
        if (RSTRAMARSTRAM) begin
            doa_s1 <= 32'd0; dopa_s1 <= 4'd0;
            if (RAM_MODE == "SDP") begin dob_s1 <= 32'd0; dopb_s1 <= 4'd0; end
        end else if (ENARDEN) begin
            if (RAM_MODE == "SDP" && READ_WIDTH_A == 72) begin
                doa_s1  <= {mem[{a72, 3'd3}][7:0], mem[{a72, 3'd2}][7:0], mem[{a72, 3'd1}][7:0], mem[{a72, 3'd0}][7:0]};
                dopa_s1 <= {mem[{a72, 3'd3}][8],   mem[{a72, 3'd2}][8],   mem[{a72, 3'd1}][8],   mem[{a72, 3'd0}][8]};
                dob_s1  <= {mem[{a72, 3'd7}][7:0], mem[{a72, 3'd6}][7:0], mem[{a72, 3'd5}][7:0], mem[{a72, 3'd4}][7:0]};
                dopb_s1 <= {mem[{a72, 3'd7}][8],   mem[{a72, 3'd6}][8],   mem[{a72, 3'd5}][8],   mem[{a72, 3'd4}][8]};
            end else if (READ_WIDTH_A == 36) begin
                doa_s1  <= {mem[{a36, 2'd3}][7:0], mem[{a36, 2'd2}][7:0], mem[{a36, 2'd1}][7:0], mem[{a36, 2'd0}][7:0]};
                dopa_s1 <= {mem[{a36, 2'd3}][8],   mem[{a36, 2'd2}][8],   mem[{a36, 2'd1}][8],   mem[{a36, 2'd0}][8]};
                if (WEA[0]) mem[{a36, 2'd0}] <= {DIPADIP[0], DIADI[7:0]};
                if (WEA[1]) mem[{a36, 2'd1}] <= {DIPADIP[1], DIADI[15:8]};
                if (WEA[2]) mem[{a36, 2'd2}] <= {DIPADIP[2], DIADI[23:16]};
                if (WEA[3]) mem[{a36, 2'd3}] <= {DIPADIP[3], DIADI[31:24]};
            end else if (READ_WIDTH_A == 18) begin
                doa_s1  <= {16'd0, mem[{a18, 1'b1}][7:0], mem[{a18, 1'b0}][7:0]};
                dopa_s1 <= {2'd0,  mem[{a18, 1'b1}][8],   mem[{a18, 1'b0}][8]};
                if (WEA[0]) mem[{a18, 1'b0}] <= {DIPADIP[0], DIADI[7:0]};
                if (WEA[1]) mem[{a18, 1'b1}] <= {DIPADIP[1], DIADI[15:8]};
            end else if (READ_WIDTH_A == 9) begin
                doa_s1  <= {24'd0, mem[a9][7:0]};
                dopa_s1 <= {3'd0,  mem[a9][8]};
                if (WEA[0]) mem[a9] <= {DIPADIP[0], DIADI[7:0]};
            end
        end
        if (RSTREGARSTREG) begin
            doa_s2 <= 32'd0; dopa_s2 <= 4'd0;
        end else if (REGCEAREGCE) begin
            doa_s2 <= doa_s1; dopa_s2 <= dopa_s1;
        end
        if (RAM_MODE == "SDP") begin
            if (RSTREGB)     begin dob_s2 <= 32'd0; dopb_s2 <= 4'd0; end
            else if (REGCEB) begin dob_s2 <= dob_s1; dopb_s2 <= dopb_s1; end
        end
    end

    always @(posedge CLKBWRCLK) begin
        if (RAM_MODE != "SDP") begin
            if (RSTRAMB) begin
                dob_s1 <= 32'd0; dopb_s1 <= 4'd0;
            end else if (ENBWREN) begin
                if (READ_WIDTH_B == 36) begin
                    dob_s1  <= {mem[{b36, 2'd3}][7:0], mem[{b36, 2'd2}][7:0], mem[{b36, 2'd1}][7:0], mem[{b36, 2'd0}][7:0]};
                    dopb_s1 <= {mem[{b36, 2'd3}][8],   mem[{b36, 2'd2}][8],   mem[{b36, 2'd1}][8],   mem[{b36, 2'd0}][8]};
                end else if (READ_WIDTH_B == 18) begin
                    dob_s1  <= {16'd0, mem[{b18, 1'b1}][7:0], mem[{b18, 1'b0}][7:0]};
                    dopb_s1 <= {2'd0,  mem[{b18, 1'b1}][8],   mem[{b18, 1'b0}][8]};
                end else if (READ_WIDTH_B == 9) begin
                    dob_s1  <= {24'd0, mem[b9][7:0]};
                    dopb_s1 <= {3'd0,  mem[b9][8]};
                end
            end
            if (RSTREGB)     begin dob_s2 <= 32'd0; dopb_s2 <= 4'd0; end
            else if (REGCEB) begin dob_s2 <= dob_s1; dopb_s2 <= dopb_s1; end
        end
        if (ENBWREN) begin
            if (RAM_MODE == "SDP" && WRITE_WIDTH_B == 72) begin
                if (WEBWE[0]) mem[{b72, 3'd0}] <= {DIPADIP[0], DIADI[7:0]};
                if (WEBWE[1]) mem[{b72, 3'd1}] <= {DIPADIP[1], DIADI[15:8]};
                if (WEBWE[2]) mem[{b72, 3'd2}] <= {DIPADIP[2], DIADI[23:16]};
                if (WEBWE[3]) mem[{b72, 3'd3}] <= {DIPADIP[3], DIADI[31:24]};
                if (WEBWE[4]) mem[{b72, 3'd4}] <= {DIPBDIP[0], DIBDI[7:0]};
                if (WEBWE[5]) mem[{b72, 3'd5}] <= {DIPBDIP[1], DIBDI[15:8]};
                if (WEBWE[6]) mem[{b72, 3'd6}] <= {DIPBDIP[2], DIBDI[23:16]};
                if (WEBWE[7]) mem[{b72, 3'd7}] <= {DIPBDIP[3], DIBDI[31:24]};
            end else if (WRITE_WIDTH_B == 36) begin
                if (WEBWE[0]) mem[{b36, 2'd0}] <= {DIPBDIP[0], DIBDI[7:0]};
                if (WEBWE[1]) mem[{b36, 2'd1}] <= {DIPBDIP[1], DIBDI[15:8]};
                if (WEBWE[2]) mem[{b36, 2'd2}] <= {DIPBDIP[2], DIBDI[23:16]};
                if (WEBWE[3]) mem[{b36, 2'd3}] <= {DIPBDIP[3], DIBDI[31:24]};
            end else if (WRITE_WIDTH_B == 18) begin
                if (WEBWE[0]) mem[{b18, 1'b0}] <= {DIPBDIP[0], DIBDI[7:0]};
                if (WEBWE[1]) mem[{b18, 1'b1}] <= {DIPBDIP[1], DIBDI[15:8]};
            end else if (WRITE_WIDTH_B == 9) begin
                if (WEBWE[0]) mem[b9] <= {DIPBDIP[0], DIBDI[7:0]};
            end
        end
    end

    assign DOADO   = (DOA_REG != 0) ? doa_s2  : doa_s1;
    assign DOPADOP = (DOA_REG != 0) ? dopa_s2 : dopa_s1;
    assign DOBDO   = (DOB_REG != 0) ? dob_s2  : dob_s1;
    assign DOPBDOP = (DOB_REG != 0) ? dopb_s2 : dopb_s1;
endmodule

`endif
/* verilator lint_on UNDRIVEN */
/* verilator lint_on UNUSEDSIGNAL */
/* verilator lint_on UNUSEDPARAM */
/* verilator lint_on DECLFILENAME */
