/*
 * Copyright (c) 2026 Computer Architecture Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Tiny Tapeout ASIC Wrapper: 8-Bit Signed Radix-4 Booth Multiplier + QSD ALU
 * Top Module: tt_um_booth_qsd_alu
 *
 * Pinout:
 *   ui_in[7:0]  : 8-bit signed input data bus (Operand A or Operand B)
 *   uio_in[0]   : load_a  (1 = latch ui_in into reg_a on posedge clk)
 *   uio_in[1]   : load_b  (1 = latch ui_in into reg_b on posedge clk)
 *   uio_in[4:2] : op[2:0] (000=ADD, 001=SUB, 010=INC, 011=DEC, 100=NEG, 101=MUL)
 *   uio_in[5]   : out_sel (0 = result[7:0] low byte, 1 = result[15:8] high byte)
 *   uio_out[6]  : zero_flag (registered)
 *   uio_out[7]  : neg_flag  (registered)
 *   uo_out[7:0] : Selected byte of 16-bit signed ALU result
 */

`default_nettype none

module tt_um_booth_qsd_alu (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);
    // Registered inputs & outputs for clean ASIC static timing analysis (STA)
    reg signed [7:0]  reg_a;
    reg signed [7:0]  reg_b;
    reg        [2:0]  reg_op;
    reg signed [15:0] reg_result;
    reg               reg_zero;
    reg               reg_neg;

    // Control signals mapped to bidirectional input pins uio_in[5:0]
    wire       load_a  = uio_in[0];
    wire       load_b  = uio_in[1];
    wire [2:0] op_in   = uio_in[4:2];
    wire       out_sel = uio_in[5];

    // Combinational outputs from unified QSD Arithmetic ALU core
    wire signed [15:0] alu_result;
    wire               alu_zero;
    wire               alu_neg;

    qsd_arithmetic_alu u_qsd_alu (
        .a         (reg_a),
        .b         (reg_b),
        .op        (reg_op),
        .result    (alu_result),
        .zero_flag (alu_zero),
        .neg_flag  (alu_neg)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            reg_a      <= 8'sd0;
            reg_b      <= 8'sd0;
            reg_op     <= 3'b000;
            reg_result <= 16'sd0;
            reg_zero   <= 1'b1;
            reg_neg    <= 1'b0;
        end else begin
            if (load_a) reg_a <= $signed(ui_in);
            if (load_b) reg_b <= $signed(ui_in);
            reg_op     <= op_in;
            reg_result <= alu_result;
            reg_zero   <= alu_zero;
            reg_neg    <= alu_neg;
        end
    end

    // Byte-multiplexed 16-bit result output + status flags on uio_out[7:6]
    assign uo_out  = out_sel ? reg_result[15:8] : reg_result[7:0];
    assign uio_out = {reg_neg, reg_zero, 6'b000000};
    assign uio_oe  = 8'b1100_0000; // bits 7,6 = outputs; bits 5..0 = inputs

    // Avoid unused input lint warnings
    wire _unused = &{ena, uio_in[7:6], 1'b0};

endmodule


// ============================================================================
// Module 1a: Radix-4 Booth Encoder (3-bit Overlapping Window)
// Project:   8-Bit x 8-Bit Signed Radix-4 Booth Multiplier using QSD
// Standard:  Verilog-2001 (ModelSim Compatible)
// ============================================================================
// Encodes a 3-bit group {b[2i+1], b[2i], b[2i-1]} into Booth control signals:
//   000 ->  0  (one=0, two=0, neg=0)
//   001 -> +1  (one=1, two=0, neg=0)
//   010 -> +1  (one=1, two=0, neg=0)
//   011 -> +2  (one=0, two=1, neg=0)
//   100 -> -2  (one=0, two=1, neg=1)
//   101 -> -1  (one=1, two=0, neg=1)
//   110 -> -1  (one=1, two=0, neg=1)
//   111 ->  0  (one=0, two=0, neg=0)
// ============================================================================

module booth_radix4_encoder (
    input  wire [2:0] booth_bits,
    output reg        one,
    output reg        two,
    output reg        neg
);
    always @(*) begin
        case (booth_bits)
            3'b000: begin one = 1'b0; two = 1'b0; neg = 1'b0; end //  0
            3'b001: begin one = 1'b1; two = 1'b0; neg = 1'b0; end // +1
            3'b010: begin one = 1'b1; two = 1'b0; neg = 1'b0; end // +1
            3'b011: begin one = 1'b0; two = 1'b1; neg = 1'b0; end // +2
            3'b100: begin one = 1'b0; two = 1'b1; neg = 1'b1; end // -2
            3'b101: begin one = 1'b1; two = 1'b0; neg = 1'b1; end // -1
            3'b110: begin one = 1'b1; two = 1'b0; neg = 1'b1; end // -1
            3'b111: begin one = 1'b0; two = 1'b0; neg = 1'b0; end //  0
            default: begin one = 1'b0; two = 1'b0; neg = 1'b0; end
        endcase
    end
endmodule


// ============================================================================
// Module 1b: Single Partial Product Selector
// ============================================================================
// Generates a 16-bit signed partial product from sign-extended multiplicand
// and Booth control signals (one, two, neg), then shifts left by SHIFT bits.
// ============================================================================

module booth_pp_select #(
    parameter SHIFT = 0
)(
    input  wire signed [15:0] a_ext,
    input  wire               one,
    input  wire               two,
    input  wire               neg,
    output reg  signed [15:0] pp_out
);
    reg signed [15:0] mag;
    reg signed [15:0] signed_pp;

    always @(*) begin
        // Step 1: Select magnitude (0, 1x, or 2x)
        if (one)
            mag = a_ext;
        else if (two)
            mag = a_ext <<< 1;
        else
            mag = 16'sd0;

        // Step 2: Apply sign (2's complement negation if neg == 1)
        if (neg)
            signed_pp = -mag;
        else
            signed_pp = mag;

        // Step 3: Align partial product by 2*i bits (weight 4^i)
        pp_out = signed_pp <<< SHIFT;
    end
endmodule


// ============================================================================
// Module 1: Radix-4 Booth Partial Product Generator (8-Bit x 8-Bit Signed)
// ============================================================================
// Takes two 8-bit signed inputs (a = multiplicand, b = multiplier)
// Produces four 16-bit signed aligned partial products (pp0, pp1, pp2, pp3).
// ============================================================================

module booth_radix4_ppg (
    input  wire signed [7:0]  a,    // 8-bit signed multiplicand
    input  wire signed [7:0]  b,    // 8-bit signed multiplier
    output wire signed [15:0] pp0,  // Partial product 0 (weight 4^0 = 1)
    output wire signed [15:0] pp1,  // Partial product 1 (weight 4^1 = 4)
    output wire signed [15:0] pp2,  // Partial product 2 (weight 4^2 = 16)
    output wire signed [15:0] pp3   // Partial product 3 (weight 4^3 = 64)
);
    // Sign-extend 8-bit multiplicand to 16-bit signed
    wire signed [15:0] a_ext = {{8{a[7]}}, a};

    // Append implicit b[-1] = 0 to multiplier for Booth grouping
    wire [8:0] b_pad = {b, 1'b0};

    // Control signals from the 4 Radix-4 Booth encoders
    wire one0, two0, neg0;
    wire one1, two1, neg1;
    wire one2, two2, neg2;
    wire one3, two3, neg3;

    // 4 Overlapping 3-bit Booth Encoders
    booth_radix4_encoder enc0 (.booth_bits(b_pad[2:0]), .one(one0), .two(two0), .neg(neg0));
    booth_radix4_encoder enc1 (.booth_bits(b_pad[4:2]), .one(one1), .two(two1), .neg(neg1));
    booth_radix4_encoder enc2 (.booth_bits(b_pad[6:4]), .one(one2), .two(two2), .neg(neg2));
    booth_radix4_encoder enc3 (.booth_bits(b_pad[8:6]), .one(one3), .two(two3), .neg(neg3));

    // 4 Partial Product Selectors with Radix-4 shifts (0, 2, 4, 6 bits)
    booth_pp_select #(.SHIFT(0)) gen0 (.a_ext(a_ext), .one(one0), .two(two0), .neg(neg0), .pp_out(pp0));
    booth_pp_select #(.SHIFT(2)) gen1 (.a_ext(a_ext), .one(one1), .two(two1), .neg(neg1), .pp_out(pp1));
    booth_pp_select #(.SHIFT(4)) gen2 (.a_ext(a_ext), .one(one2), .two(two2), .neg(neg2), .pp_out(pp2));
    booth_pp_select #(.SHIFT(6)) gen3 (.a_ext(a_ext), .one(one3), .two(two3), .neg(neg3), .pp_out(pp3));

endmodule


// ============================================================================
// Module 2: Binary-to-QSD Converter (16-Bit Signed 2's Complement -> 8 QSD Digits)
// Project:  8-Bit x 8-Bit Signed Radix-4 Booth Multiplier using QSD
// Standard: Verilog-2001 (ModelSim Compatible)
// ============================================================================
// Representation:
//   - Input:  16-bit signed 2's complement binary number: bin_in[15:0]
//   - Output: 8 QSD digits packed into 24 bits: qsd_out[23:0]
//             Digit k is at qsd_out[3*k +: 3] as a 3-bit signed 2's complement
//             number in the valid QSD digit set {-3, -2, -1, 0, +1, +2, +3}.
//
// Conversion Rule (Zero Logic Delay / Pure Wiring):
//   - Lower digits k = 0..6: {1'b0, bin_in[2k+1], bin_in[2k]}  -> {0, 1, 2, 3}
//   - MSB digit    k = 7:    {bin_in[15], bin_in[15], bin_in[14]} -> {-2, -1, 0, +1}
//   - Exact identity: bin_in == sum_{k=0}^{7} (digit_k * 4^k)
// ============================================================================

module bin_to_qsd (
    input  wire signed [15:0] bin_in,   // 16-bit signed 2's complement input
    output wire        [23:0] qsd_out   // 8 QSD digits (3-bit signed each)
);
    // Lower 7 QSD digits (k = 0..6): unsigned 2-bit groups -> {0, +1, +2, +3}
    assign qsd_out[ 2: 0] = {1'b0, bin_in[ 1: 0]};  // Digit 0 (weight 4^0 = 1)
    assign qsd_out[ 5: 3] = {1'b0, bin_in[ 3: 2]};  // Digit 1 (weight 4^1 = 4)
    assign qsd_out[ 8: 6] = {1'b0, bin_in[ 5: 4]};  // Digit 2 (weight 4^2 = 16)
    assign qsd_out[11: 9] = {1'b0, bin_in[ 7: 6]};  // Digit 3 (weight 4^3 = 64)
    assign qsd_out[14:12] = {1'b0, bin_in[ 9: 8]};  // Digit 4 (weight 4^4 = 256)
    assign qsd_out[17:15] = {1'b0, bin_in[11:10]};  // Digit 5 (weight 4^5 = 1024)
    assign qsd_out[20:18] = {1'b0, bin_in[13:12]};  // Digit 6 (weight 4^6 = 4096)

    // MSB QSD digit (k = 7): signed 2-bit group (-2*b15 + b14) -> {-2, -1, 0, +1}
    assign qsd_out[23:21] = {bin_in[15], bin_in[15], bin_in[14]}; // Digit 7 (weight 4^7 = 16384)

endmodule


// ============================================================================
// Module 3a: QSD Adder - Step 1 (Intermediate Carry & Intermediate Sum)
// Project:   8-Bit x 8-Bit Signed Radix-4 Booth Multiplier using QSD
// Standard:  Verilog-2001 (ModelSim Compatible)
// ============================================================================
// Adds two QSD digits a_d, b_d in [-3, +3] -> raw_sum in [-6, +6]
// Decomposes raw_sum = 4 * ic + is such that:
//   - Intermediate Carry: ic in {-1,  0, +1}  (2-bit signed)
//   - Intermediate Sum:   is in {-2, -1,  0, +1, +2}  (3-bit signed)
//
// Decomposition Rule:
//   raw_sum >= +2  -->  ic = +1,  is = raw_sum - 4
//   raw_sum <= -2  -->  ic = -1,  is = raw_sum + 4
//   otherwise      -->  ic =  0,  is = raw_sum
// ============================================================================

module qsd_step1_ic_is (
    input  wire signed [2:0] a_d,   // QSD digit A in [-3, +3]
    input  wire signed [2:0] b_d,   // QSD digit B in [-3, +3]
    output reg  signed [1:0] ic,    // Intermediate Carry in [-1, +1]
    output reg  signed [2:0] is     // Intermediate Sum   in [-2, +2]
);
    reg signed [3:0] raw_sum;       // 4-bit signed sum in [-6, +6]
    reg signed [3:0] is_ext;

    always @(*) begin
        // Explicit 4-bit signed addition to prevent 3-bit overflow
        raw_sum = $signed({a_d[2], a_d}) + $signed({b_d[2], b_d});

        if (raw_sum >= 4'sd2) begin
            ic     = 2'sd1;
            is_ext = raw_sum - 4'sd4;
        end else if (raw_sum <= -4'sd2) begin
            ic     = -2'sd1;
            is_ext = raw_sum + 4'sd4;
        end else begin
            ic     = 2'sd0;
            is_ext = raw_sum;
        end

        is = is_ext[2:0];
    end
endmodule


// ============================================================================
// Module 3b: QSD Adder - Step 2 (Final Carry-Free Sum Digit)
// ============================================================================
// Computes Z_i = W_i + C_{i-1}
// Since W_i in [-2, +2] and C_{i-1} in [-1, +1], Z_i is ALWAYS in [-3, +3].
// No second carry is ever generated -> Constant O(1) addition time!
// ============================================================================

module qsd_step2_final_sum (
    input  wire signed [2:0] is,       // Intermediate Sum W_i in [-2, +2]
    input  wire signed [1:0] ic_prev,  // Previous Carry C_{i-1} in [-1, +1]
    output wire signed [2:0] z_d       // Final QSD Digit Z_i in [-3, +3]
);
    assign z_d = is + $signed({ic_prev[1], ic_prev});
endmodule


// ============================================================================
// Module 3: 8-Digit QSD Carry-Free Adder (24-Bit Packed)
// ============================================================================
// Adds two 8-digit QSD numbers in parallel (zero carry ripple across digits).
// Digit k occupies bits [3*k +: 3] as a 3-bit signed 2's complement integer.
// ============================================================================

module qsd_adder (
    input  wire        [23:0] a_qsd,      // 8-digit QSD operand A
    input  wire        [23:0] b_qsd,      // 8-digit QSD operand B
    output wire        [23:0] sum_qsd,    // 8-digit QSD sum Z[7:0]
    output wire signed [1:0]  carry_out   // Final intermediate carry C_7 (weight 4^8)
);
    // Intermediate carries: ic[0] = 0 (C_{-1}), ic[i+1] = C_i, ic[8] = C_7
    wire signed [1:0] ic [0:8];
    // Intermediate sums: is[i] = W_i
    wire signed [2:0] is [0:7];

    assign ic[0]     = 2'sd0;
    assign carry_out = ic[8];

    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : qsd_digit
            // Step 1: Generate Intermediate Carry C_i and Sum W_i in parallel
            qsd_step1_ic_is step1_inst (
                .a_d (a_qsd[3*i +: 3]),
                .b_d (b_qsd[3*i +: 3]),
                .ic  (ic[i+1]),
                .is  (is[i])
            );

            // Step 2: Add W_i + C_{i-1} in parallel (carry-free!)
            qsd_step2_final_sum step2_inst (
                .is      (is[i]),
                .ic_prev (ic[i]),
                .z_d     (sum_qsd[3*i +: 3])
            );
        end
    endgenerate
endmodule


// ============================================================================
// Module 4: QSD Reduction Tree (4 Partial Products -> 1 QSD Sum)
// Project:  8-Bit x 8-Bit Signed Radix-4 Booth Multiplier using QSD
// Standard: Verilog-2001 (ModelSim Compatible)
// ============================================================================
// Reduces 4 QSD partial products in just 2 parallel levels (3 QSD adders total)
// with zero carry propagation across digits:
//   Level 1 (Parallel):  sum_01  = qpp0 + qpp1
//                        sum_23  = qpp2 + qpp3
//   Level 2 (Final):     qsd_sum = sum_01 + sum_23
// ============================================================================

module qsd_reduction_tree (
    input  wire [23:0] qpp0,      // Partial product 0 in 8-digit QSD
    input  wire [23:0] qpp1,      // Partial product 1 in 8-digit QSD
    input  wire [23:0] qpp2,      // Partial product 2 in 8-digit QSD
    input  wire [23:0] qpp3,      // Partial product 3 in 8-digit QSD
    output wire [23:0] qsd_sum    // Final accumulated 8-digit QSD sum
);
    wire [23:0] sum_01;
    wire [23:0] sum_23;

    // Carry-outs have weight 4^8 = 2^16 == 0 (mod 2^16), unused for 16-bit product
    wire signed [1:0] unused_c01, unused_c23, unused_ctot;

    // Level 1: Parallel carry-free QSD addition
    qsd_adder u_add_lvl1_01 (
        .a_qsd     (qpp0),
        .b_qsd     (qpp1),
        .sum_qsd   (sum_01),
        .carry_out (unused_c01)
    );

    qsd_adder u_add_lvl1_23 (
        .a_qsd     (qpp2),
        .b_qsd     (qpp3),
        .sum_qsd   (sum_23),
        .carry_out (unused_c23)
    );

    // Level 2: Final carry-free QSD addition
    qsd_adder u_add_lvl2_final (
        .a_qsd     (sum_01),
        .b_qsd     (sum_23),
        .sum_qsd   (qsd_sum),
        .carry_out (unused_ctot)
    );

    wire _unused_tree = &{unused_c01, unused_c23, unused_ctot, 1'b0};
endmodule


// ============================================================================
// Module 5: QSD-to-Binary Converter (8 QSD Digits -> 16-Bit Signed 2's Comp.)
// Project:  8-Bit x 8-Bit Signed Radix-4 Booth Multiplier using QSD
// Standard: Verilog-2001 (ModelSim Compatible)
// ============================================================================
// Method: Positive / Negative Vector Separation (P = Z+ - Z-)
//   For each QSD digit Z_k in {-3, -2, -1, 0, +1, +2, +3}:
//     - If Z_k > 0: z_pos[2k+1 : 2k] =  Z_k,  z_neg[2k+1 : 2k] = 0
//     - If Z_k < 0: z_pos[2k+1 : 2k] =  0,    z_neg[2k+1 : 2k] = |Z_k|
//     - If Z_k = 0: z_pos[2k+1 : 2k] =  0,    z_neg[2k+1 : 2k] = 0
//   Final 16-bit signed 2's complement output: bin_out = z_pos - z_neg
// ============================================================================

module qsd_to_bin (
    input  wire        [23:0] qsd_in,   // 8-digit QSD input (3-bit signed each)
    output wire signed [15:0] bin_out   // 16-bit signed 2's complement output
);
    reg [15:0] z_pos;
    reg [15:0] z_neg;
    reg signed [2:0] digit;
    integer k;

    always @(*) begin
        z_pos = 16'd0;
        z_neg = 16'd0;

        for (k = 0; k < 8; k = k + 1) begin
            digit = qsd_in[3*k +: 3];
            case (digit)
                3'sb001: begin z_pos[2*k +: 2] = 2'd1; z_neg[2*k +: 2] = 2'd0; end // +1
                3'sb010: begin z_pos[2*k +: 2] = 2'd2; z_neg[2*k +: 2] = 2'd0; end // +2
                3'sb011: begin z_pos[2*k +: 2] = 2'd3; z_neg[2*k +: 2] = 2'd0; end // +3
                3'sb111: begin z_pos[2*k +: 2] = 2'd0; z_neg[2*k +: 2] = 2'd1; end // -1
                3'sb110: begin z_pos[2*k +: 2] = 2'd0; z_neg[2*k +: 2] = 2'd2; end // -2
                3'sb101: begin z_pos[2*k +: 2] = 2'd0; z_neg[2*k +: 2] = 2'd3; end // -3
                default: begin z_pos[2*k +: 2] = 2'd0; z_neg[2*k +: 2] = 2'd0; end //  0
            endcase
        end
    end

    // Single final binary subtraction to produce 16-bit 2's complement result
    assign bin_out = $signed(z_pos - z_neg);

endmodule


// ============================================================================
// Top-Level Module: 8-Bit x 8-Bit Signed Radix-4 Booth Multiplier using QSD
// Project:          Computer Architecture Final Project
// Standard:         Verilog-2001 (ModelSim Compatible)
// ============================================================================
// Architecture Pipeline:
//   1. booth_radix4_ppg   : Generates 4 signed 16-bit partial products (PP0..PP3)
//   2. bin_to_qsd (x4)    : Converts each PP to 8-digit QSD (zero logic delay)
//   3. qsd_reduction_tree : Sums all 4 QSD PPs in 2 carry-free levels (O(1))
//   4. qsd_to_bin         : Converts final QSD sum back to 16-bit 2's complement
// ============================================================================

module booth_qsd_multiplier_8x8 (
    input  wire signed [7:0]  a,        // 8-bit signed multiplicand (-128..+127)
    input  wire signed [7:0]  b,        // 8-bit signed multiplier   (-128..+127)
    output wire signed [15:0] product   // 16-bit signed product     (-16256..+16384)
);
    // Stage 1 wires: 4 binary signed partial products
    wire signed [15:0] pp0, pp1, pp2, pp3;

    // Stage 2 wires: 4 partial products in 8-digit QSD (24 bits each)
    wire [23:0] qpp0, qpp1, qpp2, qpp3;

    // Stage 3 wire: Final accumulated QSD sum
    wire [23:0] qsd_total;

    // ------------------------------------------------------------------------
    // Stage 1: Radix-4 Booth Encoder & Partial Product Generator
    // ------------------------------------------------------------------------
    booth_radix4_ppg u_booth_ppg (
        .a   (a),
        .b   (b),
        .pp0 (pp0),
        .pp1 (pp1),
        .pp2 (pp2),
        .pp3 (pp3)
    );

    // ------------------------------------------------------------------------
    // Stage 2: Binary-to-QSD Conversion (4 Converters in Parallel)
    // ------------------------------------------------------------------------
    bin_to_qsd u_conv0 (.bin_in(pp0), .qsd_out(qpp0));
    bin_to_qsd u_conv1 (.bin_in(pp1), .qsd_out(qpp1));
    bin_to_qsd u_conv2 (.bin_in(pp2), .qsd_out(qpp2));
    bin_to_qsd u_conv3 (.bin_in(pp3), .qsd_out(qpp3));

    // ------------------------------------------------------------------------
    // Stage 3: 2-Level Carry-Free QSD Reduction Tree
    // ------------------------------------------------------------------------
    qsd_reduction_tree u_qsd_tree (
        .qpp0    (qpp0),
        .qpp1    (qpp1),
        .qpp2    (qpp2),
        .qpp3    (qpp3),
        .qsd_sum (qsd_total)
    );

    // ------------------------------------------------------------------------
    // Stage 4: QSD-to-Binary Converter (Z+ - Z-)
    // ------------------------------------------------------------------------
    qsd_to_bin u_qsd_to_bin (
        .qsd_in  (qsd_total),
        .bin_out (product)
    );

endmodule


// ============================================================================
// Top-Level QSD Arithmetic ALU (8-Bit Signed Inputs -> 16-Bit Signed Result)
// Project:  8-Bit x 8-Bit Signed Radix-4 Booth Multiplier + QSD Arithmetic ALU
// Standard: Verilog-2001 (ModelSim Compatible)
// ============================================================================
// Reuses the EXACT same hardware modules already built:
//   - bin_to_qsd (x2)           : Converts ALU operands to 8-digit QSD
//   - qsd_adder                 : 2-step carry-free QSD addition
//   - qsd_to_bin                : Converts QSD result to 16-bit 2's complement
//   - booth_qsd_multiplier_8x8  : Radix-4 Booth + QSD Reduction Tree multiplier
//
// Operation Codes (op[2:0]):
//   3'b000 : ADD  -> result = a + b
//   3'b001 : SUB  -> result = a - b
//   3'b010 : INC  -> result = a + 1
//   3'b011 : DEC  -> result = a - 1
//   3'b100 : NEG  -> result = -a
//   3'b101 : MUL  -> result = a * b  (Radix-4 Booth + QSD Multiplier)
//   others : NOP  -> result = 0
// ============================================================================

module qsd_arithmetic_alu (
    input  wire signed [7:0]  a,          // 8-bit signed operand A (-128..+127)
    input  wire signed [7:0]  b,          // 8-bit signed operand B (-128..+127)
    input  wire        [2:0]  op,         // 3-bit arithmetic opcode
    output reg  signed [15:0] result,     // 16-bit signed exact result
    output wire               zero_flag,  // 1 if result == 0
    output wire               neg_flag    // 1 if result < 0 (sign bit)
);
    // Sign-extend 8-bit inputs to 16-bit signed (prevents overflow on -(-128))
    wire signed [15:0] a_ext = {{8{a[7]}}, a};
    wire signed [15:0] b_ext = {{8{b[7]}}, b};

    // Operand multiplexer for the shared QSD Adder datapath
    reg  signed [15:0] alu_x;
    reg  signed [15:0] alu_y;

    wire        [23:0] qsd_x, qsd_y, qsd_sum;
    wire signed [1:0]  unused_cout;
    wire signed [15:0] qsd_arith_res;
    wire signed [15:0] mul_res;

    // Select inputs for ADD / SUB / INC / DEC / NEG
    always @(*) begin
        case (op)
            3'b000: begin alu_x = a_ext;  alu_y =  b_ext;  end // ADD: A + B
            3'b001: begin alu_x = a_ext;  alu_y = -b_ext;  end // SUB: A - B
            3'b010: begin alu_x = a_ext;  alu_y =  16'sd1; end // INC: A + 1
            3'b011: begin alu_x = a_ext;  alu_y = -16'sd1; end // DEC: A - 1
            3'b100: begin alu_x = -a_ext; alu_y =  16'sd0; end // NEG: -A
            default: begin alu_x = 16'sd0; alu_y = 16'sd0; end
        endcase
    end

    // Shared QSD Datapath (reusing existing modules)
    bin_to_qsd u_alu_conv_x (.bin_in(alu_x), .qsd_out(qsd_x));
    bin_to_qsd u_alu_conv_y (.bin_in(alu_y), .qsd_out(qsd_y));

    qsd_adder u_alu_qsd_adder (
        .a_qsd     (qsd_x),
        .b_qsd     (qsd_y),
        .sum_qsd   (qsd_sum),
        .carry_out (unused_cout)
    );

    qsd_to_bin u_alu_qsd_to_bin (
        .qsd_in  (qsd_sum),
        .bin_out (qsd_arith_res)
    );

    // Multiplier Unit (reusing existing Booth + QSD Multiplier)
    booth_qsd_multiplier_8x8 u_alu_mul (
        .a       (a),
        .b       (b),
        .product (mul_res)
    );

    // Final Output Mux
    always @(*) begin
        case (op)
            3'b000,
            3'b001,
            3'b010,
            3'b011,
            3'b100:  result = qsd_arith_res;
            3'b101:  result = mul_res;
            default: result = 16'sd0;
        endcase
    end

    // Status Flags
    assign zero_flag = (result == 16'sd0);
    assign neg_flag  = result[15];

    wire _unused_alu = &{unused_cout, 1'b0};
endmodule


`default_nettype wire
