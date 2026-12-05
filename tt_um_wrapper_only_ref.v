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

`default_nettype wire
