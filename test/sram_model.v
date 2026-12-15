`timescale 1ns / 1ps 
//default_nettype none

// =============================================================================
// Module: RM_IHPSG13_1P_1024x32_c2_bm_bist
// Purpose: Pure Verilog-2001 behavioral simulation model for the IHP SG13CMOS5L
//          1024 x 32-bit Single-Port SRAM macro with bit-masking (A_BM).
//          Used in BOTH RTL (make -B) and Gate-Level (make -B GATES=yes)
//          cocotb simulations so both physical macro instances (IMEM + DMEM)
//          resolve with exact port-level fidelity.
// =============================================================================
module RM_IHPSG13_1P_1024x32_c2_bm_bist (
input  wire        A_CLK,
input  wire        A_MEN,
input  wire        A_WEN,
input  wire        A_REN,
input  wire [9:0]  A_ADDR,
input  wire [31:0] A_DIN,
input  wire        A_DLY,
output reg  [31:0] A_DOUT,
input  wire [31:0] A_BM,
input  wire        A_BIST_CLK,
input  wire        A_BIST_EN,
input  wire        A_BIST_MEN,
input  wire        A_BIST_WEN,
input  wire        A_BIST_REN,
input  wire [9:0]  A_BIST_ADDR,
input  wire [31:0] A_BIST_DIN,
input  wire [31:0] A_BIST_BM
);
reg [31:0] mem [0:1023];
integer idx;

// Initialize memory & output register to 0 to match clean power-up for
// 32-word hardware fast-boot bursts over partially populated firmware slots.
initial begin
    A_DOUT = 32'h0000_0000;
    for (idx = 0; idx < 1024; idx = idx + 1) begin
        mem[idx] = 32'h0000_0000;
    end
end

wire _unused_bist = &{
    A_DLY, A_BIST_CLK, A_BIST_EN, A_BIST_MEN,
    A_BIST_WEN, A_BIST_REN, A_BIST_ADDR, A_BIST_DIN, A_BIST_BM, 1'b0
};

always @(posedge A_CLK) begin
    if (A_MEN) begin
        if (A_WEN) begin
            mem[A_ADDR] <= (mem[A_ADDR] & ~A_BM) | (A_DIN & A_BM);
        end else if (A_REN) begin
            A_DOUT <= mem[A_ADDR];
        end
    end
end


endmodule

`default_nettype wire