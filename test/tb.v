`default_nettype none
`timescale 1ns / 1ps

/* Tiny Tapeout IHP SG13CMOS5L cocotb testbench wrapper for tt_um_protocol_emulator.
   Works identically for both RTL (make -B) and Gate-Level (make -B GATES=yes). */
module tb ();

  // Dump waveforms to compact FST format (requires PLUSARGS += -fst in test/Makefile)
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end

  // Top-level Tiny Tapeout pins driven/monitored by test/test.py
  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

`ifdef USE_POWER_PINS
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  tt_um_protocol_emulator user_project (
`ifdef USE_POWER_PINS
      .VPWR   (VPWR),
      .VGND   (VGND),
`endif
      .ui_in  (ui_in),    // Dedicated inputs  (Host SPI + Ext Carrier)
      .uo_out (uo_out),   // Dedicated outputs (Side-Sets, MISO, Fault Trig, IRQ, Act)
      .uio_in (uio_in),   // IOs: Input path
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ena    (ena),      // Tile enable (registered internally to ena_q)
      .clk    (clk),      // 60 MHz system clock
      .rst_n  (rst_n)     // Active-low async reset
  );

endmodule

`default_nettype wire