`timescale 1ns / 1ps
`default_nettype none

// =============================================================================
// Behavioral Vendor Model Stub for RM_IHPSG13_1P_1024x32_c2_bm_bist
// Verifies BOTH physical 4 KB SRAM macro instantiations (IMEM + DMEM) when
// SIM_BEHAVIORAL_SRAM is NOT defined!
// =============================================================================
`ifndef SIM_BEHAVIORAL_SRAM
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
    wire _unused_bist = &{A_DLY, A_BIST_CLK, A_BIST_EN, A_BIST_MEN,
                          A_BIST_WEN, A_BIST_REN, A_BIST_ADDR, A_BIST_DIN, A_BIST_BM, 1'b0};

    always @(posedge A_CLK) begin
        if (A_MEN) begin
            if (A_WEN) begin
                mem[A_ADDR] <= (mem[A_ADDR] & ~A_BM) | (A_DIN & A_BM);
            end
            if (A_REN && !A_WEN) begin
                A_DOUT <= mem[A_ADDR];
            end
        end
    end
endmodule
`endif


// =============================================================================
// Module: tb_protocol_emulator_v2
// Purpose: Full-chip 6-suite verification driving ONLY Tiny Tapeout top-level
//          pins (ui_in, uo_out, uio_in, uio_out, uio_oe, ena, clk, rst_n):
//            - Test 1: Reset & ena==0 pad gating safety + SPI register R/W
//            - Test 2: 4 KB Main IMEM SRAM -> 65-Clk Hardware Fast-Boot L0 Load
//                      + Dual-Core Inter-Core IRQ Sync (SM0 wakes SM1)
//            - Test 3: Zero-Host Protocol Gateway Crossbar (SM0 RX -> SM1 TX)
//            - Test 4: Full-Chip 64B 10BASE-T Ethernet over SPI (CMD_WRITE_DMEM
//                      -> TX DMA -> SM0 -> CoProc -> SM2 -> RX DMA -> CMD_READ_DMEM)
//            - Test 5: Full-Chip Live Ethernet Wire Fault Injection + Hardware
//                      Scope Trigger (uo_out[2]) + Hardware CRC_OK == 0!
//            - Test 6: Full-Chip RLE Bus Replay on Physical uio_out/uio_oe Pads
// =============================================================================
module tb_protocol_emulator_v2;
    import soc_v2_pkg::*;
    import isa_v2_pkg::*;
    import framing_pkg::*;
    import dma_v2_pkg::*;

    // 60 MHz System Clock (16.666 ns period -> 6 clks = 100 ns = 10 Mbps Ethernet)
    logic clk   = 1'b0;
    logic rst_n = 1'b0;
    logic ena   = 1'b0;
    always #8.333 clk = ~clk;

    // Tiny Tapeout Physical Pin Signals
    logic       host_load_mode;
    logic       host_spi_cs_n;
    logic       host_spi_sck;
    logic       host_spi_mosi;
    logic       ext_rx_carrier;
    wire  [7:0] ui_in = {3'b000, ext_rx_carrier, host_spi_mosi, host_spi_sck, host_spi_cs_n, host_load_mode};

    wire  [7:0] uo_out;
    logic [7:0] uio_in_drv;
    logic       pin_loopback_en;
    wire  [7:0] uio_out;
    wire  [7:0] uio_oe;
    wire  [7:0] uio_in = pin_loopback_en ? uio_out : uio_in_drv;

    // Output Pin Aliases
    wire sm0_ss        = uo_out[0];
    wire host_spi_miso = uo_out[1];
    wire fault_trig    = uo_out[2];
    wire host_irq      = uo_out[3];
    wire sm1_ss        = uo_out[4];
    wire coproc_act    = uo_out[7];

    tt_um_protocol_emulator dut (
        .ui_in   (ui_in),
        .uo_out  (uo_out),
        .uio_in  (uio_in),
        .uio_out (uio_out),
        .uio_oe  (uio_oe),
        .ena     (ena),
        .clk     (clk),
        .rst_n   (rst_n)
    );

    // =========================================================================
    // Helper Functions & Host SPI Mode 0 Master Tasks (f_clk >= 8 * f_SPI)
    // =========================================================================
    function automatic logic [15:0] asm(
        input logic [2:0] op,
        input logic       ss_en,
        input logic       ss_val,
        input logic [2:0] delay,
        input logic [7:0] operand
    );
        begin
            asm = {op, ss_en, ss_val, delay, operand};
        end
    endfunction

    task automatic spi_wait();
        begin
            repeat (5) @(posedge clk);
        end
    endtask

    task automatic spi_cs_low();
        begin
            host_spi_cs_n = 1'b0;
            spi_wait();
        end
    endtask

    task automatic spi_cs_high();
        begin
            spi_wait();
            host_spi_cs_n = 1'b1;
            spi_wait();
        end
    endtask

    task automatic spi_xfer(input logic [7:0] tx_b, output logic [7:0] rx_b);
        integer b;
        begin
            for (b = 7; b >= 0; b = b - 1) begin
                host_spi_mosi = tx_b[b];
                repeat (4) @(posedge clk);
                host_spi_sck  = 1'b1;
                repeat (2) @(posedge clk);
                rx_b[b]       = host_spi_miso;
                repeat (2) @(posedge clk);
                host_spi_sck  = 1'b0;
            end
            repeat (2) @(posedge clk);
        end
    endtask

    task automatic spi_send16(input logic [15:0] w);
        logic [7:0] d;
        begin
            spi_xfer(w[15:8], d);
            spi_xfer(w[7:0],  d);
        end
    endtask

    task automatic spi_write_reg(input logic [7:0] addr, input logic [7:0] val);
        logic [7:0] d;
        begin
            spi_cs_low();
            spi_xfer(CMD_WRITE_REG, d);
            spi_xfer(addr, d);
            spi_xfer(val, d);
            spi_cs_high();
        end
    endtask

    task automatic spi_read_reg(input logic [7:0] addr, output logic [7:0] val);
        logic [7:0] d;
        begin
            spi_cs_low();
            spi_xfer(CMD_READ_REG, d);
            spi_xfer(addr, d);
            spi_xfer(8'h00, val);
            spi_cs_high();
        end
    endtask

    task automatic spi_read_status(output logic [7:0] st);
        logic [7:0] d;
        begin
            spi_cs_low();
            spi_xfer(CMD_STATUS, d);
            spi_xfer(8'h00, st);
            spi_cs_high();
        end
    endtask

    task automatic spi_fast_load_l0(input logic [1:0] sm_id, input logic [4:0] slot_id);
        logic [7:0] reg_v;
        begin
            spi_write_reg(REG_IMEM_LOAD, {1'b1, sm_id, slot_id});
            reg_v = 8'h80;
            while (reg_v[7]) begin
                spi_read_reg(REG_IMEM_LOAD, reg_v);
            end
        end
    endtask

    // =========================================================================
    // Main Full-Chip Verification Suite
    // =========================================================================
    integer pass_count = 0;

    initial begin
        logic [7:0]  r0, r1, st, d;
        logic [7:0]  gw_exp [0:3];
        logic [7:0]  gw_got [0:3];
        logic [7:0]  eth_payload [0:59];
        logic [7:0]  eth_rx_buf  [0:59];
        logic [10:0] desc_start;
        logic [11:0] desc_len;
        logic        desc_crc_ok;
        logic        trig_seen;
        logic [7:0]  exp_oe  [0:5];
        logic [7:0]  exp_out [0:5];
        logic [7:0]  ts_st, t0, t1, t2;
        logic [23:0] ts_sof, ts_eof, ts_dur;
        logic [7:0]  lb_rx;
        integer      i, cyc;

        $dumpfile("soc_v2_waves.vcd");
        $dumpvars(0, tb_protocol_emulator_v2);

        host_load_mode  = 1'b0;
        host_spi_cs_n   = 1'b1;
        host_spi_sck    = 1'b0;
        host_spi_mosi   = 1'b0;
        ext_rx_carrier  = 1'b0;
        uio_in_drv      = 8'h00;
        pin_loopback_en = 1'b0;

        $display("=================================================================");
        $display(" Starting v2 Step 4: Full-Chip Quad-Core + Dual-SRAM SoC Suite");
        $display("=================================================================");

        // ---------------------------------------------------------------------
        // TEST 1: Reset & ena==0 Pad Safety + SPI Register File R/W
        // ---------------------------------------------------------------------
        rst_n = 1'b0;
        ena   = 1'b0;
        repeat (5) @(posedge clk);
        if (uio_oe !== 8'h00 || uio_out !== 8'h00 || uo_out !== 8'h00) begin
            $display("[FAIL] Test 1: Pads driven during reset!");
            $fatal(1);
        end
        rst_n = 1'b1;
        repeat (5) @(posedge clk);
        if (uio_oe !== 8'h00 || uio_out !== 8'h00 || uo_out !== 8'h00) begin
            $display("[FAIL] Test 1: Pads driven while ena==0!");
            $fatal(1);
        end
        ena = 1'b1;
        repeat (4) @(posedge clk);

        spi_write_reg(REG_FAULT_OFF_LO, 8'h5A);
        spi_write_reg(REG_FAULT_OFF_HI, 8'hA5);
        spi_read_reg(REG_FAULT_OFF_LO, r0);
        spi_read_reg(REG_FAULT_OFF_HI, r1);
        if (r0 !== 8'h5A || r1 !== 8'hA5) begin
            $display("[FAIL] Test 1: SPI Register R/W mismatch! got 0x%02x 0x%02x", r0, r1);
            $fatal(1);
        end
        $display("[PASS] Test 1: Tiny Tapeout reset/ena pad gating & SPI v2 register file verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 2: 4 KB Main IMEM SRAM -> 65-Clk Hardware Fast-Boot L0 Load
        //         + Dual-Core Inter-Core IRQ Sync (SM0 wakes SM1 -> uo_out[4])
        // ---------------------------------------------------------------------
        // Write Slot 0 (addr 0) into Main IMEM SRAM: SM0 waits 4 clks, sets IRQ #2, halts
        spi_cs_low();
        spi_xfer(CMD_WRITE_IMEM, d);
        spi_send16(16'd0);
        spi_send16(asm(OP_SET, 1'b0, 1'b0, 3'd3, 8'h00));
        spi_send16(asm(OP_MOV, 1'b1, 1'b1, 3'd0, {MOV_DEST_SYS, SYS_IRQ_SET, 3'd2}));
        spi_send16(asm(OP_MOV, 1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        // Write Slot 1 (addr 64) into Main IMEM SRAM: SM1 waits on IRQ #2 w/ auto-clear, sets SS=1, halts
        spi_cs_low();
        spi_xfer(CMD_WRITE_IMEM, d);
        spi_send16(16'd64);
        spi_send16(asm(OP_WAIT, 1'b0, 1'b0, 3'd0, 8'b1_1_1_00_010)); // Wait IRQ #2 == 1 & auto-clear
        spi_send16(asm(OP_MOV,  1'b1, 1'b1, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        // Hardware 65-clock Fast-Boot DMA: Slot 0 -> SM0 L0, Slot 1 -> SM1 L0!
        spi_fast_load_l0(2'd0, 5'd0);
        spi_fast_load_l0(2'd1, 5'd1);

        // Reset SM0/SM1 and launch both concurrently via REG_SM_RUN
        spi_write_reg(REG_SM_RESET, 8'hFF);
        spi_write_reg(REG_SM_RUN,   8'h03); // Run SM0 + SM1
        repeat (40) @(posedge clk);

        spi_read_reg(REG_SM_HALTED, r0);
        spi_read_reg(REG_IRQ_SET,   r1);
        if (r0[1:0] !== 2'b11 || r1[2] !== 1'b0 || sm0_ss !== 1'b1 || sm1_ss !== 1'b1) begin
            $display("[FAIL] Test 2: Fast-Boot / IRQ Sync failed! halted=0x%02x irq=0x%02x ss0=%b ss1=%b",
                     r0, r1, sm0_ss, sm1_ss);
            $fatal(1);
        end
        $display("[PASS] Test 2: 4KB Main IMEM -> 65-Clk Hardware Fast-Boot L0 & Dual-Core IRQ Sync verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 3: Zero-Host Autonomous Protocol Gateway (SM0 RX -> SM1 TX)
        //         Host pushes 4 bytes to SM0 -> SM0 loops via uio[3:0] into SM0 RX
        //         -> Hardware Crossbar pumps SM0 RX directly into SM1 TX
        //         -> SM1 loops via uio[7:4] into SM1 RX -> Host reads from SM1!
        // ---------------------------------------------------------------------
        pin_loopback_en = 1'b1;
        gw_exp[0] = 8'hA1; gw_exp[1] = 8'hB2; gw_exp[2] = 8'hC3; gw_exp[3] = 8'hD4;

        // Direct L0 load for SM0 (4-bit Quad loopback on uio[3:0], 4 bytes = 8 nibbles)
        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_PINDIR, 6'b001111}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b111})); // AutoPull+AutoPush
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd7}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd2, 8'b01_10_0_000)); // 4-bit MSB out on uio[3:0], delay=2
        spi_send16(asm(OP_IN,   1'b0, 1'b0, 3'd0, 8'b10_10_0_000)); // 4-bit MSB in  on uio[3:0]
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd4}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        // Direct L0 load for SM1 (4-bit Quad loopback on uio[7:4], 4 bytes = 8 nibbles)
        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd1, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_PINDIR, 6'b110000}));           // OE[5:4]
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_PINDIR_HI, 3'b011}));  // OE[7:6]
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b111})); // AutoPull+AutoPush
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd7}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd2, 8'b01_10_0_100)); // 4-bit MSB out on uio[7:4], delay=2
        spi_send16(asm(OP_IN,   1'b0, 1'b0, 3'd0, 8'b10_10_0_100)); // 4-bit MSB in  on uio[7:4]
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd5}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        spi_write_reg(REG_SM_RESET, 8'hFF);
        // Select SM0 as active SPI target, enable Gateway Mode 01 (SM0 RX -> SM1 TX)
        spi_write_reg(REG_SM_SEL, 8'b00_00_01_00);

        // Push 4 payload bytes into SM0 TX FIFO
        spi_cs_low();
        spi_xfer(CMD_WRITE_TX, d);
        for (i = 0; i < 4; i = i + 1) spi_xfer(gw_exp[i], d);
        spi_cs_high();

        // Launch SM0 & SM1 simultaneously (zero host involvement during bridge!)
        spi_write_reg(REG_SM_RUN, 8'h03);
        repeat (120) @(posedge clk);
        pin_loopback_en = 1'b0;

        // Switch SPI readback target to SM1 and read 4 bridged bytes via CMD_READ_RX
        spi_write_reg(REG_SM_SEL, 8'b00_00_00_01);
        spi_cs_low();
        spi_xfer(CMD_READ_RX, d);
        for (i = 0; i < 4; i = i + 1) spi_xfer(8'hFF, gw_got[i]);
        spi_cs_high();

        for (i = 0; i < 4; i = i + 1) begin
            if (gw_got[i] !== gw_exp[i]) begin
                $display("[FAIL] Test 3: Gateway byte %0d mismatch! exp=0x%02x got=0x%02x",
                         i, gw_exp[i], gw_got[i]);
                $fatal(1);
            end
        end
        $display("[PASS] Test 3: Zero-Host Autonomous Protocol Gateway (SM0 RX -> SM1 TX Crossbar) verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 4: Full-Chip 64-Byte 10BASE-T Ethernet over SPI
        //         CMD_WRITE_DMEM (68B) -> TX DMA -> SM0 (Slot 2) -> CoProc
        //         -> DPLL RX -> SFD -> SM2 (Slot 3) -> RX Ring DMA -> CMD_READ_DMEM!
        // ---------------------------------------------------------------------
        // Load Ethernet TX microcode into Main IMEM Slot 2 (addr 128)
        spi_cs_low();
        spi_xfer(CMD_WRITE_IMEM, d);
        spi_send16(16'd128);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b011}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b101}));
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd63}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd0, 8'b00_11_0000));
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd4}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd59}));
        for (i = 0; i < 8; i = i + 1) begin
            spi_send16(asm(OP_OUT, 1'b0, 1'b0, 3'd0, 8'b00_11_0001));
        end
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd7}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd31}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd0, 8'b00_11_0010));
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd17}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        // Load Ethernet RX microcode into Main IMEM Slot 3 (addr 192)
        spi_cs_low();
        spi_xfer(CMD_WRITE_IMEM, d);
        spi_send16(16'd192);
        spi_send16(asm(OP_MOV, 1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b110}));
        spi_send16(asm(OP_MOV, 1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_JMP_CFG, 1'b1, JSRC_RX_EOF}));
        spi_send16(asm(OP_IN,  1'b0, 1'b0, 3'd0, 8'b00_11_0001));
        spi_send16(asm(OP_JMP, 1'b0, 1'b0, 3'd0, {JMP_COND_HIGH, 6'd5}));
        spi_send16(asm(OP_JMP, 1'b0, 1'b0, 3'd0, {JMP_ALWAYS, 6'd2}));
        spi_send16(asm(OP_MOV, 1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        // Fast-boot Slot 2 -> SM0 and Slot 3 -> SM2!
        spi_fast_load_l0(2'd0, 5'd2);
        spi_fast_load_l0(2'd2, 5'd3);

        // Stream 68-byte Ethernet TX frame into 4 KB Data SRAM (0x000..0x043) via CMD_WRITE_DMEM
        for (i = 0; i < 60; i = i + 1) eth_payload[i] = 8'h40 + i[7:0];
        spi_cs_low();
        spi_xfer(CMD_WRITE_DMEM, d);
        spi_send16(16'h0000);
        for (i = 0; i < 7; i = i + 1) spi_xfer(8'h55, d); // 7B Preamble
        spi_xfer(8'hD5, d);                                // 1B SFD
        for (i = 0; i < 60; i = i + 1) spi_xfer(eth_payload[i], d);
        spi_cs_high();

        // Configure Co-Processor: Manchester, CRC-32, TP_IDL=1, SFD=1, TX Pins=1, Diff=1, Loopback=1
        spi_write_reg(REG_COPROC_CFG,  8'b1_1_1_1_00_01);
        spi_write_reg(REG_TS_CTRL,     8'h01);         // Reset 24-bit hardware timestamp counter
        spi_write_reg(REG_COPROC_CFG2, 8'b010_1_0011); // rx_pin=2, loopback=1, half_clks=3 (60 MHz = 10 Mbps)
        spi_write_reg(REG_FAULT_CFG,   8'h00);         // Fault injector OFF
        spi_write_reg(REG_SM_SEL,      8'b00_0_1_00_00); // TX DMA -> SM0, RX DMA <- SM2
        spi_write_reg(REG_SM_RESET,    8'hFF);
        spi_write_reg(REG_RX_DMA_CTRL, 8'b0000_0010);  // Clear RX ring
        spi_write_reg(REG_TX_DMA_BASE_LO, 8'd0);
        spi_write_reg(REG_TX_DMA_BASE_HI, 8'd0);
        spi_write_reg(REG_TX_DMA_LEN_LO,  8'd68);
        spi_write_reg(REG_TX_DMA_LEN_HI,  8'd0);

        // Enable RX DMA, Start TX DMA (pre-fills SM0 FIFO), then Launch SM0 & SM2!
        spi_write_reg(REG_RX_DMA_CTRL, 8'b0000_0001);
        spi_write_reg(REG_TX_DMA_CTRL, 8'b0000_0001);
        spi_write_reg(REG_SM_RUN,      8'b0000_0101); // SM0 + SM2

        // Poll CMD_STATUS until rx_desc_valid (bit 7) asserts
        st = 8'h00;
        while (!st[7]) begin
            repeat (100) @(posedge clk);
            spi_read_status(st);
        end

        // Read back RX Frame Descriptor registers
        spi_read_reg(REG_RX_DESC_START_LO, r0);
        spi_read_reg(REG_RX_DESC_START_HI, r1);
        desc_start  = {r1[2:0], r0};
        desc_crc_ok = r1[6];
        spi_read_reg(REG_RX_DESC_LEN_LO, r0);
        spi_read_reg(REG_RX_DESC_LEN_HI, r1);
        desc_len    = {r1[3:0], r0};

        if (desc_len !== 12'd64 || !desc_crc_ok || !host_irq) begin
            $display("[FAIL] Test 4: Full-Chip 64B Ethernet descriptor invalid! len=%0d crc_ok=%b irq=%b",
                     desc_len, desc_crc_ok, host_irq);
            $fatal(1);
        end

        // Burst-read all 60 payload bytes out of RX Data SRAM (0x800 + desc_start) via CMD_READ_DMEM!
        spi_cs_low();
        spi_xfer(CMD_READ_DMEM, d);
        spi_send16({4'd0, 1'b1, desc_start});
        spi_xfer(8'h00, d); // Dummy byte
        for (i = 0; i < 60; i = i + 1) spi_xfer(8'h00, eth_rx_buf[i]);
        spi_cs_high();

        for (i = 0; i < 60; i = i + 1) begin
            if (eth_rx_buf[i] !== eth_payload[i]) begin
                $display("[FAIL] Test 4: Ethernet RX payload byte %0d mismatch! exp=0x%02x got=0x%02x",
                         i, eth_payload[i], eth_rx_buf[i]);
                $fatal(1);
            end
        end
        // Burst-read 24-bit SOF & EOF hardware frame timestamps (0x39..0x3F)
        spi_cs_low();
        spi_xfer(CMD_READ_REG, d);
        spi_xfer(REG_TS_CTRL, d);
        spi_xfer(8'h00, ts_st);
        spi_xfer(8'h00, t0); spi_xfer(8'h00, t1); spi_xfer(8'h00, t2);
        ts_sof = {t2, t1, t0};
        spi_xfer(8'h00, t0); spi_xfer(8'h00, t1); spi_xfer(8'h00, t2);
        ts_eof = {t2, t1, t0};
        spi_cs_high();
        ts_dur = ts_eof - ts_sof;
        // 64B (512 bits) * 6 clks/bit = 3072 clks + 9 clks EOF timeout = ~3081 clks
        if (ts_st[1:0] !== 2'b11 || ts_dur < 24'd3070 || ts_dur > 24'd3110) begin
            $display("[FAIL] Test 4: Hardware 24-bit RX Timestamps invalid! st=0x%02x sof=%0d eof=%0d dur=%0d",
                     ts_st, ts_sof, ts_eof, ts_dur);
            $fatal(1);
        end
        $display("[PASS] Test 4: 60 MHz 64B 10BASE-T Ethernet + 24-bit RX Timestamps (dur=%0d clks, CRC_OK=1)", ts_dur);
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 5: Full-Chip Live Ethernet Wire Fault Injection + Scope Trigger!
        //         Invert TX+/TX- for Payload Byte 10, Bit 0 (Clocks 576..579)
        //         Verify uo_out[2] (fault_trig_out) fires, CRC_OK == 0, and
        //         RX Data SRAM captures exact flipped byte (eth_payload[10] ^ 1)!
        // ---------------------------------------------------------------------
        spi_write_reg(REG_FAULT_PAT_CFG, 8'h00); // Legacy offset mode
        spi_write_reg(REG_FAULT_OFF_LO,  8'h60); // 144 * 6 = 864 = 0x0360 @ 60 MHz
        spi_write_reg(REG_FAULT_OFF_HI,  8'h03);
        spi_write_reg(REG_FAULT_LEN,     8'd6);
        // fault_en=1, mode=FAULT_GLITCH_INV(4), pin_mask=2'b11 -> {2'b00, 2'b11, 3'd4, 1'b1} = 8'b00_11_100_1 = 8'h39
        spi_write_reg(REG_FAULT_CFG,    8'h39);

        spi_write_reg(REG_SM_RESET,    8'hFF);
        spi_write_reg(REG_RX_DMA_CTRL, 8'b0000_0010); // Clear RX ring
        spi_write_reg(REG_RX_DMA_CTRL, 8'b0000_0001); // Enable RX DMA
        spi_write_reg(REG_TX_DMA_CTRL, 8'b0000_0001); // Start TX DMA

        trig_seen = 1'b0;
        fork
            begin
                spi_write_reg(REG_SM_RUN, 8'b0000_0101);
            end
            begin
                // Watch physical Tiny Tapeout pin uo_out[2] (fault_trig_out)
                repeat (4200) begin
                    @(posedge clk);
                    if (fault_trig) trig_seen = 1'b1;
                end
            end
        join

        st = 8'h00;
        while (!st[7]) begin
            repeat (100) @(posedge clk);
            spi_read_status(st);
        end

        spi_read_reg(REG_RX_DESC_START_HI, r1);
        desc_crc_ok = r1[6];
        spi_read_reg(REG_RX_DESC_LEN_LO, r0);

        // Read Payload Byte 10 from RX Data SRAM (0x80A)
        spi_cs_low();
        spi_xfer(CMD_READ_DMEM, d);
        spi_send16(16'h080A);
        spi_xfer(8'h00, d);
        spi_xfer(8'h00, r1);
        spi_cs_high();

        if (!trig_seen || !st[5] || desc_crc_ok !== 1'b0 || r0 !== 8'd64 ||
            r1 !== (eth_payload[10] ^ 8'h01)) begin
            $display("[FAIL] Test 5: Live Fault Injection failed! trig=%b st5=%b crc_ok=%b len=%0d b10=0x%02x",
                     trig_seen, st[5], desc_crc_ok, r0, r1);
            $fatal(1);
        end
        spi_write_reg(REG_FAULT_CFG,   8'h00);
        spi_write_reg(REG_COPROC_CFG,  8'h00);
        spi_write_reg(REG_RX_DMA_CTRL, 8'h00);
        $display("[PASS] Test 5: Full-Chip Live Ethernet Fault Injection (uo_out[2] trig=1, Byte 10 flipped, CRC_OK=0!)");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 6: Full-Chip RLE Bus Replay on Physical Tiny Tapeout uio Pads
        //         Load 3 RLE vectors at words 512..514 (byte addr 0x800..0x80B):
        //           Word 512: {oe=0xFF, out=0xA5, hold=1} -> 2 clks
        //           Word 513: {oe=0x0F, out=0x0C, hold=0} -> 1 clk
        //           Word 514: {oe=0xF0, out=0x90, hold=2} -> 3 clks (total 6 clks)
        // ---------------------------------------------------------------------
        spi_cs_low();
        spi_xfer(CMD_WRITE_DMEM, d);
        spi_send16(16'h0800);
        // Little-endian bytes of {oe[7:0], out[7:0], hold[15:0]}
        spi_xfer(8'h01, d); spi_xfer(8'h00, d); spi_xfer(8'hA5, d); spi_xfer(8'hFF, d); // Word 512
        spi_xfer(8'h00, d); spi_xfer(8'h00, d); spi_xfer(8'h0C, d); spi_xfer(8'h0F, d); // Word 513
        spi_xfer(8'h02, d); spi_xfer(8'h00, d); spi_xfer(8'h90, d); spi_xfer(8'hF0, d); // Word 514
        spi_cs_high();

        exp_oe[0] = 8'hFF; exp_out[0] = 8'hA5;
        exp_oe[1] = 8'hFF; exp_out[1] = 8'hA5;
        exp_oe[2] = 8'h0F; exp_out[2] = 8'h0C;
        exp_oe[3] = 8'hF0; exp_out[3] = 8'h90;
        exp_oe[4] = 8'hF0; exp_out[4] = 8'h90;
        exp_oe[5] = 8'hF0; exp_out[5] = 8'h90;

        spi_write_reg(REG_RLE_START_LO, 8'h00); // Word 512 = 0x200
        spi_write_reg(REG_RLE_START_HI, 8'h02);
        spi_write_reg(REG_RLE_COUNT_LO, 8'd3);
        spi_write_reg(REG_RLE_COUNT_HI, 8'd0);

        fork
            spi_write_reg(REG_RLE_CTRL, 8'b0000_0001); // Start One-Shot RLE Replay
            begin
                while (!coproc_act) begin
                    @(posedge clk);
                    #1;
                end
                for (cyc = 0; cyc < 6; cyc = cyc + 1) begin
                    #1;
                    if (uio_oe !== exp_oe[cyc] || uio_out !== exp_out[cyc]) begin
                        $display("[FAIL] Test 6: Physical uio RLE cyc %0d mismatch! oe=0x%02x out=0x%02x",
                                 cyc, uio_oe, uio_out);
                        $fatal(1);
                    end
                    @(posedge clk);
                end
                #1;
                if (uio_oe !== 8'h00 || coproc_act !== 1'b0) begin
                    $display("[FAIL] Test 6: RLE did not return pads to High-Z! oe=0x%02x act=%b",
                             uio_oe, coproc_act);
                    $fatal(1);
                end
            end
        join

        $display("[PASS] Test 6: Full-Chip RLE Bus Replay on Physical Tiny Tapeout uio_out/uio_oe verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 7: Internal Silicon Self-Test Loopback (REG_LOOPBACK_CFG)
        //         Zero external wires (pin_loopback_en=0, uio_in_drv=8'h00):
        //         Enable gpio_lb=1 + od_pullup=1 + pair_swap=1 (0<->1).
        //         SM0 shifts 0xC6 MSB-first on Open-Drain Pin 0 -> internally
        //         pulled up & swapped to Pin 1 -> sampled by SM0 OP_IN!
        // ---------------------------------------------------------------------
        pin_loopback_en = 1'b0;
        uio_in_drv      = 8'h00;

        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_OD_LOCK, 3'd0})); // Lock Pin 0 Open-Drain
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd7}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd2, 8'b11_00_0_000)); // Open-Drain MSB-first Pin 0, delay=2
        spi_send16(asm(OP_IN,   1'b0, 1'b0, 3'd0, 8'b10_00_0_001)); // MSB-first sample Pin 1 (swapped from Pin 0!)
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd3}));
        spi_send16(asm(OP_PUSH, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        spi_write_reg(REG_SM_RESET,     8'hFF);
        spi_write_reg(REG_SM_SEL,       8'h00);         // Active SPI = SM0, no DMA/gateway
        spi_write_reg(REG_LOOPBACK_CFG, 8'b0000_1101);  // pair_swap=1, od_pullup=1, coproc_lb=0, gpio_lb=1

        spi_cs_low();
        spi_xfer(CMD_WRITE_TX, d);
        spi_xfer(8'hC6, d);
        spi_cs_high();

        spi_write_reg(REG_SM_RUN, 8'h01);
        repeat (80) @(posedge clk);

        spi_cs_low();
        spi_xfer(CMD_READ_RX, d);
        spi_xfer(8'hFF, lb_rx);
        spi_cs_high();

        spi_write_reg(REG_LOOPBACK_CFG, 8'h00);
        if (lb_rx !== 8'hC6) begin
            $display("[FAIL] Test 7: Internal Silicon GPIO/OD/Pair-Swap Loopback failed! exp=0xC6 got=0x%02x", lb_rx);
            $fatal(1);
        end
        $display("[PASS] Test 7: Internal Silicon GPIO Loopback (Pair-Swap 0<->1 + Open-Drain Pull-Up) verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 8: 2-Byte Pattern-Match Hardware Fault Trigger on Live Ethernet!
        //         Arm ONLY when TX bytes 8 & 9 (0x48, 0x49) match LSB-first,
        //         wait 6 clks (finish Byte 9 Bit 7), then invert 6 clks of
        //         Payload Byte 10 Bit 0 -> uo_out[2] fires & CRC_OK == 0!
        // ---------------------------------------------------------------------
        spi_fast_load_l0(2'd0, 5'd2); // Reload Ethernet TX into SM0
        spi_fast_load_l0(2'd2, 5'd3); // Reload Ethernet RX into SM2

        spi_write_reg(REG_COPROC_CFG,    8'b1_1_1_1_00_01); // Manchester, CRC-32, TP_IDL, SFD, TX+Diff
        spi_write_reg(REG_COPROC_CFG2,   8'b010_0_0011);    // half_clks=3 (loopback via REG_LOOPBACK_CFG!)
        spi_write_reg(REG_LOOPBACK_CFG,  8'b0000_0010);     // coproc_lb=1 via new REG_LOOPBACK_CFG
        spi_write_reg(REG_SM_SEL,        8'b00_0_1_00_00);  // TX DMA -> SM0, RX DMA <- SM2

        spi_write_reg(REG_FAULT_PAT0,    8'h48);            // Payload Byte 8
        spi_write_reg(REG_FAULT_PAT1,    8'h49);            // Payload Byte 9
        spi_write_reg(REG_FAULT_MASK0,   8'hFF);
        spi_write_reg(REG_FAULT_MASK1,   8'hFF);
        spi_write_reg(REG_FAULT_PAT_CFG, 8'b0000_0011);     // pat_en=1, pat_2byte=1, LSB-first
        spi_write_reg(REG_FAULT_OFF_LO,  8'd6);             // Skip remaining 6 clks of Byte 9 Bit 7
        spi_write_reg(REG_FAULT_OFF_HI,  8'd0);
        spi_write_reg(REG_FAULT_LEN,     8'd6);             // Invert all 6 clks of Byte 10 Bit 0
        spi_write_reg(REG_FAULT_CFG,     8'h39);            // en=1, FAULT_GLITCH_INV, pin_mask=2'b11

        spi_write_reg(REG_SM_RESET,    8'hFF);
        spi_write_reg(REG_RX_DMA_CTRL, 8'b0000_0010);       // Clear RX ring
        spi_write_reg(REG_RX_DMA_CTRL, 8'b0000_0001);       // Enable RX DMA
        spi_write_reg(REG_TX_DMA_CTRL, 8'b0000_0001);       // Start TX DMA (arms/resets fault matcher!)

        spi_read_reg(REG_FAULT_CFG, r0);
        if (r0[6] !== 1'b0) begin
            $display("[FAIL] Test 8: Fault injector should NOT be armed before pattern match! cfg=0x%02x", r0);
            $fatal(1);
        end

        trig_seen = 1'b0;
        fork
            spi_write_reg(REG_SM_RUN, 8'b0000_0101);
            begin
                repeat (4200) begin
                    @(posedge clk);
                    if (fault_trig) trig_seen = 1'b1;
                end
            end
        join

        st = 8'h00;
        while (!st[7]) begin
            repeat (100) @(posedge clk);
            spi_read_status(st);
        end

        spi_read_reg(REG_FAULT_CFG, r0);
        spi_read_reg(REG_RX_DESC_START_HI, r1);
        desc_crc_ok = r1[6];

        spi_cs_low();
        spi_xfer(CMD_READ_DMEM, d);
        spi_send16(16'h080A); // Payload Byte 10
        spi_xfer(8'h00, d);
        spi_xfer(8'h00, r1);
        spi_cs_high();

        if (!trig_seen || r0[7:6] !== 2'b11 || desc_crc_ok !== 1'b0 || r1 !== (eth_payload[10] ^ 8'h01)) begin
            $display("[FAIL] Test 8: Pattern-Match Fault Trigger failed! trig=%b cfg=0x%02x crc_ok=%b b10=0x%02x",
                     trig_seen, r0, desc_crc_ok, r1);
            $fatal(1);
        end
        spi_write_reg(REG_FAULT_CFG,    8'h00);
        spi_write_reg(REG_LOOPBACK_CFG, 8'h00);
        $display("[PASS] Test 8: 2-Byte Pattern-Match Fault Trigger (0x48,0x49 -> Byte 10 flipped, CRC_OK=0!)");
        pass_count = pass_count + 1;

        $display("=================================================================");
        $display(" ALL %0d FULL-CHIP v2 STEP-4 SOC SUITES PASSED SUCCESSFULLY!", pass_count);
        $display("=================================================================");
        $finish;
    end

endmodule : tb_protocol_emulator_v2

`default_nettype wire
