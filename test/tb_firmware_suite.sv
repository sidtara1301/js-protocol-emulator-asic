`timescale 1ns / 1ps
`default_nettype none

// =============================================================================
// Behavioral Vendor Model Stub for RM_IHPSG13_1P_1024x32_c2_bm_bist
// Compiled automatically when SIM_BEHAVIORAL_SRAM is NOT defined so you can
// verify all four assembled firmware binaries against the exact physical IHP
// SRAM macro port list.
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
// Module: tb_firmware_suite
// Purpose: End-to-End Protocol Verification Suite for Phase 4 Step 3.
//          Loads assembled .hex firmware images from firmware/build/ over the
//          real SPI Mode 0 host command interface (CMD_WRITE_IMEM) and runs
//          behavioral protocol BFMs to verify:
//            Suite 1: firmware/build/uart_tx.hex    (8N1 UART TX @ 24 clks/bit)
//            Suite 2: firmware/build/uart_rx.hex    (8N1 UART RX, zero-gap back-to-back)
//            Suite 3: firmware/build/spi_master.hex (Full-Duplex SPI Mode 0 + Side-Set SCLK)
//            Suite 4: firmware/build/i2c_master.hex (Open-Drain I2C: ACK, Clock Stretch, NACK)
// =============================================================================
module tb_firmware_suite;

    // Local constants (avoids iverilog cross-file package import)
    localparam CMD_WRITE_IMEM = 8'h01;
    localparam CMD_WRITE_TX = 8'h02;
    localparam CMD_READ_RX = 8'h03;
    localparam CMD_CTRL = 8'h04;
    localparam CMD_STATUS = 8'h05;
    // System Clock (50 MHz -> 20 ns period), Reset, and Tile Enable
    logic clk   = 1'b0;
    logic rst_n = 1'b0;
    logic ena   = 1'b1;

    always #10 clk = ~clk;

    // Tiny Tapeout Wrapper Pins
    logic [7:0] ui_in;
    wire  [7:0] uo_out;
    logic [7:0] uio_in_drv;
    wire  [7:0] uio_in;
    wire  [7:0] uio_out;
    wire  [7:0] uio_oe;

    // Host SPI Mode 0 Control Signals
    logic host_load_mode = 1'b0;
    logic host_spi_cs_n  = 1'b1;
    logic host_spi_sck   = 1'b0;
    logic host_spi_mosi  = 1'b0;
    wire  host_spi_miso  = uo_out[1];
    wire  side_set_clk   = uo_out[0];
    wire  uart_tx_pin    = uio_out[0];

    assign ui_in = {4'b0000, host_spi_mosi, host_spi_sck, host_spi_cs_n, host_load_mode};

    // =========================================================================
    // Open-Drain Wired-AND I2C Bus Model (Active During Suite 4)
    // Models external pull-up resistors on GPIO[2] (SDA) and GPIO[3] (SCL).
    // =========================================================================
    logic i2c_bus_mode      = 1'b0;
    logic i2c_slave_sda_low = 1'b0;
    logic i2c_slave_scl_low = 1'b0;

    wire  master_sda_low = uio_oe[2] && !uio_out[2];
    wire  master_scl_low = uio_oe[3] && !uio_out[3];
    wire  i2c_sda_bus    = !(master_sda_low || i2c_slave_sda_low);
    wire  i2c_scl_bus    = !(master_scl_low || i2c_slave_scl_low);

    assign uio_in = i2c_bus_mode
        ? {uio_in_drv[7:4], i2c_scl_bus, i2c_sda_bus, uio_in_drv[1:0]}
        : uio_in_drv;

    // Continuous Hardware Safety Assertion: I2C open-drain pins must NEVER
    // actively drive HIGH (uio_oe == 1 && uio_out == 1) during Suite 4.
    always @(posedge clk) begin
        if (i2c_bus_mode) begin
            if (uio_oe[2] && uio_out[2]) begin
                $display("[FAIL] Open-drain violation: SDA (GPIO[2]) actively drove HIGH!");
                $fatal(1);
            end
            if (uio_oe[3] && uio_out[3]) begin
                $display("[FAIL] Open-drain violation: SCL (GPIO[3]) actively drove HIGH!");
                $fatal(1);
            end
        end
    end

    // Global Simulation Watchdog (Prevents hangs on any protocol mismatch)
    initial begin
        #5_000_000; // 5 ms simulated time (250,000 system clocks)
        $display("[FAIL] Simulation watchdog timeout! A protocol test stalled.");
        $fatal(1);
    end

    // Instantiate Top-Level Tiny Tapeout ASIC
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
    // Host SPI Master Driver Tasks (SPI Mode 0, f_clk >= 8 * f_SPI)
    // =========================================================================
    task automatic spi_WaitSync();
        begin
            repeat (5) @(posedge clk);
        end
    endtask

    task automatic spi_CsAssert();
        begin
            host_spi_cs_n = 1'b0;
            spi_WaitSync();
        end
    endtask

    task automatic spi_CsDeassert();
        begin
            spi_WaitSync();
            host_spi_cs_n = 1'b1;
            spi_WaitSync();
        end
    endtask

    task automatic spi_TransferByte(
        input  logic [7:0] tx_byte,
        output logic [7:0] rx_byte
    );
        integer b;
        begin
            for (b = 7; b >= 0; b = b - 1) begin
                host_spi_mosi = tx_byte[b];
                repeat (4) @(posedge clk);
                host_spi_sck  = 1'b1;
                repeat (2) @(posedge clk);
                rx_byte[b]    = host_spi_miso;
                repeat (2) @(posedge clk);
                host_spi_sck  = 1'b0;
            end
            repeat (2) @(posedge clk);
        end
    endtask

    task automatic spi_TransferWord16(input logic [15:0] word);
        logic [7:0] dummy;
        begin
            spi_TransferByte(word[15:8], dummy);
            spi_TransferByte(word[7:0],  dummy);
        end
    endtask

    task automatic host_WriteCtrl(input logic run, input logic rst_cpu, input logic clr_fifo);
        logic [7:0] dummy;
        begin
            spi_CsAssert();
            spi_TransferByte(CMD_CTRL, dummy);
            spi_TransferByte({5'b0, clr_fifo, rst_cpu, run}, dummy);
            spi_CsDeassert();
        end
    endtask

    task automatic host_ReadStatus(output logic [7:0] status);
        logic [7:0] dummy;
        begin
            spi_CsAssert();
            spi_TransferByte(CMD_STATUS, dummy);
            spi_TransferByte(8'h00, status);
            spi_CsDeassert();
        end
    endtask

    task automatic host_PushTxByte(input logic [7:0] data);
        logic [7:0] dummy;
        begin
            spi_CsAssert();
            spi_TransferByte(CMD_WRITE_TX, dummy);
            spi_TransferByte(data, dummy);
            spi_CsDeassert();
        end
    endtask

    task automatic host_ReadRxByte(output logic [7:0] data);
        logic [7:0] dummy;
        begin
            spi_CsAssert();
            spi_TransferByte(CMD_READ_RX, dummy);
            spi_TransferByte(8'hFF, data);
            spi_CsDeassert();
        end
    endtask

    // =========================================================================
    // Firmware Loader: Reads an assembled .hex file from disk and streams it
    // into ASIC SRAM over SPI CMD_WRITE_IMEM (STOP -> RESET -> WRITE_IMEM).
    // =========================================================================
    logic [15:0] hex_image [0:2047];

    task automatic host_LoadHexFirmware(
        input  reg [8*128-1:0] filename,
        output integer         loaded_words
    );
        integer      fd;
        integer      rc;
        integer      idx;
        logic [15:0] word_tmp;
        logic [7:0]  dummy;
        logic [7:0]  st;
        begin
            fd = $fopen(filename, "r");
            if (fd == 0) begin
                $display("[FAIL] Cannot open assembled firmware file: %0s", filename);
                $display("       Run 'make assemble' or tools/assembler.py first!");
                $fatal(1);
            end

            loaded_words = 0;
            while (!$feof(fd)) begin
                rc = $fscanf(fd, "%h", word_tmp);
                if (rc == 1) begin
                    hex_image[loaded_words] = word_tmp;
                    loaded_words = loaded_words + 1;
                end
            end
            $fclose(fd);

            if (loaded_words == 0) begin
                $display("[FAIL] Firmware file %0s contained 0 words!", filename);
                $fatal(1);
            end

            // Strictly enforce STOP + RESET_CPU + CLEAR_FIFO before WRITE_IMEM
            host_WriteCtrl(1'b0, 1'b1, 1'b1);

            spi_CsAssert();
            spi_TransferByte(CMD_WRITE_IMEM, dummy);
            spi_TransferWord16(16'd0); // Start address 0
            for (idx = 0; idx < loaded_words; idx = idx + 1) begin
                spi_TransferWord16(hex_image[idx]);
            end
            spi_CsDeassert();

            host_ReadStatus(st);
            if (st[5] !== 1'b0) begin
                $display("[FAIL] ASIC reported IMEM_ERR while loading %0s (status=0x%02x)", filename, st);
                $fatal(1);
            end
            $display("  [LOAD] Streamed %0d words from %0s via SPI CMD_WRITE_IMEM", loaded_words, filename);
        end
    endtask

    // =========================================================================
    // Protocol BFM 1: UART 8N1 Receiver Monitor (Verifies firmware/uart_tx.hex)
    // =========================================================================
    task automatic bfm_VerifyUartTxFrame(
        input logic [7:0] expected_byte,
        input integer     clks_per_bit
    );
        integer     c;
        integer     bit_i;
        logic [9:0] expected_frame;
        begin
            expected_frame = {1'b1, expected_byte, 1'b0}; // Stop(1), Data[7:0], Start(0)
            wait (uio_oe[0] === 1'b1 && uart_tx_pin === 1'b1);
            @(negedge uart_tx_pin);

            for (bit_i = 0; bit_i < 10; bit_i = bit_i + 1) begin
                for (c = 0; c < clks_per_bit; c = c + 1) begin
                    @(posedge clk);
                    if (c == (clks_per_bit / 2)) begin
                        if (uart_tx_pin !== expected_frame[bit_i]) begin
                            $display("[FAIL] UART TX bit %0d mismatch for 0x%02x! Expected %b, got %b",
                                     bit_i, expected_byte, expected_frame[bit_i], uart_tx_pin);
                            $fatal(1);
                        end
                    end
                end
            end
        end
    endtask

    // =========================================================================
    // Protocol BFM 2: UART 8N1 Transmitter Driver (Feeds firmware/uart_rx.hex)
    // Drives GPIO[1] (uio_in_drv[1]) with exact clks_per_bit timing.
    // =========================================================================
    task automatic bfm_DriveUartRxFrame(
        input logic [7:0] tx_byte,
        input integer     clks_per_bit
    );
        integer     bit_i;
        logic [9:0] frame;
        begin
            frame = {1'b1, tx_byte, 1'b0}; // Stop(1), Data[7:0], Start(0)
            for (bit_i = 0; bit_i < 10; bit_i = bit_i + 1) begin
                uio_in_drv[1] = frame[bit_i];
                repeat (clks_per_bit) @(posedge clk);
            end
        end
    endtask

    // =========================================================================
    // Protocol BFM 3: SPI Mode 0 Slave (Verifies firmware/spi_master.hex)
    // Monitors CS_N=GPIO[0], SCLK=uo_out[0] (Side-Set), MOSI=GPIO[1];
    // Drives MISO=GPIO[2] on CS_N assert and SCLK falling edges (CPOL=0, CPHA=0).
    // =========================================================================
    task automatic bfm_SpiMode0SlaveByte(
        input  logic [7:0] slave_miso_byte,
        output logic [7:0] slave_mosi_captured,
        output integer     measured_sclk_high_clks
    );
        integer b;
        integer hi_cnt;
        begin
            // Wait for Master to assert CS_N LOW
            wait (uio_oe[0] === 1'b1 && uio_out[0] === 1'b0);

            // Verify CPOL=0 idle clock polarity on CS assertion
            if (side_set_clk !== 1'b0) begin
                $display("[FAIL] SPI Mode 0 violation: SCLK was HIGH when CS_N asserted!");
                $fatal(1);
            end

            // Drive MSB (bit 7) onto MISO immediately on CS_N low (CPHA=0)
            uio_in_drv[2] = slave_miso_byte[7];
            measured_sclk_high_clks = 0;

            for (b = 7; b >= 0; b = b - 1) begin
                // Sample MOSI on rising edge of Side-Set SCLK
                @(posedge side_set_clk);
                slave_mosi_captured[b] = uio_out[1];

                // Measure SCLK HIGH pulse width while waiting for falling edge
                hi_cnt = 0;
                while (side_set_clk === 1'b1) begin
                    @(posedge clk);
                    if (side_set_clk === 1'b1) hi_cnt = hi_cnt + 1;
                end
                if (b == 7) measured_sclk_high_clks = hi_cnt;

                // Shift out next MISO bit on SCLK falling edge
                if (b > 0) begin
                    uio_in_drv[2] = slave_miso_byte[b - 1];
                end
            end

            // Wait for Master to deassert CS_N HIGH
            wait (uio_out[0] === 1'b1);
        end
    endtask

    // =========================================================================
    // Protocol BFM 4: Open-Drain I2C Slave (Verifies firmware/i2c_master.hex)
    // Verifies START, 8 MSB-first data bits, optional SCL clock stretching,
    // ACK/NACK signaling on the 9th clock, and STOP.
    // =========================================================================
    task automatic bfm_I2cSlaveTransaction(
        input  logic       send_ack,      // 1 = pull SDA low (ACK), 0 = leave high (NACK)
        input  integer     stretch_clks,  // >0 = hold SCL low during bit 4 to test stretching
        output logic [7:0] rx_byte
    );
        integer b;
        begin
            // 1. Wait for Bus Idle (SDA=1, SCL=1) then detect START (SDA falls while SCL=1)
            wait (i2c_sda_bus === 1'b1 && i2c_scl_bus === 1'b1);
            @(negedge i2c_sda_bus);
            if (i2c_scl_bus !== 1'b1) begin
                $display("[FAIL] I2C START error: SCL was not HIGH when SDA fell!");
                $fatal(1);
            end

            // Wait for Master to pull SCL LOW to begin bit 7
            @(negedge i2c_scl_bus);

            // 2. Receive 8 Data Bits (MSB-First)
            for (b = 7; b >= 0; b = b - 1) begin
                // Optional Slave Clock Stretching before bit 4 rises
                if (b == 4 && stretch_clks > 0) begin
                    i2c_slave_scl_low = 1'b1;
                    repeat (stretch_clks) @(posedge clk);
                    i2c_slave_scl_low <= 1'b0; // NBA ensures @(posedge i2c_scl_bus) catches release
                end

                @(posedge i2c_scl_bus);
                rx_byte[b] = i2c_sda_bus;

                @(negedge i2c_scl_bus);
            end

            // 3. 9th Clock Cycle: Drive ACK (SDA=0) or NACK (SDA=Z/1) while SCL is LOW
            i2c_slave_sda_low = send_ack;
            @(posedge i2c_scl_bus);
            @(negedge i2c_scl_bus);
            i2c_slave_sda_low = 1'b0;

            // 4. Detect I2C STOP (SCL rises, then SDA rises while SCL is HIGH)
            @(posedge i2c_scl_bus);
            @(posedge i2c_sda_bus);
            if (i2c_scl_bus !== 1'b1) begin
                $display("[FAIL] I2C STOP error: SCL was not HIGH when SDA rose!");
                $fatal(1);
            end
        end
    endtask

    // =========================================================================
    // Main End-to-End Verification Sequence
    // =========================================================================
    integer pass_count = 0;

    initial begin
        integer     n_words;
        integer     sclk_hi;
        logic [7:0] st;
        logic [7:0] rx0, rx1, rx2, rx3, rx4;
        logic [7:0] spi_m0, spi_m1, spi_m2;
        logic [7:0] spi_r0, spi_r1, spi_r2;
        logic [7:0] i2c_b0, i2c_b1, i2c_b2;
        logic [7:0] i2c_ack0, i2c_ack1, i2c_ack2;
        logic [7:0] dummy;

        $dumpfile("firmware_suite_waves.vcd");
        $dumpvars(0, tb_firmware_suite);

        // Reset ASIC cleanly
        uio_in_drv        = 8'hFF;
        i2c_bus_mode      = 1'b0;
        i2c_slave_sda_low = 1'b0;
        i2c_slave_scl_low = 1'b0;
        rst_n             = 1'b0;
        ena               = 1'b1;
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (6) @(posedge clk);

        $display("======================================================================");
        $display(" Phase 4 Step 3: End-to-End Assembled Firmware Verification Suite");
        $display("======================================================================");

        // =====================================================================
        // SUITE 1: firmware/build/uart_tx.hex (8N1 UART Transmitter)
        // =====================================================================
        $display("\n--- Suite 1: UART 8N1 Transmitter (firmware/build/uart_tx.hex) ---");
        host_LoadHexFirmware("firmware/build/uart_tx.hex", n_words);

        // Preload 4 bytes into TX FIFO (full depth)
        host_PushTxByte(8'h55);
        host_PushTxByte(8'hA5);
        host_PushTxByte(8'h3C);
        host_PushTxByte(8'hF0);

        fork
            host_WriteCtrl(1'b1, 1'b0, 1'b0); // START CPU
            begin
                bfm_VerifyUartTxFrame(8'h55, 24);
                bfm_VerifyUartTxFrame(8'hA5, 24);
                bfm_VerifyUartTxFrame(8'h3C, 24);
                bfm_VerifyUartTxFrame(8'hF0, 24);
            end
        join

        host_ReadStatus(st);
        if (st[0] !== 1'b1 || st[4] !== 1'b0) begin
            $display("[FAIL] Suite 1 post-status error! Expected TX_EMPTY=1, OVF=0; status=0x%02x", st);
            $fatal(1);
        end
        $display("[PASS] Suite 1: uart_tx.hex transmitted 0x55, 0xA5, 0x3C, 0xF0 at exact 24 clks/bit");
        pass_count = pass_count + 1;

        // =====================================================================
        // SUITE 2: firmware/build/uart_rx.hex (8N1 UART Receiver, Back-to-Back)
        // =====================================================================
        $display("\n--- Suite 2: UART 8N1 Receiver (firmware/build/uart_rx.hex) ---");
        uio_in_drv[1] = 1'b1; // Idle HIGH on GPIO[1] (UART_RX)
        host_LoadHexFirmware("firmware/build/uart_rx.hex", n_words);
        host_WriteCtrl(1'b1, 1'b0, 1'b0); // START CPU
        repeat (30) @(posedge clk);       // Allow init & WAIT 0 arming

        // Drive 4 zero-gap back-to-back UART frames onto GPIO[1]
        bfm_DriveUartRxFrame(8'hA5, 24);
        bfm_DriveUartRxFrame(8'h5A, 24);
        bfm_DriveUartRxFrame(8'h3C, 24);
        bfm_DriveUartRxFrame(8'h00, 24);
        repeat (60) @(posedge clk);

        // Multi-byte SPI CMD_READ_RX of all 4 received bytes
        spi_CsAssert();
        spi_TransferByte(CMD_READ_RX, dummy);
        spi_TransferByte(8'hFF, rx0);
        spi_TransferByte(8'hFF, rx1);
        spi_TransferByte(8'hFF, rx2);
        spi_TransferByte(8'hFF, rx3);
        spi_CsDeassert();

        // Send a 5th byte (0xFF) to verify RX FIFO pointer wraparound
        bfm_DriveUartRxFrame(8'hFF, 24);
        repeat (60) @(posedge clk);
        host_ReadRxByte(rx4);

        host_ReadStatus(st);
        if (rx0 !== 8'hA5 || rx1 !== 8'h5A || rx2 !== 8'h3C || rx3 !== 8'h00 || rx4 !== 8'hFF) begin
            $display("[FAIL] Suite 2 UART RX mismatch! Got 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x",
                     rx0, rx1, rx2, rx3, rx4);
            $fatal(1);
        end
        if (st[2] !== 1'b1 || st[4] !== 1'b0) begin
            $display("[FAIL] Suite 2 post-status error! Expected RX_EMPTY=1, OVF=0; status=0x%02x", st);
            $fatal(1);
        end
        $display("[PASS] Suite 2: uart_rx.hex received 5 back-to-back bytes (0xA5, 0x5A, 0x3C, 0x00, 0xFF)");
        pass_count = pass_count + 1;

        // =====================================================================
        // SUITE 3: firmware/build/spi_master.hex (Full-Duplex SPI Mode 0 Master)
        // =====================================================================
        $display("\n--- Suite 3: SPI Mode 0 Master (firmware/build/spi_master.hex) ---");
        uio_in_drv[2] = 1'b0;
        host_LoadHexFirmware("firmware/build/spi_master.hex", n_words);

        // Enqueue 3 outgoing MOSI bytes
        host_PushTxByte(8'h96);
        host_PushTxByte(8'hA5);
        host_PushTxByte(8'h3C);

        fork
            host_WriteCtrl(1'b1, 1'b0, 1'b0); // START CPU
            begin
                // Exchange 3 distinct full-duplex bytes with SPI Mode 0 Slave BFM
                bfm_SpiMode0SlaveByte(8'hC3, spi_m0, sclk_hi);
                if (sclk_hi != 6) begin
                    $display("[FAIL] SPI SCLK HIGH width expected 6 sysclks (50%% duty), got %0d", sclk_hi);
                    $fatal(1);
                end
                bfm_SpiMode0SlaveByte(8'h5A, spi_m1, sclk_hi);
                bfm_SpiMode0SlaveByte(8'hE7, spi_m2, sclk_hi);
            end
        join

        repeat (40) @(posedge clk);

        // Read back the 3 MISO bytes received by the ASIC
        spi_CsAssert();
        spi_TransferByte(CMD_READ_RX, dummy);
        spi_TransferByte(8'hFF, spi_r0);
        spi_TransferByte(8'hFF, spi_r1);
        spi_TransferByte(8'hFF, spi_r2);
        spi_CsDeassert();

        if (spi_m0 !== 8'h96 || spi_m1 !== 8'hA5 || spi_m2 !== 8'h3C) begin
            $display("[FAIL] Suite 3 SPI MOSI mismatch! Slave got 0x%02x 0x%02x 0x%02x",
                     spi_m0, spi_m1, spi_m2);
            $fatal(1);
        end
        if (spi_r0 !== 8'hC3 || spi_r1 !== 8'h5A || spi_r2 !== 8'hE7) begin
            $display("[FAIL] Suite 3 SPI MISO mismatch! Host RX FIFO got 0x%02x 0x%02x 0x%02x",
                     spi_r0, spi_r1, spi_r2);
            $fatal(1);
        end
        $display("[PASS] Suite 3: spi_master.hex verified full-duplex MOSI/MISO & 50%% Side-Set SCLK");
        pass_count = pass_count + 1;

        // =====================================================================
        // SUITE 4: firmware/build/i2c_master.hex (Open-Drain I2C + Stretch + ACK/NACK)
        // =====================================================================
        $display("\n--- Suite 4: Open-Drain I2C Master (firmware/build/i2c_master.hex) ---");
        host_LoadHexFirmware("firmware/build/i2c_master.hex", n_words);

        i2c_slave_sda_low = 1'b0;
        i2c_slave_scl_low = 1'b0;
        i2c_bus_mode      = 1'b1; // Engage open-drain wired-AND bus & active-high assertion

        // Enqueue 3 I2C bytes:
        //   Byte 0 (0xA0): Normal Slave ACK  -> Expect RX FIFO 0x00
        //   Byte 1 (0x5A): Slave stretches SCL for 25 clocks + ACK -> Expect RX FIFO 0x00
        //   Byte 2 (0xDE): Slave NACK        -> Expect RX FIFO 0x01
        host_PushTxByte(8'hA0);
        host_PushTxByte(8'h5A);
        host_PushTxByte(8'hDE);

        fork
            host_WriteCtrl(1'b1, 1'b0, 1'b0); // START CPU
            begin
                bfm_I2cSlaveTransaction(1'b1,  0, i2c_b0); // ACK, no stretch
                bfm_I2cSlaveTransaction(1'b1, 25, i2c_b1); // ACK + 25-clk SCL clock stretching!
                bfm_I2cSlaveTransaction(1'b0,  0, i2c_b2); // NACK
            end
        join

        repeat (40) @(posedge clk);
        i2c_bus_mode = 1'b0;

        // Read back the 3 ACK/NACK status bytes from RX FIFO
        spi_CsAssert();
        spi_TransferByte(CMD_READ_RX, dummy);
        spi_TransferByte(8'hFF, i2c_ack0);
        spi_TransferByte(8'hFF, i2c_ack1);
        spi_TransferByte(8'hFF, i2c_ack2);
        spi_CsDeassert();

        if (i2c_b0 !== 8'hA0 || i2c_b1 !== 8'h5A || i2c_b2 !== 8'hDE) begin
            $display("[FAIL] Suite 4 I2C data mismatch! Slave got 0x%02x 0x%02x 0x%02x",
                     i2c_b0, i2c_b1, i2c_b2);
            $fatal(1);
        end
        if (i2c_ack0 !== 8'h00 || i2c_ack1 !== 8'h00 || i2c_ack2 !== 8'h01) begin
            $display("[FAIL] Suite 4 I2C ACK/NACK status mismatch! Expected 00,00,01; got %02x,%02x,%02x",
                     i2c_ack0, i2c_ack1, i2c_ack2);
            $fatal(1);
        end
        $display("[PASS] Suite 4: i2c_master.hex verified START/STOP, ACK, 25-clk SCL stretch, NACK & 0 contention");
        pass_count = pass_count + 1;

        $display("\n======================================================================");
        $display(" ALL %0d END-TO-END PROTOCOL FIRMWARE SUITES PASSED!", pass_count);
        $display("======================================================================");
        $finish;
    end

endmodule : tb_firmware_suite

`default_nettype wire