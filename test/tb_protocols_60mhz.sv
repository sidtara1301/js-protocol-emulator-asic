`timescale 1ns / 1ps
`default_nettype none

// =============================================================================
// Module: tb_protocols_60mhz
// Purpose: Phase 4B Full Multi-Protocol Verification Suite at 60 MHz driving
//          ONLY Tiny Tapeout top-level pins (ui_in, uo_out, uio_in, uio_out,
//          uio_oe, ena, clk, rst_n) across all 6 target protocols:
//            1. UART 8N1 Full-Duplex @ 115,200 bps (16.8 frac divider 65+27/256)
//            2. SPI Mode 0 Master @ 5.0 MHz (full-duplex MOSI/MISO + Side-Set SCLK)
//            3. I2C Master Open-Drain (START + 0xA6 + Slave ACK + STOP, zero push-pull)
//            4. CAN 2.0 @ 1.0 Mbps (5-bit stuffing, CRC-15=0x0000, OD arbitration loss)
//            5. Low-Speed USB @ 1.5 Mbps (diff D+/D-, NRZI, 6-ones stuff, CRC-16=0xB001)
//            6. 10BASE-T Ethernet @ 10.0 Mbps (64B DMA, 6x DPLL, 24-bit TS, CRC-32 OK)
// =============================================================================
module tb_protocols_60mhz;
    import soc_v2_pkg::*;
    import isa_v2_pkg::*;
    import framing_pkg::*;
    import dma_v2_pkg::*;

    // 60 MHz System Clock (16.666 ns period)
    logic clk   = 1'b0;
    logic rst_n = 1'b0;
    logic ena   = 1'b0;
    always #8.333 clk = ~clk;

    // Tiny Tapeout Physical Pins
    logic       host_load_mode;
    logic       host_spi_cs_n;
    logic       host_spi_sck;
    logic       host_spi_mosi;
    logic       ext_rx_carrier;
    wire  [7:0] ui_in = {3'b000, ext_rx_carrier, host_spi_mosi, host_spi_sck, host_spi_cs_n, host_load_mode};

    wire  [7:0] uo_out;
    wire  [7:0] uio_out;
    wire  [7:0] uio_oe;

    // Configurable external bus harness for uio_in (push-pull drive or open-drain pull-ups)
    logic [7:0] uio_ext_drv;
    logic [7:0] uio_od_en;      // 1 = external pull-up bus on pin (wired-AND with uio_ext_drv)
    wire  [7:0] uio_in;

    genvar k;
    generate
        for (k = 0; k < 8; k = k + 1) begin : gen_bus
            assign uio_in[k] = uio_od_en[k]
                ? ((uio_oe[k] ? uio_out[k] : 1'b1) & uio_ext_drv[k])
                : uio_ext_drv[k];
        end
    endgenerate

    wire sm0_ss        = uo_out[0];
    wire host_spi_miso = uo_out[1];
    wire host_irq      = uo_out[3];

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
    // Helper Assembler & Host SPI Mode 0 Master Tasks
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

    task automatic spi_cs_low();
        begin
            host_spi_cs_n = 1'b0;
            repeat (5) @(posedge clk);
        end
    endtask

    task automatic spi_cs_high();
        begin
            repeat (5) @(posedge clk);
            host_spi_cs_n = 1'b1;
            repeat (5) @(posedge clk);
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

    task automatic spi_set_clkdiv(
        input logic [1:0]  sm_id,
        input logic [15:0] div_int,
        input logic [7:0]  div_frac,
        input logic        dpll_en,
        input logic [2:0]  dpll_pin
    );
        begin
            spi_write_reg(REG_CLKDIV_INT_LO, div_int[7:0]);
            spi_write_reg(REG_CLKDIV_INT_HI, div_int[15:8]);
            spi_write_reg(REG_CLKDIV_FRAC,   div_frac);
            spi_write_reg(REG_CLKDIV_APPLY,  {1'b1, 1'b0, dpll_pin, dpll_en, sm_id});
        end
    endtask

    task automatic spi_fast_load_l0(input logic [1:0] sm_id, input logic [4:0] slot_id);
        logic [7:0] rv;
        begin
            spi_write_reg(REG_IMEM_LOAD, {1'b1, sm_id, slot_id});
            rv = 8'h80;
            while (rv[7]) spi_read_reg(REG_IMEM_LOAD, rv);
        end
    endtask

    task automatic reset_chip();
        begin
            host_load_mode = 1'b0;
            host_spi_cs_n  = 1'b1;
            host_spi_sck   = 1'b0;
            host_spi_mosi  = 1'b0;
            ext_rx_carrier = 1'b0;
            uio_ext_drv    = 8'hFF;
            uio_od_en      = 8'h00;
            rst_n          = 1'b0;
            ena            = 1'b0;
            repeat (6) @(posedge clk);
            rst_n          = 1'b1;
            ena            = 1'b1;
            repeat (4) @(posedge clk);
        end
    endtask

    // =========================================================================
    // Main 6-Protocol Verification Suite @ 60 MHz
    // =========================================================================
    integer pass_count = 0;

    initial begin
        logic [7:0]  d, r0, r1, st;
        logic [7:0]  uart_tx [0:2];
        logic [7:0]  uart_rx [0:2];
        logic [7:0]  spi_mosi_exp [0:2];
        logic [7:0]  spi_miso_tx  [0:2];
        logic [7:0]  spi_mosi_got [0:2];
        logic [7:0]  spi_miso_got [0:2];
        logic [7:0]  i2c_got;
        logic        i2c_start_ok, i2c_stop_ok, i2c_od_viol;
        logic [7:0]  can_rx_byte;
        logic [14:0] can_crc;
        logic        can_last_bit, can_stuff_err;
        integer      can_run, can_stuffed, can_bits;
        logic [7:0]  usb_rx_byte;
        logic [15:0] usb_crc;
        logic        usb_nrzi_prev, usb_stuff_err, usb_diff_err;
        integer      usb_ones, usb_stuffed, usb_bits;
        logic [7:0]  eth_payload [0:59];
        logic [7:0]  eth_rx_buf  [0:59];
        logic [7:0]  eth_mtu_pay [0:1513];
        logic [7:0]  eth_mtu_rx  [0:1513];
        logic [10:0] desc_start;
        logic [11:0] desc_len;
        logic        desc_crc_ok;
        logic [7:0]  ts_st, t0, t1, t2;
        logic [23:0] ts_sof, ts_eof, ts_dur;
        logic        cur_b, dec_b, fb;
        integer      i, b, t_cnt;

        $dumpfile("proto_60mhz_waves.vcd");
        $dumpvars(0, tb_protocols_60mhz);

        $display("========================================================================");
        $display(" Starting Phase 4B: 60 MHz Multi-Protocol Full-Chip Verification Suite");
        $display("========================================================================");

        // =====================================================================
        // PROTOCOL 1: UART 8N1 Full-Duplex @ Exact 115,200 bps (60 MHz)
        //   Fractional Divider = 65 + 27/256 = 65.1055 clks/tick
        //   8 ticks/bit = 520.84 clks/bit -> 115,198 bps (0.002% baud error!)
        //   Tested wire-free via internal silicon pair-swap loopback (0 <-> 1)
        // =====================================================================
        reset_chip();
        uart_tx[0] = 8'h55; uart_tx[1] = 8'hA3; uart_tx[2] = 8'hC9;

        // Load SM0 UART TX (Pin 0, 8 ticks/bit)
        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd0, 8'b0001_0001));               // Idle HIGH
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd7, {MOV_DEST_PINDIR, 6'b000001})); // OE[0]=1, hold 8 ticks
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd7}));
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd7, 8'b0001_0000));               // Start bit (0) = 8 ticks
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd5, 8'b00_00_0_000));             // LSB-first Pin 0 (6 ticks)
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd1, {JMP_X_NZ_DEC, 6'd5}));       // Loop (2 ticks -> 8/bit)
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd7, 8'b0001_0001));               // Stop bit (1) = 8 ticks
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_ALWAYS, 6'd2}));
        spi_cs_high();

        // Load SM1 UART RX (Pin 1, samples center of every bit at 12 + 8*k ticks)
        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd1, 6'd0}, d);
        spi_send16(asm(OP_WAIT, 1'b0, 1'b0, 3'd0, 8'b1_0_0_00_001));            // Wait Pin 1 == 1 (idle)
        spi_send16(asm(OP_WAIT, 1'b0, 1'b0, 3'd7, 8'b0_0_0_00_001));            // Wait Start == 0 (+8 ticks)
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd3, {MOV_DEST_X, 6'd7}));         // +4 ticks -> bit 0 center!
        spi_send16(asm(OP_IN,   1'b0, 1'b0, 3'd5, 8'b00_00_0_001));             // Sample LSB-first Pin 1
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd1, {JMP_X_NZ_DEC, 6'd3}));       // 8 ticks/bit
        spi_send16(asm(OP_PUSH, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_ALWAYS, 6'd0}));
        spi_cs_high();

        spi_write_reg(REG_SM_RESET,     8'hFF);
        // Set fractional divider AFTER reset!
        spi_set_clkdiv(2'd0, 16'd65, 8'd27, 1'b0, 3'd0);
        spi_set_clkdiv(2'd1, 16'd65, 8'd27, 1'b1, 3'd1); // DPLL edge sync on RX Pin 1!
        spi_write_reg(REG_LOOPBACK_CFG, 8'b0000_1001);   // gpio_lb=1 + pair_swap=1 (0<->1)
        spi_write_reg(REG_SM_SEL,       8'h00);

        spi_cs_low();
        spi_xfer(CMD_WRITE_TX, d);
        for (i = 0; i < 3; i = i + 1) spi_xfer(uart_tx[i], d);
        spi_cs_high();

        // Measure external uio_out[0] start-bit width in parallel with internal RX capture
        t_cnt = 0;
        fork
            spi_write_reg(REG_SM_RUN, 8'h03);
            begin
                wait (uio_oe[0] === 1'b1 && uio_out[0] === 1'b1);
                @(negedge uio_out[0]); // Start bit of 0x55 (LSB=1, so rising edge = end of start bit!)
                while (uio_out[0] === 1'b0) begin
                    @(posedge clk);
                    t_cnt = t_cnt + 1;
                end
            end
        join

        repeat (19000) @(posedge clk);
        spi_write_reg(REG_SM_RUN,       8'h00);
        spi_write_reg(REG_LOOPBACK_CFG, 8'h00);
        spi_write_reg(REG_SM_SEL,       8'h01);

        spi_cs_low();
        spi_xfer(CMD_READ_RX, d);
        for (i = 0; i < 3; i = i + 1) spi_xfer(8'hFF, uart_rx[i]);
        spi_cs_high();

        if (t_cnt < 519 || t_cnt > 523 ||
            uart_rx[0] !== uart_tx[0] || uart_rx[1] !== uart_tx[1] || uart_rx[2] !== uart_tx[2]) begin
            $display("[FAIL] Protocol 1 (UART 115.2k): start_clks=%0d rx=%02x %02x %02x",
                     t_cnt, uart_rx[0], uart_rx[1], uart_rx[2]);
            $fatal(1);
        end
        $display("[PASS] Protocol 1: UART 8N1 Full-Duplex @ 115,200 bps (start=%0d clks, rx=55/A3/C9)", t_cnt);
        pass_count = pass_count + 1;

        // =====================================================================
        // PROTOCOL 2: SPI Mode 0 Master @ 5.0 MHz (Full-Duplex MOSI/MISO + SCLK)
        //   clkdiv=4 -> 3 ticks/bit = 12 clks/bit = 5.000 MHz SCLK @ 60 MHz!
        // =====================================================================
        reset_chip();
        spi_mosi_exp[0] = 8'hA5; spi_mosi_exp[1] = 8'h5A; spi_mosi_exp[2] = 8'hC3;
        spi_miso_tx[0]  = 8'h3C; spi_miso_tx[1]  = 8'h7E; spi_miso_tx[2]  = 8'h91;

        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b1, 1'b0, 3'd0, {MOV_DEST_PINDIR, 6'b000001})); // MOSI=Pin0, SCLK=0
        spi_send16(asm(OP_PULL, 1'b1, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b1, 1'b0, 3'd0, {MOV_DEST_X, 6'd7}));
        spi_send16(asm(OP_OUT,  1'b1, 1'b0, 3'd0, 8'b01_00_0_000));               // SCLK=0, MOSI MSB (1 tick)
        spi_send16(asm(OP_IN,   1'b1, 1'b1, 3'd0, 8'b10_00_0_001));               // SCLK=1, MISO Pin1 (1 tick)
        spi_send16(asm(OP_JMP,  1'b1, 1'b1, 3'd0, {JMP_X_NZ_DEC, 6'd3}));         // SCLK=1 hold (1 tick)
        spi_send16(asm(OP_PUSH, 1'b1, 1'b0, 3'd0, 8'h00));                        // SCLK=0
        spi_send16(asm(OP_JMP,  1'b1, 1'b0, 3'd0, {JMP_ALWAYS, 6'd1}));
        spi_cs_high();

        spi_write_reg(REG_SM_RESET, 8'hFF);
        spi_set_clkdiv(2'd0, 16'd4, 8'd0, 1'b0, 3'd0); // 12 clks/bit = 5.0 MHz SCLK!
        spi_write_reg(REG_SM_SEL,   8'h00);

        spi_cs_low();
        spi_xfer(CMD_WRITE_TX, d);
        for (i = 0; i < 3; i = i + 1) spi_xfer(spi_mosi_exp[i], d);
        spi_cs_high();

        // External SPI Mode 0 Slave responding on uio_in[1] while sampling uio_out[0] on posedge sm0_ss
        fork
            spi_write_reg(REG_SM_RUN, 8'h01);
            begin
                for (i = 0; i < 3; i = i + 1) begin
                    for (b = 7; b >= 0; b = b - 1) begin
                        uio_ext_drv[1] = spi_miso_tx[i][b];
                        @(posedge sm0_ss);
                        spi_mosi_got[i][b] = uio_out[0];
                        @(negedge sm0_ss);
                    end
                end
            end
        join

        repeat (30) @(posedge clk);
        spi_write_reg(REG_SM_RUN, 8'h00);

        spi_cs_low();
        spi_xfer(CMD_READ_RX, d);
        for (i = 0; i < 3; i = i + 1) spi_xfer(8'hFF, spi_miso_got[i]);
        spi_cs_high();

        for (i = 0; i < 3; i = i + 1) begin
            if (spi_mosi_got[i] !== spi_mosi_exp[i] || spi_miso_got[i] !== spi_miso_tx[i]) begin
                $display("[FAIL] Protocol 2 (SPI 5M): byte %0d mosi=%02x(exp %02x) miso=%02x(exp %02x)",
                         i, spi_mosi_got[i], spi_mosi_exp[i], spi_miso_got[i], spi_miso_tx[i]);
                $fatal(1);
            end
        end
        $display("[PASS] Protocol 2: SPI Mode 0 Master @ 5.0 MHz (full-duplex MOSI/MISO + Side-Set SCLK)");
        pass_count = pass_count + 1;

        // =====================================================================
        // PROTOCOL 3: I2C Master Open-Drain (START + 0xA6 + Slave ACK + STOP)
        //   Pin 2 = SDA (Open-Drain), Pin 3 = SCL (Open-Drain)
        //   Verifies zero active-HIGH drive on uio_out[3:2] at every clock!
        // =====================================================================
        reset_chip();
        uio_od_en   = 8'b0000_1100; // External pull-ups on SDA (Pin 2) and SCL (Pin 3)
        uio_ext_drv = 8'hFF;

        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_OD_LOCK, 3'd2})); // Lock SDA OD
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_OD_LOCK, 3'd3})); // Lock SCL OD
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd2, {MOV_DEST_PINDIR, 6'b000000}));      // Idle: SDA=Z, SCL=Z
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd2, {MOV_DEST_PINDIR, 6'b000100}));      // START: SDA=0, SCL=1
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd2, {MOV_DEST_PINDIR, 6'b001100}));      // SCL=0
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd7}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd2, 8'b11_00_0_010));                    // SDA=bit (OD MSB)
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd3, {MOV_DEST_PINDIR, 6'b000000}));      // Release SCL -> Wait: keep SDA!
        // Note: OP_OUT controls SDA OE; use OP_SET to release/pull SCL without disturbing SDA OE!
        spi_cs_high();

        // Reload clean I2C program using OP_SET on OD-locked SCL (Pin 3):
        // Because Pin 3 is OD-locked with OE[3]=1, SET pin3=1 releases OE[3]=0 (HIGH), SET pin3=0 pulls LOW!
        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_OD_LOCK, 3'd2})); // Lock SDA(2) OD
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_OD_LOCK, 3'd3})); // Lock SCL(3) OD
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd0, 8'b1100_1100));                      // SDA=1(Z), SCL=1(Z)
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd3, {MOV_DEST_PINDIR, 6'b001100}));      // Arm OD OE[3:2]
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd3, 8'b0100_0000));                      // START: SDA=0 while SCL=1
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd3, 8'b1000_0000));                      // SCL=0
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd7}));
        // Bit loop (addr 8..11): drive SDA via OP_OUT (OD), pulse SCL HIGH then LOW via OP_SET!
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd2, 8'b11_00_0_010));                    // SDA = MSB (OD)
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd3, 8'b1000_1000));                      // SCL = 1 (High-Z)
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd2, 8'b1000_0000));                      // SCL = 0 (Pull low)
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd8}));
        // 9th clock (ACK): release SDA, raise SCL, sample ACK into ISR, lower SCL
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd1, 8'b0100_0100));                      // SDA = 1 (release)
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd1, {MOV_DEST_PINDIR, 6'b001000}));      // Ensure SDA OE=0
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd3, 8'b1000_1000));                      // SCL = 1 (ACK clk)
        spi_send16(asm(OP_IN,   1'b0, 1'b0, 3'd0, 8'b10_00_0_010));                    // Sample ACK (0)
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd2, 8'b1000_0000));                      // SCL = 0
        // STOP: pull SDA=0, raise SCL=1, then release SDA=1 while SCL=1
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd0, 8'b0100_0000));                      // SDA = 0
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd2, {MOV_DEST_PINDIR, 6'b001100}));      // Pull SDA low
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd3, 8'b1000_1000));                      // SCL = 1
        spi_send16(asm(OP_SET,  1'b0, 1'b0, 3'd3, 8'b0100_0100));                      // STOP: SDA=1 while SCL=1
        spi_send16(asm(OP_PUSH, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        spi_write_reg(REG_SM_RESET, 8'hFF);
        spi_set_clkdiv(2'd0, 16'd15, 8'd0, 1'b0, 3'd0); // ~400 kHz Fast-Mode I2C @ 60 MHz
        spi_write_reg(REG_SM_SEL,   8'h00);

        spi_cs_low();
        spi_xfer(CMD_WRITE_TX, d);
        spi_xfer(8'hA6, d);
        spi_cs_high();

        i2c_got      = 8'h00;
        i2c_start_ok = 1'b0;
        i2c_stop_ok  = 1'b0;
        i2c_od_viol  = 1'b0;

        fork
            spi_write_reg(REG_SM_RUN, 8'h01);
            // Continuous hardware open-drain monitor: uio_out[3:2] MUST NEVER drive 1!
            begin
                repeat (2400) begin
                    @(posedge clk);
                    if ((uio_out[3:2] & uio_oe[3:2]) !== 2'b00) i2c_od_viol = 1'b1;
                end
            end
            // External I2C Slave model
            begin
                wait (uio_in[3] === 1'b1 && uio_in[2] === 1'b1);
                @(negedge uio_in[2]);
                if (uio_in[3] === 1'b1) i2c_start_ok = 1'b1;

                for (b = 7; b >= 0; b = b - 1) begin
                    @(posedge uio_in[3]);
                    i2c_got[b] = uio_in[2];
                    @(negedge uio_in[3]);
                end
                // Drive ACK (SDA=0) on 9th clock!
                uio_ext_drv[2] = 1'b0;
                @(posedge uio_in[3]);
                @(negedge uio_in[3]);
                uio_ext_drv[2] = 1'b1; // Release SDA (rises while SCL=0)

                // Wait specifically for STOP: SDA rising edge while SCL is HIGH
                while (!i2c_stop_ok) begin
                    @(posedge uio_in[2]);
                    if (uio_in[3] === 1'b1) i2c_stop_ok = 1'b1;
                end
            end
        join

        spi_cs_low();
        spi_xfer(CMD_READ_RX, d);
        spi_xfer(8'hFF, r0);
        spi_cs_high();

        if (!i2c_start_ok || !i2c_stop_ok || i2c_od_viol || i2c_got !== 8'hA6 || r0[0] !== 1'b0) begin
            $display("[FAIL] Protocol 3 (I2C): start=%b stop=%b od_viol=%b got=0x%02x ack=%b",
                     i2c_start_ok, i2c_stop_ok, i2c_od_viol, i2c_got, r0[0]);
            $fatal(1);
        end
        $display("[PASS] Protocol 3: I2C Master Open-Drain (START + 0xA6 + Slave ACK=0 + STOP, zero push-pull)");
        pass_count = pass_count + 1;

        // =====================================================================
        // PROTOCOL 4: CAN 2.0 @ Exact 1.000 Mbps (60 clks/bit)
        //   4A: Hardware 5-Bit Stuffing + Hardware CRC-15 on 0x00 payload
        //   4B: Open-Drain CAN Bitwise Arbitration / Collision Detect & Branch
        // =====================================================================
        reset_chip();
        // Unrolled 1-tick/bit (60 clks/bit = 1.000 Mbps) CAN TX: 8b payload (0x00) + 15b CRC-15
        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b011})); // Init TX/RX
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        for (i = 0; i < 8; i = i + 1)
            spi_send16(asm(OP_OUT, 1'b0, 1'b0, 3'd0, 8'b01_11_0001)); // MSB-first CAN + CRC15
        for (i = 0; i < 15; i = i + 1)
            spi_send16(asm(OP_OUT, 1'b0, 1'b0, 3'd0, 8'b01_11_0010)); // Flush 15-bit CAN CRC-15
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        spi_write_reg(REG_COPROC_CFG, 8'b0_1_0_0_11_11); // LINE_CAN_STUFF, CRC_MODE_CAN15, tx_pin_en=1
        spi_write_reg(REG_SM_RESET,   8'hFF);
        spi_set_clkdiv(2'd0, 16'd60, 8'd0, 1'b0, 3'd0);  // Exact 1.000 Mbps @ 60 MHz!
        spi_write_reg(REG_SM_SEL,     8'h00);

        spi_cs_low();
        spi_xfer(CMD_WRITE_TX, d);
        spi_xfer(8'h00, d); // 8 dominant zeros -> forces hardware 5-bit stuff!
        spi_cs_high();

        can_rx_byte   = 8'hFF;
        can_crc       = 15'h0000;
        can_last_bit  = 1'b1;
        can_run       = 0;
        can_stuffed   = 0;
        can_stuff_err = 1'b0;
        can_bits      = 0;

        fork
            spi_write_reg(REG_SM_RUN, 8'h01);
            // External 1.000 Mbps CAN Receiver & CRC-15 Verifier
            begin
                @(negedge uio_out[0]); // Exact SOF falling edge (recessive 1 -> dominant 0)
                repeat (30) @(posedge clk); // Center of Bit 0
                while (can_bits < 23) begin
                    cur_b = uio_out[0];
                    if (can_run == 5) begin
                        if (cur_b === can_last_bit) can_stuff_err = 1'b1;
                        can_stuffed  = can_stuffed + 1;
                        can_last_bit = cur_b;
                        can_run      = 1;
                    end else begin
                        if (can_bits < 8) can_rx_byte[7 - can_bits] = cur_b;
                        fb      = can_crc[14] ^ cur_b;
                        can_crc = {can_crc[13:0], 1'b0} ^ (fb ? 15'h4599 : 15'h0000);
                        can_bits = can_bits + 1;
                        if (can_run == 0 || cur_b !== can_last_bit) begin
                            can_last_bit = cur_b;
                            can_run      = 1;
                        end else begin
                            can_run = can_run + 1;
                        end
                    end
                    repeat (60) @(posedge clk);
                end
            end
        join

        // 4B: Open-Drain CAN Bitwise Arbitration Loss
        spi_write_reg(REG_COPROC_CFG, 8'h00);
        uio_od_en      = 8'b0000_0100;
        uio_ext_drv    = 8'b1111_1011; // Competing CAN node holds Pin 2 DOMINANT (0)
        repeat (4) @(posedge clk);

        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_OD_LOCK, 3'd2}));
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd2, 8'b11_00_0_010)); // Recessive 1 -> releases OE[2]=0
        spi_send16(asm(OP_IN,   1'b0, 1'b0, 3'd0, 8'b10_00_0_010)); // Reads 0 while OE==0 -> COLLISION!
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_JMP_CFG, 1'b0, JSRC_COLLISION}));
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_COND_HIGH, 6'd7}));
        spi_send16(asm(OP_MOV,  1'b1, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_send16(asm(OP_MOV,  1'b1, 1'b1, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0})); // Arb-lost handler!
        spi_cs_high();

        spi_write_reg(REG_SM_RESET, 8'hFF);
        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d); spi_xfer(8'h80, d); spi_cs_high();
        spi_write_reg(REG_SM_RUN,   8'h01);
        repeat (30) @(posedge clk);
        spi_read_reg(REG_SM_HALTED, r0);

        if (can_stuff_err || can_stuffed < 1 || can_rx_byte !== 8'h00 || can_crc !== 15'h0000 ||
            r0[4] !== 1'b1 || sm0_ss !== 1'b1) begin
            $display("[FAIL] Protocol 4 (CAN 1M): byte=0x%02x stuff=%0d err=%b crc=0x%04x coll=%b ss=%b",
                     can_rx_byte, can_stuffed, can_stuff_err, can_crc, r0[4], sm0_ss);
            $fatal(1);
        end
        $display("[PASS] Protocol 4: CAN 2.0 @ 1.0 Mbps (stuffed=%0d, CRC-15=0x0000, OD arbitration loss OK)", can_stuffed);
        pass_count = pass_count + 1;

        // =====================================================================
        // PROTOCOL 5: Low-Speed USB @ Exact 1.500 Mbps (40 clks/bit @ 60 MHz)
        //   Differential D+/D- (uio_out[0]/[1]), NRZI + 6-Ones Stuff + CRC-16
        //   Payload 0xFE LSB-first: Bit 0 = '0' (edge), Bits 1..7 = seven '1's!
        // =====================================================================
        reset_chip();
        spi_cs_low();
        spi_xfer(CMD_LOAD_L0, d);
        spi_xfer({2'd0, 6'd0}, d);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b011}));
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        for (i = 0; i < 8; i = i + 1)
            spi_send16(asm(OP_OUT, 1'b0, 1'b0, 3'd0, 8'b00_11_0001)); // LSB-first USB + CRC-16
        for (i = 0; i < 16; i = i + 1)
            spi_send16(asm(OP_OUT, 1'b0, 1'b0, 3'd0, 8'b00_11_0010)); // Flush 16-bit USB CRC-16
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

        spi_write_reg(REG_COPROC_CFG, 8'b1_1_0_0_01_10); // diff=1, tx_pin=1, CRC_USB16, LINE_USB_NRZI
        spi_write_reg(REG_SM_RESET,   8'hFF);
        spi_set_clkdiv(2'd0, 16'd40, 8'd0, 1'b0, 3'd0);  // Exact 1.500 Mbps @ 60 MHz!
        spi_write_reg(REG_SM_SEL,     8'h00);

        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d); spi_xfer(8'hFE, d); spi_cs_high();

        usb_rx_byte   = 8'h00;
        usb_crc       = 16'hFFFF;
        usb_nrzi_prev = 1'b1; // Idle J state
        usb_ones      = 0;
        usb_stuffed   = 0;
        usb_stuff_err = 1'b0;
        usb_diff_err  = 1'b0;
        usb_bits      = 0;

        fork
            spi_write_reg(REG_SM_RUN, 8'h01);
            // External 1.500 Mbps Differential USB NRZI Receiver & CRC-16 Verifier
            begin
                @(negedge uio_out[0]); // Bit 0 ('0') toggles J(1) -> K(0)
                repeat (20) @(posedge clk); // Center of Bit 0
                while (usb_bits < 24) begin
                    if (uio_out[0] === uio_out[1]) usb_diff_err = 1'b1;
                    cur_b         = uio_out[0];
                    dec_b         = (cur_b == usb_nrzi_prev); // NRZI: same=1, toggle=0
                    usb_nrzi_prev = cur_b;

                    if (usb_ones == 6) begin
                        if (dec_b !== 1'b0) usb_stuff_err = 1'b1;
                        usb_stuffed = usb_stuffed + 1;
                        usb_ones    = 0;
                    end else begin
                        if (usb_bits < 8) usb_rx_byte[usb_bits] = dec_b;
                        fb      = usb_crc[0] ^ dec_b;
                        usb_crc = {1'b0, usb_crc[15:1]} ^ (fb ? 16'hA001 : 16'h0000);
                        usb_bits = usb_bits + 1;
                        usb_ones = dec_b ? (usb_ones + 1) : 0;
                    end
                    repeat (40) @(posedge clk);
                end
            end
        join

        if (usb_diff_err || usb_stuff_err || usb_stuffed < 1 ||
            usb_rx_byte !== 8'hFE || usb_crc !== 16'hB001) begin
            $display("[FAIL] Protocol 5 (USB 1.5M): byte=0x%02x stuff=%0d err=%b diff=%b crc=0x%04x",
                     usb_rx_byte, usb_stuffed, usb_stuff_err, usb_diff_err, usb_crc);
            $fatal(1);
        end
        $display("[PASS] Protocol 5: Low-Speed USB @ 1.5 Mbps (diff D+/D-, stuffed=%0d, CRC-16=0xB001)", usb_stuffed);
        pass_count = pass_count + 1;

        // =====================================================================
        // PROTOCOL 6: 10BASE-T Ethernet @ Exact 10.000 Mbps (60 MHz, 6x DPLL)
        //   Full 64B Wire Frame (60B payload + 4B FCS) + Dual 4 KB SRAM DMA + TS
        // =====================================================================
        reset_chip();
        // Universal 13-instruction Variable-Length 10BASE-T TX (handles 1B .. 2,040B!)
        spi_cs_low();
        spi_xfer(CMD_WRITE_IMEM, d);
        spi_send16(16'd128);
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b011}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b101}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_JMP_CFG, 1'b0, JSRC_TX_DONE}));
        spi_send16(asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd63}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd0, 8'b00_11_0000));
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd5}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd0, 8'b00_11_0001));
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_COND_LOW, 6'd7}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd31}));
        spi_send16(asm(OP_OUT,  1'b0, 1'b0, 3'd0, 8'b00_11_0010));
        spi_send16(asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd10}));
        spi_send16(asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        spi_cs_high();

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

        spi_fast_load_l0(2'd0, 5'd2);
        spi_fast_load_l0(2'd2, 5'd3);

        for (i = 0; i < 60; i = i + 1) eth_payload[i] = 8'h20 + i[7:0];
        spi_cs_low();
        spi_xfer(CMD_WRITE_DMEM, d);
        spi_send16(16'h0000);
        for (i = 0; i < 7; i = i + 1) spi_xfer(8'h55, d);
        spi_xfer(8'hD5, d);
        for (i = 0; i < 60; i = i + 1) spi_xfer(eth_payload[i], d);
        spi_cs_high();

        spi_write_reg(REG_TS_CTRL,      8'h01);
        spi_write_reg(REG_COPROC_CFG,   8'b1_1_1_1_00_01);
        spi_write_reg(REG_COPROC_CFG2,  8'b010_0_0011); // half_clks=3 (60 MHz -> 10.0 Mbps)
        spi_write_reg(REG_LOOPBACK_CFG, 8'h02);
        spi_write_reg(REG_SM_SEL,       8'b00_0_1_00_00);
        spi_write_reg(REG_SM_RESET,     8'hFF);
        spi_write_reg(REG_RX_DMA_CTRL,  8'h02);
        spi_write_reg(REG_TX_DMA_BASE_LO, 8'd0);
        spi_write_reg(REG_TX_DMA_BASE_HI, 8'd0);
        spi_write_reg(REG_TX_DMA_LEN_LO,  8'd68);
        spi_write_reg(REG_TX_DMA_LEN_HI,  8'd0);
        spi_write_reg(REG_RX_DMA_CTRL,  8'h01);
        spi_write_reg(REG_TX_DMA_CTRL,  8'h01);
        spi_write_reg(REG_SM_RUN,       8'h05);

        st = 8'h00;
        while (!st[7]) begin
            repeat (120) @(posedge clk);
            spi_read_status(st);
        end

        spi_read_reg(REG_RX_DESC_START_LO, r0);
        spi_read_reg(REG_RX_DESC_START_HI, r1);
        desc_start  = {r1[2:0], r0};
        desc_crc_ok = r1[6];
        spi_read_reg(REG_RX_DESC_LEN_LO, r0);
        spi_read_reg(REG_RX_DESC_LEN_HI, r1);
        desc_len    = {r1[3:0], r0};

        spi_cs_low();
        spi_xfer(CMD_READ_DMEM, d);
        spi_send16({4'd0, 1'b1, desc_start});
        spi_xfer(8'h00, d);
        for (i = 0; i < 60; i = i + 1) spi_xfer(8'h00, eth_rx_buf[i]);
        spi_cs_high();

        spi_cs_low();
        spi_xfer(CMD_READ_REG, d);
        spi_xfer(REG_TS_CTRL, d);
        spi_xfer(8'h00, ts_st);
        spi_xfer(8'h00, t0); spi_xfer(8'h00, t1); spi_xfer(8'h00, t2); ts_sof = {t2, t1, t0};
        spi_xfer(8'h00, t0); spi_xfer(8'h00, t1); spi_xfer(8'h00, t2); ts_eof = {t2, t1, t0};
        spi_cs_high();
        ts_dur = ts_eof - ts_sof;

        if (desc_len !== 12'd64 || !desc_crc_ok || !host_irq ||
            ts_st[1:0] !== 2'b11 || ts_dur < 24'd3070 || ts_dur > 24'd3110) begin
            $display("[FAIL] Protocol 6 (10BASE-T): len=%0d crc=%b irq=%b ts_dur=%0d",
                     desc_len, desc_crc_ok, host_irq, ts_dur);
            $fatal(1);
        end
        for (i = 0; i < 60; i = i + 1) begin
            if (eth_rx_buf[i] !== eth_payload[i]) begin
                $display("[FAIL] Protocol 6 (10BASE-T): byte %0d mismatch exp=0x%02x got=0x%02x",
                         i, eth_payload[i], eth_rx_buf[i]);
                $fatal(1);
            end
        end
        $display("[PASS] Protocol 6A: 10BASE-T Ethernet 64B Min Frame @ 10.0 Mbps (dur=%0d clks, CRC-32 OK)", ts_dur);

        // =====================================================================
        // PROTOCOL 6B: Full 1,518-Byte IEEE 802.3 Max MTU 10BASE-T Frame!
        //   Uses the EXACT SAME unmodified 13-instruction TX microcode — ONLY
        //   REG_TX_DMA_LEN changes from 68 to 1522 (8B Pre/SFD + 1514B payload)!
        // =====================================================================
        for (i = 0; i < 1514; i = i + 1) eth_mtu_pay[i] = (i[7:0] ^ i[11:4] ^ 8'h5A);
        spi_cs_low();
        spi_xfer(CMD_WRITE_DMEM, d);
        spi_send16(16'h0000);
        for (i = 0; i < 7; i = i + 1) spi_xfer(8'h55, d);
        spi_xfer(8'hD5, d);
        for (i = 0; i < 1514; i = i + 1) spi_xfer(eth_mtu_pay[i], d);
        spi_cs_high();

        spi_write_reg(REG_TS_CTRL,        8'h01);
        spi_write_reg(REG_SM_RESET,       8'hFF);
        spi_write_reg(REG_RX_DMA_CTRL,    8'h02);
        spi_write_reg(REG_TX_DMA_BASE_LO, 8'd0);
        spi_write_reg(REG_TX_DMA_BASE_HI, 8'd0);
        spi_write_reg(REG_TX_DMA_LEN_LO,  8'hF2); // 1522 = 0x05F2
        spi_write_reg(REG_TX_DMA_LEN_HI,  8'h05);
        spi_write_reg(REG_RX_DMA_CTRL,    8'h01);
        spi_write_reg(REG_TX_DMA_CTRL,    8'h01);
        spi_write_reg(REG_SM_RUN,         8'h05);

        st = 8'h00;
        while (!st[7]) begin
            repeat (400) @(posedge clk);
            spi_read_status(st);
        end

        spi_read_reg(REG_RX_DESC_START_LO, r0);
        spi_read_reg(REG_RX_DESC_START_HI, r1);
        desc_start  = {r1[2:0], r0};
        desc_crc_ok = r1[6];
        spi_read_reg(REG_RX_DESC_LEN_LO, r0);
        spi_read_reg(REG_RX_DESC_LEN_HI, r1);
        desc_len    = {r1[3:0], r0};

        spi_cs_low();
        spi_xfer(CMD_READ_DMEM, d);
        spi_send16({4'd0, 1'b1, desc_start});
        spi_xfer(8'h00, d);
        for (i = 0; i < 1514; i = i + 1) spi_xfer(8'h00, eth_mtu_rx[i]);
        spi_cs_high();

        spi_cs_low();
        spi_xfer(CMD_READ_REG, d);
        spi_xfer(REG_TS_CTRL, d);
        spi_xfer(8'h00, ts_st);
        spi_xfer(8'h00, t0); spi_xfer(8'h00, t1); spi_xfer(8'h00, t2); ts_sof = {t2, t1, t0};
        spi_xfer(8'h00, t0); spi_xfer(8'h00, t1); spi_xfer(8'h00, t2); ts_eof = {t2, t1, t0};
        spi_cs_high();
        ts_dur = ts_eof - ts_sof;

        // 1518B * 8b * 6 clks/b = 72,864 clks + ~9 clks TP_IDL EOF = ~72,873 clks
        if (desc_len !== 12'd1518 || !desc_crc_ok || !host_irq ||
            ts_st[1:0] !== 2'b11 || ts_dur < 24'd72850 || ts_dur > 24'd72915) begin
            $display("[FAIL] Protocol 6B (1518B MTU): len=%0d crc=%b irq=%b ts_dur=%0d",
                     desc_len, desc_crc_ok, host_irq, ts_dur);
            $fatal(1);
        end
        for (i = 0; i < 1514; i = i + 1) begin
            if (eth_mtu_rx[i] !== eth_mtu_pay[i]) begin
                $display("[FAIL] Protocol 6B (1518B MTU): byte %0d mismatch exp=0x%02x got=0x%02x",
                         i, eth_mtu_pay[i], eth_mtu_rx[i]);
                $fatal(1);
            end
        end
        $display("[PASS] Protocol 6B: 10BASE-T Full 1,518B IEEE 802.3 Max MTU @ 10.0 Mbps (dur=%0d clks, CRC-32 OK!)", ts_dur);
        pass_count = pass_count + 1;

        $display("========================================================================");
        $display(" ALL %0d PROTOCOLS PASSED AT 60 MHz ON TOP-LEVEL TINY TAPEOUT PINS!", pass_count);
        $display("========================================================================");
        $finish;
    end

endmodule : tb_protocols_60mhz

`default_nettype wire