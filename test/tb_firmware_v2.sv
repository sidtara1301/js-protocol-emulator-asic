`timescale 1ns / 1ps
`default_nettype none

// =============================================================================
// Module: tb_firmware_v2
// Purpose: Phase 6A End-to-End Verification of ALL Assembled v2.2 Firmware
//          Images (firmware/build/*.hex) Running on the Frozen v2.2 Silicon
//          (tt_um_protocol_emulator) at 60 MHz via Tiny Tapeout Top Pins ONLY:
//            1. firmware/build/uart_tx.hex + uart_rx.hex      (115,200 bps, 0.002% err)
//            2. firmware/build/spi_master.hex                 (5.0 MHz full-duplex)
//            3. firmware/build/i2c_master.hex                 (400 kHz open-drain + ACK)
//            4. firmware/build/can_tx.hex + can_arb.hex       (1.0 Mbps + CRC-15 + Arb)
//            5. firmware/build/usb_ls_tx.hex                  (1.5 Mbps NRZI + CRC-16)
//            6. firmware/build/eth_10baset_tx.hex + rx.hex    (10.0 Mbps, 64B + 1,518B MTU)
//            7. firmware/build/custom_qbus_tx.hex + rx.hex    (Custom 30 Mbps 4-Bit Quad-Bus + IRQ0)
// =============================================================================
module tb_firmware_v2;
    import soc_v2_pkg::*;
    import framing_pkg::*;
    import dma_v2_pkg::*;

    // 60 MHz System Clock (16.666 ns period)
    logic clk   = 1'b0;
    logic rst_n = 1'b0;
    logic ena   = 1'b0;
    always #8.333 clk = ~clk;

    logic       host_load_mode;
    logic       host_spi_cs_n;
    logic       host_spi_sck;
    logic       host_spi_mosi;
    logic       ext_rx_carrier;
    wire  [7:0] ui_in = {3'b000, ext_rx_carrier, host_spi_mosi, host_spi_sck, host_spi_cs_n, host_load_mode};

    wire  [7:0] uo_out;
    wire  [7:0] uio_out;
    wire  [7:0] uio_oe;

    logic [7:0] uio_ext_drv;
    logic [7:0] uio_od_en;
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
    wire fault_trig    = uo_out[2];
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
    // Host SPI Mode 0 & Dynamic .hex Firmware Loader Tasks
    // =========================================================================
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

    task automatic load_hex_to_l0(input logic [1:0] sm_id, input string hex_path);
        integer fd, n, status;
        logic [15:0] word;
        logic [7:0]  d;
        begin
            fd = $fopen(hex_path, "r");
            if (fd == 0) begin
                $display("[FAIL] Cannot open assembled firmware file: %s", hex_path);
                $fatal(1);
            end
            spi_cs_low();
            spi_xfer(CMD_LOAD_L0, d);
            spi_xfer({sm_id, 6'd0}, d);
            n = 0;
            while (!$feof(fd)) begin
                status = $fscanf(fd, "%h\n", word);
                if (status == 1) begin
                    spi_send16(word);
                    n = n + 1;
                end
            end
            spi_cs_high();
            $fclose(fd);
            if (n == 0 || n > 32) begin
                $display("[FAIL] Invalid instruction count (%0d) in %s", n, hex_path);
                $fatal(1);
            end
        end
    endtask

    task automatic load_hex_to_imem_slot(input logic [4:0] slot_id, input string hex_path);
        integer fd, n, status;
        logic [15:0] word;
        logic [7:0]  d;
        begin
            fd = $fopen(hex_path, "r");
            if (fd == 0) begin
                $display("[FAIL] Cannot open assembled firmware file: %s", hex_path);
                $fatal(1);
            end
            spi_cs_low();
            spi_xfer(CMD_WRITE_IMEM, d);
            spi_send16({5'd0, slot_id, 6'd0});
            n = 0;
            while (!$feof(fd)) begin
                status = $fscanf(fd, "%h\n", word);
                if (status == 1) begin
                    spi_send16(word);
                    n = n + 1;
                end
            end
            spi_cs_high();
            $fclose(fd);
            if (n == 0 || n > 32) begin
                $display("[FAIL] Invalid instruction count (%0d) in %s", n, hex_path);
                $fatal(1);
            end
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
    // Main Assembled-Firmware Regression Suite
    // =========================================================================
    integer pass_count = 0;

    initial begin
        logic [7:0]  d, r0, r1, st;
        logic [7:0]  uart_tx [0:2];
        logic [7:0]  uart_rx [0:2];
        logic [7:0]  spi_tx  [0:2];
        logic [7:0]  spi_rx_exp [0:2];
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
        logic [7:0]  eth_pay [0:1513];
        logic [7:0]  eth_rx  [0:1513];
        logic [10:0] desc_start;
        logic [11:0] desc_len;
        logic        desc_crc_ok;
        logic [7:0]  ts_st, t0, t1, t2;
        logic [23:0] ts_sof, ts_eof, ts_dur;
        logic [7:0]  qbus_tx [0:3];
        logic [7:0]  qbus_rx [0:3];
        logic        cur_b, dec_b, fb, trig_seen;
        integer      i, b, t_cnt;

        $display("========================================================================");
        $display(" Phase 6A: Assembled v2.2 Firmware Verification Suite (60 MHz Top Pins)");
        $display("========================================================================");

        // ---------------------------------------------------------------------
        // 1. UART 8N1 Full-Duplex (firmware/build/uart_tx.hex + uart_rx.hex)
        // ---------------------------------------------------------------------
        reset_chip();
        uart_tx[0] = 8'h55; uart_tx[1] = 8'hA3; uart_tx[2] = 8'hC9;
        load_hex_to_l0(2'd0, "firmware/build/uart_tx.hex");
        load_hex_to_l0(2'd1, "firmware/build/uart_rx.hex");

        spi_write_reg(REG_SM_RESET,     8'hFF);
        spi_set_clkdiv(2'd0, 16'd65, 8'd27, 1'b0, 3'd0); // Exact 115,200 bps @ 60 MHz
        spi_set_clkdiv(2'd1, 16'd65, 8'd27, 1'b1, 3'd1); // DPLL edge-sync on Pin 1
        spi_write_reg(REG_LOOPBACK_CFG, 8'b0000_1001);   // gpio_lb + pair_swap (0<->1)
        spi_write_reg(REG_SM_SEL,       8'h00);

        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d);
        for (i = 0; i < 3; i = i + 1) spi_xfer(uart_tx[i], d);
        spi_cs_high();

        t_cnt = 0;
        fork
            spi_write_reg(REG_SM_RUN, 8'h03);
            begin
                wait (uio_oe[0] === 1'b1 && uio_out[0] === 1'b1);
                @(negedge uio_out[0]);
                while (uio_out[0] === 1'b0) begin @(posedge clk); t_cnt = t_cnt + 1; end
            end
        join
        repeat (19000) @(posedge clk);
        spi_write_reg(REG_SM_RUN, 8'h00);
        spi_write_reg(REG_LOOPBACK_CFG, 8'h00);
        spi_write_reg(REG_SM_SEL, 8'h01);
        spi_cs_low(); spi_xfer(CMD_READ_RX, d);
        for (i = 0; i < 3; i = i + 1) spi_xfer(8'hFF, uart_rx[i]);
        spi_cs_high();

        if (t_cnt < 519 || t_cnt > 523 ||
            uart_rx[0] !== uart_tx[0] || uart_rx[1] !== uart_tx[1] || uart_rx[2] !== uart_tx[2]) begin
            $display("[FAIL] FW 1 (UART): start=%0d rx=%02x %02x %02x", t_cnt, uart_rx[0], uart_rx[1], uart_rx[2]);
            $fatal(1);
        end
        $display("[PASS] FW 1: uart_tx.asm + uart_rx.asm @ 115,200 bps (start=%0d clks, rx=55/A3/C9)", t_cnt);
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // 2. SPI Mode 0 Master @ 5.0 MHz (firmware/build/spi_master.hex)
        // ---------------------------------------------------------------------
        reset_chip();
        spi_tx[0] = 8'hA5; spi_tx[1] = 8'h5A; spi_tx[2] = 8'hC3;
        spi_rx_exp[0] = 8'h3C; spi_rx_exp[1] = 8'h7E; spi_rx_exp[2] = 8'h91;
        load_hex_to_l0(2'd0, "firmware/build/spi_master.hex");
        spi_write_reg(REG_SM_RESET, 8'hFF);
        spi_set_clkdiv(2'd0, 16'd4, 8'd0, 1'b0, 3'd0); // 12 clks/bit = 5.0 MHz
        spi_write_reg(REG_SM_SEL, 8'h00);

        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d);
        for (i = 0; i < 3; i = i + 1) spi_xfer(spi_tx[i], d);
        spi_cs_high();

        fork
            spi_write_reg(REG_SM_RUN, 8'h01);
            begin
                for (i = 0; i < 3; i = i + 1) begin
                    for (b = 7; b >= 0; b = b - 1) begin
                        uio_ext_drv[1] = spi_rx_exp[i][b];
                        @(posedge sm0_ss);
                        spi_mosi_got[i][b] = uio_out[0];
                        @(negedge sm0_ss);
                    end
                end
            end
        join
        repeat (30) @(posedge clk);
        spi_write_reg(REG_SM_RUN, 8'h00);
        spi_cs_low(); spi_xfer(CMD_READ_RX, d);
        for (i = 0; i < 3; i = i + 1) spi_xfer(8'hFF, spi_miso_got[i]);
        spi_cs_high();

        for (i = 0; i < 3; i = i + 1) begin
            if (spi_mosi_got[i] !== spi_tx[i] || spi_miso_got[i] !== spi_rx_exp[i]) begin
                $display("[FAIL] FW 2 (SPI): byte %0d mosi=%02x miso=%02x", i, spi_mosi_got[i], spi_miso_got[i]);
                $fatal(1);
            end
        end
        $display("[PASS] FW 2: spi_master.asm @ 5.0 MHz (full-duplex MOSI/MISO verified)");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // 3. I2C Open-Drain Master @ 400 kHz (firmware/build/i2c_master.hex)
        // ---------------------------------------------------------------------
        reset_chip();
        uio_od_en   = 8'b0000_1100;
        uio_ext_drv = 8'hFF;
        load_hex_to_l0(2'd0, "firmware/build/i2c_master.hex");
        spi_write_reg(REG_SM_RESET, 8'hFF);
        spi_set_clkdiv(2'd0, 16'd15, 8'd0, 1'b0, 3'd0);
        spi_write_reg(REG_SM_SEL, 8'h00);
        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d); spi_xfer(8'hA6, d); spi_cs_high();

        i2c_got = 8'h00; i2c_start_ok = 1'b0; i2c_stop_ok = 1'b0; i2c_od_viol = 1'b0;
        fork
            spi_write_reg(REG_SM_RUN, 8'h01);
            begin
                repeat (2400) begin
                    @(posedge clk);
                    if ((uio_out[3:2] & uio_oe[3:2]) !== 2'b00) i2c_od_viol = 1'b1;
                end
            end
            begin
                wait (uio_in[3] === 1'b1 && uio_in[2] === 1'b1);
                @(negedge uio_in[2]);
                if (uio_in[3] === 1'b1) i2c_start_ok = 1'b1;
                for (b = 7; b >= 0; b = b - 1) begin
                    @(posedge uio_in[3]);
                    i2c_got[b] = uio_in[2];
                    @(negedge uio_in[3]);
                end
                uio_ext_drv[2] = 1'b0;
                @(posedge uio_in[3]);
                @(negedge uio_in[3]);
                uio_ext_drv[2] = 1'b1;
                @(posedge uio_in[3]);          // Wait for SCL HIGH before STOP
                @(posedge uio_in[2]);          // STOP: SDA rises while SCL is HIGH
                if (uio_in[3] === 1'b1) i2c_stop_ok = 1'b1;
            end
        join
        spi_write_reg(REG_SM_RUN, 8'h00);
        spi_cs_low(); spi_xfer(CMD_READ_RX, d); spi_xfer(8'hFF, r0); spi_cs_high();

        if (!i2c_start_ok || !i2c_stop_ok || i2c_od_viol || i2c_got !== 8'hA6 || r0[0] !== 1'b0) begin
            $display("[FAIL] FW 3 (I2C): start=%b stop=%b od_viol=%b got=%02x ack=%b",
                     i2c_start_ok, i2c_stop_ok, i2c_od_viol, i2c_got, r0[0]);
            $fatal(1);
        end
        $display("[PASS] FW 3: i2c_master.asm @ 400 kHz Open-Drain (0xA6 + ACK=0 + zero push-pull)");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // 4. CAN 2.0 @ 1.0 Mbps + Arbitration (can_tx.hex + can_arb.hex)
        // ---------------------------------------------------------------------
        reset_chip();
        load_hex_to_l0(2'd0, "firmware/build/can_tx.hex");
        spi_write_reg(REG_COPROC_CFG, 8'b0_1_0_0_11_11);
        spi_write_reg(REG_SM_RESET,   8'hFF);
        spi_set_clkdiv(2'd0, 16'd60, 8'd0, 1'b0, 3'd0);
        spi_write_reg(REG_SM_SEL, 8'h00);
        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d); spi_xfer(8'h00, d); spi_cs_high();

        can_rx_byte = 8'hFF; can_crc = 15'h0000; can_last_bit = 1'b1;
        can_run = 0; can_stuffed = 0; can_stuff_err = 1'b0; can_bits = 0;
        fork
            spi_write_reg(REG_SM_RUN, 8'h01);
            begin
                @(negedge uio_out[0]);
                repeat (30) @(posedge clk);
                while (can_bits < 23) begin
                    cur_b = uio_out[0];
                    if (can_run == 5) begin
                        if (cur_b === can_last_bit) can_stuff_err = 1'b1;
                        can_stuffed = can_stuffed + 1; can_last_bit = cur_b; can_run = 1;
                    end else begin
                        if (can_bits < 8) can_rx_byte[7 - can_bits] = cur_b;
                        fb = can_crc[14] ^ cur_b;
                        can_crc = {can_crc[13:0], 1'b0} ^ (fb ? 15'h4599 : 15'h0000);
                        can_bits = can_bits + 1;
                        if (can_run == 0 || cur_b !== can_last_bit) begin
                            can_last_bit = cur_b; can_run = 1;
                        end else can_run = can_run + 1;
                    end
                    repeat (60) @(posedge clk);
                end
            end
        join

        // CAN Arbitration Loss handler (firmware/build/can_arb.hex)
        spi_write_reg(REG_COPROC_CFG, 8'h00);
        uio_od_en   = 8'b0000_0100;
        uio_ext_drv = 8'b1111_1011;
        repeat (4) @(posedge clk);
        load_hex_to_l0(2'd0, "firmware/build/can_arb.hex");
        spi_write_reg(REG_SM_RESET, 8'hFF);
        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d); spi_xfer(8'h80, d); spi_cs_high();
        spi_write_reg(REG_SM_RUN, 8'h01);
        repeat (30) @(posedge clk);
        spi_read_reg(REG_SM_HALTED, r0);

        if (can_stuff_err || can_stuffed < 1 || can_rx_byte !== 8'h00 || can_crc !== 15'h0000 ||
            r0[4] !== 1'b1 || sm0_ss !== 1'b1) begin
            $display("[FAIL] FW 4 (CAN): byte=%02x stuff=%0d crc=%04x coll=%b ss=%b",
                     can_rx_byte, can_stuffed, can_crc, r0[4], sm0_ss);
            $fatal(1);
        end
        $display("[PASS] FW 4: can_tx.asm + can_arb.asm @ 1.0 Mbps (CRC-15=0x0000, arb-loss OK)");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // 5. Low-Speed USB @ 1.5 Mbps (firmware/build/usb_ls_tx.hex)
        // ---------------------------------------------------------------------
        reset_chip();
        load_hex_to_l0(2'd0, "firmware/build/usb_ls_tx.hex");
        spi_write_reg(REG_COPROC_CFG, 8'b1_1_0_0_01_10);
        spi_write_reg(REG_SM_RESET,   8'hFF);
        spi_set_clkdiv(2'd0, 16'd40, 8'd0, 1'b0, 3'd0);
        spi_write_reg(REG_SM_SEL, 8'h00);
        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d); spi_xfer(8'hFE, d); spi_cs_high();

        usb_rx_byte = 8'h00; usb_crc = 16'hFFFF; usb_nrzi_prev = 1'b1;
        usb_ones = 0; usb_stuffed = 0; usb_stuff_err = 1'b0; usb_diff_err = 1'b0; usb_bits = 0;
        fork
            spi_write_reg(REG_SM_RUN, 8'h01);
            begin
                @(negedge uio_out[0]);
                repeat (20) @(posedge clk);
                while (usb_bits < 24) begin
                    if (uio_out[0] === uio_out[1]) usb_diff_err = 1'b1;
                    cur_b = uio_out[0];
                    dec_b = (cur_b == usb_nrzi_prev);
                    usb_nrzi_prev = cur_b;
                    if (usb_ones == 6) begin
                        if (dec_b !== 1'b0) usb_stuff_err = 1'b1;
                        usb_stuffed = usb_stuffed + 1; usb_ones = 0;
                    end else begin
                        if (usb_bits < 8) usb_rx_byte[usb_bits] = dec_b;
                        fb = usb_crc[0] ^ dec_b;
                        usb_crc = {1'b0, usb_crc[15:1]} ^ (fb ? 16'hA001 : 16'h0000);
                        usb_bits = usb_bits + 1;
                        usb_ones = dec_b ? (usb_ones + 1) : 0;
                    end
                    repeat (40) @(posedge clk);
                end
            end
        join

        if (usb_diff_err || usb_stuff_err || usb_stuffed < 1 || usb_rx_byte !== 8'hFE || usb_crc !== 16'hB001) begin
            $display("[FAIL] FW 5 (USB): byte=%02x stuff=%0d crc=%04x", usb_rx_byte, usb_stuffed, usb_crc);
            $fatal(1);
        end
        $display("[PASS] FW 5: usb_ls_tx.asm @ 1.5 Mbps (diff D+/D-, NRZI, CRC-16=0xB001)");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // 6. 10BASE-T Ethernet (eth_10baset_tx.hex + rx.hex)
        //    Tests BOTH clean 1,518B Max MTU AND 2-Byte Pattern-Match Fault!
        // ---------------------------------------------------------------------
        reset_chip();
        load_hex_to_imem_slot(5'd2, "firmware/build/eth_10baset_tx.hex");
        load_hex_to_imem_slot(5'd3, "firmware/build/eth_10baset_rx.hex");
        spi_fast_load_l0(2'd0, 5'd2);
        spi_fast_load_l0(2'd2, 5'd3);

        for (i = 0; i < 1514; i = i + 1) eth_pay[i] = (i[7:0] ^ i[11:4] ^ 8'h5A);
        spi_cs_low(); spi_xfer(CMD_WRITE_DMEM, d); spi_send16(16'h0000);
        for (i = 0; i < 7; i = i + 1) spi_xfer(8'h55, d);
        spi_xfer(8'hD5, d);
        for (i = 0; i < 1514; i = i + 1) spi_xfer(eth_pay[i], d);
        spi_cs_high();

        spi_write_reg(REG_TS_CTRL,        8'h01);
        spi_write_reg(REG_COPROC_CFG,     8'b1_1_1_1_00_01);
        spi_write_reg(REG_COPROC_CFG2,    8'b010_0_0011);
        spi_write_reg(REG_LOOPBACK_CFG,   8'h02);
        spi_write_reg(REG_SM_SEL,         8'b00_0_1_00_00);
        spi_write_reg(REG_SM_RESET,       8'hFF);
        spi_write_reg(REG_RX_DMA_CTRL,    8'h02);
        spi_write_reg(REG_TX_DMA_BASE_LO, 8'h00);
        spi_write_reg(REG_TX_DMA_BASE_HI, 8'h00);
        spi_write_reg(REG_TX_DMA_LEN_LO,  8'hF2); // 1522 = 8B Pre/SFD + 1514B payload
        spi_write_reg(REG_TX_DMA_LEN_HI,  8'h05);
        spi_write_reg(REG_RX_DMA_CTRL,    8'h01);
        spi_write_reg(REG_TX_DMA_CTRL,    8'h01);
        spi_write_reg(REG_SM_RUN,         8'h05);

        st = 8'h00;
        while (!st[7]) begin repeat (400) @(posedge clk); spi_read_status(st); end

        spi_read_reg(REG_RX_DESC_START_LO, r0);
        spi_read_reg(REG_RX_DESC_START_HI, r1);
        desc_start = {r1[2:0], r0}; desc_crc_ok = r1[6];
        spi_read_reg(REG_RX_DESC_LEN_LO, r0);
        spi_read_reg(REG_RX_DESC_LEN_HI, r1);
        desc_len = {r1[3:0], r0};

        spi_cs_low(); spi_xfer(CMD_READ_DMEM, d); spi_send16({4'd0, 1'b1, desc_start}); spi_xfer(8'h00, d);
        for (i = 0; i < 1514; i = i + 1) spi_xfer(8'h00, eth_rx[i]);
        spi_cs_high();

        spi_cs_low(); spi_xfer(CMD_READ_REG, d); spi_xfer(REG_TS_CTRL, d);
        spi_xfer(8'h00, ts_st);
        spi_xfer(8'h00, t0); spi_xfer(8'h00, t1); spi_xfer(8'h00, t2); ts_sof = {t2, t1, t0};
        spi_xfer(8'h00, t0); spi_xfer(8'h00, t1); spi_xfer(8'h00, t2); ts_eof = {t2, t1, t0};
        spi_cs_high();
        ts_dur = ts_eof - ts_sof;

        if (desc_len !== 12'd1518 || !desc_crc_ok || !host_irq || ts_st[1:0] !== 2'b11) begin
            $display("[FAIL] FW 6A (1518B ETH): len=%0d crc=%b irq=%b ts=%02x", desc_len, desc_crc_ok, host_irq, ts_st);
            $fatal(1);
        end
        for (i = 0; i < 1514; i = i + 1) begin
            if (eth_rx[i] !== eth_pay[i]) begin
                $display("[FAIL] FW 6A (1518B ETH): byte %0d mismatch", i);
                $fatal(1);
            end
        end

        // 6B: Live 2-byte pattern-match fault injection on 16B Ethernet frame (zero microcode reload!)
        spi_cs_low(); spi_xfer(CMD_WRITE_DMEM, d); spi_send16(16'h0000);
        for (i = 0; i < 7; i = i + 1) spi_xfer(8'h55, d);
        spi_xfer(8'hD5, d);
        for (i = 0; i < 16; i = i + 1) spi_xfer(8'h40 + i[7:0], d);
        spi_cs_high();

        spi_write_reg(REG_FAULT_PAT0,    8'h42);
        spi_write_reg(REG_FAULT_PAT1,    8'h43);
        spi_write_reg(REG_FAULT_MASK0,   8'hFF);
        spi_write_reg(REG_FAULT_MASK1,   8'hFF);
        spi_write_reg(REG_FAULT_PAT_CFG, 8'b0000_0011);
        spi_write_reg(REG_FAULT_OFF_LO,  8'd6);
        spi_write_reg(REG_FAULT_OFF_HI,  8'd0);
        spi_write_reg(REG_FAULT_LEN,     8'd6);
        spi_write_reg(REG_FAULT_CFG,     8'h39);
        spi_write_reg(REG_SM_RESET,      8'hFF);
        spi_write_reg(REG_RX_DMA_CTRL,   8'h02);
        spi_write_reg(REG_TX_DMA_LEN_LO, 8'd24);
        spi_write_reg(REG_TX_DMA_LEN_HI, 8'd0);
        spi_write_reg(REG_RX_DMA_CTRL,   8'h01);
        spi_write_reg(REG_TX_DMA_CTRL,   8'h01);

        trig_seen = 1'b0;
        fork
            spi_write_reg(REG_SM_RUN, 8'h05);
            begin
                repeat (2000) begin @(posedge clk); if (fault_trig) trig_seen = 1'b1; end
            end
        join
        st = 8'h00;
        while (!st[7]) begin repeat (100) @(posedge clk); spi_read_status(st); end
        spi_read_reg(REG_RX_DESC_START_HI, r1);
        if (!trig_seen || r1[6] !== 1'b0) begin
            $display("[FAIL] FW 6B (Pattern Fault): trig=%b crc_ok=%b", trig_seen, r1[6]);
            $fatal(1);
        end
        $display("[PASS] FW 6: eth_10baset_tx/rx.asm @ 10.0 Mbps (1,518B MTU dur=%0d clks + Pattern Fault OK)", ts_dur);
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // 7. CUSTOM PROTOCOL DEMO: QBus-4 30.0 Mbps 4-Bit Quad-Parallel Sync Bus
        //    (firmware/build/custom_qbus_tx.hex + custom_qbus_rx.hex)
        //    Demonstrates: 4-bit parallel OUT/IN, Side-Set strobe, AutoPull,
        //    AutoPush, JSRC_TX_DONE, Inter-Core IRQ0 sync, Zero-Wire Loopback!
        // ---------------------------------------------------------------------
        reset_chip();
        qbus_tx[0] = 8'hA5; qbus_tx[1] = 8'h3C; qbus_tx[2] = 8'hF0; qbus_tx[3] = 8'h19;
        load_hex_to_imem_slot(5'd6, "firmware/build/custom_qbus_tx.hex");
        load_hex_to_imem_slot(5'd7, "firmware/build/custom_qbus_rx.hex");
        spi_fast_load_l0(2'd0, 5'd6);
        spi_fast_load_l0(2'd1, 5'd7);

        spi_write_reg(REG_SM_RESET,     8'hFF);
        spi_set_clkdiv(2'd0, 16'd4, 8'd0, 1'b0, 3'd0); // 4 clks/tick, 2 ticks/nibble = 30.0 Mbps!
        spi_set_clkdiv(2'd1, 16'd4, 8'd0, 1'b0, 3'd0);
        spi_write_reg(REG_LOOPBACK_CFG, 8'b0000_0001); // Internal zero-wire GPIO loopback
        spi_write_reg(REG_SM_SEL,       8'h00);

        spi_cs_low(); spi_xfer(CMD_WRITE_TX, d);
        for (i = 0; i < 4; i = i + 1) spi_xfer(qbus_tx[i], d);
        spi_cs_high();

        spi_write_reg(REG_SM_RUN, 8'h03); // Launch SM0 (TX) & SM1 (RX) simultaneously!
        repeat (160) @(posedge clk);

        spi_read_reg(REG_SM_HALTED, r0);
        spi_write_reg(REG_LOOPBACK_CFG, 8'h00);
        spi_write_reg(REG_SM_SEL, 8'h01);
        spi_cs_low(); spi_xfer(CMD_READ_RX, d);
        for (i = 0; i < 4; i = i + 1) spi_xfer(8'hFF, qbus_rx[i]);
        spi_cs_high();

        if ((r0 & 8'h03) !== 8'h03 ||
            qbus_rx[0] !== qbus_tx[0] || qbus_rx[1] !== qbus_tx[1] ||
            qbus_rx[2] !== qbus_tx[2] || qbus_rx[3] !== qbus_tx[3]) begin
            $display("[FAIL] FW 7 (Custom QBus-4): halted=%02x rx=%02x %02x %02x %02x",
                     r0, qbus_rx[0], qbus_rx[1], qbus_rx[2], qbus_rx[3]);
            $fatal(1);
        end
        $display("[PASS] FW 7: custom_qbus_tx/rx.asm — Custom 30.0 Mbps 4-Bit Quad-Bus + IRQ0 Sync (A5/3C/F0/19)");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // 8. Flagship Hardware Offloads:
        //    8A) Zero-Bubble 60 MHz RLE Bus Replay (4/2/1/5-clock vectors)
        //    8B) 33-Clk Fast-Boot + Zero-Host Autonomous UART -> I2C Gateway
        // ---------------------------------------------------------------------
        begin : fw8_blk
            integer fd, w_cnt, rle_c, gw_b, gw_mon_clks;
            logic [15:0] w16;
            logic [7:0]  rle_oe_cap  [0:11];
            logic [7:0]  rle_out_cap [0:11];
            logic        rle_act_cap [0:11];
            logic        rle_act_end;
            logic [7:0]  exp_oe, exp_out;
            logic [7:0]  gw_tx_byte, gw_i2c_got, gw_ack;
            logic        gw_start_ok, gw_stop_ok, gw_od_viol;

            // --- 8A: Zero-Bubble 60 MHz RLE Bus Replay ---
            reset_chip();
            spi_cs_low();
            spi_xfer(CMD_WRITE_DMEM, d);
            spi_xfer(8'h00, d); spi_xfer(8'h00, d); // DMEM byte addr 0x000 (word 0)
            // Vec 0: oe=0xFF, out=0xA5, hold=3 (4 clks)
            spi_xfer(8'h03, d); spi_xfer(8'h00, d); spi_xfer(8'hA5, d); spi_xfer(8'hFF, d);
            // Vec 1: oe=0xFF, out=0x5A, hold=1 (2 clks)
            spi_xfer(8'h01, d); spi_xfer(8'h00, d); spi_xfer(8'h5A, d); spi_xfer(8'hFF, d);
            // Vec 2: oe=0x0F, out=0x0C, hold=0 (1 clk — 60 MHz!)
            spi_xfer(8'h00, d); spi_xfer(8'h00, d); spi_xfer(8'h0C, d); spi_xfer(8'h0F, d);
            // Vec 3: oe=0xFF, out=0xF0, hold=4 (5 clks)
            spi_xfer(8'h04, d); spi_xfer(8'h00, d); spi_xfer(8'hF0, d); spi_xfer(8'hFF, d);
            spi_cs_high();

            spi_write_reg(REG_RLE_START_LO, 8'h00);
            spi_write_reg(REG_RLE_START_HI, 8'h00);
            spi_write_reg(REG_RLE_COUNT_LO, 8'h04);
            spi_write_reg(REG_RLE_COUNT_HI, 8'h00);

            fork
                spi_write_reg(REG_RLE_CTRL, 8'h01); // One-shot start
                begin
                    wait (uo_out[7] === 1'b1);
                    for (rle_c = 0; rle_c < 12; rle_c = rle_c + 1) begin
                        #1;
                        rle_oe_cap[rle_c]  = uio_oe;
                        rle_out_cap[rle_c] = uio_out;
                        rle_act_cap[rle_c] = uo_out[7];
                        @(posedge clk);
                    end
                    #1;
                    rle_act_end = uo_out[7];
                end
            join
            repeat (10) @(posedge clk);
            spi_read_reg(REG_RLE_CTRL, r0);

            for (rle_c = 0; rle_c < 12; rle_c = rle_c + 1) begin
                if (rle_c < 4)       begin exp_oe = 8'hFF; exp_out = 8'hA5; end
                else if (rle_c < 6)  begin exp_oe = 8'hFF; exp_out = 8'h5A; end
                else if (rle_c == 6) begin exp_oe = 8'h0F; exp_out = 8'h0C; end
                else                 begin exp_oe = 8'hFF; exp_out = 8'hF0; end
                if (!rle_act_cap[rle_c] || rle_oe_cap[rle_c] !== exp_oe || rle_out_cap[rle_c] !== exp_out) begin
                    $display("[FAIL] FW 8A (RLE): clk=%0d act=%b oe=%02x(exp %02x) out=%02x(exp %02x)",
                             rle_c, rle_act_cap[rle_c], rle_oe_cap[rle_c], exp_oe, rle_out_cap[rle_c], exp_out);
                    $fatal(1);
                end
            end
            if (rle_act_end !== 1'b0 || (r0 & 8'h03) !== 8'h02) begin
                $display("[FAIL] FW 8A (RLE): end_act=%b rle_ctrl=%02x", rle_act_end, r0);
                $fatal(1);
            end

            // --- 8B: 33-Clk Hardware Fast-Boot + Zero-Host UART -> I2C Gateway ---
            reset_chip();
            uio_od_en   = 8'b0000_1100; // Open-drain on SDA(2) & SCL(3)
            uio_ext_drv = 8'hFF;        // UART RX(1) idle HIGH; I2C pull-ups HIGH

            // Load uart_rx.hex -> Main IMEM Slot 0 (addr 0), padded to 32 words
            fd = $fopen("firmware/build/uart_rx.hex", "r");
            if (fd == 0) begin $display("[FAIL] FW 8B: cannot open uart_rx.hex"); $fatal(1); end
            spi_cs_low(); spi_xfer(CMD_WRITE_IMEM, d); spi_xfer(8'h00, d); spi_xfer(8'h00, d);
            w_cnt = 0;
            while ($fscanf(fd, "%h", w16) == 1) begin
                spi_xfer(w16[15:8], d); spi_xfer(w16[7:0], d); w_cnt = w_cnt + 1;
            end
            while (w_cnt < 32) begin
                spi_xfer(8'h00, d); spi_xfer(8'h00, d); w_cnt = w_cnt + 1;
            end
            spi_cs_high(); $fclose(fd);

            // Load i2c_master.hex -> Main IMEM Slot 1 (addr 64), padded to 32 words
            fd = $fopen("firmware/build/i2c_master.hex", "r");
            if (fd == 0) begin $display("[FAIL] FW 8B: cannot open i2c_master.hex"); $fatal(1); end
            spi_cs_low(); spi_xfer(CMD_WRITE_IMEM, d); spi_xfer(8'h00, d); spi_xfer(8'h40, d);
            w_cnt = 0;
            while ($fscanf(fd, "%h", w16) == 1) begin
                spi_xfer(w16[15:8], d); spi_xfer(w16[7:0], d); w_cnt = w_cnt + 1;
            end
            while (w_cnt < 32) begin
                spi_xfer(8'h00, d); spi_xfer(8'h00, d); w_cnt = w_cnt + 1;
            end
            spi_cs_high(); $fclose(fd);

            // Trigger 33-Clock Hardware Fast-Boot: Slot 0 -> SM0, Slot 1 -> SM1
            spi_write_reg(REG_IMEM_LOAD, 8'b1_00_00000);
            repeat (45) @(posedge clk);
            spi_write_reg(REG_IMEM_LOAD, 8'b1_01_00001);
            repeat (45) @(posedge clk);

            spi_write_reg(REG_SM_RESET, 8'hFF);
            spi_set_clkdiv(2'd0, 16'd65, 8'd27, 1'b0, 3'd0); // SM0: 115,200 bps UART RX
            spi_set_clkdiv(2'd1, 16'd15, 8'd0,  1'b0, 3'd0); // SM1: 400 kHz I2C Master
            spi_write_reg(REG_SM_SEL, 8'b0000_01_01);        // Gateway: SM0 RX -> SM1 TX; active_sm=1

            gw_tx_byte = 8'h5A;
            gw_i2c_got = 8'h00; gw_start_ok = 1'b0; gw_stop_ok = 1'b0; gw_od_viol = 1'b0;
            gw_mon_clks = 0;

            spi_write_reg(REG_SM_RUN, 8'h03); // Launch SM0 & SM1; ZERO host SPI commands during bridge!
            fork
                // External UART 8N1 transmitter driving uio[1] (521 clks/bit = 115,163 bps)
                begin
                    repeat (120) @(posedge clk);
                    uio_ext_drv[1] = 1'b0; repeat (521) @(posedge clk); // Start bit
                    for (gw_b = 0; gw_b < 8; gw_b = gw_b + 1) begin
                        uio_ext_drv[1] = gw_tx_byte[gw_b];
                        repeat (521) @(posedge clk);
                    end
                    uio_ext_drv[1] = 1'b1; repeat (521) @(posedge clk); // Stop bit
                end
                // External I2C slave responder on uio[3:2]
                begin
                    wait (uio_in[3] === 1'b1 && uio_in[2] === 1'b1);
                    @(negedge uio_in[2]);
                    if (uio_in[3] === 1'b1) gw_start_ok = 1'b1;
                    for (gw_b = 7; gw_b >= 0; gw_b = gw_b - 1) begin
                        @(posedge uio_in[3]);
                        gw_i2c_got[gw_b] = uio_in[2];
                        @(negedge uio_in[3]);
                    end
                    uio_ext_drv[2] = 1'b0; // Slave ACK
                    @(posedge uio_in[3]);
                    @(negedge uio_in[3]);
                    uio_ext_drv[2] = 1'b1;
                    @(posedge uio_in[3]);
                    @(posedge uio_in[2]);
                    if (uio_in[3] === 1'b1) gw_stop_ok = 1'b1;
                end
                // Open-drain safety monitor
                begin
                    while (!gw_stop_ok && gw_mon_clks < 15000) begin
                        @(posedge clk);
                        if ((uio_out[3:2] & uio_oe[3:2]) !== 2'b00) gw_od_viol = 1'b1;
                        gw_mon_clks = gw_mon_clks + 1;
                    end
                end
            join
            repeat (100) @(posedge clk);
            spi_write_reg(REG_SM_RUN, 8'h00);
            spi_cs_low(); spi_xfer(CMD_READ_RX, d); spi_xfer(8'hFF, gw_ack); spi_cs_high();

            if (!gw_start_ok || !gw_stop_ok || gw_od_viol || gw_i2c_got !== gw_tx_byte || gw_ack[0] !== 1'b0) begin
                $display("[FAIL] FW 8B (Gateway): start=%b stop=%b od_viol=%b got=%02x ack=%b",
                         gw_start_ok, gw_stop_ok, gw_od_viol, gw_i2c_got, gw_ack[0]);
                $fatal(1);
            end
            $display("[PASS] FW 8: RLE Bus Replay (60 MHz zero-bubble) + Fast-Boot + Zero-Host UART->I2C Gateway (0x5A + ACK)");
            pass_count = pass_count + 1;
        end

        // ---------------------------------------------------------------------
        // 9. QUAD-CORE CONCURRENT MULTI-PROTOCOL ENGINE (ALL 4 CORES @ 60 MHz):
        //    SM0: 10.0 Mbps 10BASE-T Ethernet TX (64B frame via TX Packet DMA + CRC-32)
        //    SM1: 100.0 ns (6-clk) IEEE 802.3 NLP Keepalive (yields during TX, fires on idle)
        //    SM2: 10.0 Mbps 10BASE-T Ethernet RX (0xD5 SFD + RX Ring DMA + 24b Timestamps)
        //    SM3:  5.0 MHz Full-Duplex SPI Master (uo_out[6] SCLK + uio[5:3]) IN PARALLEL!
        // ---------------------------------------------------------------------
        begin : fw9_quad_blk
            integer q_i, q_b, nlp_clks;
            logic [7:0]  q_spi_tx   [0:3];
            logic [7:0]  q_spi_rx   [0:3];
            logic [7:0]  q_spi_mosi [0:3];
            logic [7:0]  q_spi_miso [0:3];
            logic [7:0]  desc_hi, desc_len_lo, desc_len_hi;
            logic [7:0]  ts_ctrl, s0, s1, s2, e0, e1, e2;
            logic [23:0] ts_sof, ts_eof, ts_dur;
            logic [7:0]  rx_first, rx_last;
            logic [11:0] desc_len;

            reset_chip();
            load_hex_to_l0(2'd0, "firmware/build/eth_10baset_tx.hex");
            load_hex_to_l0(2'd1, "firmware/build/eth_10baset_nlp.hex");
            load_hex_to_l0(2'd2, "firmware/build/eth_10baset_rx.hex");
            load_hex_to_l0(2'd3, "firmware/build/spi_aux_master.hex");

            spi_write_reg(REG_COPROC_CFG,  8'b1_1_1_1_00_01); // Diff, TxPin, SFD, TP_IDL, ETH32, Manch
            spi_write_reg(REG_COPROC_CFG2, 8'b010_1_0011);    // rx_pin=2, coproc_lb=1, half=3 (10 Mbps)
            spi_write_reg(REG_SM_RESET,    8'hFF);

            spi_set_clkdiv(2'd0, 16'd1, 8'd0, 1'b0, 3'd0); // SM0: 10BASE-T TX
            spi_set_clkdiv(2'd1, 16'd1, 8'd0, 1'b0, 3'd0); // SM1: 100.0 ns NLP Keepalive
            spi_set_clkdiv(2'd2, 16'd1, 8'd0, 1'b0, 3'd0); // SM2: 10BASE-T RX
            spi_set_clkdiv(2'd3, 16'd3, 8'd0, 1'b0, 3'd0); // SM3: 5.0 MHz SPI Aux Master

            // Write 68-byte Ethernet TX buffer (7B 0x55 + 0xD5 + 60B payload) into TX DMEM 0x000
            spi_cs_low();
            spi_xfer(CMD_WRITE_DMEM, d);
            spi_xfer(8'h00, d); spi_xfer(8'h00, d);
            for (q_i = 0; q_i < 7; q_i = q_i + 1) spi_xfer(8'h55, d);
            spi_xfer(8'hD5, d);
            for (q_i = 0; q_i < 60; q_i = q_i + 1) spi_xfer(8'h30 + q_i[7:0], d);
            spi_cs_high();

            // TX DMA -> SM0, SM2 -> RX DMA, active_sm = SM3 (for concurrent SPI TX/RX FIFO!)
            spi_write_reg(REG_SM_SEL, 8'b00_0_1_00_11);
            q_spi_tx[0] = 8'hDE; q_spi_tx[1] = 8'hAD; q_spi_tx[2] = 8'hBE; q_spi_tx[3] = 8'hEF;
            q_spi_rx[0] = 8'h12; q_spi_rx[1] = 8'h34; q_spi_rx[2] = 8'h56; q_spi_rx[3] = 8'h78;
            spi_cs_low();
            spi_xfer(CMD_WRITE_TX, d);
            for (q_i = 0; q_i < 4; q_i = q_i + 1) spi_xfer(q_spi_tx[q_i], d);
            spi_cs_high();

            // Arm RX DMA, Clear 24-bit Timestamps, Arm TX DMA (68 bytes)
            spi_write_reg(REG_RX_DMA_CTRL, 8'h02);
            spi_write_reg(REG_RX_DMA_CTRL, 8'h01);
            spi_write_reg(REG_TS_CTRL,     8'h01);
            spi_write_reg(REG_TX_DMA_BASE_LO, 8'h00);
            spi_write_reg(REG_TX_DMA_BASE_HI, 8'h00);
            spi_write_reg(REG_TX_DMA_LEN_LO,  8'd68);
            spi_write_reg(REG_TX_DMA_LEN_HI,  8'h00);
            spi_write_reg(REG_TX_DMA_CTRL,    8'h01);

            nlp_clks = 0;
            fork
                // Launch ALL 4 CORES SIMULTANEOUSLY!
                spi_write_reg(REG_SM_RUN, 8'h0F);

                // Monitor A: External SPI Mode 0 Slave on SM3 (uo_out[6]=SCLK, uio[3]=CS_N, uio[4]=MOSI, uio[5]=MISO)
                begin
                    wait (uio_oe[3] === 1'b1 && uio_out[3] === 1'b1);
                    for (q_i = 0; q_i < 4; q_i = q_i + 1) begin
                        @(negedge uio_out[3]);
                        uio_ext_drv[5] = q_spi_rx[q_i][7];
                        for (q_b = 7; q_b >= 0; q_b = q_b - 1) begin
                            @(posedge uo_out[6]);
                            q_spi_mosi[q_i][q_b] = uio_out[4];
                            @(negedge uo_out[6]);
                            if (q_b > 0) uio_ext_drv[5] = q_spi_rx[q_i][q_b - 1];
                        end
                        @(posedge uio_out[3]);
                    end
                end

                // Monitor B: Wait for SM0 Ethernet TX to finish, then measure SM1's 100.0 ns (6-clk) NLP pulse!
                begin
                    wait (uo_out[7] === 1'b1);
                    wait (uo_out[7] === 1'b0);
                    wait (uio_out[1:0] === 2'b00);
                    wait (uio_out[1:0] === 2'b01 && uio_oe[1:0] === 2'b11);
                    while (uio_out[1:0] === 2'b01 && uio_oe[1:0] === 2'b11 && nlp_clks < 20) begin
                        nlp_clks = nlp_clks + 1;
                        @(posedge clk);
                        #1;
                    end
                end
            join

            repeat (40) @(posedge clk);
            spi_write_reg(REG_SM_RUN, 8'h00);

            // Readback 1: SM3 SPI MISO bytes
            spi_cs_low(); spi_xfer(CMD_READ_RX, d);
            for (q_i = 0; q_i < 4; q_i = q_i + 1) spi_xfer(8'hFF, q_spi_miso[q_i]);
            spi_cs_high();

            // Readback 2: SM2 Ethernet RX Descriptor + 24-bit Timestamps + First/Last Payload Byte
            spi_read_reg(REG_RX_DESC_START_HI, desc_hi);
            spi_read_reg(REG_RX_DESC_LEN_LO,   desc_len_lo);
            spi_read_reg(REG_RX_DESC_LEN_HI,   desc_len_hi);
            desc_len = {desc_len_hi[3:0], desc_len_lo};

            spi_read_reg(REG_TS_CTRL,  ts_ctrl);
            spi_read_reg(REG_TS_SOF_0, s0); spi_read_reg(REG_TS_SOF_1, s1); spi_read_reg(REG_TS_SOF_2, s2);
            spi_read_reg(REG_TS_EOF_0, e0); spi_read_reg(REG_TS_EOF_1, e1); spi_read_reg(REG_TS_EOF_2, e2);
            ts_sof = {s2, s1, s0};
            ts_eof = {e2, e1, e0};
            ts_dur = ts_eof - ts_sof;

            spi_cs_low();
            spi_xfer(CMD_READ_DMEM, d); spi_xfer(8'h08, d); spi_xfer(8'h00, d); spi_xfer(8'h00, d);
            spi_xfer(8'hFF, rx_first);
            for (q_i = 1; q_i < 59; q_i = q_i + 1) spi_xfer(8'hFF, d);
            spi_xfer(8'hFF, rx_last);
            spi_cs_high();

            // Verify ALL 4 CORES simultaneously!
            for (q_i = 0; q_i < 4; q_i = q_i + 1) begin
                if (q_spi_mosi[q_i] !== q_spi_tx[q_i] || q_spi_miso[q_i] !== q_spi_rx[q_i]) begin
                    $display("[FAIL] FW 9 (SM3 SPI): idx=%0d mosi=%02x miso=%02x", q_i, q_spi_mosi[q_i], q_spi_miso[q_i]);
                    $fatal(1);
                end
            end
            if ((desc_hi & 8'hC0) !== 8'hC0 || desc_len !== 12'd64 ||
                rx_first !== 8'h30 || rx_last !== (8'h30 + 8'd59) ||
                ts_ctrl[1:0] !== 2'b11 || ts_dur < 24'd3000 || nlp_clks !== 6) begin
                $display("[FAIL] FW 9 (Quad-Core): desc_hi=%02x len=%0d first=%02x last=%02x ts=%0d nlp=%0d",
                         desc_hi, desc_len, rx_first, rx_last, ts_dur, nlp_clks);
                $fatal(1);
            end
            $display("[PASS] FW 9: QUAD-CORE CONCURRENT (SM0 Eth-TX + SM1 %0d-clk 100ns NLP + SM2 Eth-RX/CRC32/TS=%0d + SM3 5MHz SPI)",
                     nlp_clks, ts_dur);
            pass_count = pass_count + 1;
        end

        $display("========================================================================");
        $display(" ALL %0d ASSEMBLED v2.2 FIRMWARE SUITES PASSED AT 60 MHz!", pass_count);
        $display("========================================================================");
        $finish;
    end

endmodule : tb_firmware_v2

`default_nettype wire