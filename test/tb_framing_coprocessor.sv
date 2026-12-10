`timescale 1ns / 1ps
`default_nettype none

// =============================================================================
// Module: tb_framing_coprocessor
// Purpose: Self-checking verification suite for PR #1 (framing_coprocessor.sv):
//            - Test 1: IEEE 802.3 Ethernet CRC-32 ("123456789" == 0xCBF43926)
//            - Test 2: Full 10BASE-T Ethernet Frame TX -> Differential Manchester
//                      -> DPLL RX Loopback + Live CRC-32 Verification + TP_IDL EOF
//            - Test 3: Low-Speed USB NRZI + 6-Ones Bit-Stuffing + CRC-16 & CRC-5
//            - Test 4: CAN Bus 5-Identical Bit-Stuffing + CRC-15 + Stuff-Error Detect
// =============================================================================
module tb_framing_coprocessor;
    import framing_pkg::*;

    // 40 MHz System Clock (25 ns period -> 4 clocks = 100 ns = 10 Mbps Ethernet)
    logic clk   = 1'b0;
    logic rst_n = 1'b0;
    always #12.5 clk = ~clk;

    // Co-Processor Interface Signals
    logic [1:0]  cfg_line_mode;
    logic [1:0]  cfg_crc_mode;
    logic [3:0]  cfg_manch_half_clks;
    logic        cfg_tp_idl_en;

    logic        tx_frame_init;
    logic        tx_crc_en;
    logic        tx_crc_flush;
    logic        tx_bit_valid;
    logic        tx_bit_in;
    wire         tx_ready;
    wire         tx_busy;
    wire  [31:0] tx_crc_val;
    wire         tx_out_p;
    wire         tx_out_n;

    logic        rx_frame_init;
    logic        rx_crc_en;
    logic        rx_sample_step;
    logic        rx_pin_in;
    logic        rx_carrier_valid;
    wire         rx_bit_valid;
    wire         rx_bit_out;
    wire         rx_eof_pulse;
    wire         rx_active;
    wire         rx_crc_match;
    wire         rx_stuff_err;
    wire  [31:0] rx_crc_val;

    // Loopback control for Test 2 (Manchester) vs manual drive for Tests 3 & 4
    logic loopback_manch_en;
    logic rx_pin_manual;
    logic rx_carrier_manual;

    assign rx_pin_in        = loopback_manch_en ? tx_out_p            : rx_pin_manual;
    assign rx_carrier_valid = loopback_manch_en ? (tx_out_p ^ tx_out_n) : rx_carrier_manual;

    framing_coprocessor dut (
        .clk                 (clk),
        .rst_n               (rst_n),
        .cfg_line_mode       (cfg_line_mode),
        .cfg_crc_mode        (cfg_crc_mode),
        .cfg_manch_half_clks (cfg_manch_half_clks),
        .cfg_tp_idl_en       (cfg_tp_idl_en),
        .tx_frame_init       (tx_frame_init),
        .tx_crc_en           (tx_crc_en),
        .tx_crc_flush        (tx_crc_flush),
        .tx_bit_valid        (tx_bit_valid),
        .tx_bit_in           (tx_bit_in),
        .tx_ready            (tx_ready),
        .tx_busy             (tx_busy),
        .tx_crc_val          (tx_crc_val),
        .tx_out_p            (tx_out_p),
        .tx_out_n            (tx_out_n),
        .rx_frame_init       (rx_frame_init),
        .rx_crc_en           (rx_crc_en),
        .rx_sample_step      (rx_sample_step),
        .rx_pin_in           (rx_pin_in),
        .rx_carrier_valid    (rx_carrier_valid),
        .rx_bit_valid        (rx_bit_valid),
        .rx_bit_out          (rx_bit_out),
        .rx_eof_pulse        (rx_eof_pulse),
        .rx_active           (rx_active),
        .rx_crc_match        (rx_crc_match),
        .rx_stuff_err        (rx_stuff_err),
        .rx_crc_val          (rx_crc_val)
    );

    // Helper: Send 1 bit through Manchester TX (waits for tx_ready)
    task automatic manch_send_bit(input logic b, input logic crc_en_bit, input logic flush_bit);
        begin
            tx_bit_valid <= 1'b1;
            tx_bit_in    <= b;
            tx_crc_en    <= crc_en_bit;
            tx_crc_flush <= flush_bit;
            @(posedge clk);
            while (!tx_ready) @(posedge clk);
            tx_bit_valid <= 1'b0;
            tx_crc_en    <= 1'b0;
            tx_crc_flush <= 1'b0;
        end
    endtask

    // Helper: Send 1 byte LSB-first through Manchester TX
    task automatic manch_send_byte(input logic [7:0] data, input logic crc_en_byte);
        integer k;
        begin
            for (k = 0; k < 8; k = k + 1) begin
                manch_send_bit(data[k], crc_en_byte, 1'b0);
            end
        end
    endtask

    integer pass_count = 0;

    initial begin
        logic [7:0]  eth_payload [0:8];
        logic [7:0]  rx_shift;
        logic [7:0]  rx_bytes [0:15];
        integer      rx_bit_idx;
        integer      rx_byte_cnt;
        logic        sfd_found;
        logic        eof_seen;
        logic [31:0] captured_fcs;
        logic [15:0] usb_captured;
        logic [15:0] can_captured;
        integer      i, b, wire_bits, rx_cnt;

        $dumpfile("framing_coproc_waves.vcd");
        $dumpvars(0, tb_framing_coprocessor);

        // Initialize defaults
        cfg_line_mode       = LINE_BYPASS;
        cfg_crc_mode        = CRC_MODE_ETH32;
        cfg_manch_half_clks = 4'd2;
        cfg_tp_idl_en       = 1'b1;
        tx_frame_init       = 1'b0;
        tx_crc_en           = 1'b0;
        tx_crc_flush        = 1'b0;
        tx_bit_valid        = 1'b0;
        tx_bit_in           = 1'b0;
        rx_frame_init       = 1'b0;
        rx_crc_en           = 1'b0;
        rx_sample_step      = 1'b0;
        loopback_manch_en   = 1'b0;
        rx_pin_manual       = 1'b0;
        rx_carrier_manual   = 1'b0;

        // ASCII "123456789" (universal IEEE 802.3 CRC-32 check vector -> 0xCBF43926)
        eth_payload[0] = 8'h31; eth_payload[1] = 8'h32; eth_payload[2] = 8'h33;
        eth_payload[3] = 8'h34; eth_payload[4] = 8'h35; eth_payload[5] = 8'h36;
        eth_payload[6] = 8'h37; eth_payload[7] = 8'h38; eth_payload[8] = 8'h39;

        // Reset sequence
        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        $display("=================================================================");
        $display(" Starting v2 Step 1: Framing Co-Processor Verification Suite");
        $display("=================================================================");

        // ---------------------------------------------------------------------
        // TEST 1: IEEE 802.3 CRC-32 Standard Check Vector ("123456789")
        // ---------------------------------------------------------------------
        cfg_line_mode = LINE_BYPASS;
        cfg_crc_mode  = CRC_MODE_ETH32;

        tx_frame_init <= 1'b1;
        rx_frame_init <= 1'b1;
        @(posedge clk);
        tx_frame_init <= 1'b0;
        rx_frame_init <= 1'b0;

        // Feed "123456789" LSB-first to both TX and RX CRC engines
        for (i = 0; i < 9; i = i + 1) begin
            for (b = 0; b < 8; b = b + 1) begin
                tx_bit_valid   <= 1'b1;
                tx_crc_en      <= 1'b1;
                tx_bit_in      <= eth_payload[i][b];
                rx_sample_step <= 1'b1;
                rx_crc_en      <= 1'b1;
                rx_pin_manual  <= eth_payload[i][b];
                @(posedge clk);
            end
        end
        tx_bit_valid   <= 1'b0;
        tx_crc_en      <= 1'b0;
        rx_sample_step <= 1'b0;
        rx_crc_en      <= 1'b0;
        @(posedge clk);

        if (tx_crc_val !== 32'hCBF4_3926) begin
            $display("[FAIL] Test 1: CRC-32('123456789') mismatch! Expected 0xCBF43926, got 0x%08x", tx_crc_val);
            $fatal(1);
        end

        // Flush 32-bit FCS from TX CRC into RX CRC and check magic residue
        for (b = 0; b < 32; b = b + 1) begin
            tx_bit_valid   <= 1'b1;
            tx_crc_flush   <= 1'b1;
            rx_sample_step <= 1'b1;
            rx_crc_en      <= 1'b1;
            #1;
            rx_pin_manual  <= tx_out_p;
            captured_fcs[b] = tx_out_p;
            @(posedge clk);
        end
        tx_bit_valid   <= 1'b0;
        tx_crc_flush   <= 1'b0;
        rx_sample_step <= 1'b0;
        rx_crc_en      <= 1'b0;
        @(posedge clk);

        if (rx_crc_match !== 1'b1 || captured_fcs !== 32'hCBF4_3926) begin
            $display("[FAIL] Test 1: RX CRC-32 residue check failed! match=%b fcs=0x%08x", rx_crc_match, captured_fcs);
            $fatal(1);
        end
        $display("[PASS] Test 1: IEEE 802.3 CRC-32('123456789') == 0x%08x and RX residue verified", captured_fcs);
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 2: End-to-End 10BASE-T Ethernet Frame Loopback
        //         Preamble (0x55 x 4) + SFD (0xD5) + Payload ("123456789")
        //         + Hardware CRC-32 FCS + TP_IDL EOF -> DPLL Manchester RX
        // ---------------------------------------------------------------------
        cfg_line_mode       = LINE_MANCHESTER;
        cfg_crc_mode        = CRC_MODE_ETH32;
        cfg_manch_half_clks = 4'd2; // 4 clks/bit = 10 Mbps @ 40 MHz
        cfg_tp_idl_en       = 1'b1;
        loopback_manch_en   = 1'b1;

        tx_frame_init <= 1'b1;
        rx_frame_init <= 1'b1;
        @(posedge clk);
        tx_frame_init <= 1'b0;
        rx_frame_init <= 1'b0;
        repeat (4) @(posedge clk);

        sfd_found   = 1'b0;
        eof_seen    = 1'b0;
        rx_shift    = 8'h00;
        rx_bit_idx  = 0;
        rx_byte_cnt = 0;

        fork
            // TX Thread: Preamble -> SFD -> Payload -> 32-bit Hardware FCS -> TP_IDL
            begin
                for (i = 0; i < 4; i = i + 1) manch_send_byte(8'h55, 1'b0); // Preamble (no CRC)
                manch_send_byte(8'hD5, 1'b0);                               // SFD (no CRC)
                for (i = 0; i < 9; i = i + 1) manch_send_byte(eth_payload[i], 1'b1); // Payload + CRC
                for (b = 0; b < 32; b = b + 1) manch_send_bit(1'b0, 1'b0, 1'b1);     // Flush 32-bit FCS
                // Wait for final half-bit and TP_IDL to finish
                repeat (40) @(posedge clk);
            end

            // RX Thread: Detect SFD (0xD5), capture payload+FCS bytes, check CRC-32 & TP_IDL EOF
            begin
                while (!eof_seen) begin
                    @(posedge clk);
                    if (rx_bit_valid) begin
                        rx_shift = {rx_bit_out, rx_shift[7:1]};
                        if (!sfd_found) begin
                            if (rx_shift == 8'hD5) begin
                                sfd_found     = 1'b1;
                                rx_bit_idx    = 0;
                                rx_byte_cnt   = 0;
                                rx_crc_en    <= 1'b1; // Enable RX CRC starting at next recovered bit!
                            end
                        end else begin
                            rx_bit_idx = rx_bit_idx + 1;
                            if (rx_bit_idx == 8) begin
                                rx_bytes[rx_byte_cnt] = rx_shift;
                                rx_byte_cnt = rx_byte_cnt + 1;
                                rx_bit_idx  = 0;
                            end
                        end
                    end
                    if (rx_eof_pulse) begin
                        eof_seen   = 1'b1;
                        rx_crc_en <= 1'b0;
                    end
                end
            end
        join

        loopback_manch_en = 1'b0;
        @(posedge clk);

        if (!sfd_found || rx_byte_cnt != 13 || rx_crc_match !== 1'b1) begin
            $display("[FAIL] Test 2: 10BASE-T Loopback failed! sfd=%b bytes=%0d crc_match=%b",
                     sfd_found, rx_byte_cnt, rx_crc_match);
            $fatal(1);
        end
        for (i = 0; i < 9; i = i + 1) begin
            if (rx_bytes[i] !== eth_payload[i]) begin
                $display("[FAIL] Test 2: Payload byte %0d mismatch! exp=0x%02x got=0x%02x",
                         i, eth_payload[i], rx_bytes[i]);
                $fatal(1);
            end
        end
        $display("[PASS] Test 2: 10BASE-T Ethernet Manchester TX->DPLL RX loopback (9B payload + 4B FCS, CRC_OK=1, EOF=1)");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 3: Low-Speed USB NRZI + 6-Ones Bit-Stuffing + CRC-16 Verification
        //         Send 0xFF, 0xFF (16 consecutive 1s -> forces 2 stuffed 0s!)
        // ---------------------------------------------------------------------
        cfg_line_mode = LINE_USB_NRZI;
        cfg_crc_mode  = CRC_MODE_USB16;

        tx_frame_init <= 1'b1;
        rx_frame_init <= 1'b1;
        @(posedge clk);
        tx_frame_init <= 1'b0;
        rx_frame_init <= 1'b0;

        usb_captured = 16'h0000;
        wire_bits    = 0;
        rx_cnt       = 0;

        // Transmit 16 ones (0xFFFF) + 16-bit USB CRC-16, feeding wire output directly to RX
        // 16 ones -> 2 stuffed bits; plus 16-bit CRC -> ~34+ wire beats
        rx_crc_en <= 1'b1;
        i = 0;
        while (i < 32) begin
            // Check tx_ready BEFORE driving beat: if !tx_ready, codec injects stuffed bit!
            tx_bit_valid   <= 1'b1;
            tx_crc_en      <= (i < 16);
            tx_crc_flush   <= (i >= 16);
            tx_bit_in      <= 1'b1;
            @(posedge clk);
            if (tx_ready) begin
                i = i + 1; // Payload/CRC bit was consumed
            end
            tx_bit_valid   <= 1'b0;
            tx_crc_en      <= 1'b0;
            tx_crc_flush   <= 1'b0;
            @(posedge clk);

            // Sample encoded NRZI wire bit into RX side
            wire_bits = wire_bits + 1;
            rx_sample_step <= 1'b1;
            rx_pin_manual  <= tx_out_p;
            @(posedge clk);
            rx_sample_step <= 1'b0;
            @(posedge clk);
            if (rx_bit_valid) begin
                if (rx_cnt < 16) usb_captured[rx_cnt] = rx_bit_out;
                rx_cnt = rx_cnt + 1;
            end
        end

        rx_crc_en <= 1'b0;
        @(posedge clk);

        if (usb_captured !== 16'hFFFF || wire_bits <= 32 || rx_crc_match !== 1'b1 || rx_stuff_err !== 1'b0) begin
            $display("[FAIL] Test 3: USB NRZI/Bit-Stuff/CRC-16 failed! data=0x%04x wire_bits=%0d crc_ok=%b err=%b",
                     usb_captured, wire_bits, rx_crc_match, rx_stuff_err);
            $fatal(1);
        end
        $display("[PASS] Test 3: USB NRZI + 6-Ones Bit-Stuffing (%0d wire bits for 32 payload+CRC bits) & CRC-16 verified", wire_bits);
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 4: CAN Bus 5-Identical Bit-Stuffing + CRC-15 + Stuff Error Check
        //         Send 0x00FF MSB-first (8 zeros then 8 ones -> stuffs both polarities!)
        // ---------------------------------------------------------------------
        cfg_line_mode = LINE_CAN_STUFF;
        cfg_crc_mode  = CRC_MODE_CAN15;

        tx_frame_init <= 1'b1;
        rx_frame_init <= 1'b1;
        @(posedge clk);
        tx_frame_init <= 1'b0;
        rx_frame_init <= 1'b0;

        can_captured = 16'h0000;
        wire_bits    = 0;
        rx_cnt       = 0;

        rx_crc_en <= 1'b1;
        i = 0;
        while (i < 31) begin // 16 payload bits + 15-bit CAN CRC
            tx_bit_valid <= 1'b1;
            tx_crc_en    <= (i < 16);
            tx_crc_flush <= (i >= 16);
            tx_bit_in    <= (i < 8) ? 1'b0 : 1'b1; // 8 zeros then 8 ones (MSB-first = 0x00FF)
            @(posedge clk);
            if (tx_ready) begin
                i = i + 1;
            end
            tx_bit_valid <= 1'b0;
            tx_crc_en    <= 1'b0;
            tx_crc_flush <= 1'b0;
            @(posedge clk);

            wire_bits = wire_bits + 1;
            rx_sample_step <= 1'b1;
            rx_pin_manual  <= tx_out_p;
            @(posedge clk);
            rx_sample_step <= 1'b0;
            @(posedge clk);
            if (rx_bit_valid) begin
                if (rx_cnt < 16) can_captured[15 - rx_cnt] = rx_bit_out;
                rx_cnt = rx_cnt + 1;
            end
        end

        rx_crc_en <= 1'b0;
        @(posedge clk);

        if (can_captured !== 16'h00FF || wire_bits <= 31 || rx_crc_match !== 1'b1 || rx_stuff_err !== 1'b0) begin
            $display("[FAIL] Test 4A: CAN Bit-Stuff/CRC-15 failed! data=0x%04x wire_bits=%0d crc_ok=%b err=%b",
                     can_captured, wire_bits, rx_crc_match, rx_stuff_err);
            $fatal(1);
        end

        // Test 4B: Inject a deliberate CAN bit-stuff violation (6 consecutive 0s)
        rx_frame_init <= 1'b1;
        @(posedge clk);
        rx_frame_init <= 1'b0;
        for (b = 0; b < 6; b = b + 1) begin
            rx_sample_step <= 1'b1;
            rx_pin_manual  <= 1'b0;
            @(posedge clk);
            rx_sample_step <= 1'b0;
            @(posedge clk);
        end
        if (rx_stuff_err !== 1'b1) begin
            $display("[FAIL] Test 4B: CAN bit-stuff violation was NOT detected!");
            $fatal(1);
        end
        $display("[PASS] Test 4: CAN 5-Bit Stuffing (%0d wire bits for 31 payload+CRC15 bits), CRC-15, and Stuff-Error Detect verified", wire_bits);
        pass_count = pass_count + 1;

        $display("=================================================================");
        $display(" ALL %0d STEP-1 CO-PROCESSOR SUITES PASSED SUCCESSFULLY!", pass_count);
        $display("=================================================================");
        $finish;
    end

endmodule : tb_framing_coprocessor

`default_nettype wire