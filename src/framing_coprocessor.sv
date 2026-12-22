`default_nettype none

// =============================================================================
// Package: framing_pkg
// Purpose: Defines configuration modes and constants for the v2 Protocol
//          Framing Co-Processor (CRC-32/16/15/5, 10BASE-T Manchester Codec
//          with DPLL edge-lock, and USB/CAN NRZI + Bit-Stuffer/Unstuffer).
// =============================================================================
`ifndef SYNTHESIS
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off UNUSED */
package framing_pkg;

    // Selectable Hardware CRC Modes (all share a single 32-bit LFSR register)
    typedef enum logic [1:0] {
        CRC_MODE_ETH32 = 2'd0, // IEEE 802.3 Ethernet CRC-32 (LSB-first, poly 0xEDB88320, inv)
        CRC_MODE_USB16 = 2'd1, // USB 1.1/2.0 Data CRC-16    (LSB-first, poly 0xA001, inv)
        CRC_MODE_USB5  = 2'd2, // USB 1.1/2.0 Token CRC-5    (LSB-first, poly 0x14, inv)
        CRC_MODE_CAN15 = 2'd3  // ISO 11898 CAN Bus CRC-15   (MSB-first, poly 0x4599, non-inv)
    } crc_mode_e;

    // Selectable Line-Coding Modes
    typedef enum logic [1:0] {
        LINE_BYPASS     = 2'd0, // Direct passthrough (UART / SPI / I2C / JTAG)
        LINE_MANCHESTER = 2'd1, // IEEE 802.3 10BASE-T differential Manchester (TX+/TX-)
        LINE_USB_NRZI   = 2'd2, // Low-Speed USB: NRZI + bit-stuffing after 6 consecutive 1s
        LINE_CAN_STUFF  = 2'd3  // CAN Bus: Non-NRZI + bit-stuffing after 5 identical bits
    } line_mode_e;

endpackage : framing_pkg
/* verilator lint_on UNUSED */
/* verilator lint_on UNUSEDPARAM */
`endif


// =============================================================================
// Module: crc_engine
// Purpose: Multi-standard serial CRC generator & verifier sharing ONE 32-bit
//          register across Ethernet CRC-32, USB CRC-16, USB CRC-5, and CAN CRC-15.
//          - Assert `init` for 1 cycle to seed the register for the chosen mode.
//          - Assert `bit_en` with `bit_in` to accumulate 1 bit per clock.
//          - Assert `flush_en` (with `bit_en=1`) on TX to shift out the final
//            CRC/FCS bits in wire order without LFSR feedback.
//          - On RX, feed payload + received CRC; `crc_match` asserts HIGH when
//            the remainder matches the protocol's exact magic residue.
// =============================================================================
module crc_engine (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  crc_mode,     // framing_pkg::crc_mode_e
    input  logic        init,         // Synchronous seed for start of frame
    input  logic        bit_en,       // Advance LFSR by 1 bit
    input  logic        flush_en,     // 1 = shift out FCS bit (no XOR feedback)
    input  logic        bit_in,       // Serial data bit in
    output logic        flush_bit,    // Current FCS bit to transmit onto wire
    output logic [31:0] crc_val,      // Finalized CRC value (inverted where required)
    output logic        crc_match     // 1 = RX frame + FCS passed integrity check
);
    localparam logic [1:0] CRC_MODE_ETH32 = 2'd0;
    localparam logic [1:0] CRC_MODE_USB16 = 2'd1;
    localparam logic [1:0] CRC_MODE_USB5  = 2'd2;
    localparam logic [1:0] CRC_MODE_CAN15 = 2'd3;

    logic [31:0] crc_q;
    logic        fb;

    // Feedback bit depends on LSB-first (reflected) vs MSB-first (CAN)
    always_comb begin
        case (crc_mode)
            CRC_MODE_CAN15: fb = crc_q[14] ^ bit_in;
            default:        fb = crc_q[0]  ^ bit_in;
        endcase
    end

    // Serial FCS output bit during TX flush
    always_comb begin
        case (crc_mode)
            CRC_MODE_CAN15: flush_bit = crc_q[14];
            default:        flush_bit = ~crc_q[0];
        endcase
    end

    // Finalized CRC value (for host inspection / debugging)
    always_comb begin
        case (crc_mode)
            CRC_MODE_ETH32: crc_val = ~crc_q;
            CRC_MODE_USB16: crc_val = {16'h0000, ~crc_q[15:0]};
            CRC_MODE_USB5:  crc_val = {27'd0,    ~crc_q[4:0]};
            CRC_MODE_CAN15: crc_val = {17'd0,     crc_q[14:0]};
            default:        crc_val = 32'h0000_0000;
        endcase
    end

    // Hardware magic residue check after feeding payload + received FCS:
    //   ETH32: raw register == 0xDEBB20E3 (~crc_q == 0x2144DF1C)
    //   USB16: raw register == 0xB001     (bit-reversed 0x800D)
    //   USB5:  raw register == 5'h06      (bit-reversed 5'b01100)
    //   CAN15: raw register == 15'h0000
    always_comb begin
        case (crc_mode)
            CRC_MODE_ETH32: crc_match = (crc_q       == 32'hDEBB_20E3);
            CRC_MODE_USB16: crc_match = (crc_q[15:0] == 16'hB001);
            CRC_MODE_USB5:  crc_match = (crc_q[4:0]  == 5'h06);
            CRC_MODE_CAN15: crc_match = (crc_q[14:0] == 15'h0000);
            default:        crc_match = 1'b0;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            crc_q <= 32'hFFFF_FFFF;
        end else if (init) begin
            case (crc_mode)
                CRC_MODE_ETH32: crc_q <= 32'hFFFF_FFFF;
                CRC_MODE_USB16: crc_q <= 32'h0000_FFFF;
                CRC_MODE_USB5:  crc_q <= 32'h0000_001F;
                CRC_MODE_CAN15: crc_q <= 32'h0000_0000;
                default:        crc_q <= 32'hFFFF_FFFF;
            endcase
        end else if (bit_en) begin
            if (flush_en) begin
                // Pure shift-out of FCS bits (no feedback)
                case (crc_mode)
                    CRC_MODE_CAN15: crc_q <= {17'd0, crc_q[13:0], 1'b0};
                    default:        crc_q <= {1'b1, crc_q[31:1]};
                endcase
            end else begin
                // Normal LFSR accumulation
                case (crc_mode)
                    CRC_MODE_ETH32: begin
                        crc_q <= {1'b0, crc_q[31:1]} ^ (fb ? 32'hEDB8_8320 : 32'h0000_0000);
                    end
                    CRC_MODE_USB16: begin
                        crc_q <= {16'h0000, ({1'b0, crc_q[15:1]} ^ (fb ? 16'hA001 : 16'h0000))};
                    end
                    CRC_MODE_USB5: begin
                        crc_q <= {27'd0, ({1'b0, crc_q[4:1]} ^ (fb ? 5'h14 : 5'h00))};
                    end
                    CRC_MODE_CAN15: begin
                        crc_q <= {17'd0, ({crc_q[13:0], 1'b0} ^ (fb ? 15'h4599 : 15'h0000))};
                    end
                    default: crc_q <= 32'hFFFF_FFFF;
                endcase
            end
        end
    end

endmodule : crc_engine


// =============================================================================
// Module: manchester_codec
// Purpose: Full-duplex IEEE 802.3 10BASE-T Differential Manchester Codec with
//          an Edge-Synced Retriggerable DPLL Lockout Decoder.
//          At 40 MHz system clock, set clks_per_half_bit = 4'd2:
//            - 1 half-bit = 2 clocks (50 ns)
//            - 1 full bit = 4 clocks (100 ns -> 10.0 Mbps)
//          Encoding (IEEE 802.3):
//            - Data '0' -> First half (TX+, TX-) = (1, 0), Second half = (0, 1)
//            - Data '1' -> First half (TX+, TX-) = (0, 1), Second half = (1, 0)
//            - TP_IDL   -> Holds (1, 0) for 10 clocks at EOF, then idle (0, 0)
// =============================================================================
module manchester_codec (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       enable,
    input  logic [3:0] clks_per_half_bit, // Must be >= 2 (2 = 10 Mbps @ 40 MHz)

    // TX Stream Interface
    input  logic       tx_valid,          // Present next bit when tx_ready == 1
    input  logic       tx_bit_in,         // Raw data bit (LSB-first for Ethernet)
    input  logic       tx_tp_idl_en,      // 1 = emit TP_IDL pulse when tx_valid drops
    output logic       tx_ready,          // High when ready to accept a new bit
    output logic       tx_busy,           // High while shifting or emitting TP_IDL
    output logic       tx_p,              // Differential TX+ output (registered)
    output logic       tx_n,              // Differential TX- output (registered)

    // RX Wire & Decoded Stream Interface
    input  logic       rx_in,             // Single-ended comparator output (TX+ side)
    input  logic       rx_carrier_valid,  // Squelch/carrier detect (1 = active wire)
    output logic       rx_bit_valid,      // 1-clock strobe when a bit is recovered
    output logic       rx_bit_out,        // Recovered data bit
    output logic       rx_eof_pulse,      // 1-clock strobe when TP_IDL / EOF detected
    output logic       rx_active          // High while locked onto incoming packet
);

    // Clamp minimum clks_per_half_bit to 2 to prevent underflow
    wire [3:0] half_clks = (clks_per_half_bit < 4'd2) ? 4'd2 : clks_per_half_bit;
    wire [3:0] half_max  = half_clks - 4'd1;

    // -------------------------------------------------------------------------
    // TX Differential Manchester Encoder
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        MTX_IDLE   = 2'd0,
        MTX_HALF0  = 2'd1,
        MTX_HALF1  = 2'd2,
        MTX_TP_IDL = 2'd3
    } mtx_state_e;

    mtx_state_e mtx_state_q;
    logic       tx_cur_bit_q;
    logic [3:0] tx_cnt_q;
    logic       tx_p_q;
    logic       tx_n_q;

    assign tx_p     = tx_p_q;
    assign tx_n     = tx_n_q;
    assign tx_busy  = (mtx_state_q != MTX_IDLE);
    assign tx_ready = enable && (
        (mtx_state_q == MTX_IDLE) ||
        (mtx_state_q == MTX_HALF1 && tx_cnt_q == 4'd0)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mtx_state_q  <= MTX_IDLE;
            tx_cur_bit_q <= 1'b0;
            tx_cnt_q     <= 4'd0;
            tx_p_q       <= 1'b0;
            tx_n_q       <= 1'b0;
        end else if (!enable) begin
            mtx_state_q  <= MTX_IDLE;
            tx_cnt_q     <= 4'd0;
            tx_p_q       <= 1'b0;
            tx_n_q       <= 1'b0;
        end else begin
            case (mtx_state_q)
                MTX_IDLE: begin
                    if (tx_valid) begin
                        tx_cur_bit_q <= tx_bit_in;
                        tx_p_q       <= ~tx_bit_in; // 0->(1,0), 1->(0,1)
                        tx_n_q       <=  tx_bit_in;
                        tx_cnt_q     <= half_max;
                        mtx_state_q  <= MTX_HALF0;
                    end else begin
                        tx_p_q <= 1'b0;
                        tx_n_q <= 1'b0;
                    end
                end

                MTX_HALF0: begin
                    if (tx_cnt_q == 4'd0) begin
                        // Mid-bit transition to 2nd half: 0->(0,1), 1->(1,0)
                        tx_p_q      <=  tx_cur_bit_q;
                        tx_n_q      <= ~tx_cur_bit_q;
                        tx_cnt_q    <= half_max;
                        mtx_state_q <= MTX_HALF1;
                    end else begin
                        tx_cnt_q <= tx_cnt_q - 4'd1;
                    end
                end

                MTX_HALF1: begin
                    if (tx_cnt_q == 4'd0) begin
                        if (tx_valid) begin
                            // Back-to-back next bit with zero dead clocks
                            tx_cur_bit_q <= tx_bit_in;
                            tx_p_q       <= ~tx_bit_in;
                            tx_n_q       <=  tx_bit_in;
                            tx_cnt_q     <= half_max;
                            mtx_state_q  <= MTX_HALF0;
                        end else if (tx_tp_idl_en) begin
                            // Drive IEEE 802.3 TP_IDL positive hold (1, 0) for ~250 ns (10 clks @ 40 MHz)
                            tx_p_q      <= 1'b1;
                            tx_n_q      <= 1'b0;
                            tx_cnt_q    <= 4'd9;
                            mtx_state_q <= MTX_TP_IDL;
                        end else begin
                            tx_p_q      <= 1'b0;
                            tx_n_q      <= 1'b0;
                            mtx_state_q <= MTX_IDLE;
                        end
                    end else begin
                        tx_cnt_q <= tx_cnt_q - 4'd1;
                    end
                end

                MTX_TP_IDL: begin
                    if (tx_cnt_q == 4'd0) begin
                        tx_p_q      <= 1'b0;
                        tx_n_q      <= 1'b0;
                        mtx_state_q <= MTX_IDLE;
                    end else begin
                        tx_cnt_q <= tx_cnt_q - 4'd1;
                    end
                end

                default: mtx_state_q <= MTX_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // RX Edge-Synced DPLL Lockout Manchester Decoder
    // -------------------------------------------------------------------------
    // 2-FF input synchronizer + 1-cycle edge detector
    logic [2:0] rx_sync_q;
    logic [1:0] carrier_sync_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync_q      <= 3'b000;
            carrier_sync_q <= 2'b00;
        end else begin
            rx_sync_q      <= {rx_sync_q[1:0], rx_in};
            carrier_sync_q <= {carrier_sync_q[0], rx_carrier_valid};
        end
    end

    wire rx_level    = rx_sync_q[1];
    wire rx_edge     = (rx_sync_q[1] != rx_sync_q[2]);
    wire rx_carrier  = carrier_sync_q[1];

    // Lockout window = 1.5 * half_clks (ignores bit-boundary edges at 1.0 * half_clks,
    // accepts mid-bit edges around 2.0 * half_clks with +/-25% phase drift tolerance).
    // EOF timeout = 3.0 * half_clks (detects TP_IDL flat hold).
    wire [5:0] lockout_thr = {2'b00, half_clks} + {3'b000, half_clks[3:1]};
    wire [5:0] eof_thr     = {2'b00, half_clks} + {1'b0, half_clks, 1'b0};

    logic       rx_active_q;
    logic [5:0] rx_timer_q;

    assign rx_active = rx_active_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_active_q  <= 1'b0;
            rx_timer_q   <= 6'd0;
            rx_bit_valid <= 1'b0;
            rx_bit_out   <= 1'b0;
            rx_eof_pulse <= 1'b0;
        end else if (!enable) begin
            rx_active_q  <= 1'b0;
            rx_timer_q   <= 6'd0;
            rx_bit_valid <= 1'b0;
            rx_eof_pulse <= 1'b0;
        end else begin
            rx_bit_valid <= 1'b0;
            rx_eof_pulse <= 1'b0;

            if (!rx_active_q) begin
                // Wait for carrier + first mid-bit transition (Ethernet preamble 0x55 starts with LSB=1)
                if (rx_carrier && rx_edge) begin
                    rx_active_q  <= 1'b1;
                    rx_bit_valid <= 1'b1;
                    rx_bit_out   <= rx_level; // Rising (0->1) = 1, Falling (1->0) = 0
                    rx_timer_q   <= 6'd1;
                end
            end else begin
                if (!rx_carrier) begin
                    // Carrier dropped cleanly -> EOF
                    rx_active_q  <= 1'b0;
                    rx_eof_pulse <= 1'b1;
                    rx_timer_q   <= 6'd0;
                end else if (rx_edge && (rx_timer_q >= lockout_thr)) begin
                    // Valid mid-bit transition -> recover bit and resync DPLL timer!
                    rx_bit_valid <= 1'b1;
                    rx_bit_out   <= rx_level;
                    rx_timer_q   <= 6'd1;
                end else if (rx_timer_q >= eof_thr) begin
                    // No mid-bit transition for 1.5 bit times -> TP_IDL End-of-Frame!
                    rx_active_q  <= 1'b0;
                    rx_eof_pulse <= 1'b1;
                    rx_timer_q   <= 6'd0;
                end else begin
                    rx_timer_q <= rx_timer_q + 6'd1;
                end
            end
        end
    end

endmodule : manchester_codec


// =============================================================================
// Module: nrzi_bitstuff_codec
// Purpose: Hardware NRZI Encoder/Decoder & Bit-Stuffer/Unstuffer for:
//            - Low-Speed USB (nrzi_en=1, can_mode=0, stuff_limit=6):
//                Stuffs a '0' after 6 consecutive '1's; NRZI toggles on '0'.
//            - CAN Bus (nrzi_en=0, can_mode=1, stuff_limit=5):
//                Stuffs inverse bit after 5 consecutive identical bits; stuffed
//                bit counts as the 1st bit of the opposite-polarity run.
// =============================================================================
module nrzi_bitstuff_codec (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       init,          // Reset NRZI state & run counters at SOF
    input  logic       nrzi_en,       // 1 = USB NRZI, 0 = raw polarity (CAN)
    input  logic       can_mode,      // 0 = count '1's only (USB), 1 = count any run (CAN)
    input  logic [2:0] stuff_limit,   // 6 for USB, 5 for CAN

    // TX Bit-Stuffer & NRZI Encoder
    input  logic       tx_step,       // Advance TX by 1 wire bit time
    input  logic       tx_bit_in,     // Next unstuffed payload bit
    output logic       tx_stall_req,  // 1 = current tx_step will inject a stuffed bit (hold payload!)
    output logic       tx_wire_valid, // 1-clock strobe when tx_wire_out updates
    output logic       tx_wire_out,   // Encoded wire bit (J/K for USB, Dom/Rec for CAN)

    // RX NRZI Decoder & Bit-Unstuffer
    input  logic       rx_step,       // Advance RX by 1 sampled wire bit
    input  logic       rx_wire_in,    // Sampled wire bit
    output logic       rx_data_valid, // 1-clock strobe for genuine payload bit (0 for stuffed bit)
    output logic       rx_data_out,   // Unstuffed decoded payload bit
    output logic       rx_stuff_err   // Sticky error flag if expected stuff bit is violated
);

    // -------------------------------------------------------------------------
    // TX State
    // -------------------------------------------------------------------------
    logic [2:0] tx_run_cnt_q;
    logic       tx_last_raw_q;
    logic       tx_has_prev_q;
    logic       tx_nrzi_q;

    assign tx_stall_req = (stuff_limit != 3'd0) && (tx_run_cnt_q == stuff_limit);

    logic tx_raw_selected;
    logic tx_nrzi_next;

    always_comb begin
        if (tx_stall_req) begin
            tx_raw_selected = can_mode ? ~tx_last_raw_q : 1'b0;
        end else begin
            tx_raw_selected = tx_bit_in;
        end
        // USB NRZI: '1' holds previous wire level, '0' toggles wire level
        tx_nrzi_next = nrzi_en ? (tx_raw_selected ? tx_nrzi_q : ~tx_nrzi_q)
                               : tx_raw_selected;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_run_cnt_q  <= 3'd0;
            tx_last_raw_q <= 1'b1;
            tx_has_prev_q <= 1'b0;
            tx_nrzi_q     <= 1'b1; // USB Idle J state = 1
            tx_wire_valid <= 1'b0;
            tx_wire_out   <= 1'b1;
        end else if (init) begin
            tx_run_cnt_q  <= 3'd0;
            tx_last_raw_q <= 1'b1;
            tx_has_prev_q <= 1'b0;
            tx_nrzi_q     <= 1'b1;
            tx_wire_valid <= 1'b0;
            tx_wire_out   <= 1'b1;
        end else begin
            tx_wire_valid <= 1'b0;

            if (tx_step) begin
                tx_wire_valid <= 1'b1;
                tx_wire_out   <= tx_nrzi_next;
                tx_nrzi_q     <= tx_nrzi_next;

                if (tx_stall_req) begin
                    // Stuffed bit transmitted
                    if (can_mode) begin
                        tx_run_cnt_q  <= 3'd1;
                        tx_last_raw_q <= tx_raw_selected;
                        tx_has_prev_q <= 1'b1;
                    end else begin
                        tx_run_cnt_q  <= 3'd0;
                    end
                end else begin
                    // Normal payload bit transmitted
                    if (can_mode) begin
                        if (!tx_has_prev_q || (tx_bit_in != tx_last_raw_q)) begin
                            tx_run_cnt_q  <= 3'd1;
                            tx_last_raw_q <= tx_bit_in;
                            tx_has_prev_q <= 1'b1;
                        end else begin
                            tx_run_cnt_q <= tx_run_cnt_q + 3'd1;
                        end
                    end else begin
                        if (tx_bit_in == 1'b1) begin
                            tx_run_cnt_q <= tx_run_cnt_q + 3'd1;
                        end else begin
                            tx_run_cnt_q <= 3'd0;
                        end
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // RX State
    // -------------------------------------------------------------------------
    logic [2:0] rx_run_cnt_q;
    logic       rx_last_raw_q;
    logic       rx_has_prev_q;
    logic       rx_nrzi_prev_q;

    wire rx_decoded_bit = nrzi_en ? (rx_wire_in == rx_nrzi_prev_q) : rx_wire_in;
    wire rx_expect_stuff = (stuff_limit != 3'd0) && (rx_run_cnt_q == stuff_limit);
    wire rx_exp_stuff_val = can_mode ? ~rx_last_raw_q : 1'b0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_run_cnt_q   <= 3'd0;
            rx_last_raw_q  <= 1'b1;
            rx_has_prev_q  <= 1'b0;
            rx_nrzi_prev_q <= 1'b1; // USB Idle J state = 1
            rx_data_valid  <= 1'b0;
            rx_data_out    <= 1'b0;
            rx_stuff_err   <= 1'b0;
        end else if (init) begin
            rx_run_cnt_q   <= 3'd0;
            rx_last_raw_q  <= 1'b1;
            rx_has_prev_q  <= 1'b0;
            rx_nrzi_prev_q <= 1'b1;
            rx_data_valid  <= 1'b0;
            rx_data_out    <= 1'b0;
            rx_stuff_err   <= 1'b0;
        end else begin
            rx_data_valid <= 1'b0;

            if (rx_step) begin
                rx_nrzi_prev_q <= rx_wire_in;

                if (rx_expect_stuff) begin
                    // Strip stuffed bit from payload stream and validate polarity
                    rx_data_valid <= 1'b0;
                    if (rx_decoded_bit != rx_exp_stuff_val) begin
                        rx_stuff_err <= 1'b1;
                    end
                    if (can_mode) begin
                        rx_run_cnt_q  <= 3'd1;
                        rx_last_raw_q <= rx_decoded_bit;
                        rx_has_prev_q <= 1'b1;
                    end else begin
                        rx_run_cnt_q  <= 3'd0;
                    end
                end else begin
                    // Emit genuine unstuffed payload bit
                    rx_data_valid <= 1'b1;
                    rx_data_out   <= rx_decoded_bit;

                    if (can_mode) begin
                        if (!rx_has_prev_q || (rx_decoded_bit != rx_last_raw_q)) begin
                            rx_run_cnt_q  <= 3'd1;
                            rx_last_raw_q <= rx_decoded_bit;
                            rx_has_prev_q <= 1'b1;
                        end else begin
                            rx_run_cnt_q <= rx_run_cnt_q + 3'd1;
                        end
                    end else begin
                        if (rx_decoded_bit == 1'b1) begin
                            rx_run_cnt_q <= rx_run_cnt_q + 3'd1;
                        end else begin
                            rx_run_cnt_q <= 3'd0;
                        end
                    end
                end
            end
        end
    end

endmodule : nrzi_bitstuff_codec


// =============================================================================
// Module: framing_coprocessor
// Purpose: Top-level Step 1 Hardware Co-Processor combining independent TX & RX
//          CRC engines, the 10BASE-T Manchester Codec, and the USB/CAN NRZI +
//          Bit-Stuffer Codec behind a clean control/data interface ready for
//          integration into the v2 Quad-Core Execution Cluster in Step 2.
// =============================================================================
module framing_coprocessor #(
    parameter [0:0] REG_BYPASS_TX = 1'b0
) (
    input  logic        clk,
    input  logic        rst_n,

    // Configuration Registers (controlled by Host SPI or Core MOV_COPROC)
    input  logic [1:0]  cfg_line_mode,        // framing_pkg::line_mode_e
    input  logic [1:0]  cfg_crc_mode,         // framing_pkg::crc_mode_e
    input  logic [3:0]  cfg_manch_half_clks,  // Clocks per Manchester half-bit (2 @ 40 MHz)
    input  logic        cfg_tp_idl_en,        // Enable 10BASE-T TP_IDL EOF hold

    // TX Control & Serial Stream (from SM0 OSR / DMA)
    input  logic        tx_frame_init,        // Reset TX CRC & bit-stuffer at SOF
    input  logic        tx_crc_en,            // 1 = accumulate TX bits into CRC
    input  logic        tx_crc_flush,         // 1 = mux TX CRC FCS bits onto line coder
    input  logic        tx_bit_valid,         // Present payload bit (or clock flush bit)
    input  logic        tx_bit_in,            // Payload bit from OSR
    output logic        tx_ready,             // Ready for next TX bit (low during bit-stuff stall)
    output logic        tx_busy,              // Line coder active
    output logic [31:0] tx_crc_val,           // Live TX CRC register value
    output logic        tx_out_p,             // Primary TX wire / differential TX+ / USB D+
    output logic        tx_out_n,             // Differential TX- / USB D-

    // RX Control & Serial Stream (to SM2 ISR / DMA)
    input  logic        rx_frame_init,        // Reset RX CRC & unstuffer at SOF / SFD
    input  logic        rx_crc_en,            // 1 = accumulate decoded RX bits into CRC
    input  logic        rx_sample_step,       // Bit-sample strobe for USB/CAN/Bypass RX
    input  logic        rx_pin_in,            // External RX pad input
    input  logic        rx_carrier_valid,     // Squelch/carrier detect for Manchester RX
    output logic        rx_bit_valid,         // 1-clock strobe for decoded payload bit
    output logic        rx_bit_out,           // Decoded payload bit -> ISR
    output logic        rx_eof_pulse,         // 10BASE-T TP_IDL EOF detected
    output logic        rx_active,            // Manchester DPLL locked
    output logic        rx_crc_match,         // 1 = RX CRC verified against magic residue
    output logic        rx_stuff_err,         // 1 = USB/CAN bit-stuffing violation detected
    output logic [31:0] rx_crc_val            // Live RX CRC register value
);
    localparam logic [1:0] LINE_MANCHESTER = 2'd1;
    localparam logic [1:0] LINE_USB_NRZI   = 2'd2;
    localparam logic [1:0] LINE_CAN_STUFF  = 2'd3;

    wire is_manch   = (cfg_line_mode == LINE_MANCHESTER);
    wire is_usb     = (cfg_line_mode == LINE_USB_NRZI);
    wire is_can     = (cfg_line_mode == LINE_CAN_STUFF);
    wire is_stuffer = is_usb || is_can;

    // -------------------------------------------------------------------------
    // TX CRC Engine (feeds Manchester or NRZI/Bit-Stuffer seamlessly)
    // -------------------------------------------------------------------------
    logic tx_crc_flush_bit;
    logic tx_manch_ready;
    logic tx_manch_busy;
    logic tx_manch_p, tx_manch_n;
    logic tx_stuff_stall;
    logic tx_stuff_valid;
    logic tx_stuff_wire;

    // Advance TX CRC only when a genuine payload/flush bit is accepted (NOT during a stuffed bit!)
    wire tx_accept_beat = is_manch   ? (tx_bit_valid && tx_manch_ready) :
                          is_stuffer ? (tx_bit_valid && !tx_stuff_stall) :
                                       tx_bit_valid;

    wire tx_crc_step    = tx_accept_beat && (tx_crc_en || tx_crc_flush);
    wire tx_coder_bit   = tx_crc_flush ? tx_crc_flush_bit : tx_bit_in;

    logic _unused_tx_crc_match;
    logic _unused_rx_crc_flush_bit;

    crc_engine u_tx_crc (
        .clk       (clk),
        .rst_n     (rst_n),
        .crc_mode  (cfg_crc_mode),
        .init      (tx_frame_init),
        .bit_en    (tx_crc_step),
        .flush_en  (tx_crc_flush),
        .bit_in    (tx_bit_in),
        .flush_bit (tx_crc_flush_bit),
        .crc_val   (tx_crc_val),
        .crc_match (_unused_tx_crc_match)
    );

    // -------------------------------------------------------------------------
    // 10BASE-T Differential Manchester Codec
    // -------------------------------------------------------------------------
    logic rx_manch_valid;
    logic rx_manch_bit;
    logic rx_manch_eof;
    logic rx_manch_active;

    manchester_codec u_manch (
        .clk               (clk),
        .rst_n             (rst_n),
        .enable            (is_manch),
        .clks_per_half_bit (cfg_manch_half_clks),
        .tx_valid          (is_manch && tx_bit_valid),
        .tx_bit_in         (tx_coder_bit),
        .tx_tp_idl_en      (cfg_tp_idl_en),
        .tx_ready          (tx_manch_ready),
        .tx_busy           (tx_manch_busy),
        .tx_p              (tx_manch_p),
        .tx_n              (tx_manch_n),
        .rx_in             (rx_pin_in),
        .rx_carrier_valid  (rx_carrier_valid),
        .rx_bit_valid      (rx_manch_valid),
        .rx_bit_out        (rx_manch_bit),
        .rx_eof_pulse      (rx_manch_eof),
        .rx_active         (rx_manch_active)
    );

    // -------------------------------------------------------------------------
    // USB NRZI & CAN Bit-Stuffer Codec
    // -------------------------------------------------------------------------
    logic rx_stuff_valid;
    logic rx_stuff_bit;
    wire  [2:0] cfg_stuff_limit = is_usb ? 3'd6 : (is_can ? 3'd5 : 3'd0);

    nrzi_bitstuff_codec u_nrzi_stuff (
        .clk           (clk),
        .rst_n         (rst_n),
        .init          (tx_frame_init || rx_frame_init),
        .nrzi_en       (is_usb),
        .can_mode      (is_can),
        .stuff_limit   (cfg_stuff_limit),
        .tx_step       (is_stuffer && tx_bit_valid),
        .tx_bit_in     (tx_coder_bit),
        .tx_stall_req  (tx_stuff_stall),
        .tx_wire_valid (tx_stuff_valid),
        .tx_wire_out   (tx_stuff_wire),
        .rx_step       (is_stuffer && rx_sample_step),
        .rx_wire_in    (rx_pin_in),
        .rx_data_valid (rx_stuff_valid),
        .rx_data_out   (rx_stuff_bit),
        .rx_stuff_err  (rx_stuff_err)
    );

    // -------------------------------------------------------------------------
    // TX Output Mux
    // -------------------------------------------------------------------------
    // Optional registered LINE_BYPASS TX path (breaks SM0.pc_q -> pad path at 60 MHz
    // while keeping standalone tb_framing_coprocessor combinational when REG_BYPASS_TX==0)
    wire tx_bypass_out;
    generate
        if (REG_BYPASS_TX) begin : gen_reg_bypass
            logic tx_bypass_q;
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    tx_bypass_q <= 1'b0;
                end else if (tx_frame_init) begin
                    tx_bypass_q <= 1'b0;
                end else if (tx_bit_valid) begin
                    tx_bypass_q <= tx_coder_bit;
                end
            end
            assign tx_bypass_out = tx_bypass_q;
        end else begin : gen_comb_bypass
            assign tx_bypass_out = tx_coder_bit;
        end
    endgenerate

    assign tx_ready = is_manch   ? tx_manch_ready :
                      is_stuffer ? ~tx_stuff_stall :
                                   1'b1;

    assign tx_busy  = is_manch   ? tx_manch_busy :
                      is_stuffer ? tx_stuff_valid :
                                   1'b0;

    always_comb begin
        case (cfg_line_mode)
            LINE_MANCHESTER: begin
                tx_out_p = tx_manch_p;
                tx_out_n = tx_manch_n;
            end
            LINE_USB_NRZI: begin
                // Differential USB D+/D- (J/K complementary signaling)
                tx_out_p =  tx_stuff_wire;
                tx_out_n = ~tx_stuff_wire;
            end
            LINE_CAN_STUFF: begin
                tx_out_p = tx_stuff_wire;
                tx_out_n = 1'b0;
            end
            default: begin
                tx_out_p = tx_bypass_out;
                tx_out_n = 1'b0;
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // RX Output Mux & Dedicated RX CRC Engine
    // -------------------------------------------------------------------------
    assign rx_bit_valid = is_manch   ? rx_manch_valid :
                          is_stuffer ? rx_stuff_valid :
                                       rx_sample_step;

    assign rx_bit_out   = is_manch   ? rx_manch_bit :
                          is_stuffer ? rx_stuff_bit :
                                       rx_pin_in;

    assign rx_eof_pulse = is_manch ? rx_manch_eof    : 1'b0;
    assign rx_active    = is_manch ? rx_manch_active : 1'b0;

    crc_engine u_rx_crc (
        .clk       (clk),
        .rst_n     (rst_n),
        .crc_mode  (cfg_crc_mode),
        .init      (rx_frame_init),
        .bit_en    (rx_bit_valid && rx_crc_en),
        .flush_en  (1'b0),
        .bit_in    (rx_bit_out),
        .flush_bit (_unused_rx_crc_flush_bit),
        .crc_val   (rx_crc_val),
        .crc_match (rx_crc_match)
    );

endmodule : framing_coprocessor

`default_nettype wire
