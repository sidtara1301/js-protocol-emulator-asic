`default_nettype none

module fv_crc (
    input  wire clk,
    input  wire rst_n,
    input  wire bit_in
);

    // Symbolically verify ALL 4 CRC standards simultaneously:
    //   0 = ETH CRC-32, 1 = USB CRC-16, 2 = USB CRC-5, 3 = CAN CRC-15
    (* anyconst *) wire [1:0] f_mode;
    (* anyconst *) wire [3:0] f_payload_len;
    (* anyconst *) wire [5:0] f_err_idx;

    wire [5:0] f_fcs_bits = (f_mode == 2'd0) ? 6'd32 :
                            (f_mode == 2'd1) ? 6'd16 :
                            (f_mode == 2'd2) ? 6'd5  : 6'd15;
    wire [5:0] f_total_bits = {2'd0, f_payload_len} + f_fcs_bits;

    reg f_init = 1'b1;
    always @(posedge clk) f_init <= 1'b0;

    always @(*) begin
        assume (f_payload_len <= 4'd8);
        assume (f_err_idx < f_total_bits);
        if (f_init) assume (!rst_n);
        else        assume (rst_n);
    end

    localparam logic [1:0] ST_INIT    = 2'd0;
    localparam logic [1:0] ST_PAYLOAD = 2'd1;
    localparam logic [1:0] ST_FLUSH   = 2'd2;
    localparam logic [1:0] ST_DONE    = 2'd3;

    reg [1:0] st;
    reg [5:0] phase_cnt;
    reg [5:0] total_cnt;

    wire crc_init     = (st == ST_INIT);
    wire crc_bit_en   = (st == ST_PAYLOAD) || (st == ST_FLUSH);
    wire tx_flush_en  = (st == ST_FLUSH);

    wire        tx_flush_bit;
    wire [31:0] tx_crc_val;
    wire        tx_crc_match;

    wire        rx_clean_flush_bit;
    wire [31:0] rx_clean_val;
    wire        rx_clean_match;

    wire        rx_corrupt_flush_bit;
    wire [31:0] rx_corrupt_val;
    wire        rx_corrupt_match;

    wire wire_bit        = (st == ST_FLUSH) ? tx_flush_bit : bit_in;
    wire wire_bit_corrupt= wire_bit ^ (total_cnt == f_err_idx);

    crc_engine u_tx (
        .clk       (clk),
        .rst_n     (rst_n),
        .crc_mode  (f_mode),
        .init      (crc_init),
        .bit_en    (crc_bit_en),
        .flush_en  (tx_flush_en),
        .bit_in    (bit_in),
        .flush_bit (tx_flush_bit),
        .crc_val   (tx_crc_val),
        .crc_match (tx_crc_match)
    );

    crc_engine u_rx_clean (
        .clk       (clk),
        .rst_n     (rst_n),
        .crc_mode  (f_mode),
        .init      (crc_init),
        .bit_en    (crc_bit_en),
        .flush_en  (1'b0),
        .bit_in    (wire_bit),
        .flush_bit (rx_clean_flush_bit),
        .crc_val   (rx_clean_val),
        .crc_match (rx_clean_match)
    );

    crc_engine u_rx_corrupt (
        .clk       (clk),
        .rst_n     (rst_n),
        .crc_mode  (f_mode),
        .init      (crc_init),
        .bit_en    (crc_bit_en),
        .flush_en  (1'b0),
        .bit_in    (wire_bit_corrupt),
        .flush_bit (rx_corrupt_flush_bit),
        .crc_val   (rx_corrupt_val),
        .crc_match (rx_corrupt_match)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st        <= ST_INIT;
            phase_cnt <= 6'd0;
            total_cnt <= 6'd0;
        end else begin
            case (st)
                ST_INIT: begin
                    phase_cnt <= 6'd0;
                    total_cnt <= 6'd0;
                    st        <= (f_payload_len == 4'd0) ? ST_FLUSH : ST_PAYLOAD;
                end
                ST_PAYLOAD: begin
                    total_cnt <= total_cnt + 6'd1;
                    if (phase_cnt + 6'd1 == {2'd0, f_payload_len}) begin
                        phase_cnt <= 6'd0;
                        st        <= ST_FLUSH;
                    end else begin
                        phase_cnt <= phase_cnt + 6'd1;
                    end
                end
                ST_FLUSH: begin
                    total_cnt <= total_cnt + 6'd1;
                    if (phase_cnt + 6'd1 == f_fcs_bits) begin
                        st <= ST_DONE;
                    end else begin
                        phase_cnt <= phase_cnt + 6'd1;
                    end
                end
                ST_DONE: begin
                    st <= ST_DONE;
                end
            endcase
        end
    end

    always @(posedge clk) begin
        if (rst_n && (st == ST_DONE)) begin
            // Theorem 1: TX payload + flushed FCS ALWAYS matches RX magic residue (all 4 modes)
            a_crc_clean_match:       assert (rx_clean_match == 1'b1);
            // Theorem 2: ANY single-bit flip in payload or FCS ALWAYS fails CRC check (all 4 modes)
            a_crc_1bit_err_detected: assert (rx_corrupt_match == 1'b0);
        end

        // Non-vacuity cover witnesses proving all 4 CRC standards complete & verify
        c_eth32_pass: cover (rst_n && (st == ST_DONE) && (f_mode == 2'd0) && (f_payload_len == 4'd8));
        c_usb16_pass: cover (rst_n && (st == ST_DONE) && (f_mode == 2'd1) && (f_payload_len == 4'd8));
        c_usb5_pass:  cover (rst_n && (st == ST_DONE) && (f_mode == 2'd2) && (f_payload_len == 4'd8));
        c_can15_pass: cover (rst_n && (st == ST_DONE) && (f_mode == 2'd3) && (f_payload_len == 4'd8));
    end

endmodule
`default_nettype wire
