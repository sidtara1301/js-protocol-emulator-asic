`default_nettype none

module fv_manchester (
    input  wire clk,
    input  wire rst_n,
    input  wire tx_bit_in
);

    // Symbolically verify across 40 MHz (2), 60 MHz (3), and 80 MHz (4) half-bit rates
    (* anyconst *) wire [3:0] f_half_clks;
    (* anyconst *) wire [3:0] f_len;

    reg f_init = 1'b1;
    always @(posedge clk) f_init <= 1'b0;

    always @(*) begin
        assume ((f_half_clks >= 4'd2) && (f_half_clks <= 4'd4));
        assume ((f_len >= 4'd1) && (f_len <= 4'd4));
        if (f_init) assume (!rst_n);
        else        assume (rst_n);
    end

    reg [7:0] f_q;
    reg [3:0] f_tx_cnt;
    reg [3:0] f_rx_cnt;
    reg       f_eof_seen;

    // IEEE 802.3 10BASE-T preamble (0x55) starts with LSB = 1; all subsequent bits are symbolic
    wire cur_tx_valid = rst_n && (f_tx_cnt < f_len);
    wire cur_tx_bit   = (f_tx_cnt == 4'd0) ? 1'b1 : tx_bit_in;

    wire tx_ready, tx_busy, tx_p, tx_n;
    wire rx_bit_valid, rx_bit_out, rx_eof_pulse, rx_active;

    manchester_codec dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .enable            (1'b1),
        .clks_per_half_bit (f_half_clks),
        .tx_valid          (cur_tx_valid),
        .tx_bit_in         (cur_tx_bit),
        .tx_tp_idl_en      (1'b1),
        .tx_ready          (tx_ready),
        .tx_busy           (tx_busy),
        .tx_p              (tx_p),
        .tx_n              (tx_n),
        .rx_in             (tx_p),
        .rx_carrier_valid  (tx_busy),
        .rx_bit_valid      (rx_bit_valid),
        .rx_bit_out        (rx_bit_out),
        .rx_eof_pulse      (rx_eof_pulse),
        .rx_active         (rx_active)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            f_q        <= 8'd0;
            f_tx_cnt   <= 4'd0;
            f_rx_cnt   <= 4'd0;
            f_eof_seen <= 1'b0;
        end else begin
            if (cur_tx_valid && tx_ready) begin
                f_q[f_tx_cnt[2:0]] <= cur_tx_bit;
                f_tx_cnt           <= f_tx_cnt + 4'd1;
            end
            if (rx_bit_valid) begin
                f_rx_cnt <= f_rx_cnt + 4'd1;
            end
            if (rx_eof_pulse) begin
                f_eof_seen <= 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        // Theorem 1: Differential Pair Electrical Safety (never drive both TX+ and TX- high)
        a_diff_no_both_high: assert (!(tx_p && tx_n));
        if (rst_n && tx_busy) begin
            a_diff_complementary: assert (tx_p == ~tx_n);
        end
        if (rst_n && !tx_busy) begin
            a_idle_zero: assert (!tx_p && !tx_n);
        end

        // Theorem 2: Exact TX->RX Round-Trip Bijection (zero dropped or spurious boundary bits)
        if (rst_n && rx_bit_valid) begin
            a_rx_not_after_eof: assert (!f_eof_seen);
            a_rx_no_spurious:   assert (f_rx_cnt < f_tx_cnt);
            a_rx_bit_match:     assert (rx_bit_out == f_q[f_rx_cnt[2:0]]);
        end

        // Theorem 3: Exact TP_IDL EOF Handshake (proves fv_core_isa assume-guarantee boundary)
        if (rst_n && rx_eof_pulse) begin
            a_eof_mutex_valid:  assert (!rx_bit_valid);
            a_eof_single_pulse: assert (!f_eof_seen);
            a_eof_all_bits_rx:  assert (f_rx_cnt == f_len);
        end

        // Non-vacuity witnesses across all 3 clock rates (40 / 60 / 80 MHz)
        c_manch_40mhz_eof: cover (rst_n && (f_half_clks == 4'd2) && (f_len == 4'd4) && rx_eof_pulse && (f_rx_cnt == 4'd4));
        c_manch_60mhz_eof: cover (rst_n && (f_half_clks == 4'd3) && (f_len == 4'd4) && rx_eof_pulse && (f_rx_cnt == 4'd4));
        c_manch_80mhz_eof: cover (rst_n && (f_half_clks == 4'd4) && (f_len == 4'd4) && rx_eof_pulse && (f_rx_cnt == 4'd4));
    end

endmodule
`default_nettype wire
