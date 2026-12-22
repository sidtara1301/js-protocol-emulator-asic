`default_nettype none

module fv_nrzi_bitstuff (
    input  wire clk,
    input  wire rst_n,
    input  wire init,
    input  wire tx_step,
    input  wire tx_bit_in
);

    // Symbolically select either Low-Speed USB (0) or CAN 2.0 (1)
    (* anyconst *) wire f_is_can;

    wire       nrzi_en     = ~f_is_can;
    wire       can_mode    =  f_is_can;
    wire [2:0] stuff_limit =  f_is_can ? 3'd5 : 3'd6;

    wire tx_stall_req;
    wire tx_wire_valid;
    wire tx_wire_out;
    wire rx_data_valid;
    wire rx_data_out;
    wire rx_stuff_err;

    nrzi_bitstuff_codec dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .init          (init),
        .nrzi_en       (nrzi_en),
        .can_mode      (can_mode),
        .stuff_limit   (stuff_limit),
        .tx_step       (tx_step),
        .tx_bit_in     (tx_bit_in),
        .tx_stall_req  (tx_stall_req),
        .tx_wire_valid (tx_wire_valid),
        .tx_wire_out   (tx_wire_out),
        .rx_step       (tx_wire_valid),
        .rx_wire_in    (tx_wire_out),
        .rx_data_valid (rx_data_valid),
        .rx_data_out   (rx_data_out),
        .rx_stuff_err  (rx_stuff_err)
    );

    reg f_init = 1'b1;
    always @(posedge clk) f_init <= 1'b0;
    always @(*) begin
        if (f_init) assume (!rst_n);
    end

    // 2-stage pipeline tracker matching TX (1 clk) -> RX (1 clk) loopback
    reg f_p1_payload, f_p1_stuff, f_p1_bit;
    reg f_p2_payload, f_p2_stuff, f_p2_bit;

    // Independent physical wire consecutive-identical-bit counter
    reg       f_wire_has_prev;
    reg       f_wire_last;
    reg [3:0] f_wire_run;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            f_p1_payload    <= 1'b0;
            f_p1_stuff      <= 1'b0;
            f_p1_bit        <= 1'b0;
            f_p2_payload    <= 1'b0;
            f_p2_stuff      <= 1'b0;
            f_p2_bit        <= 1'b0;
            f_wire_has_prev <= 1'b0;
            f_wire_last     <= 1'b1;
            f_wire_run      <= 4'd0;
        end else if (init) begin
            f_p1_payload    <= 1'b0;
            f_p1_stuff      <= 1'b0;
            f_p1_bit        <= 1'b0;
            f_p2_payload    <= 1'b0;
            f_p2_stuff      <= 1'b0;
            f_p2_bit        <= 1'b0;
            f_wire_has_prev <= 1'b0;
            f_wire_last     <= 1'b1;
            f_wire_run      <= 4'd0;
        end else begin
            f_p1_payload <= tx_step && !tx_stall_req;
            f_p1_stuff   <= tx_step &&  tx_stall_req;
            f_p1_bit     <= tx_bit_in;

            f_p2_payload <= f_p1_payload;
            f_p2_stuff   <= f_p1_stuff;
            f_p2_bit     <= f_p1_bit;

            if (tx_wire_valid) begin
                if (!f_wire_has_prev || (tx_wire_out != f_wire_last)) begin
                    f_wire_has_prev <= 1'b1;
                    f_wire_last     <= tx_wire_out;
                    f_wire_run      <= 4'd1;
                end else begin
                    f_wire_run <= f_wire_run + 4'd1;
                end
            end
        end
    end

    always @(posedge clk) begin
        if (rst_n) begin
            // Theorem 1: Exact TX->RX round-trip bijection (left-inverse proof)
            a_rx_valid_exact: assert (rx_data_valid == f_p2_payload);
            if (f_p2_payload) begin
                a_rx_bit_exact: assert (rx_data_out == f_p2_bit);
            end
            // Theorem 2: Stuffed bits are always stripped cleanly with zero false errors
            if (f_p2_stuff) begin
                a_stuff_stripped: assert (!rx_data_valid);
            end
            a_no_false_stuff_err: assert (!rx_stuff_err);

            // Theorem 3: Physical wire run-length safety (unbounded!)
            //   CAN 2.0:  never > 5 identical consecutive wire bits
            //   USB NRZI: never > 7 identical wire bit-times without a clock-sync edge
            if (f_is_can) begin
                a_can_max_run_5: assert (f_wire_run <= 4'd5);
            end else begin
                a_usb_max_run_7: assert (f_wire_run <= 4'd7);
            end
        end

        // Non-vacuity cover witnesses proving bit-stuffing fires & recovers cleanly in both modes
        c_can_stuff_and_recover: cover (rst_n &&  f_is_can && f_p2_stuff && !rx_stuff_err);
        c_usb_stuff_and_recover: cover (rst_n && !f_is_can && f_p2_stuff && !rx_stuff_err);
        c_can_hit_run_5:         cover (rst_n &&  f_is_can && (f_wire_run == 4'd5));
        c_usb_hit_run_7:         cover (rst_n && !f_is_can && (f_wire_run == 4'd7));
    end

endmodule
`default_nettype wire
