`default_nettype none

module fv_sync_fifo (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear,
    input  wire       push,
    input  wire [7:0] wdata,
    input  wire       pop
);

    wire [7:0] rdata;
    wire [3:0] count;
    wire       full;
    wire       empty;
    wire       overflow;

    sync_fifo_v2 #(
        .DATA_WIDTH (8),
        .DEPTH      (8),
        .PTR_WIDTH  (3)
    ) dut (
        .clk      (clk),
        .rst_n    (rst_n),
        .clear    (clear),
        .push     (push),
        .wdata    (wdata),
        .pop      (pop),
        .rdata    (rdata),
        .count    (count),
        .full     (full),
        .empty    (empty),
        .overflow (overflow)
    );

    // Start cleanly from reset at cycle 0; rst_n is unconstrained thereafter
    reg f_init = 1'b1;
    always @(posedge clk) begin
        f_init <= 1'b0;
    end
    always @(*) begin
        if (f_init) assume (!rst_n);
    end

    // Symbolic consecutive pair of FIFO slots (unbounded two-element FIFO contract)
    (* anyconst *) wire [2:0] f_addr0;
    wire [2:0] f_addr1 = f_addr0 + 3'd1;

    reg [2:0] f_wptr;
    reg [2:0] f_rptr;
    reg [3:0] f_cnt;
    reg       f_valid0, f_valid1;
    reg [7:0] f_data0,  f_data1;
    reg       f_wrapped;

    wire f_do_pop  = pop  && (f_cnt != 4'd0);
    wire f_do_push = push && ((f_cnt != 4'd8) || f_do_pop);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            f_wptr    <= 3'd0;
            f_rptr    <= 3'd0;
            f_cnt     <= 4'd0;
            f_valid0  <= 1'b0;
            f_valid1  <= 1'b0;
            f_data0   <= 8'd0;
            f_data1   <= 8'd0;
            f_wrapped <= 1'b0;
        end else if (clear) begin
            f_wptr    <= 3'd0;
            f_rptr    <= 3'd0;
            f_cnt     <= 4'd0;
            f_valid0  <= 1'b0;
            f_valid1  <= 1'b0;
            f_wrapped <= 1'b0;
        end else begin
            case ({f_do_push, f_do_pop})
                2'b10: begin
                    f_wptr <= f_wptr + 3'd1;
                    f_cnt  <= f_cnt  + 4'd1;
                end
                2'b01: begin
                    f_rptr <= f_rptr + 3'd1;
                    f_cnt  <= f_cnt  - 4'd1;
                end
                2'b11: begin
                    f_wptr <= f_wptr + 3'd1;
                    f_rptr <= f_rptr + 3'd1;
                end
                default: ;
            endcase

            if (f_do_push && (f_wptr == 3'd7)) begin
                f_wrapped <= 1'b1;
            end

            // Track arbitrary slot 0 (simultaneous push+pop when full overwrites slot cleanly)
            if (f_do_push && (f_wptr == f_addr0)) begin
                f_valid0 <= 1'b1;
                f_data0  <= wdata;
            end else if (f_do_pop && (f_rptr == f_addr0)) begin
                f_valid0 <= 1'b0;
            end

            // Track consecutive slot 1 to prove strict FIFO ordering across wrap-around
            if (f_do_push && (f_wptr == f_addr1)) begin
                f_valid1 <= 1'b1;
                f_data1  <= wdata;
            end else if (f_do_pop && (f_rptr == f_addr1)) begin
                f_valid1 <= 1'b0;
            end
        end
    end

    always @(posedge clk) begin
        // Exact occupancy, boundary, and overflow flag invariants
        a_count_bound:   assert (count <= 4'd8);
        a_count_exact:   assert (count == f_cnt);
        a_empty_exact:   assert (empty == (f_cnt == 4'd0));
        a_full_exact:    assert (full  == (f_cnt == 4'd8));
        a_not_both:      assert (!(full && empty));
        a_overflow_flag: assert (overflow == (push && (f_cnt == 4'd8) && !pop));

        if (!rst_n) begin
            a_rst_empty: assert (empty && !full && (count == 4'd0));
        end

        // Combinational lookahead data integrity for both tracked symbolic slots
        if (rst_n && f_valid0 && (f_rptr == f_addr0)) begin
            a_data0_match: assert (rdata == f_data0);
        end
        if (rst_n && f_valid1 && (f_rptr == f_addr1)) begin
            a_data1_match: assert (rdata == f_data1);
        end

        // Non-vacuity cover witnesses
        c_reach_full:       cover (rst_n && full);
        c_full_push_pop:    cover (rst_n && full && push && pop && !overflow);
        c_overflow_blocked: cover (rst_n && overflow);
        c_wrap_and_verify:  cover (rst_n && f_wrapped && f_valid0 && f_valid1 && (f_rptr == f_addr0) && (f_data0 != f_data1));
        c_clear_from_full:  cover (rst_n && clear && full);
    end

endmodule
`default_nettype wire
