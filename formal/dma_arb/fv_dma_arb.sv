`default_nettype none

module fv_dma_arb (
    input  wire        clk,
    input  wire        rst_n,

    // Host SPI DMEM port
    input  wire        host_req,
    input  wire        host_wen,
    input  wire        host_word_mode,
    input  wire [11:0] host_addr,
    input  wire [31:0] host_wdata,

    // TX Packet DMA port
    input  wire        tx_dma_start,
    input  wire        tx_dma_abort,
    input  wire [10:0] tx_dma_base,
    input  wire [11:0] tx_dma_len,
    input  wire        tx_fifo_full,

    // RX Ring-Buffer DMA port
    input  wire        rx_dma_en,
    input  wire        rx_dma_clear,
    input  wire        rx_consume_pulse,
    input  wire [11:0] rx_consume_len,
    input  wire        rx_eof_in,
    input  wire        rx_crc_ok_in,
    input  wire        rx_desc_ack,
    input  wire [7:0]  rx_fifo_rdata,
    input  wire        rx_fifo_empty,

    // RLE Replay port
    input  wire        replay_start,
    input  wire        replay_stop,
    input  wire        replay_loop_en,
    input  wire [9:0]  replay_start_word,
    input  wire [10:0] replay_entry_count
);

    wire        host_gnt;
    wire        host_rvalid;
    wire [7:0]  host_rdata_byte;
    wire [31:0] host_rdata_word;

    wire        tx_dma_active;
    wire        tx_dma_done;
    wire        tx_dma_done_pulse;
    wire        tx_fifo_push;
    wire [7:0]  tx_fifo_wdata;

    wire        rx_fifo_pop;
    wire [10:0] rx_ring_wptr;
    wire [10:0] rx_ring_rptr;
    wire [11:0] rx_ring_count;
    wire        rx_ring_ovf;
    wire        rx_desc_valid;
    wire [10:0] rx_desc_start;
    wire [11:0] rx_desc_len;
    wire        rx_desc_crc_ok;

    wire        replay_active;
    wire        replay_done;
    wire [7:0]  replay_oe;
    wire [7:0]  replay_out;

    wire        fault_bit_out;
    wire        fault_wire_p_out;
    wire        fault_wire_n_out;
    wire        fault_trig_out;
    wire        fault_triggered;
    wire        fault_armed;

    dmem_dma_engine dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .host_req          (host_req),
        .host_wen          (host_wen),
        .host_word_mode    (host_word_mode),
        .host_addr         (host_addr),
        .host_wdata        (host_wdata),
        .host_gnt          (host_gnt),
        .host_rvalid       (host_rvalid),
        .host_rdata_byte   (host_rdata_byte),
        .host_rdata_word   (host_rdata_word),
        .tx_dma_start      (tx_dma_start),
        .tx_dma_abort      (tx_dma_abort),
        .tx_dma_base       (tx_dma_base),
        .tx_dma_len        (tx_dma_len),
        .tx_dma_active     (tx_dma_active),
        .tx_dma_done       (tx_dma_done),
        .tx_dma_done_pulse (tx_dma_done_pulse),
        .tx_fifo_push      (tx_fifo_push),
        .tx_fifo_wdata     (tx_fifo_wdata),
        .tx_fifo_full      (tx_fifo_full),
        .rx_dma_en         (rx_dma_en),
        .rx_dma_clear      (rx_dma_clear),
        .rx_consume_pulse  (rx_consume_pulse),
        .rx_consume_len    (rx_consume_len),
        .rx_eof_in         (rx_eof_in),
        .rx_crc_ok_in      (rx_crc_ok_in),
        .rx_desc_ack       (rx_desc_ack),
        .rx_fifo_pop       (rx_fifo_pop),
        .rx_fifo_rdata     (rx_fifo_rdata),
        .rx_fifo_empty     (rx_fifo_empty),
        .rx_ring_wptr      (rx_ring_wptr),
        .rx_ring_rptr      (rx_ring_rptr),
        .rx_ring_count     (rx_ring_count),
        .rx_ring_ovf       (rx_ring_ovf),
        .rx_desc_valid     (rx_desc_valid),
        .rx_desc_start     (rx_desc_start),
        .rx_desc_len       (rx_desc_len),
        .rx_desc_crc_ok    (rx_desc_crc_ok),
        .replay_start      (replay_start),
        .replay_stop       (replay_stop),
        .replay_loop_en    (replay_loop_en),
        .replay_start_word (replay_start_word),
        .replay_entry_count(replay_entry_count),
        .replay_active     (replay_active),
        .replay_done       (replay_done),
        .replay_oe         (replay_oe),
        .replay_out        (replay_out),
        // Fault injector inputs tied idle (verified separately)
        .fault_en          (1'b0),
        .fault_mode        (3'd0),
        .fault_offset      (16'd0),
        .fault_len         (8'd0),
        .fault_pin_mask    (2'd0),
        .fault_frame_init  (1'b0),
        .fault_bit_step    (1'b0),
        .fault_bit_in      (1'b0),
        .fault_bit_out     (fault_bit_out),
        .fault_wire_active (1'b0),
        .fault_wire_p_in   (1'b0),
        .fault_wire_n_in   (1'b0),
        .fault_wire_p_out  (fault_wire_p_out),
        .fault_wire_n_out  (fault_wire_n_out),
        .fault_pat_en      (1'b0),
        .fault_pat_2byte   (1'b0),
        .fault_pat_msb     (1'b0),
        .fault_pat0        (8'd0),
        .fault_pat1        (8'd0),
        .fault_mask0       (8'd0),
        .fault_mask1       (8'd0),
        .fault_trig_out    (fault_trig_out),
        .fault_triggered   (fault_triggered),
        .fault_armed       (fault_armed)
    );

    reg f_init       = 1'b1;
    reg f_past_valid = 1'b0;
    always @(posedge clk) begin
        f_init       <= 1'b0;
        f_past_valid <= 1'b1;
    end
    always @(*) begin
        if (f_init) assume (!rst_n);
    end

    // -------------------------------------------------------------------------
    // Golden Trackers: TX Byte Conservation, RX Ring & EOF Descriptor, Liveness
    // -------------------------------------------------------------------------
    reg [11:0] f_tx_rem;
    reg        f_tx_done;
    reg        f_tx_done_pulse;

    reg [10:0] f_rx_wptr;
    reg [10:0] f_rx_rptr;
    reg [11:0] f_rx_cnt;
    reg        f_rx_ovf;
    reg [10:0] f_rx_frame_start;
    reg [11:0] f_rx_frame_bytes;
    reg        f_rx_eof_pending;
    reg        f_rx_eof_crc;
    reg        f_rx_desc_valid;
    reg [10:0] f_rx_desc_start;
    reg [11:0] f_rx_desc_len;
    reg        f_rx_desc_crc_ok;

    reg        f_rle_ever_started;
    reg        f_host_waited_1clk;

    wire [11:0] f_eff_consume = (rx_consume_len > f_rx_cnt) ? f_rx_cnt : rx_consume_len;
    wire [11:0] f_rx_inc      = rx_fifo_pop ? 12'd1 : 12'd0;
    wire [11:0] f_rx_dec      = rx_consume_pulse ? f_eff_consume : 12'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            f_tx_rem           <= 12'd0;
            f_tx_done          <= 1'b0;
            f_tx_done_pulse    <= 1'b0;
            f_rx_wptr          <= 11'd0;
            f_rx_rptr          <= 11'd0;
            f_rx_cnt           <= 12'd0;
            f_rx_ovf           <= 1'b0;
            f_rx_frame_start   <= 11'd0;
            f_rx_frame_bytes   <= 12'd0;
            f_rx_eof_pending   <= 1'b0;
            f_rx_eof_crc       <= 1'b0;
            f_rx_desc_valid    <= 1'b0;
            f_rx_desc_start    <= 11'd0;
            f_rx_desc_len      <= 12'd0;
            f_rx_desc_crc_ok   <= 1'b0;
            f_rle_ever_started <= 1'b0;
            f_host_waited_1clk <= 1'b0;
        end else begin
            // Track RLE start for Host SPI liveness bound
            if (replay_start) f_rle_ever_started <= 1'b1;

            if (!f_rle_ever_started && !replay_start && !rx_dma_en && host_req && !host_gnt)
                f_host_waited_1clk <= 1'b1;
            else
                f_host_waited_1clk <= 1'b0;

            // Golden TX DMA byte-count conservation
            f_tx_done_pulse <= 1'b0;
            if (tx_dma_abort) begin
                f_tx_rem <= 12'd0;
            end else if (tx_dma_start) begin
                f_tx_rem <= tx_dma_len;
                if (tx_dma_len == 12'd0) begin
                    f_tx_done       <= 1'b1;
                    f_tx_done_pulse <= 1'b1;
                end else begin
                    f_tx_done <= 1'b0;
                end
            end else if (tx_fifo_push) begin
                if (f_tx_rem == 12'd1) begin
                    f_tx_rem        <= 12'd0;
                    f_tx_done       <= 1'b1;
                    f_tx_done_pulse <= 1'b1;
                end else begin
                    f_tx_rem <= f_tx_rem - 12'd1;
                end
            end

            // Golden RX Ring-Buffer & Descriptor Commit
            if (rx_dma_clear) begin
                f_rx_wptr        <= 11'd0;
                f_rx_rptr        <= 11'd0;
                f_rx_cnt         <= 12'd0;
                f_rx_ovf         <= 1'b0;
                f_rx_frame_start <= 11'd0;
                f_rx_frame_bytes <= 12'd0;
                f_rx_eof_pending <= 1'b0;
                f_rx_eof_crc     <= 1'b0;
                f_rx_desc_valid  <= 1'b0;
                f_rx_desc_start  <= 11'd0;
                f_rx_desc_len    <= 12'd0;
                f_rx_desc_crc_ok <= 1'b0;
            end else begin
                if (rx_fifo_pop) begin
                    f_rx_wptr        <= f_rx_wptr + 11'd1;
                    f_rx_frame_bytes <= f_rx_frame_bytes + 12'd1;
                end
                if (rx_consume_pulse) begin
                    f_rx_rptr <= f_rx_rptr + f_eff_consume[10:0];
                end
                f_rx_cnt <= f_rx_cnt + f_rx_inc - f_rx_dec;

                if (rx_dma_en && !rx_fifo_empty && (f_rx_cnt == 12'd2048)) begin
                    f_rx_ovf <= 1'b1;
                end
                if (rx_desc_ack) begin
                    f_rx_desc_valid <= 1'b0;
                end
                if (rx_eof_in) begin
                    if (rx_fifo_empty) begin
                        f_rx_desc_valid  <= 1'b1;
                        f_rx_desc_start  <= f_rx_frame_start;
                        f_rx_desc_len    <= f_rx_frame_bytes;
                        f_rx_desc_crc_ok <= rx_crc_ok_in;
                        f_rx_frame_start <= f_rx_wptr;
                        f_rx_frame_bytes <= 12'd0;
                        f_rx_eof_pending <= 1'b0;
                    end else begin
                        f_rx_eof_pending <= 1'b1;
                        f_rx_eof_crc     <= rx_crc_ok_in;
                    end
                end else if (f_rx_eof_pending && rx_fifo_empty) begin
                    f_rx_desc_valid  <= 1'b1;
                    f_rx_desc_start  <= f_rx_frame_start;
                    f_rx_desc_len    <= f_rx_frame_bytes;
                    f_rx_desc_crc_ok <= f_rx_eof_crc;
                    f_rx_frame_start <= f_rx_wptr;
                    f_rx_frame_bytes <= 12'd0;
                    f_rx_eof_pending <= 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Pillar 4 Assertions: Arbiter Mutual Exclusion, Liveness & Ring Invariants
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        // P4.1: Arbiter Mutual Exclusion & Grant Legality
        a_mutex_host_rx: assert (!(host_gnt && rx_fifo_pop));
        if (host_gnt) begin
            a_host_gnt_needs_req: assert (host_req);
        end
        if (rx_fifo_pop) begin
            a_rx_pop_legal: assert (rx_dma_en && !rx_fifo_empty && (rx_ring_count < 12'd2048));
        end

        // P4.2: Deterministic 1-Cycle Host Read Pipeline
        if (!rst_n || (f_past_valid && !$past(rst_n))) begin
            a_host_rvalid_rst: assert (!host_rvalid);
        end else if (f_past_valid && rst_n && $past(rst_n)) begin
            a_host_rvalid_exact: assert (host_rvalid == ($past(host_gnt) && !$past(host_wen)));
        end

        // P4.3: Bounded Arbiter Liveness (Host SPI granted within <= 2 clks during TX DMA!)
        if (rst_n && f_host_waited_1clk && host_req && !rx_dma_en && !replay_start && !f_rle_ever_started) begin
            a_host_no_starvation_2clk: assert (host_gnt);
        end

        // P4.4: TX DMA Byte Conservation & Zero FIFO Overflow
        a_tx_no_push_full:    assert (!(tx_fifo_push && tx_fifo_full));
        if (tx_fifo_push) begin
            a_tx_push_active: assert (tx_dma_active && !tx_dma_abort && !tx_dma_start);
        end
        a_tx_active_exact:    assert (tx_dma_active     == (f_tx_rem != 12'd0));
        a_tx_done_exact:      assert (tx_dma_done       == f_tx_done);
        a_tx_done_pulse_exact:assert (tx_dma_done_pulse == f_tx_done_pulse);

        // P4.5: 2 KB RX Ring-Buffer Exact Accounting & Pointer Alignment
        a_rx_cnt_bound:     assert (rx_ring_count <= 12'd2048);
        a_rx_cnt_exact:     assert (rx_ring_count == f_rx_cnt);
        a_rx_wptr_exact:    assert (rx_ring_wptr  == f_rx_wptr);
        a_rx_rptr_exact:    assert (rx_ring_rptr  == f_rx_rptr);
        a_rx_ptr_mod_inv:   assert ((rx_ring_wptr - rx_ring_rptr) == rx_ring_count[10:0]);
        a_rx_ovf_exact:     assert (rx_ring_ovf   == f_rx_ovf);

        // P4.6: Race-Free EOF Frame Descriptor Commit
        a_desc_valid_exact: assert (rx_desc_valid  == f_rx_desc_valid);
        a_desc_start_exact: assert (rx_desc_start  == f_rx_desc_start);
        a_desc_len_exact:   assert (rx_desc_len    == f_rx_desc_len);
        a_desc_crc_exact:   assert (rx_desc_crc_ok == f_rx_desc_crc_ok);

        // Non-vacuity cover witnesses
        c_tx_burst_complete:   cover (rst_n && tx_dma_done_pulse && f_past_valid && $past(tx_fifo_push));
        c_tx_zero_len:         cover (rst_n && tx_dma_done_pulse && f_past_valid && $past(tx_dma_start) && ($past(tx_dma_len) == 12'd0));
        c_host_waits_then_gnt: cover (rst_n && f_host_waited_1clk && host_gnt);
        c_rx_deferred_eof:     cover (rst_n && rx_desc_valid && (rx_desc_len >= 12'd2) && rx_desc_crc_ok);
        c_rx_overconsume:      cover (rst_n && rx_consume_pulse && (rx_consume_len > rx_ring_count) && (rx_ring_count != 12'd0));
        c_rle_active:          cover (rst_n && replay_active);
    end

endmodule
`default_nettype wire
