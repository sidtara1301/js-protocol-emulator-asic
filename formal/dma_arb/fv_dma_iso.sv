`default_nettype none

module fv_dma_iso (
    input  wire        clk,
    input  wire        rst_n,

    // Unconstrained TX Packet DMA inputs (arbitrary base, length 0..2048, aborts, backpressure)
    input  wire        tx_dma_start,
    input  wire        tx_dma_abort,
    input  wire [10:0] tx_dma_base,
    input  wire [11:0] tx_dma_len,
    input  wire        tx_fifo_full,

    // Unconstrained RX Ring-Buffer DMA inputs (arbitrary traffic, consumes, EOFs)
    input  wire        rx_dma_en,
    input  wire        rx_dma_clear,
    input  wire        rx_consume_pulse,
    input  wire [11:0] rx_consume_len,
    input  wire        rx_eof_in,
    input  wire        rx_crc_ok_in,
    input  wire        rx_desc_ack,
    input  wire [7:0]  rx_fifo_rdata,
    input  wire        rx_fifo_empty
);

    wire        host_gnt, host_rvalid;
    wire [7:0]  host_rdata_byte;
    wire [31:0] host_rdata_word;
    wire        tx_dma_active, tx_dma_done, tx_dma_done_pulse, tx_fifo_push;
    wire [7:0]  tx_fifo_wdata;
    wire        rx_fifo_pop, rx_ring_ovf, rx_desc_valid, rx_desc_crc_ok;
    wire [10:0] rx_ring_wptr, rx_ring_rptr, rx_desc_start;
    wire [11:0] rx_ring_count, rx_desc_len;
    wire        replay_active, replay_done;
    wire [7:0]  replay_oe, replay_out;
    wire        fault_bit_out, fault_wire_p_out, fault_wire_n_out;
    wire        fault_trig_out, fault_triggered, fault_armed;

    dmem_dma_engine dut (
        .clk               (clk),
        .rst_n             (rst_n),
        // Hold Host SPI & RLE idle to verify autonomous TX/RX DMA spatial isolation
        .host_req          (1'b0),
        .host_wen          (1'b0),
        .host_word_mode    (1'b0),
        .host_addr         (12'd0),
        .host_wdata        (32'd0),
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
        .replay_start      (1'b0),
        .replay_stop       (1'b0),
        .replay_loop_en    (1'b0),
        .replay_start_word (10'd0),
        .replay_entry_count(11'd0),
        .replay_active     (replay_active),
        .replay_done       (replay_done),
        .replay_oe         (replay_oe),
        .replay_out        (replay_out),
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

    reg f_init = 1'b1;
    always @(posedge clk) f_init <= 1'b0;
    always @(*) begin
        if (f_init) assume (!rst_n);
    end

    always @(posedge clk) begin
        a_host_idle: assert (!host_gnt && !host_rvalid);
        a_rle_idle:  assert (!replay_active);
    end

endmodule
`default_nettype wire
