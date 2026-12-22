`default_nettype none

// =============================================================================
// Package: soc_v2_pkg
// Purpose: Host SPI Mode 0 Command Opcodes and Register Map for the v2
//          Quad-Core + Dual-SRAM Protocol Emulator SoC.
// =============================================================================
`ifndef SYNTHESIS
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off UNUSED */
package soc_v2_pkg;

    // Host SPI Command Opcodes (first byte after CS_N asserts low)
    // Requirement: f_clk >= 8 * f_SPI (2/3-FF synchronizers on CS_N, SCK, MOSI)
    typedef enum logic [7:0] {
        CMD_NOP        = 8'h00,
        CMD_WRITE_IMEM = 8'h01, // [0x01][addr_hi][addr_lo][inst_hi][inst_lo]... -> 4 KB Main IMEM SRAM
        CMD_WRITE_TX   = 8'h02, // [0x02][b0][b1]...                             -> Active SM 8B TX FIFO
        CMD_READ_RX    = 8'h03, // [0x03][rx0][rx1]...                           -> Active SM 8B RX FIFO
        CMD_CTRL       = 8'h04, // [0x04][val]: [3:0]=run_mask, [4]=rst_all, [5]=clr_fifos, [6]=clr_errs
        CMD_STATUS     = 8'h05, // [0x05][stat]: {rx_desc_v, tx_dma_done, fault_trig, rle_act, rx_ovf, imem_err, any_halt, any_run}
        CMD_WRITE_REG  = 8'h06, // [0x06][reg_addr][val0][val1]...               -> Auto-inc Register Write
        CMD_READ_REG   = 8'h07, // [0x07][reg_addr][val0][val1]...               -> Auto-inc Register Read
        CMD_WRITE_DMEM = 8'h08, // [0x08][addr_hi][addr_lo][b0][b1]...           -> 4 KB Data SRAM Write
        CMD_READ_DMEM  = 8'h09, // [0x09][addr_hi][addr_lo][dummy][b0][b1]...    -> 4 KB Data SRAM Read
        CMD_LOAD_L0    = 8'h0A  // [0x0A][{sm[1:0], addr[5:0]}][i_hi][i_lo]...   -> Direct SM L0 IMEM Write
    } spi_cmd_v2_e;

    // Register Addresses (0x00 .. 0x37)
    localparam logic [7:0] REG_SM_RUN           = 8'h00;
    localparam logic [7:0] REG_SM_RESET         = 8'h01;
    localparam logic [7:0] REG_SM_SEL           = 8'h02;
    localparam logic [7:0] REG_SM_HALTED        = 8'h03;
    localparam logic [7:0] REG_IRQ_SET          = 8'h04;
    localparam logic [7:0] REG_IRQ_CLR          = 8'h05;
    localparam logic [7:0] REG_IMEM_LOAD        = 8'h06;
    localparam logic [7:0] REG_FIFO_STAT        = 8'h07;
    localparam logic [7:0] REG_COPROC_CFG       = 8'h08;
    localparam logic [7:0] REG_COPROC_CFG2      = 8'h09;
    localparam logic [7:0] REG_COPROC_STAT      = 8'h0A;
    localparam logic [7:0] REG_CARRIER_CFG      = 8'h0B;
    localparam logic [7:0] REG_LOOPBACK_CFG     = 8'h0C;

    localparam logic [7:0] REG_TX_DMA_BASE_LO   = 8'h10;
    localparam logic [7:0] REG_TX_DMA_BASE_HI   = 8'h11;
    localparam logic [7:0] REG_TX_DMA_LEN_LO    = 8'h12;
    localparam logic [7:0] REG_TX_DMA_LEN_HI    = 8'h13;
    localparam logic [7:0] REG_TX_DMA_CTRL      = 8'h14;
    localparam logic [7:0] REG_RX_DMA_CTRL      = 8'h15;
    localparam logic [7:0] REG_RX_CONSUME_LO    = 8'h16;
    localparam logic [7:0] REG_RX_CONSUME_HI    = 8'h17;
    localparam logic [7:0] REG_RX_DESC_START_LO = 8'h18;
    localparam logic [7:0] REG_RX_DESC_START_HI = 8'h19;
    localparam logic [7:0] REG_RX_DESC_LEN_LO   = 8'h1A;
    localparam logic [7:0] REG_RX_DESC_LEN_HI   = 8'h1B;
    localparam logic [7:0] REG_RX_RING_CNT_LO   = 8'h1C;
    localparam logic [7:0] REG_RX_RING_CNT_HI   = 8'h1D;

    localparam logic [7:0] REG_RLE_START_LO     = 8'h20;
    localparam logic [7:0] REG_RLE_START_HI     = 8'h21;
    localparam logic [7:0] REG_RLE_COUNT_LO     = 8'h22;
    localparam logic [7:0] REG_RLE_COUNT_HI     = 8'h23;
    localparam logic [7:0] REG_RLE_CTRL         = 8'h24;

    localparam logic [7:0] REG_FAULT_CFG        = 8'h28;
    localparam logic [7:0] REG_FAULT_OFF_LO     = 8'h29;
    localparam logic [7:0] REG_FAULT_OFF_HI     = 8'h2A;
    localparam logic [7:0] REG_FAULT_LEN        = 8'h2B;
    localparam logic [7:0] REG_FAULT_PAT_CFG    = 8'h2C;
    localparam logic [7:0] REG_FAULT_PAT0       = 8'h2D;
    localparam logic [7:0] REG_FAULT_PAT1       = 8'h2E;
    localparam logic [7:0] REG_FAULT_MASK0      = 8'h2F;

    localparam logic [7:0] REG_CLKDIV_INT_LO    = 8'h30;
    localparam logic [7:0] REG_CLKDIV_INT_HI    = 8'h31;
    localparam logic [7:0] REG_CLKDIV_FRAC      = 8'h32;
    localparam logic [7:0] REG_CLKDIV_APPLY     = 8'h33;
    localparam logic [7:0] REG_RX_CRC_0         = 8'h34;
    localparam logic [7:0] REG_RX_CRC_1         = 8'h35;
    localparam logic [7:0] REG_RX_CRC_2         = 8'h36;
    localparam logic [7:0] REG_RX_CRC_3         = 8'h37;
    localparam logic [7:0] REG_FAULT_MASK1      = 8'h38;
    localparam logic [7:0] REG_TS_CTRL          = 8'h39;
    localparam logic [7:0] REG_TS_SOF_0         = 8'h3A;
    localparam logic [7:0] REG_TS_SOF_1         = 8'h3B;
    localparam logic [7:0] REG_TS_SOF_2         = 8'h3C;
    localparam logic [7:0] REG_TS_EOF_0         = 8'h3D;
    localparam logic [7:0] REG_TS_EOF_1         = 8'h3E;
    localparam logic [7:0] REG_TS_EOF_2         = 8'h3F;

endpackage : soc_v2_pkg
/* verilator lint_on UNUSED */
/* verilator lint_on UNUSEDPARAM */
`endif


// =============================================================================
// Module: imem_sram_wrapper
// Purpose: Wraps the 1st physical IHP 130nm 1024x32 Single-Port SRAM Macro
//          (RM_IHPSG13_1P_1024x32_c2_bm_bist) as a 2,048-instruction (32 slots
//          x 64 instructions) Protocol Firmware Library. Uses addr[0] and
//          half-word bit-masks (A_BM) for zero-waste 16-bit packing.
// =============================================================================
module imem_sram_wrapper (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        ren,        // Read Enable
    input  logic        wen,        // Write Enable
    input  logic [10:0] addr,       // 11-bit instruction address (0..2047)
    input  logic [15:0] wdata,      // 16-bit instruction write data
    output logic [15:0] rdata       // 16-bit instruction read data (1-cycle latency)
);

    logic [31:0] sram_dout;
    logic [31:0] bit_mask;
    logic        addr_lsb_q;

    assign bit_mask = addr[0] ? 32'hFFFF_0000 : 32'h0000_FFFF;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            addr_lsb_q <= 1'b0;
        end else if (ren && !wen) begin
            addr_lsb_q <= addr[0];
        end
    end

`ifdef SIM_BEHAVIORAL_SRAM
    logic [31:0] sim_mem [0:1023];
    logic [31:0] rdata_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rdata_q <= 32'h0000_0000;
        end else begin
            if (wen) begin
                sim_mem[addr[10:1]] <= (sim_mem[addr[10:1]] & ~bit_mask) |
                                       ({wdata, wdata} & bit_mask);
            end
            if (ren && !wen) begin
                rdata_q <= sim_mem[addr[10:1]];
            end
        end
    end
    assign sram_dout = rdata_q;
`else
    RM_IHPSG13_1P_1024x32_c2_bm_bist u_ihp_imem_sram (
        .A_CLK        (clk),
        .A_MEN        (ren | wen),
        .A_WEN        (wen),
        .A_REN        (ren & ~wen),
        .A_ADDR       (addr[10:1]),
        .A_DIN        ({wdata, wdata}),
        .A_DLY        (1'b1),
        .A_DOUT       (sram_dout),
        .A_BM         (bit_mask),

        // Tie off BIST interface for normal ASIC operation
        .A_BIST_CLK   (1'b0),
        .A_BIST_EN    (1'b0),
        .A_BIST_MEN   (1'b0),
        .A_BIST_WEN   (1'b0),
        .A_BIST_REN   (1'b0),
        .A_BIST_ADDR  (10'd0),
        .A_BIST_DIN   (32'd0),
        .A_BIST_BM    (32'd0)
    );
`endif

    assign rdata = addr_lsb_q ? sram_dout[31:16] : sram_dout[15:0];

endmodule : imem_sram_wrapper


// =============================================================================
// Module: host_spi_bridge_v2
// Purpose: Metastability-safe SPI Mode 0 Command, Memory & Register Bridge
//          controlling all 4 cores, both 4 KB SRAMs, Framing Co-Processor,
//          TX/RX DMA, RLE Bus Replay, and Deterministic Fault Injector.
//          Preserves v1's safe pop-on-8th-bit-complete CMD_READ_RX behavior.
// =============================================================================
module host_spi_bridge_v2 (
    input  logic        clk,
    input  logic        rst_n,

    // External Host SPI & Mode Pins
    input  logic        load_mode,
    input  logic        spi_cs_n,
    input  logic        spi_sck,
    input  logic        spi_mosi,
    output logic        spi_miso,

    // Main 4 KB IMEM SRAM Write Port
    output logic        imem_wen,
    output logic [10:0] imem_waddr,
    output logic [15:0] imem_wdata,
    input  logic        imem_loader_busy,
    output logic        imem_err_sticky,

    // Direct L0 IMEM Write Port (CMD_LOAD_L0)
    output logic        l0_wen,
    output logic [1:0]  l0_wsm,
    output logic [5:0]  l0_waddr,
    output logic [15:0] l0_wdata,

    // Active SM 8-Byte FIFO Port
    output logic        tx_fifo_push,
    output logic [7:0]  tx_fifo_wdata,
    output logic        rx_fifo_pop,
    input  logic [7:0]  rx_fifo_rdata,
    input  logic        rx_fifo_empty,

    // Quick CMD_CTRL Strobes
    output logic        ctrl_wen,
    output logic [7:0]  ctrl_wdata,

    // Auto-Incrementing Register File Bus (0x00..0x37)
    output logic        reg_wen,
    output logic [7:0]  reg_addr,
    output logic [7:0]  reg_wdata,
    input  logic [7:0]  reg_rdata,

    // Global 8-Bit Status Word (CMD_STATUS)
    input  logic [7:0]  global_status,

    // 2nd 4 KB Data SRAM Byte Access Port (CMD_WRITE_DMEM / CMD_READ_DMEM)
    output logic        dmem_req,
    output logic        dmem_wen,
    output logic [11:0] dmem_addr,
    output logic [7:0]  dmem_wdata,
    input  logic        dmem_gnt,
    input  logic        dmem_rvalid,
    input  logic [7:0]  dmem_rdata_byte
);
    localparam logic [7:0] CMD_WRITE_IMEM = 8'h01;
    localparam logic [7:0] CMD_WRITE_TX   = 8'h02;
    localparam logic [7:0] CMD_READ_RX    = 8'h03;
    localparam logic [7:0] CMD_CTRL       = 8'h04;
    localparam logic [7:0] CMD_STATUS     = 8'h05;
    localparam logic [7:0] CMD_WRITE_REG  = 8'h06;
    localparam logic [7:0] CMD_READ_REG   = 8'h07;
    localparam logic [7:0] CMD_WRITE_DMEM = 8'h08;
    localparam logic [7:0] CMD_READ_DMEM  = 8'h09;
    localparam logic [7:0] CMD_LOAD_L0    = 8'h0A;

    // 2/3-FF Synchronizers for Asynchronous Host Pins
    logic [1:0] load_mode_sync_q;
    logic [1:0] cs_n_sync_q;
    logic [2:0] sck_sync_q;
    logic [1:0] mosi_sync_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            load_mode_sync_q <= 2'b00;
            cs_n_sync_q      <= 2'b11;
            sck_sync_q       <= 3'b000;
            mosi_sync_q      <= 2'b00;
        end else begin
            load_mode_sync_q <= {load_mode_sync_q[0], load_mode};
            cs_n_sync_q      <= {cs_n_sync_q[0], spi_cs_n};
            sck_sync_q       <= {sck_sync_q[1:0], spi_sck};
            mosi_sync_q      <= {mosi_sync_q[0], spi_mosi};
        end
    end

    wire sync_load_mode = load_mode_sync_q[1];
    wire cs_active      = ~cs_n_sync_q[1];
    wire sck_rising     = (sck_sync_q[2:1] == 2'b01);
    wire sck_falling    = (sck_sync_q[2:1] == 2'b10);
    wire mosi_bit       = mosi_sync_q[1];

    typedef enum logic [3:0] {
        SPI_IDLE          = 4'd0,
        SPI_IMEM_ADDR     = 4'd1,
        SPI_IMEM_DATA     = 4'd2,
        SPI_WRITE_TX      = 4'd3,
        SPI_READ_RX       = 4'd4,
        SPI_CTRL_BYTE     = 4'd5,
        SPI_STATUS_OUT    = 4'd6,
        SPI_REG_WR_ADDR   = 4'd7,
        SPI_REG_WR_DATA   = 4'd8,
        SPI_REG_RD_ADDR   = 4'd9,
        SPI_REG_RD_DATA   = 4'd10,
        SPI_DMEM_WR_ADDR  = 4'd11,
        SPI_DMEM_WR_DATA  = 4'd12,
        SPI_DMEM_RD_ADDR  = 4'd13,
        SPI_DMEM_RD_DUMMY = 4'd14,
        SPI_DMEM_RD_DATA  = 4'd15
    } spi_state_v2_e;

    spi_state_v2_e spi_state_q;
    logic          ignore_frame_q;
    logic          l0_mode_q;
    logic          l0_hdr_done_q;
    logic [1:0]    l0_sm_q;
    logic [5:0]    l0_addr_q;

    logic [10:0]   imem_addr_q;
    logic [7:0]    reg_addr_q;
    logic [11:0]   dmem_addr_q;
    logic          dmem_wr_req_q;
    logic          dmem_rd_req_q;
    logic [7:0]    dmem_wr_data_q;
    logic [7:0]    dmem_rd_buf_q;

    logic [15:0]   shift_in_q;
    wire           _unused_shift_in_msb = shift_in_q[15];
    logic [7:0]    shift_out_q;
    logic          load_miso_on_fall_q;
    logic [3:0]    bit_cnt_q;
    logic          prev_load_mode_q;
    logic          imem_err_q;

    wire [7:0]  rx_byte_in = {shift_in_q[6:0], mosi_bit};
    wire [15:0] rx_word_in = {shift_in_q[14:0], mosi_bit};

    assign spi_miso        = cs_active ? shift_out_q[7] : 1'b0;
    assign reg_addr        = reg_addr_q;
    assign imem_err_sticky = imem_err_q;

    assign dmem_req        = dmem_wr_req_q || dmem_rd_req_q;
    assign dmem_wen        = dmem_wr_req_q;
    assign dmem_addr       = dmem_addr_q;
    assign dmem_wdata      = dmem_wr_data_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spi_state_q         <= SPI_IDLE;
            ignore_frame_q      <= 1'b0;
            l0_mode_q           <= 1'b0;
            l0_hdr_done_q       <= 1'b0;
            l0_sm_q             <= 2'd0;
            l0_addr_q           <= 6'd0;
            imem_addr_q         <= 11'd0;
            reg_addr_q          <= 8'd0;
            dmem_addr_q         <= 12'd0;
            dmem_wr_req_q       <= 1'b0;
            dmem_rd_req_q       <= 1'b0;
            dmem_wr_data_q      <= 8'd0;
            dmem_rd_buf_q       <= 8'd0;
            shift_in_q          <= 16'd0;
            shift_out_q         <= 8'd0;
            load_miso_on_fall_q <= 1'b0;
            bit_cnt_q           <= 4'd0;
            prev_load_mode_q    <= 1'b0;
            imem_err_q          <= 1'b0;
            imem_wen            <= 1'b0;
            imem_waddr          <= 11'd0;
            imem_wdata          <= 16'd0;
            l0_wen              <= 1'b0;
            l0_wsm              <= 2'd0;
            l0_waddr            <= 6'd0;
            l0_wdata            <= 16'd0;
            tx_fifo_push        <= 1'b0;
            tx_fifo_wdata       <= 8'd0;
            rx_fifo_pop         <= 1'b0;
            ctrl_wen            <= 1'b0;
            ctrl_wdata          <= 8'd0;
            reg_wen             <= 1'b0;
            reg_wdata           <= 8'd0;
        end else begin
            // Clear single-cycle output pulses
            imem_wen         <= 1'b0;
            l0_wen           <= 1'b0;
            tx_fifo_push     <= 1'b0;
            rx_fifo_pop      <= 1'b0;
            ctrl_wen         <= 1'b0;
            reg_wen          <= 1'b0;
            if (reg_wen) begin
                reg_addr_q <= reg_addr_q + 8'd1;
            end
            prev_load_mode_q <= sync_load_mode;

            // Complete Data SRAM handshakes asynchronously to SCK
            if (dmem_wr_req_q && dmem_gnt) begin
                dmem_wr_req_q <= 1'b0;
                dmem_addr_q   <= dmem_addr_q + 12'd1;
            end
            if (dmem_rd_req_q && dmem_gnt) begin
                dmem_rd_req_q <= 1'b0;
            end
            if (dmem_rvalid) begin
                dmem_rd_buf_q <= dmem_rdata_byte;
            end

            // Entering raw load_mode resets Main IMEM write pointer to 0
            if (sync_load_mode && !prev_load_mode_q) begin
                imem_addr_q <= 11'd0;
            end

            if (sync_load_mode) begin
                spi_state_q    <= SPI_IDLE;
                ignore_frame_q <= 1'b0;
                l0_mode_q      <= 1'b0;
                if (!cs_active) begin
                    bit_cnt_q <= 4'd0;
                end else if (sck_rising) begin
                    shift_in_q <= rx_word_in;
                    bit_cnt_q  <= bit_cnt_q + 4'd1;
                    if (bit_cnt_q == 4'd15) begin
                        imem_wdata  <= rx_word_in;
                        imem_waddr  <= imem_addr_q;
                        imem_wen    <= 1'b1;
                        imem_addr_q <= imem_addr_q + 11'd1;
                        bit_cnt_q   <= 4'd0;
                    end
                end
            end else begin
                if (!cs_active) begin
                    spi_state_q         <= SPI_IDLE;
                    ignore_frame_q      <= 1'b0;
                    l0_mode_q           <= 1'b0;
                    l0_hdr_done_q       <= 1'b0;
                    bit_cnt_q           <= 4'd0;
                    shift_out_q         <= global_status;
                    load_miso_on_fall_q <= 1'b0;
                end else begin
                    if (sck_rising) begin
                        shift_in_q <= rx_word_in;
                        bit_cnt_q  <= bit_cnt_q + 4'd1;

                        if (ignore_frame_q) begin
                            bit_cnt_q <= 4'd0;
                        end else if (l0_mode_q) begin
                            if (!l0_hdr_done_q) begin
                                if (bit_cnt_q == 4'd7) begin
                                    l0_sm_q       <= rx_byte_in[7:6];
                                    l0_addr_q     <= rx_byte_in[5:0];
                                    l0_hdr_done_q <= 1'b1;
                                    bit_cnt_q     <= 4'd0;
                                end
                            end else if (bit_cnt_q == 4'd15) begin
                                l0_wen    <= 1'b1;
                                l0_wsm    <= l0_sm_q;
                                l0_waddr  <= l0_addr_q;
                                l0_wdata  <= rx_word_in;
                                l0_addr_q <= l0_addr_q + 6'd1;
                                bit_cnt_q <= 4'd0;
                            end
                        end else begin
                            case (spi_state_q)
                                SPI_IDLE: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        bit_cnt_q <= 4'd0;
                                        case (rx_byte_in)
                                            CMD_WRITE_IMEM: begin
                                                if (imem_loader_busy) begin
                                                    imem_err_q     <= 1'b1;
                                                    ignore_frame_q <= 1'b1;
                                                end else begin
                                                    spi_state_q <= SPI_IMEM_ADDR;
                                                end
                                            end
                                            CMD_WRITE_TX:   spi_state_q <= SPI_WRITE_TX;
                                            CMD_READ_RX: begin
                                                spi_state_q         <= SPI_READ_RX;
                                                load_miso_on_fall_q <= 1'b1;
                                            end
                                            CMD_CTRL:       spi_state_q <= SPI_CTRL_BYTE;
                                            CMD_STATUS: begin
                                                spi_state_q         <= SPI_STATUS_OUT;
                                                load_miso_on_fall_q <= 1'b1;
                                            end
                                            CMD_WRITE_REG:  spi_state_q <= SPI_REG_WR_ADDR;
                                            CMD_READ_REG:   spi_state_q <= SPI_REG_RD_ADDR;
                                            CMD_WRITE_DMEM: spi_state_q <= SPI_DMEM_WR_ADDR;
                                            CMD_READ_DMEM:  spi_state_q <= SPI_DMEM_RD_ADDR;
                                            CMD_LOAD_L0: begin
                                                l0_mode_q     <= 1'b1;
                                                l0_hdr_done_q <= 1'b0;
                                            end
                                            default:        ignore_frame_q <= 1'b1;
                                        endcase
                                    end
                                end

                                SPI_IMEM_ADDR: begin
                                    if (bit_cnt_q == 4'd15) begin
                                        imem_addr_q <= rx_word_in[10:0];
                                        bit_cnt_q   <= 4'd0;
                                        spi_state_q <= SPI_IMEM_DATA;
                                    end
                                end

                                SPI_IMEM_DATA: begin
                                    if (bit_cnt_q == 4'd15) begin
                                        imem_wdata  <= rx_word_in;
                                        imem_waddr  <= imem_addr_q;
                                        imem_wen    <= 1'b1;
                                        imem_addr_q <= imem_addr_q + 11'd1;
                                        bit_cnt_q   <= 4'd0;
                                    end
                                end

                                SPI_WRITE_TX: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        tx_fifo_wdata <= rx_byte_in;
                                        tx_fifo_push  <= 1'b1;
                                        bit_cnt_q     <= 4'd0;
                                    end
                                end

                                SPI_READ_RX: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        rx_fifo_pop         <= ~rx_fifo_empty;
                                        load_miso_on_fall_q <= 1'b1;
                                        bit_cnt_q           <= 4'd0;
                                    end
                                end

                                SPI_CTRL_BYTE: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        ctrl_wen   <= 1'b1;
                                        ctrl_wdata <= rx_byte_in;
                                        if (rx_byte_in[4] || rx_byte_in[6]) begin
                                            imem_err_q <= 1'b0;
                                        end
                                        bit_cnt_q  <= 4'd0;
                                    end
                                end

                                SPI_STATUS_OUT: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        load_miso_on_fall_q <= 1'b1;
                                        bit_cnt_q           <= 4'd0;
                                    end
                                end

                                SPI_REG_WR_ADDR: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        reg_addr_q  <= rx_byte_in;
                                        bit_cnt_q   <= 4'd0;
                                        spi_state_q <= SPI_REG_WR_DATA;
                                    end
                                end

                                SPI_REG_WR_DATA: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        reg_wen    <= 1'b1;
                                        reg_wdata  <= rx_byte_in;
                                        bit_cnt_q  <= 4'd0;
                                    end
                                end

                                SPI_REG_RD_ADDR: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        reg_addr_q          <= rx_byte_in;
                                        load_miso_on_fall_q <= 1'b1;
                                        bit_cnt_q           <= 4'd0;
                                        spi_state_q         <= SPI_REG_RD_DATA;
                                    end
                                end

                                SPI_REG_RD_DATA: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        reg_addr_q          <= reg_addr_q + 8'd1;
                                        load_miso_on_fall_q <= 1'b1;
                                        bit_cnt_q           <= 4'd0;
                                    end
                                end

                                SPI_DMEM_WR_ADDR: begin
                                    if (bit_cnt_q == 4'd15) begin
                                        dmem_addr_q <= rx_word_in[11:0];
                                        bit_cnt_q   <= 4'd0;
                                        spi_state_q <= SPI_DMEM_WR_DATA;
                                    end
                                end

                                SPI_DMEM_WR_DATA: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        dmem_wr_data_q <= rx_byte_in;
                                        dmem_wr_req_q  <= 1'b1;
                                        bit_cnt_q      <= 4'd0;
                                    end
                                end

                                SPI_DMEM_RD_ADDR: begin
                                    if (bit_cnt_q == 4'd15) begin
                                        dmem_addr_q   <= rx_word_in[11:0];
                                        dmem_rd_req_q <= 1'b1; // Fetch first byte during dummy byte!
                                        bit_cnt_q     <= 4'd0;
                                        spi_state_q   <= SPI_DMEM_RD_DUMMY;
                                    end
                                end

                                SPI_DMEM_RD_DUMMY: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        load_miso_on_fall_q <= 1'b1;
                                        bit_cnt_q           <= 4'd0;
                                        spi_state_q         <= SPI_DMEM_RD_DATA;
                                    end
                                end

                                SPI_DMEM_RD_DATA: begin
                                    if (bit_cnt_q == 4'd7) begin
                                        load_miso_on_fall_q <= 1'b1;
                                        bit_cnt_q           <= 4'd0;
                                    end
                                end

                                default: spi_state_q <= SPI_IDLE;
                            endcase
                        end
                    end else if (sck_falling) begin
                        if (load_miso_on_fall_q) begin
                            case (spi_state_q)
                                SPI_READ_RX:    shift_out_q <= rx_fifo_empty ? 8'h00 : rx_fifo_rdata;
                                SPI_REG_RD_DATA: shift_out_q <= reg_rdata;
                                SPI_DMEM_RD_DATA: begin
                                    shift_out_q   <= dmem_rd_buf_q;
                                    dmem_addr_q   <= dmem_addr_q + 12'd1;
                                    dmem_rd_req_q <= 1'b1; // Zero-bubble prefetch of next byte!
                                end
                                default:        shift_out_q <= global_status;
                            endcase
                            load_miso_on_fall_q <= 1'b0;
                        end else begin
                            shift_out_q <= {shift_out_q[6:0], 1'b0};
                        end
                    end
                end
            end
        end
    end

endmodule : host_spi_bridge_v2


// =============================================================================
// Module: protocol_emulator_v2_top
// Purpose: Complete v2 Quad-Core + Dual-SRAM Protocol SoC integrating:
//            - 1st 4 KB Main IMEM SRAM + 65-Clock Hardware Fast-Boot L0 Loader
//            - 4x 1-Cycle Pipelined Execution Cores (SM0..SM3) w/ 8-Byte FIFOs
//            - 8-Bit Inter-Core IRQ Sync Bus & Zero-Host FIFO Gateway Crossbar
//            - Step 1 Framing Co-Processor + Hardware 0xD5 Ethernet SFD Matcher
//            - Step 3 2nd 4 KB Data SRAM + TX/RX Ring DMA + RLE Replay + Fault Injector
//            - Upgraded SPI Mode 0 Command & Register Bridge
// =============================================================================
module protocol_emulator_v2_top (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       ena,

    // Host SPI & Control Interface
    input  logic       host_load_mode,
    input  logic       host_spi_cs_n,
    input  logic       host_spi_sck,
    input  logic       host_spi_mosi,
    output logic       host_spi_miso,
    input  logic       ext_rx_carrier,

    // Dedicated Status, Side-Set & Hardware Trigger Outputs
    output logic       sm0_side_set,
    output logic       sm1_side_set,
    output logic       sm2_side_set,
    output logic       sm3_side_set,
    output logic       fault_trig_out,
    output logic       host_irq_out,
    output logic       coproc_or_rle_act,

    // Physical 8-Bit Bidirectional Protocol Bus
    input  logic [7:0] protocol_rx_pins,
    output logic [7:0] protocol_tx_pins,
    output logic [7:0] protocol_oe_pins
);
    localparam logic [1:0] LINE_BYPASS          = 2'd0;
    localparam logic [1:0] LINE_MANCHESTER      = 2'd1;
    localparam logic [1:0] CRC_MODE_ETH32       = 2'd0;
    localparam logic [2:0] FAULT_OFF            = 3'd0;

    localparam logic [7:0] REG_SM_RUN           = 8'h00;
    localparam logic [7:0] REG_SM_RESET         = 8'h01;
    localparam logic [7:0] REG_SM_SEL           = 8'h02;
    localparam logic [7:0] REG_SM_HALTED        = 8'h03;
    localparam logic [7:0] REG_IRQ_SET          = 8'h04;
    localparam logic [7:0] REG_IRQ_CLR          = 8'h05;
    localparam logic [7:0] REG_IMEM_LOAD        = 8'h06;
    localparam logic [7:0] REG_FIFO_STAT        = 8'h07;
    localparam logic [7:0] REG_COPROC_CFG       = 8'h08;
    localparam logic [7:0] REG_COPROC_CFG2      = 8'h09;
    localparam logic [7:0] REG_COPROC_STAT      = 8'h0A;
    localparam logic [7:0] REG_CARRIER_CFG      = 8'h0B;
    localparam logic [7:0] REG_LOOPBACK_CFG     = 8'h0C;
    localparam logic [7:0] REG_TX_DMA_BASE_LO   = 8'h10;
    localparam logic [7:0] REG_TX_DMA_BASE_HI   = 8'h11;
    localparam logic [7:0] REG_TX_DMA_LEN_LO    = 8'h12;
    localparam logic [7:0] REG_TX_DMA_LEN_HI    = 8'h13;
    localparam logic [7:0] REG_TX_DMA_CTRL      = 8'h14;
    localparam logic [7:0] REG_RX_DMA_CTRL      = 8'h15;
    localparam logic [7:0] REG_RX_CONSUME_LO    = 8'h16;
    localparam logic [7:0] REG_RX_CONSUME_HI    = 8'h17;
    localparam logic [7:0] REG_RX_DESC_START_LO = 8'h18;
    localparam logic [7:0] REG_RX_DESC_START_HI = 8'h19;
    localparam logic [7:0] REG_RX_DESC_LEN_LO   = 8'h1A;
    localparam logic [7:0] REG_RX_DESC_LEN_HI   = 8'h1B;
    localparam logic [7:0] REG_RX_RING_CNT_LO   = 8'h1C;
    localparam logic [7:0] REG_RX_RING_CNT_HI   = 8'h1D;
    localparam logic [7:0] REG_RLE_START_LO     = 8'h20;
    localparam logic [7:0] REG_RLE_START_HI     = 8'h21;
    localparam logic [7:0] REG_RLE_COUNT_LO     = 8'h22;
    localparam logic [7:0] REG_RLE_COUNT_HI     = 8'h23;
    localparam logic [7:0] REG_RLE_CTRL         = 8'h24;
    localparam logic [7:0] REG_FAULT_CFG        = 8'h28;
    localparam logic [7:0] REG_FAULT_OFF_LO     = 8'h29;
    localparam logic [7:0] REG_FAULT_OFF_HI     = 8'h2A;
    localparam logic [7:0] REG_FAULT_LEN        = 8'h2B;
    localparam logic [7:0] REG_FAULT_PAT_CFG    = 8'h2C;
    localparam logic [7:0] REG_FAULT_PAT0       = 8'h2D;
    localparam logic [7:0] REG_FAULT_PAT1       = 8'h2E;
    localparam logic [7:0] REG_FAULT_MASK0      = 8'h2F;
    localparam logic [7:0] REG_CLKDIV_INT_LO    = 8'h30;
    localparam logic [7:0] REG_CLKDIV_INT_HI    = 8'h31;
    localparam logic [7:0] REG_CLKDIV_FRAC      = 8'h32;
    localparam logic [7:0] REG_CLKDIV_APPLY     = 8'h33;
    localparam logic [7:0] REG_RX_CRC_0         = 8'h34;
    localparam logic [7:0] REG_RX_CRC_1         = 8'h35;
    localparam logic [7:0] REG_RX_CRC_2         = 8'h36;
    localparam logic [7:0] REG_RX_CRC_3         = 8'h37;
    localparam logic [7:0] REG_FAULT_MASK1      = 8'h38;
    localparam logic [7:0] REG_TS_CTRL          = 8'h39;
    localparam logic [7:0] REG_TS_SOF_0         = 8'h3A;
    localparam logic [7:0] REG_TS_SOF_1         = 8'h3B;
    localparam logic [7:0] REG_TS_SOF_2         = 8'h3C;
    localparam logic [7:0] REG_TS_EOF_0         = 8'h3D;
    localparam logic [7:0] REG_TS_EOF_1         = 8'h3E;
    localparam logic [7:0] REG_TS_EOF_2         = 8'h3F;

    // =========================================================================
    // 1. Control & Configuration Registers
    // =========================================================================
    logic [3:0]  sm_run_q;
    logic [3:0]  sm_reset_pulse_q;
    logic [3:0]  sm_fclr_pulse_q;
    logic [1:0]  active_sm_q;
    logic [1:0]  gateway_mode_q;
    logic        tx_dma_route_en_q;
    logic        rx_dma_sm_sel_q;

    // Inter-Core 8-Bit Shared IRQ Flags
    logic [7:0]  irq_flags_q;
    logic [7:0]  host_irq_set_q;
    logic [7:0]  host_irq_clr_q;

    // Hardware Main IMEM -> L0 IMEM 65-Clock Fast-Boot Loader
    logic        loader_busy_q;
    logic        loader_rd_valid_q;
    logic [1:0]  loader_sm_q;
    logic [4:0]  loader_slot_q;
    logic [4:0]  loader_rd_idx_q;
    logic [4:0]  loader_wr_idx_q;

    // Co-Processor Configuration Registers
    logic [1:0]  cfg_line_mode_q;
    logic [1:0]  cfg_crc_mode_q;
    logic        cfg_tp_idl_en_q;
    logic        cfg_sfd_match_en_q;
    logic        cfg_coproc_tx_pin_en_q;
    logic        cfg_coproc_diff_en_q;
    logic [3:0]  cfg_manch_half_clks_q;
    logic        cfg_coproc_loopback_q;
    logic [2:0]  cfg_rx_pin_sel_q;
    logic        cfg_ext_carrier_en_q;
    logic        cfg_tx_dma_irq7_en_q;

    // TX & RX DMA Configuration Registers
    logic [10:0] cfg_tx_dma_base_q;
    logic [11:0] cfg_tx_dma_len_q;
    logic        tx_dma_start_q;
    logic        tx_dma_abort_q;

    logic        cfg_rx_dma_en_q;
    logic        rx_dma_clear_q;
    logic        rx_desc_ack_q;
    logic        rx_consume_pulse_q;
    logic [11:0] cfg_rx_consume_len_q;

    // RLE Bus Replay Configuration Registers
    logic [9:0]  cfg_rle_start_word_q;
    logic [10:0] cfg_rle_entry_cnt_q;
    logic        cfg_rle_loop_en_q;
    logic        rle_start_q;
    logic        rle_stop_q;

    // Silicon Self-Test Loopback Registers (REG_LOOPBACK_CFG)
    logic        cfg_gpio_loopback_q;
    logic        cfg_lb_coproc_q;
    logic        cfg_lb_od_pullup_q;
    logic        cfg_lb_pair_swap_q;

    // Deterministic Fault Injector & Pattern-Match Configuration Registers
    logic        cfg_fault_en_q;
    logic [2:0]  cfg_fault_mode_q;
    logic [1:0]  cfg_fault_pin_mask_q;
    logic [15:0] cfg_fault_offset_q;
    logic [7:0]  cfg_fault_len_q;
    logic        cfg_fault_pat_en_q;
    logic        cfg_fault_pat_2byte_q;
    logic        cfg_fault_pat_msb_q;
    logic [7:0]  cfg_fault_pat0_q;
    logic [7:0]  cfg_fault_pat1_q;
    logic [7:0]  cfg_fault_mask0_q;
    logic [7:0]  cfg_fault_mask1_q;

    // Cycle-Accurate 24-Bit RX Frame Timestamp Registers
    logic [23:0] ts_cnt_q;
    logic [23:0] ts_sof_q;
    logic [23:0] ts_eof_q;
    logic        ts_sof_valid_q;
    logic        ts_eof_valid_q;
    logic        ts_clear_q;
    logic        coproc_rx_act_prev_q;

    // Fractional Clock Divider Staging & Per-SM DPLL Config
    logic [15:0] cfg_div_int_stage_q;
    logic [7:0]  cfg_div_frac_stage_q;
    logic [3:0]  sm_div_we_q;
    logic [3:0]  sm_dpll_en_q;
    logic [2:0]  sm_dpll_pin_q [0:3];

    // =========================================================================
    // 2. Host SPI Bridge Wires & Main 4 KB IMEM SRAM
    // =========================================================================
    logic        spi_imem_wen;
    logic [10:0] spi_imem_waddr;
    logic [15:0] spi_imem_wdata;
    logic        spi_imem_err;

    logic        spi_l0_wen;
    logic [1:0]  spi_l0_wsm;
    logic [5:0]  spi_l0_waddr;
    logic [15:0] spi_l0_wdata;

    logic        spi_tx_push;
    logic [7:0]  spi_tx_wdata;
    logic        spi_rx_pop;

    logic        spi_ctrl_wen;
    logic [7:0]  spi_ctrl_wdata;

    logic        spi_reg_wen;
    logic [7:0]  spi_reg_addr;
    logic [7:0]  spi_reg_wdata;
    logic [7:0]  spi_reg_rdata;

    logic        spi_dmem_req;
    logic        spi_dmem_wen;
    logic [11:0] spi_dmem_addr;
    logic [7:0]  spi_dmem_wdata;
    logic        spi_dmem_gnt;
    logic        spi_dmem_rvalid;
    logic [7:0]  spi_dmem_rdata_byte;
    logic [31:0] spi_dmem_rdata_word;

    // Main 4 KB IMEM SRAM Bus (Muxed between Host SPI writes & Hardware Fast-Boot Loader reads)
    wire         imem_sram_ren   = loader_busy_q;
    wire         imem_sram_wen   = !loader_busy_q && spi_imem_wen;
    wire  [10:0] imem_sram_addr  = loader_busy_q ? {loader_slot_q, 1'b0, loader_rd_idx_q} : spi_imem_waddr;
    logic [15:0] imem_sram_rdata;

    imem_sram_wrapper u_imem_sram (
        .clk   (clk),
        .rst_n (rst_n),
        .ren   (imem_sram_ren),
        .wen   (imem_sram_wen),
        .addr  (imem_sram_addr),
        .wdata (spi_imem_wdata),
        .rdata (imem_sram_rdata)
    );

    // =========================================================================
    // 3. Quad-Core Execution Cluster Signals (SM0 .. SM3)
    // =========================================================================
    logic [3:0]  sm_halted;
    logic [3:0]  sm_coll;
    logic [3:0]  sm_osr_empty;
    logic [3:0]  sm_tx_full, sm_tx_empty, sm_tx_ovf;
    logic [3:0]  sm_rx_full, sm_rx_empty, sm_rx_ovf;
    logic [3:0]  sm_tx_cnt [0:3];
    logic [3:0]  sm_rx_cnt [0:3];
    logic [7:0]  sm_rx_rdata [0:3];
    logic [7:0]  sm_irq_set [0:3];
    logic [7:0]  sm_irq_clr [0:3];
    logic [7:0]  sm_gpio_out [0:3];
    logic [7:0]  sm_gpio_oe [0:3];
    logic [5:0]  sm_pc [0:3];
    logic [3:0]  sm_ss;

    logic [3:0]  sm_coproc_tx_init, sm_coproc_tx_valid, sm_coproc_tx_bit;
    logic [3:0]  sm_coproc_tx_crc_en, sm_coproc_tx_crc_flush;
    logic [3:0]  sm_coproc_rx_init, sm_coproc_rx_crc_en;

    // Active SM RX FIFO Readback Mux for Host SPI
    wire [7:0] active_rx_rdata = sm_rx_rdata[active_sm_q];
    wire       active_rx_empty = sm_rx_empty[active_sm_q];
    wire       active_rx_full  = sm_rx_full[active_sm_q];
    wire       active_tx_full  = sm_tx_full[active_sm_q];
    wire       active_tx_empty = sm_tx_empty[active_sm_q];
    wire [3:0] active_rx_cnt   = sm_rx_cnt[active_sm_q];

    // =========================================================================
    // 4. DMA, RLE Bus Replay & Fault Injector Wires
    // =========================================================================
    logic        tx_dma_active, tx_dma_done, tx_dma_done_pulse;
    logic        dma_tx_push;
    logic [7:0]  dma_tx_wdata;

    logic        dma_rx_pop;
    logic [10:0] rx_ring_wptr, rx_ring_rptr;
    logic [11:0] rx_ring_count;
    logic        rx_ring_ovf;
    logic        rx_desc_valid, rx_desc_crc_ok;
    logic [10:0] rx_desc_start;
    logic [11:0] rx_desc_len;

    logic        replay_active, replay_done;
    logic [7:0]  replay_oe, replay_out;

    logic        fault_bit_out, fault_wire_p_out, fault_wire_n_out, fault_triggered, fault_armed, fault_trig_raw, fault_trig_q;

    // Step 1 Framing Co-Processor Wires
    logic        coproc_tx_ready, coproc_tx_busy;
    logic [31:0] coproc_tx_crc_val, coproc_rx_crc_val;
    logic        coproc_tx_p, coproc_tx_n;
    logic        coproc_rx_valid, coproc_rx_bit, coproc_rx_eof;
    logic        coproc_rx_active, coproc_rx_crc_match, coproc_rx_stuff_err;

    // =========================================================================
    // 5. Zero-Host Autonomous Protocol Gateway (FIFO Crossbar)
    //      01: SM0 RX -> SM1 TX
    //      10: SM2 RX -> SM0 TX
    //      11: Bidirectional SM0 <-> SM1
    // =========================================================================
    wire gw_0to1_en = (gateway_mode_q == 2'b01) || (gateway_mode_q == 2'b11);
    wire gw_1to0_en = (gateway_mode_q == 2'b11);
    wire gw_2to0_en = (gateway_mode_q == 2'b10);

    wire gw_0to1_xfer = gw_0to1_en && !sm_rx_empty[0] && !sm_tx_full[1];
    wire gw_1to0_xfer = gw_1to0_en && !sm_rx_empty[1] && !sm_tx_full[0];
    wire gw_2to0_xfer = gw_2to0_en && !sm_rx_empty[2] && !sm_tx_full[0];

    // Per-SM TX FIFO Push & Data Mux
    logic [3:0] sm_host_tx_push;
    logic [7:0] sm_host_tx_wdata [0:3];
    logic [3:0] sm_host_rx_pop;

    always_comb begin
        // SM0 TX: TX DMA > Gateway (SM1->SM0 or SM2->SM0) > Host SPI
        if (tx_dma_route_en_q) begin
            sm_host_tx_push[0]  = dma_tx_push;
            sm_host_tx_wdata[0] = dma_tx_wdata;
        end else if (gw_1to0_xfer) begin
            sm_host_tx_push[0]  = 1'b1;
            sm_host_tx_wdata[0] = sm_rx_rdata[1];
        end else if (gw_2to0_xfer) begin
            sm_host_tx_push[0]  = 1'b1;
            sm_host_tx_wdata[0] = sm_rx_rdata[2];
        end else begin
            sm_host_tx_push[0]  = spi_tx_push && (active_sm_q == 2'd0);
            sm_host_tx_wdata[0] = spi_tx_wdata;
        end

        // SM1 TX: Gateway (SM0->SM1) > Host SPI
        if (gw_0to1_xfer) begin
            sm_host_tx_push[1]  = 1'b1;
            sm_host_tx_wdata[1] = sm_rx_rdata[0];
        end else begin
            sm_host_tx_push[1]  = spi_tx_push && (active_sm_q == 2'd1);
            sm_host_tx_wdata[1] = spi_tx_wdata;
        end

        // SM2 & SM3 TX: Host SPI
        sm_host_tx_push[2]  = spi_tx_push && (active_sm_q == 2'd2);
        sm_host_tx_wdata[2] = spi_tx_wdata;
        sm_host_tx_push[3]  = spi_tx_push && (active_sm_q == 2'd3);
        sm_host_tx_wdata[3] = spi_tx_wdata;

        // Per-SM RX FIFO Pop Mux
        sm_host_rx_pop[0] = (cfg_rx_dma_en_q &&  rx_dma_sm_sel_q) ? dma_rx_pop :
                            gw_0to1_xfer                          ? 1'b1 :
                                                                    (spi_rx_pop && (active_sm_q == 2'd0));
        sm_host_rx_pop[1] = gw_1to0_xfer ? 1'b1 : (spi_rx_pop && (active_sm_q == 2'd1));
        sm_host_rx_pop[2] = (cfg_rx_dma_en_q && !rx_dma_sm_sel_q) ? dma_rx_pop :
                            gw_2to0_xfer                          ? 1'b1 :
                                                                    (spi_rx_pop && (active_sm_q == 2'd2));
        sm_host_rx_pop[3] = spi_rx_pop && (active_sm_q == 2'd3);
    end

    // =========================================================================
    // 6. Hardware 0xD5 Ethernet SFD Matcher & Co-Processor Wiring
    // =========================================================================
    logic       sfd_locked_q;
    logic [7:0] sfd_shift_q;
    logic       sm2_ss_prev_q;

    wire coproc_rx_init_comb = sm_coproc_rx_init[0] || sm_coproc_rx_init[2] || rx_dma_clear_q;

    wire sfd_hit = coproc_rx_valid && !sfd_locked_q && ({coproc_rx_bit, sfd_shift_q[7:1]} == 8'hD5);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sfd_locked_q         <= 1'b0;
            sfd_shift_q          <= 8'h00;
            sm2_ss_prev_q        <= 1'b0;
            coproc_rx_act_prev_q <= 1'b0;
        end else begin
            sm2_ss_prev_q        <= sm_ss[2];
            coproc_rx_act_prev_q <= coproc_rx_active;
            if (coproc_rx_init_comb || sm_reset_pulse_q[2] || coproc_rx_eof) begin
                sfd_locked_q <= 1'b0;
                sfd_shift_q  <= 8'h00;
            end else if (coproc_rx_valid && !sfd_locked_q) begin
                sfd_shift_q <= {coproc_rx_bit, sfd_shift_q[7:1]};
                if (sfd_hit) begin
                    sfd_locked_q <= 1'b1;
                end
            end
        end
    end

    wire sm2_rx_valid_in   = cfg_sfd_match_en_q ? (coproc_rx_valid && sfd_locked_q) : coproc_rx_valid;
    wire coproc_rx_crc_en  = cfg_sfd_match_en_q ? (sm_coproc_rx_crc_en[2] && sfd_locked_q)
                                                :  sm_coproc_rx_crc_en[2];
    wire coproc_rx_sample  = (cfg_line_mode_q != LINE_MANCHESTER) && (sm_ss[2] && !sm2_ss_prev_q);

    // Hardware SOF/EOF Timestamp Trigger Pulses
    wire ts_sof_pulse = cfg_sfd_match_en_q ? sfd_hit : (coproc_rx_active && !coproc_rx_act_prev_q);
    wire ts_eof_pulse = coproc_rx_eof;

    // Carrier & RX pin selection (supports zero-wire internal silicon loopback self-test!)
    wire coproc_lb_eff     = cfg_coproc_loopback_q || cfg_lb_coproc_q;
    wire coproc_rx_pin_in  = coproc_lb_eff ? fault_wire_p_out
                                           : protocol_rx_pins[cfg_rx_pin_sel_q];
    wire coproc_rx_carrier = coproc_lb_eff
                           ? ((cfg_line_mode_q == LINE_MANCHESTER) ? (fault_wire_p_out ^ fault_wire_n_out) : 1'b1)
                           : (cfg_ext_carrier_en_q ? ext_rx_carrier : 1'b1);

    // Internal Silicon GPIO Loopback (with optional open-drain pull-up & pair-swap 0<->1, 2<->3...)
    // Feeds directly into each SM's 2-FF input synchronizer (zero combinational loops!)
    wire [7:0] lb_raw_bus  = (protocol_oe_pins & protocol_tx_pins) |
                             (~protocol_oe_pins & (cfg_lb_od_pullup_q ? 8'hFF : protocol_rx_pins));
    wire [7:0] lb_swap_bus = {
        lb_raw_bus[6], lb_raw_bus[7],
        lb_raw_bus[4], lb_raw_bus[5],
        lb_raw_bus[2], lb_raw_bus[3],
        lb_raw_bus[0], lb_raw_bus[1]
    };
    wire [7:0] sm_gpio_in_eff = cfg_gpio_loopback_q
                              ? (cfg_lb_pair_swap_q ? lb_swap_bus : lb_raw_bus)
                              : protocol_rx_pins;

    // Fault Injector TX activity & frame init
    wire fault_wire_act    = (cfg_line_mode_q == LINE_MANCHESTER)
                             ? (coproc_tx_p ^ coproc_tx_n)
                             : coproc_tx_busy;
    wire fault_frame_init  = sm_coproc_tx_init[0] || tx_dma_start_q;
    wire fault_bit_step    = sm_coproc_tx_valid[0] && coproc_tx_ready;

    framing_coprocessor #(.REG_BYPASS_TX(1'b1)) u_coproc (
        .clk                 (clk),
        .rst_n               (rst_n),
        .cfg_line_mode       (cfg_line_mode_q),
        .cfg_crc_mode        (cfg_crc_mode_q),
        .cfg_manch_half_clks (cfg_manch_half_clks_q),
        .cfg_tp_idl_en       (cfg_tp_idl_en_q),
        .tx_frame_init       (sm_coproc_tx_init[0]),
        .tx_crc_en           (sm_coproc_tx_crc_en[0]),
        .tx_crc_flush        (sm_coproc_tx_crc_flush[0]),
        .tx_bit_valid        (sm_coproc_tx_valid[0]),
        .tx_bit_in           (fault_bit_out),
        .tx_ready            (coproc_tx_ready),
        .tx_busy             (coproc_tx_busy),
        .tx_crc_val          (coproc_tx_crc_val),
        .tx_out_p            (coproc_tx_p),
        .tx_out_n            (coproc_tx_n),
        .rx_frame_init       (coproc_rx_init_comb),
        .rx_crc_en           (coproc_rx_crc_en),
        .rx_sample_step      (coproc_rx_sample),
        .rx_pin_in           (coproc_rx_pin_in),
        .rx_carrier_valid    (coproc_rx_carrier),
        .rx_bit_valid        (coproc_rx_valid),
        .rx_bit_out          (coproc_rx_bit),
        .rx_eof_pulse        (coproc_rx_eof),
        .rx_active           (coproc_rx_active),
        .rx_crc_match        (coproc_rx_crc_match),
        .rx_stuff_err        (coproc_rx_stuff_err),
        .rx_crc_val          (coproc_rx_crc_val)
    );

    // =========================================================================
    // 7. Instantiate 4x Independent v2 State Machine Tiles (SM0 .. SM3)
    // =========================================================================
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : gen_sm
            wire        sm_en_eff     = ena && sm_run_q[g] && !sm_halted[g] && !loader_busy_q;
            wire        sm_l0_wen_eff = (loader_rd_valid_q && (loader_sm_q == g[1:0])) ||
                                        (spi_l0_wen        && (spi_l0_wsm  == g[1:0]));
            wire [5:0]  sm_l0_wad_eff = loader_rd_valid_q ? {1'b0, loader_wr_idx_q} : spi_l0_waddr;
            wire [15:0] sm_l0_wdt_eff = loader_rd_valid_q ? imem_sram_rdata : spi_l0_wdata;

            wire sm_cp_tx_rdy = (g == 0) ? coproc_tx_ready     : 1'b1;
            wire sm_cp_rx_val = (g == 2) ? sm2_rx_valid_in     : 1'b0;
            wire sm_cp_rx_bit = (g == 2) ? coproc_rx_bit       : 1'b0;
            wire sm_cp_rx_eof = (g == 2) ? coproc_rx_eof       : 1'b0;
            // Variable-length TX completion flag (SM0/1/3): OSR empty + TX FIFO empty + TX DMA idle
            wire sm_tx_done   = sm_osr_empty[g] && sm_tx_empty[g] &&
                                ((g == 0) ? !(tx_dma_route_en_q && tx_dma_active) : 1'b1);
            wire sm_cp_rx_crc = (g == 2) ? coproc_rx_crc_match : sm_tx_done;

            protocol_sm_v2 u_sm (
                .clk                 (clk),
                .rst_n               (rst_n),
                .enable              (sm_en_eff),
                .cpu_reset           (sm_reset_pulse_q[g]),
                .fifo_clear          (sm_fclr_pulse_q[g]),
                .cpu_halted          (sm_halted[g]),
                .imem_wen            (sm_l0_wen_eff),
                .imem_waddr          (sm_l0_wad_eff),
                .imem_wdata          (sm_l0_wdt_eff),
                .cfg_clkdiv_we       (sm_div_we_q[g]),
                .cfg_clkdiv_int      (cfg_div_int_stage_q),
                .cfg_clkdiv_frac     (cfg_div_frac_stage_q),
                .cfg_dpll_en         (sm_dpll_en_q[g]),
                .cfg_dpll_pin        (sm_dpll_pin_q[g]),
                .host_tx_push        (sm_host_tx_push[g]),
                .host_tx_wdata       (sm_host_tx_wdata[g]),
                .tx_fifo_full        (sm_tx_full[g]),
                .tx_fifo_empty       (sm_tx_empty[g]),
                .tx_fifo_count       (sm_tx_cnt[g]),
                .tx_fifo_ovf         (sm_tx_ovf[g]),
                .host_rx_pop         (sm_host_rx_pop[g]),
                .host_rx_rdata       (sm_rx_rdata[g]),
                .rx_fifo_full        (sm_rx_full[g]),
                .rx_fifo_empty       (sm_rx_empty[g]),
                .rx_fifo_count       (sm_rx_cnt[g]),
                .rx_fifo_ovf         (sm_rx_ovf[g]),
                .irq_flags_in        (irq_flags_q),
                .irq_set_pulse       (sm_irq_set[g]),
                .irq_clr_pulse       (sm_irq_clr[g]),
                .coproc_tx_init      (sm_coproc_tx_init[g]),
                .coproc_tx_valid     (sm_coproc_tx_valid[g]),
                .coproc_tx_bit       (sm_coproc_tx_bit[g]),
                .coproc_tx_crc_en    (sm_coproc_tx_crc_en[g]),
                .coproc_tx_crc_flush (sm_coproc_tx_crc_flush[g]),
                .coproc_tx_ready     (sm_cp_tx_rdy),
                .coproc_rx_init      (sm_coproc_rx_init[g]),
                .coproc_rx_crc_en    (sm_coproc_rx_crc_en[g]),
                .coproc_rx_valid     (sm_cp_rx_val),
                .coproc_rx_bit       (sm_cp_rx_bit),
                .coproc_rx_eof       (sm_cp_rx_eof),
                .coproc_rx_crc_match (sm_cp_rx_crc),
                .collision_flag      (sm_coll[g]),
                .pc_debug            (sm_pc[g]),
                .osr_empty           (sm_osr_empty[g]),
                .gpio_in_raw         (sm_gpio_in_eff),
                .gpio_out            (sm_gpio_out[g]),
                .gpio_oe             (sm_gpio_oe[g]),
                .side_set_pin        (sm_ss[g])
            );
        end
    endgenerate

    // =========================================================================
    // 8. Step 3 Subsystem: 2nd 4 KB Data SRAM, TX/RX Ring DMA, RLE & Faults
    // =========================================================================
    wire [7:0] dma_rx_fifo_rdata = rx_dma_sm_sel_q ? sm_rx_rdata[0] : sm_rx_rdata[2];
    wire       dma_rx_fifo_empty = rx_dma_sm_sel_q ? sm_rx_empty[0] : sm_rx_empty[2];

    dmem_dma_engine u_dmem_dma (
        .clk                (clk),
        .rst_n              (rst_n),
        .host_req           (spi_dmem_req),
        .host_wen           (spi_dmem_wen),
        .host_word_mode     (1'b0),
        .host_addr          (spi_dmem_addr),
        .host_wdata         ({24'd0, spi_dmem_wdata}),
        .host_gnt           (spi_dmem_gnt),
        .host_rvalid        (spi_dmem_rvalid),
        .host_rdata_byte    (spi_dmem_rdata_byte),
        .host_rdata_word    (spi_dmem_rdata_word),
        .tx_dma_start       (tx_dma_start_q),
        .tx_dma_abort       (tx_dma_abort_q),
        .tx_dma_base        (cfg_tx_dma_base_q),
        .tx_dma_len         (cfg_tx_dma_len_q),
        .tx_dma_active      (tx_dma_active),
        .tx_dma_done        (tx_dma_done),
        .tx_dma_done_pulse  (tx_dma_done_pulse),
        .tx_fifo_push       (dma_tx_push),
        .tx_fifo_wdata      (dma_tx_wdata),
        .tx_fifo_full       (sm_tx_full[0]),
        .rx_dma_en          (cfg_rx_dma_en_q),
        .rx_dma_clear       (rx_dma_clear_q),
        .rx_consume_pulse   (rx_consume_pulse_q),
        .rx_consume_len     (cfg_rx_consume_len_q),
        .rx_eof_in          (coproc_rx_eof),
        .rx_crc_ok_in       (coproc_rx_crc_match),
        .rx_desc_ack        (rx_desc_ack_q),
        .rx_fifo_pop        (dma_rx_pop),
        .rx_fifo_rdata      (dma_rx_fifo_rdata),
        .rx_fifo_empty      (dma_rx_fifo_empty),
        .rx_ring_wptr       (rx_ring_wptr),
        .rx_ring_rptr       (rx_ring_rptr),
        .rx_ring_count      (rx_ring_count),
        .rx_ring_ovf        (rx_ring_ovf),
        .rx_desc_valid      (rx_desc_valid),
        .rx_desc_start      (rx_desc_start),
        .rx_desc_len        (rx_desc_len),
        .rx_desc_crc_ok     (rx_desc_crc_ok),
        .replay_start       (rle_start_q),
        .replay_stop        (rle_stop_q),
        .replay_loop_en     (cfg_rle_loop_en_q),
        .replay_start_word  (cfg_rle_start_word_q),
        .replay_entry_count (cfg_rle_entry_cnt_q),
        .replay_active      (replay_active),
        .replay_done        (replay_done),
        .replay_oe          (replay_oe),
        .replay_out         (replay_out),
        .fault_en           (cfg_fault_en_q),
        .fault_mode         (cfg_fault_mode_q),
        .fault_offset       (cfg_fault_offset_q),
        .fault_len          (cfg_fault_len_q),
        .fault_pin_mask     (cfg_fault_pin_mask_q),
        .fault_frame_init   (fault_frame_init),
        .fault_bit_step     (fault_bit_step),
        .fault_bit_in       (sm_coproc_tx_bit[0]),
        .fault_bit_out      (fault_bit_out),
        .fault_wire_active  (fault_wire_act),
        .fault_wire_p_in    (coproc_tx_p),
        .fault_wire_n_in    (coproc_tx_n),
        .fault_wire_p_out   (fault_wire_p_out),
        .fault_wire_n_out   (fault_wire_n_out),
        .fault_pat_en       (cfg_fault_pat_en_q),
        .fault_pat_2byte    (cfg_fault_pat_2byte_q),
        .fault_pat_msb      (cfg_fault_pat_msb_q),
        .fault_pat0         (cfg_fault_pat0_q),
        .fault_pat1         (cfg_fault_pat1_q),
        .fault_mask0        (cfg_fault_mask0_q),
        .fault_mask1        (cfg_fault_mask1_q),
        .fault_trig_out     (fault_trig_raw),
        .fault_triggered    (fault_triggered),
        .fault_armed        (fault_armed)
    );

    // =========================================================================
    // 9. Host SPI Bridge & Global Status / Register Readback Mux
    // =========================================================================
    wire [7:0] global_status = {
        rx_desc_valid,
        tx_dma_done,
        fault_triggered,
        replay_active,
        rx_ring_ovf,
        spi_imem_err,
        (|sm_halted),
        (|(sm_run_q & ~sm_halted))
    };

    always_comb begin
        case (spi_reg_addr)
            REG_SM_RUN:           spi_reg_rdata = {4'b0000, sm_run_q};
            REG_SM_SEL:           spi_reg_rdata = {2'b00, rx_dma_sm_sel_q, tx_dma_route_en_q, gateway_mode_q, active_sm_q};
            REG_SM_HALTED:        spi_reg_rdata = {sm_coll, sm_halted};
            REG_IRQ_SET,
            REG_IRQ_CLR:          spi_reg_rdata = irq_flags_q;
            REG_IMEM_LOAD:        spi_reg_rdata = {loader_busy_q, loader_sm_q, loader_slot_q};
            REG_FIFO_STAT:        spi_reg_rdata = {active_rx_full, active_rx_empty, active_tx_full, active_tx_empty, active_rx_cnt};
            REG_COPROC_CFG:       spi_reg_rdata = {cfg_coproc_diff_en_q, cfg_coproc_tx_pin_en_q, cfg_sfd_match_en_q, cfg_tp_idl_en_q, cfg_crc_mode_q, cfg_line_mode_q};
            REG_COPROC_CFG2:      spi_reg_rdata = {cfg_rx_pin_sel_q, cfg_coproc_loopback_q, cfg_manch_half_clks_q};
            REG_COPROC_STAT:      spi_reg_rdata = {coproc_rx_active, coproc_tx_busy, coproc_rx_crc_match, coproc_rx_stuff_err, sfd_locked_q, 3'b000};
            REG_CARRIER_CFG:      spi_reg_rdata = {6'd0, cfg_tx_dma_irq7_en_q, cfg_ext_carrier_en_q};
            REG_LOOPBACK_CFG:     spi_reg_rdata = {4'd0, cfg_lb_pair_swap_q, cfg_lb_od_pullup_q, cfg_lb_coproc_q, cfg_gpio_loopback_q};
            REG_TX_DMA_BASE_LO:   spi_reg_rdata = cfg_tx_dma_base_q[7:0];
            REG_TX_DMA_BASE_HI:   spi_reg_rdata = {5'd0, cfg_tx_dma_base_q[10:8]};
            REG_TX_DMA_LEN_LO:    spi_reg_rdata = cfg_tx_dma_len_q[7:0];
            REG_TX_DMA_LEN_HI:    spi_reg_rdata = {4'd0, cfg_tx_dma_len_q[11:8]};
            REG_TX_DMA_CTRL:      spi_reg_rdata = {6'd0, tx_dma_done, tx_dma_active};
            REG_RX_DMA_CTRL:      spi_reg_rdata = {rx_desc_valid, rx_desc_crc_ok, rx_ring_ovf, 4'd0, cfg_rx_dma_en_q};
            REG_RX_CONSUME_LO:    spi_reg_rdata = cfg_rx_consume_len_q[7:0];
            REG_RX_CONSUME_HI:    spi_reg_rdata = {4'd0, cfg_rx_consume_len_q[11:8]};
            REG_RX_DESC_START_LO: spi_reg_rdata = rx_desc_start[7:0];
            REG_RX_DESC_START_HI: spi_reg_rdata = {rx_desc_valid, rx_desc_crc_ok, rx_ring_ovf, 2'b00, rx_desc_start[10:8]};
            REG_RX_DESC_LEN_LO:   spi_reg_rdata = rx_desc_len[7:0];
            REG_RX_DESC_LEN_HI:   spi_reg_rdata = {4'd0, rx_desc_len[11:8]};
            REG_RX_RING_CNT_LO:   spi_reg_rdata = rx_ring_count[7:0];
            REG_RX_RING_CNT_HI:   spi_reg_rdata = {4'd0, rx_ring_count[11:8]};
            REG_RLE_START_LO:     spi_reg_rdata = cfg_rle_start_word_q[7:0];
            REG_RLE_START_HI:     spi_reg_rdata = {6'd0, cfg_rle_start_word_q[9:8]};
            REG_RLE_COUNT_LO:     spi_reg_rdata = cfg_rle_entry_cnt_q[7:0];
            REG_RLE_COUNT_HI:     spi_reg_rdata = {5'd0, cfg_rle_entry_cnt_q[10:8]};
            REG_RLE_CTRL:         spi_reg_rdata = {5'd0, cfg_rle_loop_en_q, replay_done, replay_active};
            REG_FAULT_CFG:        spi_reg_rdata = {fault_triggered, fault_armed, cfg_fault_pin_mask_q, cfg_fault_mode_q, cfg_fault_en_q};
            REG_FAULT_OFF_LO:     spi_reg_rdata = cfg_fault_offset_q[7:0];
            REG_FAULT_OFF_HI:     spi_reg_rdata = cfg_fault_offset_q[15:8];
            REG_FAULT_LEN:        spi_reg_rdata = cfg_fault_len_q;
            REG_FAULT_PAT_CFG:    spi_reg_rdata = {5'd0, cfg_fault_pat_msb_q, cfg_fault_pat_2byte_q, cfg_fault_pat_en_q};
            REG_FAULT_PAT0:       spi_reg_rdata = cfg_fault_pat0_q;
            REG_FAULT_PAT1:       spi_reg_rdata = cfg_fault_pat1_q;
            REG_FAULT_MASK0:      spi_reg_rdata = cfg_fault_mask0_q;
            REG_CLKDIV_INT_LO:    spi_reg_rdata = cfg_div_int_stage_q[7:0];
            REG_CLKDIV_INT_HI:    spi_reg_rdata = cfg_div_int_stage_q[15:8];
            REG_CLKDIV_FRAC:      spi_reg_rdata = cfg_div_frac_stage_q;
            REG_RX_CRC_0:         spi_reg_rdata = coproc_rx_crc_val[7:0];
            REG_RX_CRC_1:         spi_reg_rdata = coproc_rx_crc_val[15:8];
            REG_RX_CRC_2:         spi_reg_rdata = coproc_rx_crc_val[23:16];
            REG_RX_CRC_3:         spi_reg_rdata = coproc_rx_crc_val[31:24];
            REG_FAULT_MASK1:      spi_reg_rdata = cfg_fault_mask1_q;
            REG_TS_CTRL:          spi_reg_rdata = {6'd0, ts_eof_valid_q, ts_sof_valid_q};
            REG_TS_SOF_0:         spi_reg_rdata = ts_sof_q[7:0];
            REG_TS_SOF_1:         spi_reg_rdata = ts_sof_q[15:8];
            REG_TS_SOF_2:         spi_reg_rdata = ts_sof_q[23:16];
            REG_TS_EOF_0:         spi_reg_rdata = ts_eof_q[7:0];
            REG_TS_EOF_1:         spi_reg_rdata = ts_eof_q[15:8];
            REG_TS_EOF_2:         spi_reg_rdata = ts_eof_q[23:16];
            default:              spi_reg_rdata = 8'h00;
        endcase
    end

    host_spi_bridge_v2 u_host_spi (
        .clk              (clk),
        .rst_n            (rst_n),
        .load_mode        (host_load_mode),
        .spi_cs_n         (host_spi_cs_n),
        .spi_sck          (host_spi_sck),
        .spi_mosi         (host_spi_mosi),
        .spi_miso         (host_spi_miso),
        .imem_wen         (spi_imem_wen),
        .imem_waddr       (spi_imem_waddr),
        .imem_wdata       (spi_imem_wdata),
        .imem_loader_busy (loader_busy_q),
        .imem_err_sticky  (spi_imem_err),
        .l0_wen           (spi_l0_wen),
        .l0_wsm           (spi_l0_wsm),
        .l0_waddr         (spi_l0_waddr),
        .l0_wdata         (spi_l0_wdata),
        .tx_fifo_push     (spi_tx_push),
        .tx_fifo_wdata    (spi_tx_wdata),
        .rx_fifo_pop      (spi_rx_pop),
        .rx_fifo_rdata    (active_rx_rdata),
        .rx_fifo_empty    (active_rx_empty),
        .ctrl_wen         (spi_ctrl_wen),
        .ctrl_wdata       (spi_ctrl_wdata),
        .reg_wen          (spi_reg_wen),
        .reg_addr         (spi_reg_addr),
        .reg_wdata        (spi_reg_wdata),
        .reg_rdata        (spi_reg_rdata),
        .global_status    (global_status),
        .dmem_req         (spi_dmem_req),
        .dmem_wen         (spi_dmem_wen),
        .dmem_addr        (spi_dmem_addr),
        .dmem_wdata       (spi_dmem_wdata),
        .dmem_gnt         (spi_dmem_gnt),
        .dmem_rvalid      (spi_dmem_rvalid),
        .dmem_rdata_byte  (spi_dmem_rdata_byte)
    );

    // =========================================================================
    // 10. Sequential Register File, Inter-Core IRQ Bus & 65-Clk L0 Loader FSM
    // =========================================================================
    wire [7:0] all_irq_set = sm_irq_set[0] | sm_irq_set[1] | sm_irq_set[2] | sm_irq_set[3] |
                             host_irq_set_q | {cfg_tx_dma_irq7_en_q && tx_dma_done_pulse, 7'd0};
    wire [7:0] all_irq_clr = sm_irq_clr[0] | sm_irq_clr[1] | sm_irq_clr[2] | sm_irq_clr[3] |
                             host_irq_clr_q;

    integer k;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sm_run_q               <= 4'b0000;
            sm_reset_pulse_q       <= 4'b0000;
            sm_fclr_pulse_q        <= 4'b0000;
            active_sm_q            <= 2'd0;
            gateway_mode_q         <= 2'b00;
            tx_dma_route_en_q      <= 1'b0;
            rx_dma_sm_sel_q        <= 1'b0;
            irq_flags_q            <= 8'h00;
            host_irq_set_q         <= 8'h00;
            host_irq_clr_q         <= 8'h00;
            loader_busy_q          <= 1'b0;
            loader_rd_valid_q      <= 1'b0;
            loader_sm_q            <= 2'd0;
            loader_slot_q          <= 5'd0;
            loader_rd_idx_q        <= 5'd0;
            loader_wr_idx_q        <= 5'd0;
            cfg_line_mode_q        <= LINE_BYPASS;
            cfg_crc_mode_q         <= CRC_MODE_ETH32;
            cfg_tp_idl_en_q        <= 1'b1;
            cfg_sfd_match_en_q     <= 1'b0;
            cfg_coproc_tx_pin_en_q <= 1'b0;
            cfg_coproc_diff_en_q   <= 1'b0;
            cfg_manch_half_clks_q  <= 4'd3;
            cfg_coproc_loopback_q  <= 1'b0;
            cfg_rx_pin_sel_q       <= 3'd2;
            cfg_ext_carrier_en_q   <= 1'b0;
            cfg_tx_dma_irq7_en_q   <= 1'b0;
            cfg_tx_dma_base_q      <= 11'd0;
            cfg_tx_dma_len_q       <= 12'd0;
            tx_dma_start_q         <= 1'b0;
            tx_dma_abort_q         <= 1'b0;
            cfg_rx_dma_en_q        <= 1'b0;
            rx_dma_clear_q         <= 1'b0;
            rx_desc_ack_q          <= 1'b0;
            rx_consume_pulse_q     <= 1'b0;
            cfg_rx_consume_len_q   <= 12'd0;
            cfg_rle_start_word_q   <= 10'd0;
            cfg_rle_entry_cnt_q    <= 11'd0;
            cfg_rle_loop_en_q      <= 1'b0;
            rle_start_q            <= 1'b0;
            rle_stop_q             <= 1'b0;
            cfg_gpio_loopback_q    <= 1'b0;
            cfg_lb_coproc_q        <= 1'b0;
            cfg_lb_od_pullup_q     <= 1'b0;
            cfg_lb_pair_swap_q     <= 1'b0;
            cfg_fault_en_q         <= 1'b0;
            cfg_fault_mode_q       <= FAULT_OFF;
            cfg_fault_pin_mask_q   <= 2'b00;
            cfg_fault_offset_q     <= 16'd0;
            cfg_fault_len_q        <= 8'd0;
            cfg_fault_pat_en_q     <= 1'b0;
            cfg_fault_pat_2byte_q  <= 1'b0;
            cfg_fault_pat_msb_q    <= 1'b0;
            cfg_fault_pat0_q       <= 8'h00;
            cfg_fault_pat1_q       <= 8'h00;
            cfg_fault_mask0_q      <= 8'hFF;
            cfg_fault_mask1_q      <= 8'hFF;
            ts_cnt_q               <= 24'd0;
            ts_sof_q               <= 24'd0;
            ts_eof_q               <= 24'd0;
            ts_sof_valid_q         <= 1'b0;
            ts_eof_valid_q         <= 1'b0;
            ts_clear_q             <= 1'b0;
            cfg_div_int_stage_q    <= 16'd1;
            cfg_div_frac_stage_q   <= 8'd0;
            sm_div_we_q            <= 4'b0000;
            sm_dpll_en_q           <= 4'b0000;
            for (k = 0; k < 4; k = k + 1) begin
                sm_dpll_pin_q[k] <= 3'd0;
            end
        end else begin
            // Clear 1-cycle strobes
            sm_reset_pulse_q   <= 4'b0000;
            sm_fclr_pulse_q    <= 4'b0000;
            host_irq_set_q     <= 8'h00;
            host_irq_clr_q     <= 8'h00;
            tx_dma_start_q     <= 1'b0;
            tx_dma_abort_q     <= 1'b0;
            rx_dma_clear_q     <= 1'b0;
            rx_desc_ack_q      <= 1'b0;
            rx_consume_pulse_q <= 1'b0;
            rle_start_q        <= 1'b0;
            rle_stop_q         <= 1'b0;
            sm_div_we_q        <= 4'b0000;
            ts_clear_q         <= 1'b0;

            // Free-running 24-bit hardware cycle timestamp counter & SOF/EOF capture
            if (ts_clear_q) begin
                ts_cnt_q       <= 24'd0;
                ts_sof_q       <= 24'd0;
                ts_eof_q       <= 24'd0;
                ts_sof_valid_q <= 1'b0;
                ts_eof_valid_q <= 1'b0;
            end else begin
                if (ena) begin
                    ts_cnt_q <= ts_cnt_q + 24'd1;
                end
                if (rx_dma_clear_q) begin
                    ts_sof_valid_q <= 1'b0;
                    ts_eof_valid_q <= 1'b0;
                end
                if (ts_sof_pulse) begin
                    ts_sof_q       <= ts_cnt_q;
                    ts_sof_valid_q <= 1'b1;
                end
                if (ts_eof_pulse) begin
                    ts_eof_q       <= ts_cnt_q;
                    ts_eof_valid_q <= 1'b1;
                end
            end

            // Update Shared 8-Bit Inter-Core IRQ Sync Register
            irq_flags_q <= (irq_flags_q & ~all_irq_clr) | all_irq_set;

            // Auto-clear run bit for any SM that reaches HALT
            sm_run_q <= sm_run_q & ~sm_halted;

            // 65-Clock Main IMEM SRAM -> Target SM L0 IMEM Fast-Boot Loader
            loader_rd_valid_q <= loader_busy_q;
            loader_wr_idx_q   <= loader_rd_idx_q;
            if (loader_busy_q) begin
                if (loader_rd_idx_q == 5'd31) begin
                    loader_busy_q <= 1'b0;
                end else begin
                    loader_rd_idx_q <= loader_rd_idx_q + 5'd1;
                end
            end

            // Quick CMD_CTRL decode
            if (spi_ctrl_wen) begin
                sm_run_q <= spi_ctrl_wdata[3:0];
                if (spi_ctrl_wdata[4]) begin
                    sm_reset_pulse_q <= 4'b1111;
                    irq_flags_q      <= 8'h00;
                end
                if (spi_ctrl_wdata[5]) begin
                    sm_fclr_pulse_q <= 4'b1111;
                end
            end

            // Register File Writes (CMD_WRITE_REG)
            if (spi_reg_wen) begin
                case (spi_reg_addr)
                    REG_SM_RUN:   sm_run_q <= spi_reg_wdata[3:0];
                    REG_SM_RESET: begin
                        sm_reset_pulse_q <= spi_reg_wdata[3:0];
                        sm_fclr_pulse_q  <= spi_reg_wdata[7:4];
                    end
                    REG_SM_SEL: begin
                        active_sm_q       <= spi_reg_wdata[1:0];
                        gateway_mode_q    <= spi_reg_wdata[3:2];
                        tx_dma_route_en_q <= spi_reg_wdata[4];
                        rx_dma_sm_sel_q   <= spi_reg_wdata[5];
                    end
                    REG_IRQ_SET: host_irq_set_q <= spi_reg_wdata;
                    REG_IRQ_CLR: host_irq_clr_q <= spi_reg_wdata;
                    REG_IMEM_LOAD: begin
                        if (spi_reg_wdata[7] && !loader_busy_q) begin
                            loader_busy_q   <= 1'b1;
                            loader_sm_q     <= spi_reg_wdata[6:5];
                            loader_slot_q   <= spi_reg_wdata[4:0];
                            loader_rd_idx_q <= 5'd0;
                            sm_run_q[spi_reg_wdata[6:5]] <= 1'b0;
                        end
                    end
                    REG_COPROC_CFG: begin
                        cfg_line_mode_q        <= spi_reg_wdata[1:0];
                        cfg_crc_mode_q         <= spi_reg_wdata[3:2];
                        cfg_tp_idl_en_q        <= spi_reg_wdata[4];
                        cfg_sfd_match_en_q     <= spi_reg_wdata[5];
                        cfg_coproc_tx_pin_en_q <= spi_reg_wdata[6];
                        cfg_coproc_diff_en_q   <= spi_reg_wdata[7];
                    end
                    REG_COPROC_CFG2: begin
                        cfg_manch_half_clks_q <= spi_reg_wdata[3:0];
                        cfg_coproc_loopback_q <= spi_reg_wdata[4];
                        cfg_rx_pin_sel_q      <= spi_reg_wdata[7:5];
                    end
                    REG_CARRIER_CFG: begin
                        cfg_ext_carrier_en_q <= spi_reg_wdata[0];
                        cfg_tx_dma_irq7_en_q <= spi_reg_wdata[1];
                    end
                    REG_LOOPBACK_CFG: begin
                        cfg_gpio_loopback_q <= spi_reg_wdata[0];
                        cfg_lb_coproc_q     <= spi_reg_wdata[1];
                        cfg_lb_od_pullup_q  <= spi_reg_wdata[2];
                        cfg_lb_pair_swap_q  <= spi_reg_wdata[3];
                    end
                    REG_TX_DMA_BASE_LO: cfg_tx_dma_base_q[7:0]  <= spi_reg_wdata;
                    REG_TX_DMA_BASE_HI: cfg_tx_dma_base_q[10:8] <= spi_reg_wdata[2:0];
                    REG_TX_DMA_LEN_LO:  cfg_tx_dma_len_q[7:0]   <= spi_reg_wdata;
                    REG_TX_DMA_LEN_HI:  cfg_tx_dma_len_q[11:8]  <= spi_reg_wdata[3:0];
                    REG_TX_DMA_CTRL: begin
                        tx_dma_start_q <= spi_reg_wdata[0];
                        tx_dma_abort_q <= spi_reg_wdata[1];
                    end
                    REG_RX_DMA_CTRL: begin
                        cfg_rx_dma_en_q    <= spi_reg_wdata[0];
                        rx_dma_clear_q     <= spi_reg_wdata[1];
                        rx_desc_ack_q      <= spi_reg_wdata[2];
                        rx_consume_pulse_q <= spi_reg_wdata[3];
                    end
                    REG_RX_CONSUME_LO: cfg_rx_consume_len_q[7:0]  <= spi_reg_wdata;
                    REG_RX_CONSUME_HI: cfg_rx_consume_len_q[11:8] <= spi_reg_wdata[3:0];
                    REG_RLE_START_LO:  cfg_rle_start_word_q[7:0]  <= spi_reg_wdata;
                    REG_RLE_START_HI:  cfg_rle_start_word_q[9:8]  <= spi_reg_wdata[1:0];
                    REG_RLE_COUNT_LO:  cfg_rle_entry_cnt_q[7:0]   <= spi_reg_wdata;
                    REG_RLE_COUNT_HI:  cfg_rle_entry_cnt_q[10:8]  <= spi_reg_wdata[2:0];
                    REG_RLE_CTRL: begin
                        rle_start_q       <= spi_reg_wdata[0];
                        rle_stop_q        <= spi_reg_wdata[1];
                        cfg_rle_loop_en_q <= spi_reg_wdata[2];
                    end
                    REG_FAULT_CFG: begin
                        cfg_fault_en_q       <= spi_reg_wdata[0];
                        cfg_fault_mode_q     <= spi_reg_wdata[3:1];
                        cfg_fault_pin_mask_q <= spi_reg_wdata[5:4];
                    end
                    REG_FAULT_OFF_LO: cfg_fault_offset_q[7:0]  <= spi_reg_wdata;
                    REG_FAULT_OFF_HI: cfg_fault_offset_q[15:8] <= spi_reg_wdata;
                    REG_FAULT_LEN:    cfg_fault_len_q          <= spi_reg_wdata;
                    REG_FAULT_PAT_CFG: begin
                        cfg_fault_pat_en_q    <= spi_reg_wdata[0];
                        cfg_fault_pat_2byte_q <= spi_reg_wdata[1];
                        cfg_fault_pat_msb_q   <= spi_reg_wdata[2];
                    end
                    REG_FAULT_PAT0:  cfg_fault_pat0_q  <= spi_reg_wdata;
                    REG_FAULT_PAT1:  cfg_fault_pat1_q  <= spi_reg_wdata;
                    REG_FAULT_MASK0: cfg_fault_mask0_q <= spi_reg_wdata;
                    REG_FAULT_MASK1: cfg_fault_mask1_q <= spi_reg_wdata;
                    REG_TS_CTRL:     ts_clear_q        <= spi_reg_wdata[0];
                    REG_CLKDIV_INT_LO:  cfg_div_int_stage_q[7:0]  <= spi_reg_wdata;
                    REG_CLKDIV_INT_HI:  cfg_div_int_stage_q[15:8] <= spi_reg_wdata;
                    REG_CLKDIV_FRAC:    cfg_div_frac_stage_q      <= spi_reg_wdata;
                    REG_CLKDIV_APPLY: begin
                        if (spi_reg_wdata[7]) begin
                            sm_div_we_q[spi_reg_wdata[1:0]]   <= 1'b1;
                            sm_dpll_en_q[spi_reg_wdata[1:0]]  <= spi_reg_wdata[2];
                            sm_dpll_pin_q[spi_reg_wdata[1:0]] <= spi_reg_wdata[5:3];
                        end
                    end
                    default: ;
                endcase
            end
        end
    end

    // =========================================================================
    // 11. Physical Protocol Bus Arbiter (RLE Replay > Co-Processor > SM0..SM3)
    // =========================================================================
    logic [7:0] sm_mux_out;
    logic [7:0] sm_mux_oe;
    integer p;

    always_comb begin
        for (p = 0; p < 8; p = p + 1) begin
            if (sm_gpio_oe[0][p]) begin
                sm_mux_oe[p]  = 1'b1;
                sm_mux_out[p] = sm_gpio_out[0][p];
            end else if (sm_gpio_oe[1][p]) begin
                sm_mux_oe[p]  = 1'b1;
                sm_mux_out[p] = sm_gpio_out[1][p];
            end else if (sm_gpio_oe[2][p]) begin
                sm_mux_oe[p]  = 1'b1;
                sm_mux_out[p] = sm_gpio_out[2][p];
            end else if (sm_gpio_oe[3][p]) begin
                sm_mux_oe[p]  = 1'b1;
                sm_mux_out[p] = sm_gpio_out[3][p];
            end else begin
                sm_mux_oe[p]  = 1'b0;
                sm_mux_out[p] = 1'b0;
            end
        end

        if (replay_active) begin
            protocol_oe_pins = replay_oe;
            protocol_tx_pins = replay_out;
        end else begin
            protocol_oe_pins = sm_mux_oe;
            protocol_tx_pins = sm_mux_out;

            if (cfg_coproc_tx_pin_en_q) begin
                // Allow SM1 (e.g., 10BASE-T NLP keepalive) to drive [1:0] when Manchester TX is idle
                if (coproc_tx_busy || (cfg_line_mode_q != LINE_MANCHESTER) || !sm_gpio_oe[1][0]) begin
                    protocol_oe_pins[0] = 1'b1;
                    protocol_tx_pins[0] = fault_wire_p_out;
                end
                if (cfg_coproc_diff_en_q &&
                    (coproc_tx_busy || (cfg_line_mode_q != LINE_MANCHESTER) || !sm_gpio_oe[1][1])) begin
                    protocol_oe_pins[1] = 1'b1;
                    protocol_tx_pins[1] = fault_wire_n_out;
                end
            end
        end
    end

    // Register hardware scope trigger output (glitch-free uo_out[2] & 60 MHz I/O closure)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) fault_trig_q <= 1'b0;
        else        fault_trig_q <= fault_trig_raw;
    end
    assign fault_trig_out    = fault_trig_q;

    // Dedicated Side-Set & Status Outputs
    assign sm0_side_set      = sm_ss[0];
    assign sm1_side_set      = sm_ss[1];
    assign sm2_side_set      = sm_ss[2];
    assign sm3_side_set      = sm_ss[3];
    assign host_irq_out      = rx_desc_valid || !active_rx_empty;
    assign coproc_or_rle_act = coproc_tx_busy || replay_active;

    // Cleanly terminate intentionally unused debug/status outputs for zero lint warnings
    wire _unused_ok = &{
        spi_dmem_rdata_word,
        spi_ctrl_wdata[7:6],
        sfd_shift_q[0],
        rx_ring_wptr,
        rx_ring_rptr,
        coproc_tx_crc_val,
        sm_tx_ovf,
        sm_rx_ovf,
        sm_tx_cnt[0], sm_tx_cnt[1], sm_tx_cnt[2], sm_tx_cnt[3],
        sm_pc[0], sm_pc[1], sm_pc[2], sm_pc[3],
        sm_osr_empty[2],
        sm_coproc_tx_init[3:1],
        sm_coproc_tx_valid[3:1],
        sm_coproc_tx_bit[3:1],
        sm_coproc_tx_crc_en[3:1],
        sm_coproc_tx_crc_flush[3:1],
        sm_coproc_rx_init[3], sm_coproc_rx_init[1],
        sm_coproc_rx_crc_en[3], sm_coproc_rx_crc_en[1:0],
        1'b0
    };

endmodule : protocol_emulator_v2_top


// =============================================================================
// Module: tt_um_protocol_emulator
// Purpose: Tiny Tapeout CMOS5L Top-Level Pad Wrapper for the v2 Quad-Core
//          + Dual-SRAM Protocol Emulator SoC with full ena & rst_n gating.
// =============================================================================
module tt_um_protocol_emulator (
    input  wire [7:0] ui_in,    // Dedicated Inputs  (Host SPI + Ext Carrier)
    output wire [7:0] uo_out,   // Dedicated Outputs (Side-Sets, MISO, Scope Trig, IRQ)
    input  wire [7:0] uio_in,   // Bidirectional I/O Input Path
    output wire [7:0] uio_out,  // Bidirectional I/O Output Path
    output wire [7:0] uio_oe,   // Bidirectional I/O Output Enable (1=Out, 0=High-Z)
    input  wire       ena,      // Tiny Tapeout Tile Enable
    input  wire       clk,      // System Clock (40 MHz nominal)
    input  wire       rst_n     // Active-Low Reset
);

    logic       spi_miso;
    logic       sm0_ss, sm1_ss, sm2_ss, sm3_ss;
    logic       fault_trig;
    logic       host_irq;
    logic       act_flag;
    logic [7:0] proto_tx;
    logic [7:0] proto_oe;

    // Register ena into ena_q for internal SoC execution to break combinational
    // ena -> core -> fault -> pad setup paths at 60 MHz; keep raw ena on 1-gate pad clamp.
    logic ena_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ena_q <= 1'b0;
        else        ena_q <= ena;
    end

    wire active_tile = ena_q;

    protocol_emulator_v2_top u_soc (
        .clk               (clk),
        .rst_n             (rst_n),
        .ena               (ena_q),
        .host_load_mode    (ui_in[0]),
        .host_spi_cs_n     (ui_in[1]),
        .host_spi_sck      (ui_in[2]),
        .host_spi_mosi     (ui_in[3]),
        .host_spi_miso     (spi_miso),
        .ext_rx_carrier    (ui_in[4]),
        .sm0_side_set      (sm0_ss),
        .sm1_side_set      (sm1_ss),
        .sm2_side_set      (sm2_ss),
        .sm3_side_set      (sm3_ss),
        .fault_trig_out    (fault_trig),
        .host_irq_out      (host_irq),
        .coproc_or_rle_act (act_flag),
        .protocol_rx_pins  (uio_in),
        .protocol_tx_pins  (proto_tx),
        .protocol_oe_pins  (proto_oe)
    );

    // Gate all physical pads to 0 / High-Z when tile is deselected or in reset
    assign uio_oe  = active_tile ? proto_oe : 8'h00;
    assign uio_out = active_tile ? proto_tx : 8'h00;

    wire [7:0] uo_raw = {
        act_flag,
        sm3_ss,
        sm2_ss,
        sm1_ss,
        host_irq,
        fault_trig,
        spi_miso,
        sm0_ss
    };
    assign uo_out = active_tile ? uo_raw : 8'h00;

    wire _unused_ui = &{ui_in[7:5], 1'b0};

endmodule : tt_um_protocol_emulator

`default_nettype wire
