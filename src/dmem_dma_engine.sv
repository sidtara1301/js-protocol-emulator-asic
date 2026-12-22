`default_nettype none

// =============================================================================
// Package: dma_v2_pkg
// Purpose: Memory map constants and Fault Injector mode encodings for Step 3:
//            - 4 KB Data SRAM (1024 x 32-bit RM_IHPSG13_1P_1024x32_c2_bm_bist)
//                * 0x000..0x7FF (Words   0..511): 2 KB TX Packet Buffer
//                * 0x800..0xFFF (Words 512..1023): 2 KB RX Ring Buffer
//                * Full 0..1023 words accessible to RLE Bus Replay & Host SPI
//            - Deterministic Protocol Fault Injector (Bitstream + Wire Glitch)
//            - Zero-Bubble RLE Arbitrary Pattern Generator / Bus Replay Engine
// =============================================================================
`ifndef SYNTHESIS
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off UNUSED */
package dma_v2_pkg;

    // 3-bit Fault Injector Modes
    typedef enum logic [2:0] {
        FAULT_OFF        = 3'd0, // Transparent passthrough
        FAULT_BIT_FLIP   = 3'd1, // Bitstream: invert bit_in for [offset .. offset+len-1]
        FAULT_BIT_FORCE0 = 3'd2, // Bitstream: force bit_out = 0 for [offset .. offset+len-1]
        FAULT_BIT_FORCE1 = 3'd3, // Bitstream: force bit_out = 1 for [offset .. offset+len-1]
        FAULT_GLITCH_INV = 3'd4, // Wire: invert selected wire_p/wire_n for exact clock window
        FAULT_GLITCH_0   = 3'd5, // Wire: force selected wire_p/wire_n = 0 for exact clock window
        FAULT_GLITCH_1   = 3'd6  // Wire: force selected wire_p/wire_n = 1 for exact clock window
    } fault_mode_e;

endpackage : dma_v2_pkg
/* verilator lint_on UNUSED */
/* verilator lint_on UNUSEDPARAM */
`endif


// =============================================================================
// Module: data_sram_wrapper
// Purpose: Wraps the 2nd physical IHP 130nm 1024x32 Single-Port SRAM Macro
//          (RM_IHPSG13_1P_1024x32_c2_bm_bist) with byte-lane bit-masking
//          (A_BM) for single-cycle byte writes and full 32-bit word reads.
// =============================================================================
module data_sram_wrapper (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        ren,        // Read Enable
    input  logic        wen,        // Write Enable
    input  logic [3:0]  byte_en,    // Per-byte write mask (4'b1111 = full 32-bit write)
    input  logic [9:0]  addr,       // 10-bit 32-bit word address (0..1023 = 4 KB)
    input  logic [31:0] wdata,      // 32-bit write data
    output logic [31:0] rdata       // 32-bit synchronous read data (1-cycle latency)
);

    wire [31:0] bit_mask = {
        {8{byte_en[3]}},
        {8{byte_en[2]}},
        {8{byte_en[1]}},
        {8{byte_en[0]}}
    };

`ifdef SIM_BEHAVIORAL_SRAM
    logic [31:0] sim_mem [0:1023];
    logic [31:0] rdata_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rdata_q <= 32'h0000_0000;
        end else begin
            if (wen) begin
                sim_mem[addr] <= (sim_mem[addr] & ~bit_mask) | (wdata & bit_mask);
            end
            if (ren && !wen) begin
                rdata_q <= sim_mem[addr];
            end
        end
    end
    assign rdata = rdata_q;
`else
    wire _unused_rst_n = rst_n;

    RM_IHPSG13_1P_1024x32_c2_bm_bist u_ihp_data_sram (
        .A_CLK        (clk),
        .A_MEN        (ren | wen),
        .A_WEN        (wen),
        .A_REN        (ren & ~wen),
        .A_ADDR       (addr),
        .A_DIN        (wdata),
        .A_DLY        (1'b1),
        .A_DOUT       (rdata),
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

endmodule : data_sram_wrapper


// =============================================================================
// Module: protocol_fault_injector
// Purpose: Deterministic Protocol Compliance Fuzzer & Cycle-Exact Wire Glitcher.
//            - Bitstream path: counts serial beats (`bit_step`) from `frame_init`
//              and applies FLIP / FORCE0 / FORCE1 across [offset .. offset+len-1].
//            - Wire path: counts active wire clocks (`wire_active`) from
//              `frame_init` and applies GLITCH_INV / GLITCH_0 / GLITCH_1 to
//              selected differential pins (`cfg_pin_mask[1:0]`) with 1-clock
//              repeatability (e.g., 25 ns runt pulse or post-CRC bit flip).
//            - Drives `trig_out` high during active injection for scope probing.
// =============================================================================
module protocol_fault_injector (
    input  logic        clk,
    input  logic        rst_n,

    // Configuration Registers
    input  logic        cfg_fault_en,      // Master enable
    input  logic [2:0]  cfg_fault_mode,    // dma_v2_pkg::fault_mode_e
    input  logic [15:0] cfg_fault_offset,  // Starting bit index (bit modes) or clock index (wire modes)
    input  logic [7:0]  cfg_fault_len,     // Number of consecutive bits or clocks to mutate (0 = none)
    input  logic [1:0]  cfg_pin_mask,      // Wire modes: [0]=affect wire_p, [1]=affect wire_n

    // Pattern / Byte-Match Arming Configuration (0 = legacy immediate arm)
    input  logic        cfg_pat_en,        // 1 = wait for serial pattern match before counting offset
    input  logic        cfg_pat_2byte,     // 0 = 1-byte match (pat0/mask0), 1 = 2-byte match (pat0->pat1)
    input  logic        cfg_pat_msb,       // 0 = LSB-first (Eth/USB/UART), 1 = MSB-first (CAN/SPI/I2C)
    input  logic [7:0]  cfg_pat0,          // First expected byte
    input  logic [7:0]  cfg_pat1,          // Second expected byte (when cfg_pat_2byte == 1)
    input  logic [7:0]  cfg_mask0,         // Bit mask for byte 0 (1 = compare, 0 = don't care)
    input  logic [7:0]  cfg_mask1,         // Bit mask for byte 1 (1 = compare, 0 = don't care)

    // Frame Synchronization
    input  logic        frame_init,        // Reset counters, matcher, and sticky flags at SOF

    // Bitstream Injection Path (Pre-LineCoder / Serial Stream)
    input  logic        bit_step,          // 1 when a genuine serial bit beat occurs
    input  logic        bit_in,            // Original serial bit
    output logic        bit_out,           // Mutated (or bypassed) serial bit

    // Cycle-Exact Wire Glitch Path (Post-LineCoder / Differential Pins)
    input  logic        wire_active,       // 1 while frame is active on wire (gates cycle counter)
    input  logic        wire_p_in,         // Original TX+ / single-ended output
    input  logic        wire_n_in,         // Original TX- / complementary output
    output logic        wire_p_out,        // Glitched (or bypassed) TX+
    output logic        wire_n_out,        // Glitched (or bypassed) TX-

    // Hardware Scope Trigger & Sticky Status
    output logic        trig_out,          // High during active fault/glitch cycle(s)
    output logic        fault_triggered,   // Sticky 1 once programmed fault has fired
    output logic        fault_armed        // 1 when armed (immediate or pattern matched)
);
    localparam logic [2:0] FAULT_BIT_FLIP   = 3'd1;
    localparam logic [2:0] FAULT_BIT_FORCE0 = 3'd2;
    localparam logic [2:0] FAULT_BIT_FORCE1 = 3'd3;
    localparam logic [2:0] FAULT_GLITCH_INV = 3'd4;
    localparam logic [2:0] FAULT_GLITCH_0   = 3'd5;
    localparam logic [2:0] FAULT_GLITCH_1   = 3'd6;

    // Registered countdown flags remove 16-bit adder/comparator from output timing path!
    logic [15:0] bit_wait_q;
    logic        bit_wait_zero_q;
    logic [7:0]  bit_rem_q;
    logic        bit_rem_nz_q;

    logic [15:0] cyc_wait_q;
    logic        cyc_wait_zero_q;
    logic [7:0]  cyc_rem_q;
    logic        cyc_rem_nz_q;

    logic        armed_q;
    logic [15:0] pat_sr_q;
    logic [4:0]  pat_bits_q;
    logic        triggered_q;

    wire is_bit_mode  = (cfg_fault_mode == FAULT_BIT_FLIP)   ||
                        (cfg_fault_mode == FAULT_BIT_FORCE0) ||
                        (cfg_fault_mode == FAULT_BIT_FORCE1);

    wire is_wire_mode = (cfg_fault_mode == FAULT_GLITCH_INV) ||
                        (cfg_fault_mode == FAULT_GLITCH_0)   ||
                        (cfg_fault_mode == FAULT_GLITCH_1);

    // 1-Byte / 2-Byte Masked Serial Pattern Matcher (LSB-first or MSB-first)
    wire [15:0] pat_sr_next   = cfg_pat_msb ? {pat_sr_q[14:0], bit_in}
                                            : {bit_in, pat_sr_q[15:1]};
    wire [4:0]  pat_bits_next = (pat_bits_q == 5'd16) ? 5'd16 : (pat_bits_q + 5'd1);

    wire [7:0]  cand_b0 = cfg_pat_msb ? (cfg_pat_2byte ? pat_sr_next[15:8] : pat_sr_next[7:0])
                                      : (cfg_pat_2byte ? pat_sr_next[7:0]  : pat_sr_next[15:8]);
    wire [7:0]  cand_b1 = cfg_pat_msb ? pat_sr_next[7:0] : pat_sr_next[15:8];

    wire match_b0 = ((cand_b0 & cfg_mask0) == (cfg_pat0 & cfg_mask0));
    wire match_b1 = ((cand_b1 & cfg_mask1) == (cfg_pat1 & cfg_mask1));
    wire pat_hit  = cfg_pat_2byte ? ((pat_bits_next >= 5'd16) && match_b0 && match_b1)
                                  : ((pat_bits_next >= 5'd8)  && match_b0);

    // 2-gate output window decode (60+ MHz timing friendly)
    wire in_bit_win = cfg_fault_en && is_bit_mode  && armed_q && bit_wait_zero_q && bit_rem_nz_q;
    wire in_cyc_win = cfg_fault_en && is_wire_mode && wire_active && armed_q && cyc_wait_zero_q && cyc_rem_nz_q;

    // Combinational Bitstream Mutation
    always_comb begin
        bit_out = bit_in;
        if (in_bit_win) begin
            case (cfg_fault_mode)
                FAULT_BIT_FLIP:   bit_out = ~bit_in;
                FAULT_BIT_FORCE0: bit_out = 1'b0;
                FAULT_BIT_FORCE1: bit_out = 1'b1;
                default:          bit_out = bit_in;
            endcase
        end
    end

    // Combinational Cycle-Exact Wire Glitch Mutation
    always_comb begin
        wire_p_out = wire_p_in;
        wire_n_out = wire_n_in;
        if (in_cyc_win) begin
            if (cfg_pin_mask[0]) begin
                case (cfg_fault_mode)
                    FAULT_GLITCH_INV: wire_p_out = ~wire_p_in;
                    FAULT_GLITCH_0:   wire_p_out = 1'b0;
                    FAULT_GLITCH_1:   wire_p_out = 1'b1;
                    default:          wire_p_out = wire_p_in;
                endcase
            end
            if (cfg_pin_mask[1]) begin
                case (cfg_fault_mode)
                    FAULT_GLITCH_INV: wire_n_out = ~wire_n_in;
                    FAULT_GLITCH_0:   wire_n_out = 1'b0;
                    FAULT_GLITCH_1:   wire_n_out = 1'b1;
                    default:          wire_n_out = wire_n_in;
                endcase
            end
        end
    end

    assign trig_out        = (in_bit_win && bit_step) || in_cyc_win;
    assign fault_triggered = triggered_q;
    assign fault_armed     = armed_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bit_wait_q      <= 16'd0;
            bit_wait_zero_q <= 1'b1;
            bit_rem_q       <= 8'd0;
            bit_rem_nz_q    <= 1'b0;
            cyc_wait_q      <= 16'd0;
            cyc_wait_zero_q <= 1'b1;
            cyc_rem_q       <= 8'd0;
            cyc_rem_nz_q    <= 1'b0;
            armed_q         <= 1'b0;
            pat_sr_q        <= 16'd0;
            pat_bits_q      <= 5'd0;
            triggered_q     <= 1'b0;
        end else if (frame_init || !cfg_fault_en) begin
            bit_wait_q      <= cfg_fault_offset;
            bit_wait_zero_q <= (cfg_fault_offset == 16'd0);
            bit_rem_q       <= cfg_fault_len;
            bit_rem_nz_q    <= (cfg_fault_len != 8'd0);
            cyc_wait_q      <= cfg_fault_offset;
            cyc_wait_zero_q <= (cfg_fault_offset == 16'd0);
            cyc_rem_q       <= cfg_fault_len;
            cyc_rem_nz_q    <= (cfg_fault_len != 8'd0);
            armed_q         <= !cfg_pat_en;
            pat_sr_q        <= 16'd0;
            pat_bits_q      <= 5'd0;
            triggered_q     <= 1'b0;
        end else begin
            if (!armed_q) begin
                if (bit_step) begin
                    pat_sr_q   <= pat_sr_next;
                    pat_bits_q <= pat_bits_next;
                    if (pat_hit) begin
                        armed_q <= 1'b1;
                    end
                end
            end else begin
                if (bit_step) begin
                    if (!bit_wait_zero_q) begin
                        bit_wait_q      <= bit_wait_q - 16'd1;
                        bit_wait_zero_q <= (bit_wait_q == 16'd1);
                    end else if (bit_rem_nz_q) begin
                        bit_rem_q       <= bit_rem_q - 8'd1;
                        bit_rem_nz_q    <= (bit_rem_q != 8'd1);
                    end
                end
                if (wire_active) begin
                    if (!cyc_wait_zero_q) begin
                        cyc_wait_q      <= cyc_wait_q - 16'd1;
                        cyc_wait_zero_q <= (cyc_wait_q == 16'd1);
                    end else if (cyc_rem_nz_q) begin
                        cyc_rem_q       <= cyc_rem_q - 8'd1;
                        cyc_rem_nz_q    <= (cyc_rem_q != 8'd1);
                    end
                end
            end
            if (trig_out) begin
                triggered_q <= 1'b1;
            end
        end
    end

endmodule : protocol_fault_injector


// =============================================================================
// Module: rle_bus_replay
// Purpose: Zero-Bubble Run-Length Encoded (RLE) Arbitrary Pattern Generator &
//          Bus Replay Engine reading 32-bit vectors from the 4 KB Data SRAM:
//            Vector Format: { uio_oe[7:0], uio_out[7:0], hold_cycles[15:0] }
//            Hold Duration: (hold_cycles + 1) system clocks (1 .. 65,536 clks).
//          Uses a 2-entry prefetch queue + direct SRAM bypass to sustain up to
//          1 transition/clock (40 MHz) with zero gaps in One-Shot or Loop mode.
// =============================================================================
module rle_bus_replay (
    input  logic        clk,
    input  logic        rst_n,

    // Control & Configuration
    input  logic        replay_start,      // 1-clock pulse to begin playback
    input  logic        replay_stop,       // 1-clock pulse to abort playback immediately
    input  logic        cfg_loop_en,       // 0 = One-Shot, 1 = Zero-Bubble Continuous Loop
    input  logic [9:0]  cfg_start_word,    // Starting 32-bit word address in 4 KB SRAM (0..1023)
    input  logic [10:0] cfg_entry_count,   // Number of 32-bit RLE vectors (1..1024)

    // Unified Data SRAM Read Master Port
    output logic        sram_req,          // Read request to arbiter (Priority 1)
    output logic [9:0]  sram_addr,         // Target 32-bit word address
    input  logic        sram_gnt,          // Request granted on this clock
    input  logic        sram_rvalid,       // Granted read data valid on this clock (1-clk latency)
    input  logic [31:0] sram_rdata,        // 32-bit RLE vector from SRAM

    // Driven Pin Outputs & Status
    output logic        replay_active,     // High while actively driving pins (mux select in top)
    output logic        replay_done,       // Sticky 1 when one-shot sequence completes cleanly
    output logic [7:0]  replay_oe,         // Driven uio_oe[7:0]
    output logic [7:0]  replay_out         // Driven uio_out[7:0]
);

    logic        running_q;
    logic        fetch_en_q;
    logic        inflight_q;
    logic [9:0]  fetch_ptr_q;
    logic [10:0] fetch_rem_q;

    // 2-entry prefetch queue
    logic [31:0] buf_q [0:1];
    logic        buf_rptr_q;
    logic        buf_wptr_q;
    logic [1:0]  buf_cnt_q;

    // Active output vector registers
    logic        vec_active_q;
    logic        replay_done_q;
    logic [7:0]  cur_oe_q;
    logic [7:0]  cur_out_q;
    logic [15:0] hold_cnt_q;

    wire need_pop     = running_q && (!vec_active_q || (hold_cnt_q == 16'd0));
    wire bypass_load  = need_pop && (buf_cnt_q == 2'd0) && sram_rvalid;
    wire do_pop       = need_pop && (buf_cnt_q != 2'd0);
    wire do_push      = running_q && sram_rvalid && !bypass_load;

    wire [1:0] buf_cnt_after = buf_cnt_q + {1'b0, do_push} - {1'b0, do_pop};

    // Request next word whenever running, more entries remain, and buffer will have room
    assign sram_req      = running_q && fetch_en_q && (buf_cnt_after < 2'd2);
    assign sram_addr     = fetch_ptr_q;
    assign replay_active = vec_active_q;
    assign replay_done   = replay_done_q;
    assign replay_oe     = vec_active_q ? cur_oe_q  : 8'h00;
    assign replay_out    = vec_active_q ? cur_out_q : 8'h00;

    wire [31:0] next_vec = bypass_load ? sram_rdata : buf_q[buf_rptr_q];
    wire        load_vec = bypass_load || do_pop;
    wire        fin_done = running_q && vec_active_q && (hold_cnt_q == 16'd0) &&
                           !load_vec && !fetch_en_q && !inflight_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            running_q     <= 1'b0;
            fetch_en_q    <= 1'b0;
            inflight_q    <= 1'b0;
            fetch_ptr_q   <= 10'd0;
            fetch_rem_q   <= 11'd0;
            buf_q[0]      <= 32'd0;
            buf_q[1]      <= 32'd0;
            buf_rptr_q    <= 1'b0;
            buf_wptr_q    <= 1'b0;
            buf_cnt_q     <= 2'd0;
            vec_active_q  <= 1'b0;
            replay_done_q <= 1'b0;
            cur_oe_q      <= 8'h00;
            cur_out_q     <= 8'h00;
            hold_cnt_q    <= 16'd0;
        end else if (replay_stop) begin
            running_q     <= 1'b0;
            fetch_en_q    <= 1'b0;
            inflight_q    <= 1'b0;
            buf_rptr_q    <= 1'b0;
            buf_wptr_q    <= 1'b0;
            buf_cnt_q     <= 2'd0;
            vec_active_q  <= 1'b0;
            replay_done_q <= 1'b0;
            cur_oe_q      <= 8'h00;
            cur_out_q     <= 8'h00;
            hold_cnt_q    <= 16'd0;
        end else if (replay_start) begin
            buf_rptr_q    <= 1'b0;
            buf_wptr_q    <= 1'b0;
            buf_cnt_q     <= 2'd0;
            inflight_q    <= 1'b0;
            vec_active_q  <= 1'b0;
            cur_oe_q      <= 8'h00;
            cur_out_q     <= 8'h00;
            hold_cnt_q    <= 16'd0;
            if (cfg_entry_count == 11'd0) begin
                running_q     <= 1'b0;
                fetch_en_q    <= 1'b0;
                replay_done_q <= 1'b1;
            end else begin
                running_q     <= 1'b1;
                fetch_en_q    <= 1'b1;
                fetch_ptr_q   <= cfg_start_word;
                fetch_rem_q   <= cfg_entry_count;
                replay_done_q <= 1'b0;
            end
        end else begin
            // Track 1-cycle synchronous SRAM read pipeline
            inflight_q <= (sram_req && sram_gnt);

            // Advance fetch pointer & remaining counter on arbiter grant
            if (sram_req && sram_gnt) begin
                if (fetch_rem_q == 11'd1) begin
                    if (cfg_loop_en) begin
                        fetch_ptr_q <= cfg_start_word;
                        fetch_rem_q <= cfg_entry_count;
                    end else begin
                        fetch_rem_q <= 11'd0;
                        fetch_en_q  <= 1'b0;
                    end
                end else begin
                    fetch_ptr_q <= fetch_ptr_q + 10'd1;
                    fetch_rem_q <= fetch_rem_q - 11'd1;
                end
            end

            // Update 2-entry prefetch queue
            if (do_push) begin
                buf_q[buf_wptr_q] <= sram_rdata;
                buf_wptr_q        <= ~buf_wptr_q;
            end
            if (do_pop) begin
                buf_rptr_q <= ~buf_rptr_q;
            end
            buf_cnt_q <= buf_cnt_after;

            // Output vector stage
            if (load_vec) begin
                vec_active_q <= 1'b1;
                cur_oe_q     <= next_vec[31:24];
                cur_out_q    <= next_vec[23:16];
                hold_cnt_q   <= next_vec[15:0];
            end else if (fin_done) begin
                running_q     <= 1'b0;
                vec_active_q  <= 1'b0;
                cur_oe_q      <= 8'h00;
                cur_out_q     <= 8'h00;
                replay_done_q <= 1'b1;
            end else if (vec_active_q && (hold_cnt_q != 16'd0)) begin
                hold_cnt_q <= hold_cnt_q - 16'd1;
            end
        end
    end

endmodule : rle_bus_replay


// =============================================================================
// Module: dmem_dma_engine
// Purpose: Top-level Step 3 Memory & Hardware Offload Subsystem integrating:
//            1. 2nd 4 KB IHP Data SRAM (`data_sram_wrapper`)
//            2. Strict Priority Single-Port SRAM Arbiter:
//                 P1: RLE Bus Replay  >  P2: RX Ring DMA  >  P3: TX DMA  >  P4: Host SPI
//            3. TX Packet DMA (0x000..0x7FF -> SM TX FIFO with 32-bit word caching)
//            4. RX Ring-Buffer DMA (SM RX FIFO -> 0x800..0xFFF + EOF Frame Descriptor)
//            5. RLE Bus Replay / Arbitrary Pattern Generator (`rle_bus_replay`)
//            6. Deterministic Protocol Fault Injector (`protocol_fault_injector`)
// =============================================================================
module dmem_dma_engine (
    input  logic        clk,
    input  logic        rst_n,

    // -------------------------------------------------------------------------
    // Host SPI Byte / 32-Bit Word Data SRAM Port (0x000..0xFFF)
    // -------------------------------------------------------------------------
    input  logic        host_req,          // Assert high until host_gnt == 1
    input  logic        host_wen,          // 1 = Write, 0 = Read
    input  logic        host_word_mode,    // 0 = 8-bit byte access, 1 = 32-bit word access
    input  logic [11:0] host_addr,         // Byte address (0..4095); [11:2] = word addr
    input  logic [31:0] host_wdata,        // Byte in [7:0] (byte mode) or full 32b (word mode)
    output logic        host_gnt,          // High on clock when request is accepted
    output logic        host_rvalid,       // 1-clock strobe 1 cycle after read grant
    output logic [7:0]  host_rdata_byte,   // Selected byte from 32-bit read word
    output logic [31:0] host_rdata_word,   // Full 32-bit read word

    // -------------------------------------------------------------------------
    // TX Packet DMA Control & SM TX FIFO Master Port (Reads 0x000..0x7FF)
    // -------------------------------------------------------------------------
    input  logic        tx_dma_start,      // 1-clock pulse to start TX packet burst
    input  logic        tx_dma_abort,      // 1-clock pulse to stop TX DMA cleanly
    input  logic [10:0] tx_dma_base,       // Starting byte offset in TX SRAM (0..2047)
    input  logic [11:0] tx_dma_len,        // Total bytes to stream (0..2048)
    output logic        tx_dma_active,     // High while streaming
    output logic        tx_dma_done,       // Sticky 1 when burst finishes
    output logic        tx_dma_done_pulse, // 1-clock strobe on completion (for IRQ sync)
    output logic        tx_fifo_push,      // Push strobe into SM TX FIFO
    output logic [7:0]  tx_fifo_wdata,     // Byte into SM TX FIFO
    input  logic        tx_fifo_full,      // Backpressure from SM TX FIFO

    // -------------------------------------------------------------------------
    // RX Ring-Buffer DMA Control & SM RX FIFO Master Port (Writes 0x800..0xFFF)
    // -------------------------------------------------------------------------
    input  logic        rx_dma_en,         // Enable autonomous draining from SM RX FIFO
    input  logic        rx_dma_clear,      // Reset ring pointers, counts, descriptor & overflow
    input  logic        rx_consume_pulse,  // Host pulse to release rx_consume_len bytes
    input  logic [11:0] rx_consume_len,    // Bytes consumed by host (0..2048)
    input  logic        rx_eof_in,         // 1-clock EOF strobe from Framing Co-Processor
    input  logic        rx_crc_ok_in,      // Live RX CRC match sampled at EOF
    input  logic        rx_desc_ack,       // Host pulse to clear rx_desc_valid
    output logic        rx_fifo_pop,       // Pop strobe to SM RX FIFO
    input  logic [7:0]  rx_fifo_rdata,     // Combinational head byte from SM RX FIFO
    input  logic        rx_fifo_empty,     // Empty flag from SM RX FIFO
    output logic [10:0] rx_ring_wptr,      // Current RX ring write offset (0..2047)
    output logic [10:0] rx_ring_rptr,      // Current RX ring read offset (0..2047)
    output logic [11:0] rx_ring_count,     // Occupied bytes in 2 KB RX ring (0..2048)
    output logic        rx_ring_ovf,       // Sticky overflow flag
    output logic        rx_desc_valid,     // High when a completed frame descriptor is ready
    output logic [10:0] rx_desc_start,     // Frame start byte offset in RX ring (0..2047)
    output logic [11:0] rx_desc_len,       // Frame byte length
    output logic        rx_desc_crc_ok,    // Captured hardware CRC match status

    // -------------------------------------------------------------------------
    // Option B1: RLE Bus Replay / Arbitrary Pattern Generator Interface
    // -------------------------------------------------------------------------
    input  logic        replay_start,
    input  logic        replay_stop,
    input  logic        replay_loop_en,
    input  logic [9:0]  replay_start_word,
    input  logic [10:0] replay_entry_count,
    output logic        replay_active,
    output logic        replay_done,
    output logic [7:0]  replay_oe,
    output logic [7:0]  replay_out,

    // -------------------------------------------------------------------------
    // Option B2: Deterministic Protocol Fault Injector Interface
    // -------------------------------------------------------------------------
    input  logic        fault_en,
    input  logic [2:0]  fault_mode,
    input  logic [15:0] fault_offset,
    input  logic [7:0]  fault_len,
    input  logic [1:0]  fault_pin_mask,
    input  logic        fault_frame_init,
    input  logic        fault_bit_step,
    input  logic        fault_bit_in,
    output logic        fault_bit_out,
    input  logic        fault_wire_active,
    input  logic        fault_wire_p_in,
    input  logic        fault_wire_n_in,
    output logic        fault_wire_p_out,
    output logic        fault_wire_n_out,
    input  logic        fault_pat_en,
    input  logic        fault_pat_2byte,
    input  logic        fault_pat_msb,
    input  logic [7:0]  fault_pat0,
    input  logic [7:0]  fault_pat1,
    input  logic [7:0]  fault_mask0,
    input  logic [7:0]  fault_mask1,
    output logic        fault_trig_out,
    output logic        fault_triggered,
    output logic        fault_armed
);

    // =========================================================================
    // 1. Submodule Wires & Read-Owner Pipeline Tracking
    // =========================================================================
    typedef enum logic [1:0] {
        RD_NONE   = 2'd0,
        RD_RLE    = 2'd1,
        RD_TX_DMA = 2'd2,
        RD_HOST   = 2'd3
    } rd_owner_e;

    rd_owner_e  rd_owner_q;
    logic [1:0] host_byte_sel_q;

    // RLE Bus Replay SRAM Master signals
    logic       rle_sram_req;
    logic [9:0] rle_sram_addr;
    logic       gnt_rle;
    wire        rle_sram_rvalid = (rd_owner_q == RD_RLE);

    // TX DMA State & 32-Bit Word Cache
    logic        tx_active_q;
    logic        tx_done_q;
    logic [10:0] tx_addr_q;
    logic [11:0] tx_rem_q;
    logic [31:0] tx_word_q;
    logic [8:0]  tx_word_addr_q;
    logic        tx_word_valid_q;
    logic        tx_rd_inflight_q;
    logic        tx_rd_abort_q;
    logic [8:0]  tx_rd_word_addr_q;

    wire tx_cache_hit = tx_word_valid_q && (tx_word_addr_q == tx_addr_q[10:2]);
    wire tx_dma_req   = tx_active_q && !tx_dma_abort && !tx_dma_start && (tx_rem_q != 12'd0) && !tx_cache_hit && !tx_rd_inflight_q;
    wire tx_do_push   = tx_active_q && !tx_dma_abort && !tx_dma_start && (tx_rem_q != 12'd0) &&  tx_cache_hit && !tx_fifo_full;

    // RX Ring-Buffer State & Descriptor
    logic [10:0] rx_wptr_q;
    logic [10:0] rx_rptr_q;
    logic [11:0] rx_cnt_q;
    logic        rx_ovf_q;
    logic [10:0] rx_frame_start_q;
    logic [11:0] rx_frame_bytes_q;
    logic        rx_eof_pending_q;
    logic        rx_eof_crc_latched_q;
    logic        rx_desc_valid_q;
    logic [10:0] rx_desc_start_q;
    logic [11:0] rx_desc_len_q;
    logic        rx_desc_crc_ok_q;

    wire rx_ring_full = (rx_cnt_q == 12'd2048);
    wire rx_dma_req   = rx_dma_en && !rx_fifo_empty && !rx_ring_full;

    // =========================================================================
    // 2. Strict Priority Single-Port 4 KB Data SRAM Arbiter
    //    P1: RLE Replay > P2: RX Ring DMA > P3: TX Packet DMA > P4: Host SPI
    // =========================================================================
    logic gnt_rx_dma;
    logic gnt_tx_dma;
    logic gnt_host;

    assign gnt_rle    = rle_sram_req;
    assign gnt_rx_dma = !rle_sram_req && rx_dma_req;
    assign gnt_tx_dma = !rle_sram_req && !rx_dma_req && tx_dma_req;
    assign gnt_host   = !rle_sram_req && !rx_dma_req && !tx_dma_req && host_req;
    assign host_gnt   = gnt_host;

    // Byte-enable decoders
    logic [3:0] rx_byte_be;
    logic [3:0] host_byte_be;

    always_comb begin
        case (rx_wptr_q[1:0])
            2'd0:    rx_byte_be = 4'b0001;
            2'd1:    rx_byte_be = 4'b0010;
            2'd2:    rx_byte_be = 4'b0100;
            default: rx_byte_be = 4'b1000;
        endcase
    end

    always_comb begin
        if (host_word_mode) begin
            host_byte_be = 4'b1111;
        end else begin
            case (host_addr[1:0])
                2'd0:    host_byte_be = 4'b0001;
                2'd1:    host_byte_be = 4'b0010;
                2'd2:    host_byte_be = 4'b0100;
                default: host_byte_be = 4'b1000;
            endcase
        end
    end

    // Mux SRAM bus controls
    logic        dmem_ren;
    logic        dmem_wen;
    logic [3:0]  dmem_be;
    logic [9:0]  dmem_addr;
    logic [31:0] dmem_wdata;
    logic [31:0] dmem_rdata;

    always_comb begin
        dmem_ren   = 1'b0;
        dmem_wen   = 1'b0;
        dmem_be    = 4'b0000;
        dmem_addr  = 10'd0;
        dmem_wdata = 32'd0;

        if (gnt_rle) begin
            dmem_ren  = 1'b1;
            dmem_addr = rle_sram_addr;
        end else if (gnt_rx_dma) begin
            dmem_wen   = 1'b1;
            dmem_be    = rx_byte_be;
            dmem_addr  = {1'b1, rx_wptr_q[10:2]};
            dmem_wdata = {4{rx_fifo_rdata}};
        end else if (gnt_tx_dma) begin
            dmem_ren  = 1'b1;
            dmem_addr = {1'b0, tx_addr_q[10:2]};
        end else if (gnt_host) begin
            dmem_ren   = ~host_wen;
            dmem_wen   =  host_wen;
            dmem_be    = host_byte_be;
            dmem_addr  = host_addr[11:2];
            dmem_wdata = host_word_mode ? host_wdata : {4{host_wdata[7:0]}};
        end
    end

    // Instantiate 2nd Physical 4 KB IHP SRAM Macro Wrapper
    data_sram_wrapper u_dmem (
        .clk     (clk),
        .rst_n   (rst_n),
        .ren     (dmem_ren),
        .wen     (dmem_wen),
        .byte_en (dmem_be),
        .addr    (dmem_addr),
        .wdata   (dmem_wdata),
        .rdata   (dmem_rdata)
    );

    // Track 1-cycle synchronous read return owner
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_owner_q      <= RD_NONE;
            host_byte_sel_q <= 2'd0;
        end else begin
            if (gnt_rle) begin
                rd_owner_q <= RD_RLE;
            end else if (gnt_tx_dma) begin
                rd_owner_q <= RD_TX_DMA;
            end else if (gnt_host && !host_wen) begin
                rd_owner_q      <= RD_HOST;
                host_byte_sel_q <= host_addr[1:0];
            end else begin
                rd_owner_q <= RD_NONE;
            end
        end
    end

    // Host Read Output Mux
    assign host_rvalid     = (rd_owner_q == RD_HOST);
    assign host_rdata_word = dmem_rdata;

    always_comb begin
        case (host_byte_sel_q)
            2'd0:    host_rdata_byte = dmem_rdata[7:0];
            2'd1:    host_rdata_byte = dmem_rdata[15:8];
            2'd2:    host_rdata_byte = dmem_rdata[23:16];
            default: host_rdata_byte = dmem_rdata[31:24];
        endcase
    end

    // =========================================================================
    // 3. TX Packet DMA Controller (0x000..0x7FF -> SM TX FIFO)
    // =========================================================================
    logic [7:0] tx_byte_selected;

    always_comb begin
        case (tx_addr_q[1:0])
            2'd0:    tx_byte_selected = tx_word_q[7:0];
            2'd1:    tx_byte_selected = tx_word_q[15:8];
            2'd2:    tx_byte_selected = tx_word_q[23:16];
            default: tx_byte_selected = tx_word_q[31:24];
        endcase
    end

    assign tx_fifo_push  = tx_do_push;
    assign tx_fifo_wdata = tx_byte_selected;
    assign tx_dma_active = tx_active_q;
    assign tx_dma_done   = tx_done_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_active_q       <= 1'b0;
            tx_done_q         <= 1'b0;
            tx_dma_done_pulse <= 1'b0;
            tx_addr_q         <= 11'd0;
            tx_rem_q          <= 12'd0;
            tx_word_q         <= 32'd0;
            tx_word_addr_q    <= 9'd0;
            tx_word_valid_q   <= 1'b0;
            tx_rd_inflight_q  <= 1'b0;
            tx_rd_abort_q     <= 1'b0;
            tx_rd_word_addr_q <= 9'd0;
        end else begin
            tx_dma_done_pulse <= 1'b0;

            // Complete any in-flight TX SRAM read
            if (rd_owner_q == RD_TX_DMA) begin
                tx_rd_inflight_q <= 1'b0;
                tx_rd_abort_q    <= 1'b0;
                if (!tx_rd_abort_q && !tx_dma_abort && !tx_dma_start) begin
                    tx_word_q       <= dmem_rdata;
                    tx_word_addr_q  <= tx_rd_word_addr_q;
                    tx_word_valid_q <= 1'b1;
                end
            end

            // Invalidate TX word cache if Host writes into TX SRAM region
            if (gnt_host && host_wen && !host_addr[11]) begin
                tx_word_valid_q <= 1'b0;
            end

            if (tx_dma_abort) begin
                tx_active_q     <= 1'b0;
                tx_rem_q        <= 12'd0;
                tx_word_valid_q <= 1'b0;
                if (tx_rd_inflight_q && (rd_owner_q != RD_TX_DMA)) begin
                    tx_rd_abort_q <= 1'b1;
                end
            end else if (tx_dma_start) begin
                tx_addr_q       <= tx_dma_base;
                tx_rem_q        <= tx_dma_len;
                tx_word_valid_q <= 1'b0;
                if (tx_rd_inflight_q && (rd_owner_q != RD_TX_DMA)) begin
                    tx_rd_abort_q <= 1'b1;
                end
                if (tx_dma_len == 12'd0) begin
                    tx_active_q       <= 1'b0;
                    tx_done_q         <= 1'b1;
                    tx_dma_done_pulse <= 1'b1;
                end else begin
                    tx_active_q <= 1'b1;
                    tx_done_q   <= 1'b0;
                end
            end else begin
                if (gnt_tx_dma) begin
                    tx_rd_inflight_q  <= 1'b1;
                    tx_rd_word_addr_q <= tx_addr_q[10:2];
                end

                if (tx_do_push) begin
                    tx_addr_q <= tx_addr_q + 11'd1;
                    if (tx_rem_q == 12'd1) begin
                        tx_rem_q          <= 12'd0;
                        tx_active_q       <= 1'b0;
                        tx_done_q         <= 1'b1;
                        tx_dma_done_pulse <= 1'b1;
                    end else begin
                        tx_rem_q <= tx_rem_q - 12'd1;
                    end
                end
            end
        end
    end

    // =========================================================================
    // 4. RX Ring-Buffer DMA Controller (SM RX FIFO -> 0x800..0xFFF)
    // =========================================================================
    wire [11:0] eff_consume = (rx_consume_len > rx_cnt_q) ? rx_cnt_q : rx_consume_len;
    wire [11:0] rx_cnt_inc  = gnt_rx_dma ? 12'd1 : 12'd0;
    wire [11:0] rx_cnt_dec  = rx_consume_pulse ? eff_consume : 12'd0;

    assign rx_fifo_pop    = gnt_rx_dma;
    assign rx_ring_wptr   = rx_wptr_q;
    assign rx_ring_rptr   = rx_rptr_q;
    assign rx_ring_count  = rx_cnt_q;
    assign rx_ring_ovf    = rx_ovf_q;
    assign rx_desc_valid  = rx_desc_valid_q;
    assign rx_desc_start  = rx_desc_start_q;
    assign rx_desc_len    = rx_desc_len_q;
    assign rx_desc_crc_ok = rx_desc_crc_ok_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_wptr_q            <= 11'd0;
            rx_rptr_q            <= 11'd0;
            rx_cnt_q             <= 12'd0;
            rx_ovf_q             <= 1'b0;
            rx_frame_start_q     <= 11'd0;
            rx_frame_bytes_q     <= 12'd0;
            rx_eof_pending_q     <= 1'b0;
            rx_eof_crc_latched_q <= 1'b0;
            rx_desc_valid_q      <= 1'b0;
            rx_desc_start_q      <= 11'd0;
            rx_desc_len_q        <= 12'd0;
            rx_desc_crc_ok_q     <= 1'b0;
        end else if (rx_dma_clear) begin
            rx_wptr_q            <= 11'd0;
            rx_rptr_q            <= 11'd0;
            rx_cnt_q             <= 12'd0;
            rx_ovf_q             <= 1'b0;
            rx_frame_start_q     <= 11'd0;
            rx_frame_bytes_q     <= 12'd0;
            rx_eof_pending_q     <= 1'b0;
            rx_eof_crc_latched_q <= 1'b0;
            rx_desc_valid_q      <= 1'b0;
            rx_desc_start_q      <= 11'd0;
            rx_desc_len_q        <= 12'd0;
            rx_desc_crc_ok_q     <= 1'b0;
        end else begin
            // Ring pointer and occupancy updates (modulo 2048)
            if (gnt_rx_dma) begin
                rx_wptr_q        <= rx_wptr_q + 11'd1;
                rx_frame_bytes_q <= rx_frame_bytes_q + 12'd1;
            end
            if (rx_consume_pulse) begin
                rx_rptr_q <= rx_rptr_q + eff_consume[10:0];
            end
            rx_cnt_q <= rx_cnt_q + rx_cnt_inc - rx_cnt_dec;

            // Sticky overflow detection when RX FIFO has data but 2 KB ring is full
            if (rx_dma_en && !rx_fifo_empty && rx_ring_full) begin
                rx_ovf_q <= 1'b1;
            end

            // Host acknowledgment clears descriptor ready flag
            if (rx_desc_ack) begin
                rx_desc_valid_q <= 1'b0;
            end

            // Race-free EOF Frame Descriptor commit (waits until RX FIFO finishes draining)
            if (rx_eof_in) begin
                if (rx_fifo_empty) begin
                    rx_desc_valid_q  <= 1'b1;
                    rx_desc_start_q  <= rx_frame_start_q;
                    rx_desc_len_q    <= rx_frame_bytes_q;
                    rx_desc_crc_ok_q <= rx_crc_ok_in;
                    rx_frame_start_q <= rx_wptr_q;
                    rx_frame_bytes_q <= 12'd0;
                    rx_eof_pending_q <= 1'b0;
                end else begin
                    rx_eof_pending_q     <= 1'b1;
                    rx_eof_crc_latched_q <= rx_crc_ok_in;
                end
            end else if (rx_eof_pending_q && rx_fifo_empty) begin
                rx_desc_valid_q  <= 1'b1;
                rx_desc_start_q  <= rx_frame_start_q;
                rx_desc_len_q    <= rx_frame_bytes_q;
                rx_desc_crc_ok_q <= rx_eof_crc_latched_q;
                rx_frame_start_q <= rx_wptr_q;
                rx_frame_bytes_q <= 12'd0;
                rx_eof_pending_q <= 1'b0;
            end
        end
    end

    // =========================================================================
    // 5. Option B1: RLE Bus Replay / Arbitrary Pattern Generator
    // =========================================================================
    rle_bus_replay u_rle_replay (
        .clk             (clk),
        .rst_n           (rst_n),
        .replay_start    (replay_start),
        .replay_stop     (replay_stop),
        .cfg_loop_en     (replay_loop_en),
        .cfg_start_word  (replay_start_word),
        .cfg_entry_count (replay_entry_count),
        .sram_req        (rle_sram_req),
        .sram_addr       (rle_sram_addr),
        .sram_gnt        (gnt_rle),
        .sram_rvalid     (rle_sram_rvalid),
        .sram_rdata      (dmem_rdata),
        .replay_active   (replay_active),
        .replay_done     (replay_done),
        .replay_oe       (replay_oe),
        .replay_out      (replay_out)
    );

    // =========================================================================
    // 6. Option B2: Deterministic Protocol Fault Injector
    // =========================================================================
    protocol_fault_injector u_fault (
        .clk              (clk),
        .rst_n            (rst_n),
        .cfg_fault_en     (fault_en),
        .cfg_fault_mode   (fault_mode),
        .cfg_fault_offset (fault_offset),
        .cfg_fault_len    (fault_len),
        .cfg_pin_mask     (fault_pin_mask),
        .cfg_pat_en       (fault_pat_en),
        .cfg_pat_2byte    (fault_pat_2byte),
        .cfg_pat_msb      (fault_pat_msb),
        .cfg_pat0         (fault_pat0),
        .cfg_pat1         (fault_pat1),
        .cfg_mask0        (fault_mask0),
        .cfg_mask1        (fault_mask1),
        .frame_init       (fault_frame_init),
        .bit_step         (fault_bit_step),
        .bit_in           (fault_bit_in),
        .bit_out          (fault_bit_out),
        .wire_active      (fault_wire_active),
        .wire_p_in        (fault_wire_p_in),
        .wire_n_in        (fault_wire_n_in),
        .wire_p_out       (fault_wire_p_out),
        .wire_n_out       (fault_wire_n_out),
        .trig_out         (fault_trig_out),
        .fault_triggered  (fault_triggered),
        .fault_armed      (fault_armed)
    );

endmodule : dmem_dma_engine

`default_nettype wire
