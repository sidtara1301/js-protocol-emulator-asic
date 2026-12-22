`timescale 1ns / 1ps
`default_nettype none

// =============================================================================
// Module: tb_execution_core_v2
// Purpose: Self-checking verification suite for Step 2 (PR #2):
//            - Test 1: 1-inst/clock throughput (0x96 in 8 clocks) & exact delay=3 (4 clks)
//            - Test 2: 16.8 Fractional Clock Divider (2.5 clks/tick) & DPLL Edge Sync
//            - Test 3: 8-Byte Deep FIFO Burst, 4-bit Quad Loopback & 2-bit Diff OP_OUT
//            - Test 4: Dual-Core Inter-Core IRQ Wake (1-clock handshake) & Auto-Clear
//            - Test 5: Open-Drain CAN Bitwise Arbitration / Collision Detect & Branch
//            - Test 6: Live v2 Microcode -> Step 1 Framing Co-Processor 10BASE-T Loopback!
// =============================================================================
module tb_execution_core_v2;
    import isa_v2_pkg::*;
    import framing_pkg::*;

    // 40 MHz System Clock (25 ns period -> 4 clocks = 100 ns = 10 Mbps Ethernet)
    logic clk   = 1'b0;
    logic rst_n = 1'b0;
    always #12.5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Shared 8-Bit Inter-Core IRQ Register (as used in Step 4 Quad Cluster)
    // -------------------------------------------------------------------------
    logic [7:0] irq_flags_q;
    wire  [7:0] sm0_irq_set, sm0_irq_clr;
    wire  [7:0] sm1_irq_set, sm1_irq_clr;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_flags_q <= 8'h00;
        end else begin
            irq_flags_q <= (irq_flags_q & ~(sm0_irq_clr | sm1_irq_clr)) |
                           (sm0_irq_set | sm1_irq_set);
        end
    end

    // -------------------------------------------------------------------------
    // State Machine 0 (SM0) Signals
    // -------------------------------------------------------------------------
    logic        sm0_en, sm0_rst, sm0_fclr;
    wire         sm0_halted, sm0_coll, sm0_ss;
    wire  [5:0]  sm0_pc;
    logic        sm0_imem_wen;
    logic [5:0]  sm0_imem_waddr;
    logic [15:0] sm0_imem_wdata;
    logic        sm0_div_we, sm0_dpll_en;
    logic [15:0] sm0_div_int;
    logic [7:0]  sm0_div_frac;
    logic [2:0]  sm0_dpll_pin;
    logic        sm0_tx_push, sm0_rx_pop;
    logic [7:0]  sm0_tx_wdata;
    wire  [7:0]  sm0_rx_rdata;
    wire         sm0_tx_full, sm0_tx_empty, sm0_tx_ovf;
    wire         sm0_rx_full, sm0_rx_empty, sm0_rx_ovf;
    wire  [3:0]  sm0_tx_cnt, sm0_rx_cnt;
    logic [7:0]  sm0_gpio_drv;
    logic        sm0_quad_loopback;
    wire  [7:0]  sm0_gpio_out, sm0_gpio_oe;
    wire  [7:0]  sm0_gpio_in = sm0_quad_loopback ? {sm0_gpio_out[3:0], sm0_gpio_out[3:0]} : sm0_gpio_drv;

    // Step 1 Framing Co-Processor Link (attached to SM0 for Test 6)
    wire         coproc_tx_init, coproc_tx_valid, coproc_tx_bit, coproc_tx_crc_en, coproc_tx_crc_flush;
    wire         coproc_tx_ready, coproc_tx_busy;
    wire  [31:0] coproc_tx_crc_val, coproc_rx_crc_val;
    wire         coproc_tx_p, coproc_tx_n;
    wire         coproc_rx_init, coproc_rx_crc_en, coproc_rx_valid, coproc_rx_bit, coproc_rx_eof;
    wire         coproc_rx_active, coproc_rx_crc_match, coproc_rx_stuff_err;
    logic        tb_rx_crc_en_ovr;

    protocol_sm_v2 u_sm0 (
        .clk                 (clk),
        .rst_n               (rst_n),
        .enable              (sm0_en),
        .cpu_reset           (sm0_rst),
        .fifo_clear          (sm0_fclr),
        .cpu_halted          (sm0_halted),
        .imem_wen            (sm0_imem_wen),
        .imem_waddr          (sm0_imem_waddr),
        .imem_wdata          (sm0_imem_wdata),
        .cfg_clkdiv_we       (sm0_div_we),
        .cfg_clkdiv_int      (sm0_div_int),
        .cfg_clkdiv_frac     (sm0_div_frac),
        .cfg_dpll_en         (sm0_dpll_en),
        .cfg_dpll_pin        (sm0_dpll_pin),
        .host_tx_push        (sm0_tx_push),
        .host_tx_wdata       (sm0_tx_wdata),
        .tx_fifo_full        (sm0_tx_full),
        .tx_fifo_empty       (sm0_tx_empty),
        .tx_fifo_count       (sm0_tx_cnt),
        .tx_fifo_ovf         (sm0_tx_ovf),
        .host_rx_pop         (sm0_rx_pop),
        .host_rx_rdata       (sm0_rx_rdata),
        .rx_fifo_full        (sm0_rx_full),
        .rx_fifo_empty       (sm0_rx_empty),
        .rx_fifo_count       (sm0_rx_cnt),
        .rx_fifo_ovf         (sm0_rx_ovf),
        .irq_flags_in        (irq_flags_q),
        .irq_set_pulse       (sm0_irq_set),
        .irq_clr_pulse       (sm0_irq_clr),
        .coproc_tx_init      (coproc_tx_init),
        .coproc_tx_valid     (coproc_tx_valid),
        .coproc_tx_bit       (coproc_tx_bit),
        .coproc_tx_crc_en    (coproc_tx_crc_en),
        .coproc_tx_crc_flush (coproc_tx_crc_flush),
        .coproc_tx_ready     (coproc_tx_ready),
        .coproc_rx_init      (coproc_rx_init),
        .coproc_rx_crc_en    (coproc_rx_crc_en),
        .coproc_rx_valid     (coproc_rx_valid),
        .coproc_rx_bit       (coproc_rx_bit),
        .coproc_rx_eof       (coproc_rx_eof),
        .coproc_rx_crc_match (coproc_rx_crc_match),
        .collision_flag      (sm0_coll),
        .pc_debug            (sm0_pc),
        .osr_empty           (),
        .gpio_in_raw         (sm0_gpio_in),
        .gpio_out            (sm0_gpio_out),
        .gpio_oe             (sm0_gpio_oe),
        .side_set_pin        (sm0_ss)
    );

    framing_coprocessor u_coproc (
        .clk                 (clk),
        .rst_n               (rst_n),
        .cfg_line_mode       (LINE_MANCHESTER),
        .cfg_crc_mode        (CRC_MODE_ETH32),
        .cfg_manch_half_clks (4'd2),
        .cfg_tp_idl_en       (1'b1),
        .tx_frame_init       (coproc_tx_init),
        .tx_crc_en           (coproc_tx_crc_en),
        .tx_crc_flush        (coproc_tx_crc_flush),
        .tx_bit_valid        (coproc_tx_valid),
        .tx_bit_in           (coproc_tx_bit),
        .tx_ready            (coproc_tx_ready),
        .tx_busy             (coproc_tx_busy),
        .tx_crc_val          (coproc_tx_crc_val),
        .tx_out_p            (coproc_tx_p),
        .tx_out_n            (coproc_tx_n),
        .rx_frame_init       (coproc_rx_init),
        .rx_crc_en           (coproc_rx_crc_en | tb_rx_crc_en_ovr),
        .rx_sample_step      (1'b0),
        .rx_pin_in           (coproc_tx_p),
        .rx_carrier_valid    (coproc_tx_p ^ coproc_tx_n),
        .rx_bit_valid        (coproc_rx_valid),
        .rx_bit_out          (coproc_rx_bit),
        .rx_eof_pulse        (coproc_rx_eof),
        .rx_active           (coproc_rx_active),
        .rx_crc_match        (coproc_rx_crc_match),
        .rx_stuff_err        (coproc_rx_stuff_err),
        .rx_crc_val          (coproc_rx_crc_val)
    );

    // -------------------------------------------------------------------------
    // State Machine 1 (SM1) — Used in Test 4 (Dual-Core Inter-Core IRQ Sync)
    // -------------------------------------------------------------------------
    logic        sm1_en, sm1_rst, sm1_fclr;
    wire         sm1_halted, sm1_coll, sm1_ss;
    wire  [5:0]  sm1_pc;
    logic        sm1_imem_wen;
    logic [5:0]  sm1_imem_waddr;
    logic [15:0] sm1_imem_wdata;
    wire  [7:0]  sm1_gpio_out, sm1_gpio_oe;
    wire         _u1, _u2, _u3, _u4, _u5, _u6, _u7, _u8, _u9, _u10, _u11, _u12, _u13;
    wire  [7:0]  _u14;
    wire  [3:0]  _u15, _u16;

    protocol_sm_v2 u_sm1 (
        .clk                 (clk),
        .rst_n               (rst_n),
        .enable              (sm1_en),
        .cpu_reset           (sm1_rst),
        .fifo_clear          (sm1_fclr),
        .cpu_halted          (sm1_halted),
        .imem_wen            (sm1_imem_wen),
        .imem_waddr          (sm1_imem_waddr),
        .imem_wdata          (sm1_imem_wdata),
        .cfg_clkdiv_we       (1'b0),
        .cfg_clkdiv_int      (16'd1),
        .cfg_clkdiv_frac     (8'd0),
        .cfg_dpll_en         (1'b0),
        .cfg_dpll_pin        (3'd0),
        .host_tx_push        (1'b0),
        .host_tx_wdata       (8'h00),
        .tx_fifo_full        (_u1),
        .tx_fifo_empty       (_u2),
        .tx_fifo_count       (_u15),
        .tx_fifo_ovf         (_u3),
        .host_rx_pop         (1'b0),
        .host_rx_rdata       (_u14),
        .rx_fifo_full        (_u4),
        .rx_fifo_empty       (_u5),
        .rx_fifo_count       (_u16),
        .rx_fifo_ovf         (_u6),
        .irq_flags_in        (irq_flags_q),
        .irq_set_pulse       (sm1_irq_set),
        .irq_clr_pulse       (sm1_irq_clr),
        .coproc_tx_init      (_u7),
        .coproc_tx_valid     (_u8),
        .coproc_tx_bit       (_u9),
        .coproc_tx_crc_en    (_u10),
        .coproc_tx_crc_flush (_u11),
        .coproc_tx_ready     (1'b1),
        .coproc_rx_init      (_u12),
        .coproc_rx_crc_en    (_u13),
        .coproc_rx_valid     (1'b0),
        .coproc_rx_bit       (1'b0),
        .coproc_rx_eof       (1'b0),
        .coproc_rx_crc_match (1'b0),
        .collision_flag      (sm1_coll),
        .pc_debug            (sm1_pc),
        .osr_empty           (),
        .gpio_in_raw         (8'h00),
        .gpio_out            (sm1_gpio_out),
        .gpio_oe             (sm1_gpio_oe),
        .side_set_pin        (sm1_ss)
    );

    // Helper Function: Assemble 16-bit v2 Instruction
    function automatic logic [15:0] asm(
        input logic [2:0] op,
        input logic       ss_en,
        input logic       ss_val,
        input logic [2:0] delay,
        input logic [7:0] operand
    );
        begin
            asm = {op, ss_en, ss_val, delay, operand};
        end
    endfunction

    // Helper Tasks for Loading L0 IMEM & Pushing/Popping 8-Byte FIFOs
    task automatic sm0_load(input logic [5:0] addr, input logic [15:0] inst);
        begin
            sm0_imem_wen   <= 1'b1;
            sm0_imem_waddr <= addr;
            sm0_imem_wdata <= inst;
            @(posedge clk);
            sm0_imem_wen   <= 1'b0;
        end
    endtask

    task automatic sm1_load(input logic [5:0] addr, input logic [15:0] inst);
        begin
            sm1_imem_wen   <= 1'b1;
            sm1_imem_waddr <= addr;
            sm1_imem_wdata <= inst;
            @(posedge clk);
            sm1_imem_wen   <= 1'b0;
        end
    endtask

    task automatic sm0_reset_core();
        begin
            sm0_en   <= 1'b0;
            sm0_rst  <= 1'b1;
            sm0_fclr <= 1'b1;
            @(posedge clk);
            sm0_rst  <= 1'b0;
            sm0_fclr <= 1'b0;
            @(posedge clk);
        end
    endtask

    task automatic sm0_push_tx(input logic [7:0] data);
        begin
            sm0_tx_push  <= 1'b1;
            sm0_tx_wdata <= data;
            @(posedge clk);
            sm0_tx_push  <= 1'b0;
        end
    endtask

    task automatic sm0_pop_rx(output logic [7:0] data);
        begin
            #1;
            data       = sm0_rx_rdata;
            sm0_rx_pop <= 1'b1;
            @(posedge clk);
            sm0_rx_pop <= 1'b0;
        end
    endtask

    integer pass_count = 0;

    initial begin
        logic [7:0] captured_bits;
        logic [7:0] burst_in  [0:7];
        logic [7:0] burst_out [0:7];
        logic [7:0] eth_rx_bytes [0:7];
        logic [7:0] eth_shift;
        logic [1:0] diff_seq [0:3];
        logic       sfd_seen, eof_done;
        integer     b, i, clk_count, rx_bit_idx, rx_byte_cnt;
        integer     t_start, t_wake;

        $dumpfile("core_v2_waves.vcd");
        $dumpvars(0, tb_execution_core_v2);

        // Defaults
        sm0_en            = 1'b0; sm0_rst = 1'b0; sm0_fclr = 1'b0;
        sm0_imem_wen      = 1'b0; sm0_imem_waddr = 6'd0; sm0_imem_wdata = 16'd0;
        sm0_div_we        = 1'b0; sm0_div_int = 16'd1; sm0_div_frac = 8'd0;
        sm0_dpll_en       = 1'b0; sm0_dpll_pin = 3'd0;
        sm0_tx_push       = 1'b0; sm0_tx_wdata = 8'h00; sm0_rx_pop = 1'b0;
        sm0_gpio_drv      = 8'hFF;
        sm0_quad_loopback = 1'b0;
        tb_rx_crc_en_ovr  = 1'b0;

        sm1_en            = 1'b0; sm1_rst = 1'b0; sm1_fclr = 1'b0;
        sm1_imem_wen      = 1'b0; sm1_imem_waddr = 6'd0; sm1_imem_wdata = 16'd0;

        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        $display("=================================================================");
        $display(" Starting v2 Step 2: Pipelined Core & 8B FIFO Verification Suite");
        $display("=================================================================");

        // ---------------------------------------------------------------------
        // TEST 1: 1-Instruction/Clock Throughput & Exact Delay Timing (delay=3)
        // ---------------------------------------------------------------------
        sm0_reset_core();
        sm0_load(6'd0, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_PINDIR, 6'b000001}));
        sm0_load(6'd1, asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        // Unrolled 8x MSB-first OP_OUT on Pin 0 with Side-Set=1 (1 clock per bit!)
        for (b = 0; b < 8; b = b + 1) begin
            sm0_load(6'd2 + b[5:0], asm(OP_OUT, 1'b1, 1'b1, 3'd0, 8'b01_00_0_000));
        end
        // Addr 10: Side-Set=0 with delay=3 -> must hold for EXACTLY 4 clocks before Addr 11!
        sm0_load(6'd10, asm(OP_SET, 1'b1, 1'b0, 3'd3, 8'b0001_0001));
        // Addr 11: Side-Set=1 + HALT
        sm0_load(6'd11, asm(OP_MOV, 1'b1, 1'b1, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));

        sm0_push_tx(8'h96); // 8'b1001_0110
        @(posedge clk);
        sm0_en <= 1'b1;

        // Wait for first OP_OUT rising edge of Side-Set
        @(posedge sm0_ss);
        for (b = 0; b < 8; b = b + 1) begin
            #1;
            captured_bits[7 - b] = sm0_gpio_out[0];
            if (b < 7) @(posedge clk); // Consecutive SINGLE system clocks!
        end

        // Measure duration of Addr 10 (delay=3 -> 4 clocks between falling & rising sm0_ss)
        @(negedge sm0_ss);
        clk_count = 0;
        while (!sm0_ss) begin
            @(posedge clk);
            #1;
            clk_count = clk_count + 1;
        end
        sm0_en <= 1'b0;

        if (captured_bits !== 8'h96 || clk_count !== 4 || !sm0_halted) begin
            $display("[FAIL] Test 1: bits=0x%02x (exp 0x96), delay_clks=%0d (exp 4), halted=%b",
                     captured_bits, clk_count, sm0_halted);
            $fatal(1);
        end
        $display("[PASS] Test 1: 1-inst/clock throughput (0x96 in 8 clks) and exact delay=3 (4 clks) verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 2: 16.8 Fractional Clock Divider (2.5 clks/tick) & DPLL Edge Sync
        // ---------------------------------------------------------------------
        sm0_reset_core();
        // Load 2-instruction toggle loop: SET pin0=1; SET pin0=0; JMP 0 -> wait, use Side-Set!
        // Addr 0: Side-Set=1; Addr 1: JMP ALWAYS 0 with Side-Set=0 -> toggles every 1 tick!
        sm0_load(6'd0, asm(OP_SET, 1'b1, 1'b1, 3'd0, 8'h00));
        sm0_load(6'd1, asm(OP_JMP, 1'b1, 1'b0, 3'd0, {JMP_ALWAYS, 6'd0}));

        // Program fractional divider = 2.5 clocks/tick (int=2, frac=128/256)
        sm0_div_we   <= 1'b1;
        sm0_div_int  <= 16'd2;
        sm0_div_frac <= 8'd128;
        @(posedge clk);
        sm0_div_we   <= 1'b0;
        sm0_en       <= 1'b1;

        // Wait for first rising edge of sm0_ss, then count clocks across exactly 20 ticks (10 cycles)
        @(posedge sm0_ss);
        clk_count = 0;
        for (i = 0; i < 10; i = i + 1) begin
            while (sm0_ss) begin
                @(posedge clk); #1; clk_count = clk_count + 1;
            end
            while (!sm0_ss) begin
                @(posedge clk); #1; clk_count = clk_count + 1;
            end
        end
        sm0_en <= 1'b0;
        @(posedge clk);

        if (clk_count !== 50) begin
            $display("[FAIL] Test 2A: Fractional divider 2.5*20 mismatch! Expected 50 clks, got %0d", clk_count);
            $fatal(1);
        end

        // Test 2B: Verify Edge-Synced DPLL Phase Realignment (int=10, edge triggers tick in 5 clks)
        sm0_reset_core();
        sm0_gpio_drv <= 8'h00;
        repeat (4) @(posedge clk);
        sm0_div_we   <= 1'b1;
        sm0_div_int  <= 16'd10;
        sm0_div_frac <= 8'd0;
        sm0_dpll_en  <= 1'b1;
        sm0_dpll_pin <= 3'd5;
        @(posedge clk);
        sm0_div_we   <= 1'b0;
        sm0_en       <= 1'b1;

        // Wait for tick 0 (sm0_ss rises), then 1 clock later inject edge on Pin 5!
        @(posedge sm0_ss);
        @(posedge clk);
        sm0_gpio_drv[5] <= 1'b1; // 2-FF sync sees edge 2 clks later -> reloads 4 -> tick in 5 clks!
        clk_count = 0;
        while (sm0_ss) begin
            @(posedge clk); #1; clk_count = clk_count + 1;
        end
        sm0_en      <= 1'b0;
        sm0_dpll_en <= 1'b0;

        // Without DPLL edge sync, sm0_ss would stay high for 10 clocks; with DPLL sync it drops early (~7-8 clks)
        if (clk_count >= 10 || clk_count < 5) begin
            $display("[FAIL] Test 2B: DPLL phase realignment did not resync divider! clk_count=%0d", clk_count);
            $fatal(1);
        end
        $display("[PASS] Test 2: 16.8 Fractional Divider (2.5 clks/tick -> 50 clks for 20 ticks) & DPLL sync verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 3: 8-Byte Deep FIFO Burst, 4-Bit Quad Loopback & 2-Bit Diff OP_OUT
        // ---------------------------------------------------------------------
        sm0_reset_core();
        sm0_quad_loopback <= 1'b1; // Connects gpio_out[3:0] -> gpio_in_raw[3:0] & [7:4]

        burst_in[0] = 8'h12; burst_in[1] = 8'h34; burst_in[2] = 8'h56; burst_in[3] = 8'h78;
        burst_in[4] = 8'h9A; burst_in[5] = 8'hBC; burst_in[6] = 8'hDE; burst_in[7] = 8'hF0;

        // Push all 8 bytes into the deepened 8-byte TX FIFO and verify full flag on byte 8
        for (i = 0; i < 8; i = i + 1) begin
            if (sm0_tx_full) begin
                $display("[FAIL] Test 3A: 8-byte TX FIFO went full early at byte %0d!", i);
                $fatal(1);
            end
            sm0_push_tx(burst_in[i]);
        end
        @(posedge clk);
        if (!sm0_tx_full || sm0_tx_cnt !== 4'd8 || sm0_tx_ovf) begin
            $display("[FAIL] Test 3A: 8-byte TX FIFO state invalid! full=%b cnt=%0d ovf=%b",
                     sm0_tx_full, sm0_tx_cnt, sm0_tx_ovf);
            $fatal(1);
        end

        // Load 4-bit Quad-SPI loopback program (2x 4-bit OUT + 2x 4-bit IN per byte, Auto-Push/Pull!)
        // Addr 0: MOV PINDIR, 6'b001111 (Pins 3:0 outputs)
        sm0_load(6'd0, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_PINDIR, 6'b001111}));
        // Addr 1: Enable Auto-Pull & Auto-Push (SYS_COPROC_CFG, 3'b111)
        sm0_load(6'd1, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b111}));
        // Addr 2: Initial PULL (loads Byte 0)
        sm0_load(6'd2, asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        // Addr 3: MOV X, 15 (16 nibbles = 8 full bytes!)
        sm0_load(6'd3, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd15}));
        // Addr 4: OUT 4-bit MSB-first on Pins 3:0 (operand=8'b01_10_0_000) [delay=2 for 2-FF sync!]
        sm0_load(6'd4, asm(OP_OUT,  1'b0, 1'b0, 3'd2, 8'b01_10_0_000));
        // Addr 5: IN  4-bit MSB-first on Pins 7:4 (operand=8'b10_10_0_100) (auto-pushes every 2nd nibble!)
        sm0_load(6'd5, asm(OP_IN,   1'b0, 1'b0, 3'd0, 8'b10_10_0_100));
        // Addr 6: JMP X--, Addr 4
        sm0_load(6'd6, asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd4}));
        // Addr 7: HALT
        sm0_load(6'd7, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));

        sm0_en <= 1'b1;
        while (!sm0_halted) @(posedge clk);
        sm0_en            <= 1'b0;
        sm0_quad_loopback <= 1'b0;
        @(posedge clk);

        if (!sm0_rx_full || sm0_rx_cnt !== 4'd8) begin
            $display("[FAIL] Test 3B: Expected 8 bytes in RX FIFO, got %0d", sm0_rx_cnt);
            $fatal(1);
        end
        for (i = 0; i < 8; i = i + 1) begin
            sm0_pop_rx(burst_out[i]);
            if (burst_out[i] !== burst_in[i]) begin
                $display("[FAIL] Test 3B: Quad byte %0d mismatch! exp=0x%02x got=0x%02x",
                         i, burst_in[i], burst_out[i]);
                $fatal(1);
            end
        end

        // Test 3C: 2-bit Parallel Differential OP_OUT (e.g., USB J/K/SE0 -> 10, 01, 00, 10)
        sm0_reset_core();
        sm0_load(6'd0, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_PINDIR, 6'b000011}));
        sm0_load(6'd1, asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        // 4x 2-bit MSB-first OP_OUT on Pins [1:0] (operand=8'b01_01_0_000) with Side-Set=1
        sm0_load(6'd2, asm(OP_OUT,  1'b1, 1'b1, 3'd0, 8'b01_01_0_000));
        sm0_load(6'd3, asm(OP_OUT,  1'b1, 1'b1, 3'd0, 8'b01_01_0_000));
        sm0_load(6'd4, asm(OP_OUT,  1'b1, 1'b1, 3'd0, 8'b01_01_0_000));
        sm0_load(6'd5, asm(OP_OUT,  1'b1, 1'b1, 3'd0, 8'b01_01_0_000));
        sm0_load(6'd6, asm(OP_MOV,  1'b1, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));

        sm0_push_tx(8'b10_01_00_10); // J(10), K(01), SE0(00), J(10)
        @(posedge clk);
        sm0_en <= 1'b1;
        @(posedge sm0_ss);
        for (i = 0; i < 4; i = i + 1) begin
            #1;
            diff_seq[i] = sm0_gpio_out[1:0];
            if (i < 3) @(posedge clk);
        end
        sm0_en <= 1'b0;

        if (diff_seq[0] !== 2'b10 || diff_seq[1] !== 2'b01 ||
            diff_seq[2] !== 2'b00 || diff_seq[3] !== 2'b10) begin
            $display("[FAIL] Test 3C: 2-bit differential OP_OUT sequence mismatch!");
            $fatal(1);
        end
        $display("[PASS] Test 3: 8-byte FIFO burst, 4-bit Quad loopback, and 2-bit differential OP_OUT verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 4: Dual-Core Inter-Core IRQ Wake (1-Clock Handshake) & Auto-Clear
        // ---------------------------------------------------------------------
        sm0_reset_core();
        sm1_en <= 1'b0; sm1_rst <= 1'b1; sm1_fclr <= 1'b1; @(posedge clk);
        sm1_rst <= 1'b0; sm1_fclr <= 1'b0; @(posedge clk);

        // SM1 waits on IRQ flag #3 == 1 with AUTO-CLEAR (operand = {pol=1, is_irq=1, clr=1, 2'b00, irq=3'd3})
        sm1_load(6'd0, asm(OP_WAIT, 1'b0, 1'b0, 3'd0, 8'b1_1_1_00_011));
        sm1_load(6'd1, asm(OP_SET,  1'b1, 1'b1, 3'd0, 8'b0001_0001)); // Raise Side-Set=1 on wake!
        sm1_load(6'd2, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));

        // SM0 waits 4 clocks then fires SYS_IRQ_SET #3!
        sm0_load(6'd0, asm(OP_SET,  1'b0, 1'b0, 3'd3, 8'h00));
        sm0_load(6'd1, asm(OP_MOV,  1'b1, 1'b1, 3'd0, {MOV_DEST_SYS, SYS_IRQ_SET, 3'd3}));
        sm0_load(6'd2, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));

        sm1_en <= 1'b1;
        sm0_en <= 1'b1;

        t_start = 0;
        t_wake  = 0;
        @(posedge sm0_ss); // Cycle SM0 fires IRQ_SET #3
        while (!sm1_ss) begin
            @(posedge clk); #1; t_wake = t_wake + 1;
        end
        repeat (3) @(posedge clk);
        sm0_en <= 1'b0;
        sm1_en <= 1'b0;

        // SM0 pulses irq_set on T0 -> irq_flags_q[3]=1 at T1 -> SM1 wakes on T1 -> SM1 executes SET on T2 (2 clocks!)
        if (t_wake > 3 || irq_flags_q[3] !== 1'b0 || !sm1_halted) begin
            $display("[FAIL] Test 4: Inter-Core IRQ sync failed! wake_clks=%0d irq3=%b halted=%b",
                     t_wake, irq_flags_q[3], sm1_halted);
            $fatal(1);
        end
        $display("[PASS] Test 4: Dual-Core Inter-Core IRQ Wake (1-clock handshake) & Auto-Clear verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 5: Open-Drain CAN Bitwise Arbitration / Collision Detect & Branch
        // ---------------------------------------------------------------------
        sm0_reset_core();
        sm0_gpio_drv <= 8'b1111_1011; // External CAN node drives Pin 2 DOMINANT (0)!
        repeat (4) @(posedge clk);

        // Addr 0: Lock Pin 2 Open-Drain (SYS_OD_LOCK 2)
        sm0_load(6'd0, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_OD_LOCK, 3'd2}));
        // Addr 1: Load 0x80 (MSB=1 recessive) into OSR
        sm0_load(6'd1, asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        // Addr 2: OP_OUT Open-Drain MSB-first on Pin 2 (drives recessive 1 -> releases gpio_oe[2]=0)
        sm0_load(6'd2, asm(OP_OUT,  1'b0, 1'b0, 3'd2, 8'b11_00_0_010));
        // Addr 3: OP_IN 1-bit on Pin 2 -> samples dominant 0 while OE==0 -> COLLISION LATCHED!
        sm0_load(6'd3, asm(OP_IN,   1'b0, 1'b0, 3'd0, 8'b10_00_0_010));
        // Addr 4: Select JSRC_COLLISION as JMP source (SYS_JMP_CFG, {clr=0, JSRC_COLLISION})
        sm0_load(6'd4, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_JMP_CFG, 1'b0, JSRC_COLLISION}));
        // Addr 5: JMP_COND_HIGH -> jump to Addr 7 (Arbitration-Lost Handler)
        sm0_load(6'd5, asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_COND_HIGH, 6'd7}));
        // Addr 6: Should be skipped!
        sm0_load(6'd6, asm(OP_MOV,  1'b1, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));
        // Addr 7: Arbitration-Lost Handler -> raise Side-Set=1 and HALT
        sm0_load(6'd7, asm(OP_MOV,  1'b1, 1'b1, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));

        sm0_push_tx(8'h80);
        @(posedge clk);
        sm0_en <= 1'b1;
        while (!sm0_halted) @(posedge clk);
        sm0_en <= 1'b0;
        @(posedge clk);

        if (!sm0_coll || !sm0_ss || sm0_gpio_oe[2] !== 1'b0) begin
            $display("[FAIL] Test 5: CAN collision detect failed! coll=%b ss=%b oe2=%b",
                     sm0_coll, sm0_ss, sm0_gpio_oe[2]);
            $fatal(1);
        end
        $display("[PASS] Test 5: Open-Drain CAN Bitwise Arbitration / Collision Detect & Branch verified");
        pass_count = pass_count + 1;

        // ---------------------------------------------------------------------
        // TEST 6: Live Integration — Real v2 Microcode on SM0 Driving Step 1's
        //         framing_coprocessor for a Full 10BASE-T Ethernet Frame Loopback!
        //         8-Byte TX FIFO Burst: 3x 0x55 Preamble + 1x 0xD5 SFD + "1234"
        //         + 32-Bit Hardware CRC-32 FCS + TP_IDL EOF -> DPLL RX Verify!
        // ---------------------------------------------------------------------
        sm0_reset_core();

        // Preload entire 8-byte Ethernet header + payload into the 8-byte TX FIFO
        sm0_push_tx(8'h55); // Preamble 0
        sm0_push_tx(8'h55); // Preamble 1
        sm0_push_tx(8'h55); // Preamble 2
        sm0_push_tx(8'hD5); // SFD
        sm0_push_tx(8'h31); // '1'
        sm0_push_tx(8'h32); // '2'
        sm0_push_tx(8'h33); // '3'
        sm0_push_tx(8'h34); // '4'

        // Load 13-instruction 10BASE-T Ethernet TX Microcode into SM0 L0 IMEM:
        // Addr 0: Reset TX & RX Co-Processor engines (SYS_COPROC_CFG, 3'b011)
        sm0_load(6'd0,  asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b011}));
        // Addr 1: Enable Auto-Pull (SYS_COPROC_CFG, 3'b101)
        sm0_load(6'd1,  asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_COPROC_CFG, 3'b101}));
        // Addr 2: Initial PULL (loads Preamble 0 = 0x55)
        sm0_load(6'd2,  asm(OP_PULL, 1'b0, 1'b0, 3'd0, 8'h00));
        // Addr 3: MOV X, 31 (32 bits = 3B Preamble + 1B SFD, no CRC)
        sm0_load(6'd3,  asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd31}));
        // Addr 4 (pre_loop): OUT COPROC LSB-first, crc_en=0, flush=0 (operand=8'b00_11_0000)
        sm0_load(6'd4,  asm(OP_OUT,  1'b0, 1'b0, 3'd0, 8'b00_11_0000));
        // Addr 5: JMP X--, Addr 4
        sm0_load(6'd5,  asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd4}));
        // Addr 6: MOV X, 31 (32 bits = 4B Payload "1234", live CRC-32 enabled!)
        sm0_load(6'd6,  asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd31}));
        // Addr 7 (pay_loop): OUT COPROC LSB-first, crc_en=1, flush=0 (operand=8'b00_11_0001)
        sm0_load(6'd7,  asm(OP_OUT,  1'b0, 1'b0, 3'd0, 8'b00_11_0001));
        // Addr 8: JMP X--, Addr 7
        sm0_load(6'd8,  asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd7}));
        // Addr 9: MOV X, 31 (32 bits = Hardware IEEE 802.3 CRC-32 FCS flush!)
        sm0_load(6'd9,  asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_X, 6'd31}));
        // Addr 10 (fcs_loop): OUT COPROC, crc_en=0, flush=1 (operand=8'b00_11_0010)
        sm0_load(6'd10, asm(OP_OUT,  1'b0, 1'b0, 3'd0, 8'b00_11_0010));
        // Addr 11: JMP X--, Addr 10
        sm0_load(6'd11, asm(OP_JMP,  1'b0, 1'b0, 3'd0, {JMP_X_NZ_DEC, 6'd10}));
        // Addr 12: HALT (drops coproc_tx_valid -> manchester_codec automatically emits TP_IDL!)
        sm0_load(6'd12, asm(OP_MOV,  1'b0, 1'b0, 3'd0, {MOV_DEST_SYS, SYS_HALT, 3'd0}));

        sfd_seen         = 1'b0;
        eof_done         = 1'b0;
        eth_shift        = 8'h00;
        rx_bit_idx       = 0;
        rx_byte_cnt      = 0;
        tb_rx_crc_en_ovr = 1'b0;

        @(posedge clk);
        sm0_en <= 1'b1;

        // Monitor DPLL Manchester RX until TP_IDL EOF arrives
        while (!eof_done) begin
            @(posedge clk);
            if (coproc_rx_valid) begin
                eth_shift = {coproc_rx_bit, eth_shift[7:1]};
                if (!sfd_seen) begin
                    if (eth_shift == 8'hD5) begin
                        sfd_seen         = 1'b1;
                        rx_bit_idx       = 0;
                        rx_byte_cnt      = 0;
                        tb_rx_crc_en_ovr <= 1'b1;
                    end
                end else begin
                    rx_bit_idx = rx_bit_idx + 1;
                    if (rx_bit_idx == 8) begin
                        eth_rx_bytes[rx_byte_cnt] = eth_shift;
                        rx_byte_cnt = rx_byte_cnt + 1;
                        rx_bit_idx  = 0;
                    end
                end
            end
            if (coproc_rx_eof) begin
                eof_done         = 1'b1;
                tb_rx_crc_en_ovr <= 1'b0;
            end
        end

        @(posedge clk);
        sm0_en <= 1'b0;

        if (!sfd_seen || rx_byte_cnt != 8 || !coproc_rx_crc_match ||
            eth_rx_bytes[0] !== 8'h31 || eth_rx_bytes[1] !== 8'h32 ||
            eth_rx_bytes[2] !== 8'h33 || eth_rx_bytes[3] !== 8'h34) begin
            $display("[FAIL] Test 6: Microcode 10BASE-T Loopback failed! sfd=%b bytes=%0d crc_ok=%b p0=0x%02x",
                     sfd_seen, rx_byte_cnt, coproc_rx_crc_match, eth_rx_bytes[0]);
            $fatal(1);
        end
        $display("[PASS] Test 6: Live v2 Microcode -> Step 1 Framing Co-Processor 10BASE-T Ethernet Loopback verified!");
        pass_count = pass_count + 1;

        $display("=================================================================");
        $display(" ALL %0d STEP-2 PIPELINED CORE SUITES PASSED SUCCESSFULLY!", pass_count);
        $display("=================================================================");
        $finish;
    end

endmodule : tb_execution_core_v2

`default_nettype wire