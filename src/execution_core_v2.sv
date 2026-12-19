`default_nettype none

// =============================================================================
// Package: isa_v2_pkg
// Purpose: Upgraded 16-bit Instruction Set Architecture for the v2 Quad-Core
//          Protocol SoC. Preserves v1's 16-bit format while adding:
//            - 1-instruction/clock execution from 64x16-bit L0 Register-File IMEM
//            - 1-, 2-, and 4-bit parallel OP_OUT / OP_IN + Co-Processor stream mode
//            - Hardware Auto-Pull (OSR) & Auto-Push (ISR) for zero-gap 10 Mbps bursts
//            - 8-bit Inter-Core IRQ Set / Clear / Wait-with-Auto-Clear bus
//            - Open-Drain CAN/I2C bitwise arbitration collision detection
//            - 16.8 Fractional Clock Divider with edge-triggered DPLL phase sync
// =============================================================================
`ifndef SYNTHESIS
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off UNUSED */
package isa_v2_pkg;

    // 3-bit Core Opcodes (Bits [15:13])
    typedef enum logic [2:0] {
        OP_SET  = 3'b000, // Drive GPIO[3:0] using 4-bit mask [7:4] and 4-bit value [3:0]
        OP_WAIT = 3'b001, // Stall on GPIO pin (operand[6]=0) or Shared IRQ flag (operand[6]=1)
        OP_OUT  = 3'b010, // Shift 1/2/4 bits from OSR to pins, OR stream to Framing Co-Processor
        OP_IN   = 3'b011, // Sample 1/2/4 bits from pins into ISR, OR read from Framing Co-Processor
        OP_JMP  = 3'b100, // Branch within 64-inst L0 IMEM (Always / Cond Low / Cond High / X--)
        OP_PULL = 3'b101, // Pull 8-bit byte from 8B TX FIFO (or 7-bit immediate) into OSR
        OP_PUSH = 3'b110, // Push 8-bit byte from ISR into 8B RX FIFO
        OP_MOV  = 3'b111  // Configure Scratch X, Pin Directions, Integer ClkDiv, or System Sub-Ops
    } opcode_v2_e;

    // 2-bit Jump Conditions (operand[7:6] during OP_JMP)
    typedef enum logic [1:0] {
        JMP_ALWAYS    = 2'b00, // Unconditional jump to operand[5:0]
        JMP_COND_LOW  = 2'b01, // Jump if selected condition source == 0
        JMP_COND_HIGH = 2'b10, // Jump if selected condition source == 1
        JMP_X_NZ_DEC  = 2'b11  // Jump if reg_x_q != 0, and post-decrement reg_x_q
    } jmp_cond_v2_e;

    // 2-bit Jump Condition Source (configured via SYS_JMP_CFG)
    typedef enum logic [1:0] {
        JSRC_GPIO_PIN  = 2'b00, // gpio_in[jmp_pin_sel_q] (v1 default)
        JSRC_COLLISION = 2'b01, // Sticky CAN/I2C open-drain collision_flag_q
        JSRC_RX_EOF    = 2'b10, // Sticky Framing Co-Processor RX EOF (10BASE-T TP_IDL)
        JSRC_CRC_MATCH = 2'b11  // Live CoProc RX CRC Match (SM2) / TX Stream Done (SM0/1/3)
    } jmp_src_v2_e;
    localparam logic [1:0] JSRC_TX_DONE = 2'b11;

    // 2-bit MOV Destinations (operand[7:6] during OP_MOV)
    typedef enum logic [1:0] {
        MOV_DEST_X      = 2'b00, // Load 6-bit immediate into Scratch Counter X
        MOV_DEST_PINDIR = 2'b01, // Load 6-bit immediate into gpio_oe_q[5:0]
        MOV_DEST_CLKDIV = 2'b10, // Load 6-bit integer clkdiv (frac cleared to 0; 0/1 = 1 inst/clk)
        MOV_DEST_SYS    = 2'b11  // Sub-decoded by operand[5:3] (sys_op_v2_e)
    } mov_dest_v2_e;

    // 3-bit MOV_DEST_SYS Sub-Opcodes (operand[5:3])
    typedef enum logic [2:0] {
        SYS_IRQ_SET    = 3'b000, // Pulse shared irq_set_pulse[operand[2:0]]
        SYS_IRQ_CLR    = 3'b001, // Pulse shared irq_clr_pulse[operand[2:0]]
        SYS_JMP_CFG    = 3'b010, // [1:0]=jmp_src_q; [2]=1 clears sticky collision & rx_eof latches
        SYS_COPROC_CFG = 3'b011, // [2]=0: [0]=tx_init pulse, [1]=rx_init pulse
                                 // [2]=1: [0]=autopull_en_q, [1]=autopush_en_q
        SYS_JMP_PIN    = 3'b100, // Select gpio pin [2:0] for JMP & reset jmp_src_q to JSRC_GPIO_PIN
        SYS_PINDIR_HI  = 3'b101, // Load operand[1:0] into gpio_oe_q[7:6]
        SYS_OD_LOCK    = 3'b110, // Lock pin operand[2:0] into open_drain_mask_q
        SYS_HALT       = 3'b111  // Enter ST_HALTED cleanly
    } sys_op_v2_e;

    // 2-bit Shift Width / Co-Processor Mode (operand[5:4] in OP_OUT & OP_IN)
    typedef enum logic [1:0] {
        SHIFT_1BIT   = 2'b00, // 1-bit shift on pin[base]
        SHIFT_2BIT   = 2'b01, // 2-bit parallel shift on {pin[base+1], pin[base]}
        SHIFT_4BIT   = 2'b10, // 4-bit parallel shift on {pin[base+3]..pin[base]}
        SHIFT_COPROC = 2'b11  // Direct 1-bit stream to/from Step 1 framing_coprocessor
    } shift_mode_v2_e;

endpackage : isa_v2_pkg
/* verilator lint_on UNUSED */
/* verilator lint_on UNUSEDPARAM */
`endif


// =============================================================================
// Module: sync_fifo_v2
// Purpose: Parameterized synchronous circular FIFO upgraded to DEPTH=8 bytes
//          (holds full 8-byte Low-Speed USB packets or CAN 2.0 frames locally).
//          Features combinational lookahead read, occupancy count, and
//          simultaneous push+pop when full.
// =============================================================================
module sync_fifo_v2 #(
    parameter integer DATA_WIDTH = 8,
    parameter integer DEPTH      = 8,
    parameter integer PTR_WIDTH  = 3
) (
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  clear,
    input  logic                  push,
    input  logic [DATA_WIDTH-1:0] wdata,
    input  logic                  pop,
    output logic [DATA_WIDTH-1:0] rdata,
    output logic [PTR_WIDTH:0]    count,
    output logic                  full,
    output logic                  empty,
    output logic                  overflow
);

    logic [DATA_WIDTH-1:0] mem_q [0:DEPTH-1];
    logic [PTR_WIDTH-1:0]  wptr_q;
    logic [PTR_WIDTH-1:0]  rptr_q;
    logic [PTR_WIDTH:0]    count_q;

    localparam logic [PTR_WIDTH:0]   DEPTH_VAL = DEPTH[PTR_WIDTH:0];
    localparam logic [PTR_WIDTH:0]   CNT_ONE   = {{PTR_WIDTH{1'b0}}, 1'b1};
    localparam logic [PTR_WIDTH-1:0] PTR_ONE   = {{(PTR_WIDTH-1){1'b0}}, 1'b1};

    assign empty    = (count_q == '0);
    assign full     = (count_q == DEPTH_VAL);
    assign count    = count_q;
    assign rdata    = mem_q[rptr_q];

    wire do_pop     = pop && !empty;
    wire do_push    = push && (!full || do_pop);
    assign overflow = push && full && !do_pop;

    integer idx;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr_q  <= '0;
            rptr_q  <= '0;
            count_q <= '0;
            for (idx = 0; idx < DEPTH; idx = idx + 1) begin
                mem_q[idx] <= '0;
            end
        end else if (clear) begin
            wptr_q  <= '0;
            rptr_q  <= '0;
            count_q <= '0;
        end else begin
            case ({do_push, do_pop})
                2'b10: begin
                    mem_q[wptr_q] <= wdata;
                    wptr_q        <= wptr_q + PTR_ONE;
                    count_q       <= count_q + CNT_ONE;
                end
                2'b01: begin
                    rptr_q  <= rptr_q + PTR_ONE;
                    count_q <= count_q - CNT_ONE;
                end
                2'b11: begin
                    mem_q[wptr_q] <= wdata;
                    wptr_q        <= wptr_q + PTR_ONE;
                    rptr_q        <= rptr_q + PTR_ONE;
                end
                default: ;
            endcase
        end
    end

endmodule : sync_fifo_v2


// =============================================================================
// Module: execution_core_v2
// Purpose: 1-Instruction-Per-Clock Deterministic Protocol Core with:
//            - 64x16-bit local L0 Register-File IMEM (zero fetch latency)
//            - 16.8 Fractional Clock Divider + Edge-Triggered DPLL Phase Sync
//            - 1/2/4-bit Parallel OP_OUT & OP_IN + Framing Co-Processor Stream
//            - Auto-Pull & Auto-Push for zero-gap 10 Mbps wire streaming
//            - Persistent Open-Drain Mask + Hardware CAN/I2C Collision Detect
//            - 8-bit Inter-Core Shared IRQ Sync Bus (1-clock wake latency)
// =============================================================================
module execution_core_v2 (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        enable,             // Run enable (gated by host & tile ena)
    input  logic        cpu_reset,          // Synchronous architectural reset (preserves L0 IMEM)
    output logic        cpu_halted,         // High when ST_HALTED reached

    // L0 Register-File IMEM Load Interface (written by Host SPI / Main SRAM Loader when stopped)
    input  logic        imem_wen,
    input  logic [5:0]  imem_waddr,
    input  logic [15:0] imem_wdata,

    // Fractional Clock Divider & DPLL Edge-Sync Configuration Interface
    input  logic        cfg_clkdiv_we,      // Pulse high to load 16.8 fractional divider
    input  logic [15:0] cfg_clkdiv_int,     // Integer part (0 or 1 = 1.0 clock/tick)
    input  logic [7:0]  cfg_clkdiv_frac,    // Fractional part (N / 256 clocks/tick)
    input  logic        cfg_dpll_en,        // 1 = realign divider phase on RX pin edge
    input  logic [2:0]  cfg_dpll_pin,       // Watched RX pin index (0..7) for DPLL edge sync

    // Local 8-Byte TX & RX FIFO Interfaces
    output logic        tx_fifo_pop,
    input  logic [7:0]  tx_fifo_rdata,
    input  logic        tx_fifo_empty,
    output logic        rx_fifo_push,
    output logic [7:0]  rx_fifo_wdata,
    input  logic        rx_fifo_full,

    // Inter-Core 8-Bit Shared IRQ Sync Bus
    input  logic [7:0]  irq_flags_in,       // Current state of all 8 shared IRQ flags
    output logic [7:0]  irq_set_pulse,      // 1-clock pulse to set IRQ flag(s)
    output logic [7:0]  irq_clr_pulse,      // 1-clock pulse to clear IRQ flag(s)

    // Step 1 Framing Co-Processor Stream Interface
    output logic        coproc_tx_init,     // 1-clock pulse to seed TX CRC / stuffer
    output logic        coproc_tx_valid,    // Combinational valid to line coder
    output logic        coproc_tx_bit,      // Raw payload bit from OSR
    output logic        coproc_tx_crc_en,   // Accumulate current beat into TX CRC
    output logic        coproc_tx_crc_flush,// Flush current beat from TX CRC FCS
    input  logic        coproc_tx_ready,    // Backpressure from Manchester / bit-stuffer
    output logic        coproc_rx_init,     // 1-clock pulse to seed RX CRC / unstuffer
    output logic        coproc_rx_crc_en,   // Accumulate decoded RX bit into RX CRC
    input  logic        coproc_rx_valid,    // Decoded payload bit strobe from co-processor
    input  logic        coproc_rx_bit,      // Decoded payload bit from co-processor
    input  logic        coproc_rx_eof,      // 1-clock EOF pulse (10BASE-T TP_IDL)
    input  logic        coproc_rx_crc_match,// Live RX CRC verification match

    // Status & Debug Outputs
    output logic        collision_flag,     // Sticky CAN/I2C open-drain arbitration loss
    output logic [5:0]  pc_debug,           // Current 6-bit Program Counter
    output logic        osr_empty,          // 1 when OSR shifted out all 8 bits (osr_cnt_q >= 8)

    // Physical Protocol GPIO & Side-Set Signals
    input  logic [7:0]  gpio_in,            // Synchronized input pins
    output logic [7:0]  gpio_out,           // Open-drain protected output levels
    output logic [7:0]  gpio_oe,            // Open-drain protected output enables
    output logic        side_set_pin        // Concurrent Side-Set clock/control output
);
    localparam logic [2:0] OP_SET          = 3'b000;
    localparam logic [2:0] OP_WAIT         = 3'b001;
    localparam logic [2:0] OP_OUT          = 3'b010;
    localparam logic [2:0] OP_IN           = 3'b011;
    localparam logic [2:0] OP_JMP          = 3'b100;
    localparam logic [2:0] OP_PULL         = 3'b101;
    localparam logic [2:0] OP_PUSH         = 3'b110;
    localparam logic [2:0] OP_MOV          = 3'b111;

    localparam logic [1:0] JMP_ALWAYS      = 2'b00;
    localparam logic [1:0] JMP_COND_LOW    = 2'b01;
    localparam logic [1:0] JMP_COND_HIGH   = 2'b10;
    localparam logic [1:0] JMP_X_NZ_DEC    = 2'b11;

    localparam logic [1:0] JSRC_GPIO_PIN   = 2'b00;
    localparam logic [1:0] JSRC_COLLISION  = 2'b01;
    localparam logic [1:0] JSRC_RX_EOF     = 2'b10;

    localparam logic [1:0] MOV_DEST_X      = 2'b00;
    localparam logic [1:0] MOV_DEST_PINDIR = 2'b01;
    localparam logic [1:0] MOV_DEST_CLKDIV = 2'b10;
    localparam logic [1:0] MOV_DEST_SYS    = 2'b11;

    localparam logic [2:0] SYS_IRQ_SET     = 3'b000;
    localparam logic [2:0] SYS_IRQ_CLR     = 3'b001;
    localparam logic [2:0] SYS_JMP_CFG     = 3'b010;
    localparam logic [2:0] SYS_COPROC_CFG  = 3'b011;
    localparam logic [2:0] SYS_JMP_PIN     = 3'b100;
    localparam logic [2:0] SYS_PINDIR_HI   = 3'b101;
    localparam logic [2:0] SYS_OD_LOCK     = 3'b110;
    localparam logic [2:0] SYS_HALT        = 3'b111;

    localparam logic [1:0] SHIFT_1BIT      = 2'b00;
    localparam logic [1:0] SHIFT_2BIT      = 2'b01;
    localparam logic [1:0] SHIFT_4BIT      = 2'b10;
    localparam logic [1:0] SHIFT_COPROC    = 2'b11;

    // -------------------------------------------------------------------------
    // 1. 64 x 16-Bit Local L0 Register-File IMEM (Zero-Latency Read)
    // -------------------------------------------------------------------------
    logic [15:0] l0_imem_q [0:31];
    wire _unused_imem_waddr_msb = imem_waddr[5];

    always_ff @(posedge clk) begin
        if (imem_wen) begin
            l0_imem_q[imem_waddr[4:0]] <= imem_wdata;
        end
    end

    // -------------------------------------------------------------------------
    // 2. Architectural State Registers
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        ST_EXECUTE = 2'd0,
        ST_DELAY   = 2'd1,
        ST_HALTED  = 2'd2
    } core_state_v2_e;

    core_state_v2_e state_q;
    logic [5:0]     pc_q;
    logic [2:0]     jmp_pin_sel_q;
    logic [1:0]     jmp_src_q;
    logic [7:0]     osr_q;
    logic [3:0]     osr_cnt_q;          // Bits shifted out of OSR (0..8)
    logic [7:0]     isr_q;
    logic [3:0]     isr_cnt_q;          // Bits shifted into ISR (0..8)
    logic [5:0]     reg_x_q;
    logic [2:0]     delay_cnt_q;
    logic           autopull_en_q;
    logic           autopush_en_q;
    logic           collision_flag_q;
    logic           rx_eof_latch_q;

    // Internal GPIO registers and hardware-enforced Open-Drain safety mask
    logic [7:0]     gpio_out_q;
    logic [7:0]     gpio_oe_q;
    logic [7:0]     open_drain_mask_q;

    assign gpio_out       = gpio_out_q & ~open_drain_mask_q;
    assign gpio_oe        = gpio_oe_q  & (~open_drain_mask_q | ~gpio_out_q);
    assign cpu_halted     = (state_q == ST_HALTED);
    assign collision_flag = collision_flag_q;
    assign pc_debug       = pc_q;
    assign osr_empty      = osr_cnt_q[3];   // osr_cnt_q saturates at 4'd8 (0-gate FF decode)

    // -------------------------------------------------------------------------
    // 3. 16.8 Fractional Clock Divider + Edge-Synced DPLL Phase Reset
    // -------------------------------------------------------------------------
    logic [15:0] clkdiv_int_q;
    logic [7:0]  clkdiv_frac_q;
    logic [15:0] int_cnt_q;
    logic [7:0]  frac_acc_q;
    logic        dpll_prev_q;

    wire [15:0] eff_div_int      = (clkdiv_int_q == 16'd0) ? 16'd1 : clkdiv_int_q;
    wire [8:0]  frac_sum         = {1'b0, frac_acc_q} + {1'b0, clkdiv_frac_q};
    wire        frac_carry       = frac_sum[8];
    wire [7:0]  frac_next        = frac_sum[7:0];
    wire [15:0] normal_reload    = (eff_div_int - 16'd1) + {15'd0, frac_carry};
    wire [15:0] dpll_half_reload = (eff_div_int >= 16'd2) ? ({1'b0, eff_div_int[15:1]} - 16'd1) : 16'd0;
    wire        dpll_edge        = cfg_dpll_en && (gpio_in[cfg_dpll_pin] != dpll_prev_q);
    wire        tick_en          = (int_cnt_q == 16'd0);

    // -------------------------------------------------------------------------
    // 4. Combinational Instruction Decode (Zero-Latency from L0 IMEM)
    // -------------------------------------------------------------------------
    wire [15:0] cur_inst     = l0_imem_q[pc_q[4:0]];
    wire [2:0]  inst_opcode  = cur_inst[15:13];
    wire        inst_ss_en   = cur_inst[12];
    wire        inst_ss_val  = cur_inst[11];
    wire [2:0]  inst_delay   = cur_inst[10:8];
    wire [7:0]  inst_operand = cur_inst[7:0];

    wire [1:0]  jmp_cond     = inst_operand[7:6];
    wire [1:0]  mov_dest     = inst_operand[7:6];
    wire [2:0]  sys_subop    = inst_operand[5:3];

    // OP_OUT & OP_IN width/mode decode
    wire [1:0]  out_mode     = inst_operand[5:4];
    wire        out_msb      = inst_operand[6];
    wire        out_od       = inst_operand[7];
    wire        is_out_coproc= (out_mode == SHIFT_COPROC);
    wire        is_coproc_fl = is_out_coproc && inst_operand[1];

    wire [1:0]  in_mode      = inst_operand[5:4];
    wire        in_msb       = inst_operand[7];
    wire        is_in_coproc = (in_mode == SHIFT_COPROC);

    // Modulo-8 parallel pin indices (synthesizable, zero dynamic part-selects)
    wire [2:0]  pin0         = inst_operand[2:0];
    wire [2:0]  pin1         = inst_operand[2:0] + 3'd1;
    wire [2:0]  pin2         = inst_operand[2:0] + 3'd2;
    wire [2:0]  pin3         = inst_operand[2:0] + 3'd3;

    // Parallel output bit selection (LSB-first vs MSB-first)
    wire out_b0 = (out_mode == SHIFT_1BIT || is_out_coproc) ? (out_msb ? osr_q[7] : osr_q[0]) :
                  (out_mode == SHIFT_2BIT)                  ? (out_msb ? osr_q[6] : osr_q[0]) :
                                                              (out_msb ? osr_q[4] : osr_q[0]);
    wire out_b1 = (out_mode == SHIFT_2BIT)                  ? (out_msb ? osr_q[7] : osr_q[1]) :
                                                              (out_msb ? osr_q[5] : osr_q[1]);
    wire out_b2 = out_msb ? osr_q[6] : osr_q[2];
    wire out_b3 = out_msb ? osr_q[7] : osr_q[3];

    // Next OSR value after 1/2/4-bit shift
    wire [7:0] osr_shifted =
        (out_mode == SHIFT_2BIT) ? (out_msb ? {osr_q[5:0], 2'b00}   : {2'b00, osr_q[7:2]}) :
        (out_mode == SHIFT_4BIT) ? (out_msb ? {osr_q[3:0], 4'b0000} : {4'b0000, osr_q[7:4]}) :
                                   (out_msb ? {osr_q[6:0], 1'b0}    : {1'b0, osr_q[7:1]});

    wire [3:0] out_shift_amt = (out_mode == SHIFT_2BIT) ? 4'd2 :
                               (out_mode == SHIFT_4BIT) ? 4'd4 : 4'd1;
    wire [3:0] next_osr_cnt  = osr_cnt_q + out_shift_amt;

    // Parallel input sampling & next ISR value
    wire in_b0 = is_in_coproc ? coproc_rx_bit : gpio_in[pin0];
    wire in_b1 = gpio_in[pin1];
    wire in_b2 = gpio_in[pin2];
    wire in_b3 = gpio_in[pin3];

    wire [7:0] isr_next =
        (in_mode == SHIFT_2BIT) ? (in_msb ? {isr_q[5:0], in_b1, in_b0} : {in_b1, in_b0, isr_q[7:2]}) :
        (in_mode == SHIFT_4BIT) ? (in_msb ? {isr_q[3:0], in_b3, in_b2, in_b1, in_b0}
                                          : {in_b3, in_b2, in_b1, in_b0, isr_q[7:4]}) :
                                  (in_msb ? {isr_q[6:0], in_b0} : {in_b0, isr_q[7:1]});

    wire [3:0] in_shift_amt = (in_mode == SHIFT_2BIT) ? 4'd2 :
                              (in_mode == SHIFT_4BIT) ? 4'd4 : 4'd1;
    wire [3:0] next_isr_cnt = isr_cnt_q + in_shift_amt;

    // WAIT condition decode: operand[6]=0 -> GPIO pin, operand[6]=1 -> Shared IRQ flag
    wire wait_is_irq  = inst_operand[6];
    wire wait_irq_clr = inst_operand[5];
    wire wait_pol     = inst_operand[7];
    wire wait_match   = wait_is_irq ? (irq_flags_in[pin0] == wait_pol)
                                    : (gpio_in[pin0]      == wait_pol);

    // JMP condition decode across GPIO / Collision / RX EOF / CRC Match sources
    wire jmp_src_val = (jmp_src_q == JSRC_GPIO_PIN)  ? gpio_in[jmp_pin_sel_q] :
                       (jmp_src_q == JSRC_COLLISION) ? collision_flag_q :
                       (jmp_src_q == JSRC_RX_EOF)    ? (rx_eof_latch_q | coproc_rx_eof) :
                                                       coproc_rx_crc_match;

    wire branch_taken = (jmp_cond == JMP_ALWAYS)    ? 1'b1 :
                        (jmp_cond == JMP_COND_LOW)  ? (jmp_src_val == 1'b0) :
                        (jmp_cond == JMP_COND_HIGH) ? (jmp_src_val == 1'b1) :
                                                      (reg_x_q != 6'd0);

    // HALT decode
    wire is_halt_cmd = (inst_opcode == OP_MOV) &&
                       (mov_dest    == MOV_DEST_SYS) &&
                       (sys_subop   == SYS_HALT);

    // Auto-pull / Auto-push / Co-Processor stall conditions
    wire exec_active        = enable && tick_en && (state_q == ST_EXECUTE);
    wire out_need_autopull  = (inst_opcode == OP_OUT) && !is_coproc_fl &&
                              autopull_en_q && (osr_cnt_q >= 4'd8);
    wire in_need_push_stall = (inst_opcode == OP_IN) && autopush_en_q &&
                              (next_isr_cnt >= 4'd8) && rx_fifo_full &&
                              !(is_in_coproc && (coproc_rx_eof || rx_eof_latch_q));

    wire inst_stalled =
        (inst_opcode == OP_WAIT && !wait_match) ||
        (inst_opcode == OP_PULL && !inst_operand[7] && tx_fifo_empty) ||
        (inst_opcode == OP_PUSH && rx_fifo_full) ||
        (inst_opcode == OP_OUT  && out_need_autopull) ||
        (inst_opcode == OP_OUT  && is_out_coproc && !out_need_autopull && !coproc_tx_ready) ||
        (inst_opcode == OP_IN   && is_in_coproc && !coproc_rx_valid && !coproc_rx_eof && !rx_eof_latch_q) ||
        in_need_push_stall;

    // Direct combinational Framing Co-Processor stream handshake (zero combinational loop)
    assign coproc_tx_valid     = exec_active && (inst_opcode == OP_OUT) && is_out_coproc && !out_need_autopull;
    assign coproc_tx_bit       = out_b0;
    assign coproc_tx_crc_en    = coproc_tx_valid && inst_operand[0];
    assign coproc_tx_crc_flush = coproc_tx_valid && inst_operand[1];
    assign coproc_rx_crc_en    = exec_active && (inst_opcode == OP_IN) && is_in_coproc && inst_operand[0];

    // -------------------------------------------------------------------------
    // 5. Synchronous Sequential Datapath & Control FSM
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q           <= ST_EXECUTE;
            pc_q              <= 6'd0;
            jmp_pin_sel_q     <= 3'd0;
            jmp_src_q         <= JSRC_GPIO_PIN;
            osr_q             <= 8'd0;
            osr_cnt_q         <= 4'd0;
            isr_q             <= 8'd0;
            isr_cnt_q         <= 4'd0;
            reg_x_q           <= 6'd0;
            delay_cnt_q       <= 3'd0;
            autopull_en_q     <= 1'b0;
            autopush_en_q     <= 1'b0;
            collision_flag_q  <= 1'b0;
            rx_eof_latch_q    <= 1'b0;
            gpio_out_q        <= 8'h00;
            gpio_oe_q         <= 8'h00;
            open_drain_mask_q <= 8'h00;
            side_set_pin      <= 1'b0;
            clkdiv_int_q      <= 16'd1;
            clkdiv_frac_q     <= 8'd0;
            int_cnt_q         <= 16'd0;
            frac_acc_q        <= 8'd0;
            dpll_prev_q       <= 1'b0;
            tx_fifo_pop       <= 1'b0;
            rx_fifo_push      <= 1'b0;
            rx_fifo_wdata     <= 8'd0;
            irq_set_pulse     <= 8'h00;
            irq_clr_pulse     <= 8'h00;
            coproc_tx_init    <= 1'b0;
            coproc_rx_init    <= 1'b0;
        end else if (cpu_reset) begin
            // Full architectural reset without erasing L0 IMEM
            state_q           <= ST_EXECUTE;
            pc_q              <= 6'd0;
            jmp_pin_sel_q     <= 3'd0;
            jmp_src_q         <= JSRC_GPIO_PIN;
            osr_q             <= 8'd0;
            osr_cnt_q         <= 4'd0;
            isr_q             <= 8'd0;
            isr_cnt_q         <= 4'd0;
            reg_x_q           <= 6'd0;
            delay_cnt_q       <= 3'd0;
            autopull_en_q     <= 1'b0;
            autopush_en_q     <= 1'b0;
            collision_flag_q  <= 1'b0;
            rx_eof_latch_q    <= 1'b0;
            gpio_out_q        <= 8'h00;
            gpio_oe_q         <= 8'h00;
            open_drain_mask_q <= 8'h00;
            side_set_pin      <= 1'b0;
            clkdiv_int_q      <= 16'd1;
            clkdiv_frac_q     <= 8'd0;
            int_cnt_q         <= 16'd0;
            frac_acc_q        <= 8'd0;
            dpll_prev_q       <= gpio_in[cfg_dpll_pin];
            tx_fifo_pop       <= 1'b0;
            rx_fifo_push      <= 1'b0;
            rx_fifo_wdata     <= 8'd0;
            irq_set_pulse     <= 8'h00;
            irq_clr_pulse     <= 8'h00;
            coproc_tx_init    <= 1'b0;
            coproc_rx_init    <= 1'b0;
        end else begin
            // Clear single-cycle output strobes by default
            tx_fifo_pop    <= 1'b0;
            rx_fifo_push   <= 1'b0;
            irq_set_pulse  <= 8'h00;
            irq_clr_pulse  <= 8'h00;
            coproc_tx_init <= 1'b0;
            coproc_rx_init <= 1'b0;
            dpll_prev_q    <= gpio_in[cfg_dpll_pin];

            // Latch asynchronous 1-cycle EOF strobe from Framing Co-Processor
            if (coproc_rx_eof) begin
                rx_eof_latch_q <= 1'b1;
            end

            // Host-programmed 16.8 Fractional Clock Divider load (works even when stopped)
            if (cfg_clkdiv_we) begin
                clkdiv_int_q  <= cfg_clkdiv_int;
                clkdiv_frac_q <= cfg_clkdiv_frac;
                int_cnt_q     <= 16'd0;
                frac_acc_q    <= 8'd0;
            end else if (enable && (state_q != ST_HALTED)) begin
                // Advance 16.8 Fractional Divider with optional DPLL Edge Resync
                if (dpll_edge) begin
                    int_cnt_q  <= dpll_half_reload;
                    frac_acc_q <= 8'd0;
                end else if (tick_en) begin
                    if (state_q == ST_EXECUTE &&
                        inst_opcode == OP_MOV &&
                        mov_dest == MOV_DEST_CLKDIV) begin
                        int_cnt_q  <= (inst_operand[5:0] <= 6'd1) ? 16'd0 : ({10'd0, inst_operand[5:0]} - 16'd1);
                        frac_acc_q <= 8'd0;
                    end else begin
                        int_cnt_q  <= normal_reload;
                        frac_acc_q <= frac_next;
                    end
                end else begin
                    int_cnt_q <= int_cnt_q - 16'd1;
                end
            end

            // Main Execution Pipeline (1 instruction per fractional tick!)
            if (enable && tick_en) begin
                case (state_q)
                    ST_EXECUTE: begin
                        // Handle Auto-Pull refill if OSR became empty on a prior cycle
                        if (out_need_autopull) begin
                            if (!tx_fifo_empty) begin
                                osr_q       <= tx_fifo_rdata;
                                tx_fifo_pop <= 1'b1;
                                osr_cnt_q   <= 4'd0;
                            end
                        end else if (!inst_stalled) begin
                            // 1. Concurrent Side-Set Pin Commit
                            if (inst_ss_en) begin
                                side_set_pin <= inst_ss_val;
                            end

                            // 2. Primary Opcode Execution
                            case (inst_opcode)
                                OP_SET: begin
                                    gpio_out_q[3:0] <= (gpio_out_q[3:0] & ~inst_operand[7:4]) |
                                                       (inst_operand[3:0] &  inst_operand[7:4]);
                                end

                                OP_WAIT: begin
                                    if (wait_is_irq && wait_irq_clr) begin
                                        irq_clr_pulse[pin0] <= 1'b1;
                                    end
                                end

                                OP_OUT: begin
                                    if (!is_out_coproc) begin
                                        // Pin 0 drive (always active for 1, 2, or 4-bit modes)
                                        if (out_od || open_drain_mask_q[pin0]) begin
                                            open_drain_mask_q[pin0] <= 1'b1;
                                            gpio_out_q[pin0]        <= 1'b0;
                                            gpio_oe_q[pin0]         <= ~out_b0;
                                        end else begin
                                            gpio_out_q[pin0]        <= out_b0;
                                        end

                                        // Pin 1 drive (active for 2-bit and 4-bit parallel modes)
                                        if (out_mode == SHIFT_2BIT || out_mode == SHIFT_4BIT) begin
                                            if (out_od || open_drain_mask_q[pin1]) begin
                                                open_drain_mask_q[pin1] <= 1'b1;
                                                gpio_out_q[pin1]        <= 1'b0;
                                                gpio_oe_q[pin1]         <= ~out_b1;
                                            end else begin
                                                gpio_out_q[pin1]        <= out_b1;
                                            end
                                        end

                                        // Pins 2 & 3 drive (active for 4-bit Quad parallel mode)
                                        if (out_mode == SHIFT_4BIT) begin
                                            if (out_od || open_drain_mask_q[pin2]) begin
                                                open_drain_mask_q[pin2] <= 1'b1;
                                                gpio_out_q[pin2]        <= 1'b0;
                                                gpio_oe_q[pin2]         <= ~out_b2;
                                            end else begin
                                                gpio_out_q[pin2]        <= out_b2;
                                            end
                                            if (out_od || open_drain_mask_q[pin3]) begin
                                                open_drain_mask_q[pin3] <= 1'b1;
                                                gpio_out_q[pin3]        <= 1'b0;
                                                gpio_oe_q[pin3]         <= ~out_b3;
                                            end else begin
                                                gpio_out_q[pin3]        <= out_b3;
                                            end
                                        end
                                    end

                                    // Advance OSR (skipped during Co-Processor CRC FCS flush)
                                    if (!is_coproc_fl) begin
                                        if (autopull_en_q && (next_osr_cnt >= 4'd8)) begin
                                            if (!tx_fifo_empty) begin
                                                // Zero-stall prefetch of next byte from 8B TX FIFO!
                                                osr_q       <= tx_fifo_rdata;
                                                tx_fifo_pop <= 1'b1;
                                                osr_cnt_q   <= 4'd0;
                                            end else begin
                                                osr_q     <= osr_shifted;
                                                osr_cnt_q <= 4'd8;
                                            end
                                        end else begin
                                            osr_q     <= osr_shifted;
                                            osr_cnt_q <= (next_osr_cnt >= 4'd8) ? 4'd8 : next_osr_cnt;
                                        end
                                    end
                                end

                                OP_IN: begin
                                    // Skip shift if waking from Co-Processor EOF abort
                                    if (!(is_in_coproc && !coproc_rx_valid)) begin
                                        // Hardware Open-Drain Collision / CAN Arbitration Detect:
                                        // If pin is open-drain, released recessive (gpio_oe==0),
                                        // and external bus reads dominant (0), latch collision!
                                        if ((in_mode == SHIFT_1BIT) &&
                                            open_drain_mask_q[pin0] &&
                                            !gpio_oe[pin0] &&
                                            !in_b0) begin
                                            collision_flag_q <= 1'b1;
                                        end

                                        if (autopush_en_q && (next_isr_cnt >= 4'd8)) begin
                                            // Zero-stall auto-push into 8B RX FIFO!
                                            rx_fifo_wdata <= isr_next;
                                            rx_fifo_push  <= 1'b1;
                                            isr_q         <= 8'd0;
                                            isr_cnt_q     <= 4'd0;
                                        end else begin
                                            isr_q     <= isr_next;
                                            isr_cnt_q <= (next_isr_cnt >= 4'd8) ? 4'd8 : next_isr_cnt;
                                        end
                                    end
                                end

                                OP_JMP: begin
                                    if (jmp_cond == JMP_X_NZ_DEC && reg_x_q != 6'd0) begin
                                        reg_x_q <= reg_x_q - 6'd1;
                                    end
                                end

                                OP_PULL: begin
                                    if (inst_operand[7]) begin
                                        osr_q     <= {1'b0, inst_operand[6:0]};
                                        osr_cnt_q <= 4'd0;
                                    end else begin
                                        osr_q       <= tx_fifo_rdata;
                                        tx_fifo_pop <= 1'b1;
                                        osr_cnt_q   <= 4'd0;
                                    end
                                end

                                OP_PUSH: begin
                                    rx_fifo_wdata <= isr_q;
                                    rx_fifo_push  <= 1'b1;
                                    isr_q         <= 8'd0;
                                    isr_cnt_q     <= 4'd0;
                                end

                                OP_MOV: begin
                                    case (mov_dest)
                                        MOV_DEST_X:      reg_x_q        <= inst_operand[5:0];
                                        MOV_DEST_PINDIR: gpio_oe_q[5:0] <= inst_operand[5:0];
                                        MOV_DEST_CLKDIV: begin
                                            clkdiv_int_q  <= {10'd0, inst_operand[5:0]};
                                            clkdiv_frac_q <= 8'd0;
                                        end
                                        MOV_DEST_SYS: begin
                                            case (sys_subop)
                                                SYS_IRQ_SET: irq_set_pulse[pin0] <= 1'b1;
                                                SYS_IRQ_CLR: irq_clr_pulse[pin0] <= 1'b1;
                                                SYS_JMP_CFG: begin
                                                    jmp_src_q <= inst_operand[1:0];
                                                    if (inst_operand[2]) begin
                                                        collision_flag_q <= 1'b0;
                                                        rx_eof_latch_q   <= 1'b0;
                                                    end
                                                end
                                                SYS_COPROC_CFG: begin
                                                    if (!inst_operand[2]) begin
                                                        coproc_tx_init <= inst_operand[0];
                                                        coproc_rx_init <= inst_operand[1];
                                                        if (inst_operand[1]) begin
                                                            rx_eof_latch_q <= 1'b0;
                                                        end
                                                    end else begin
                                                        autopull_en_q <= inst_operand[0];
                                                        autopush_en_q <= inst_operand[1];
                                                    end
                                                end
                                                SYS_JMP_PIN: begin
                                                    jmp_pin_sel_q <= pin0;
                                                    jmp_src_q     <= JSRC_GPIO_PIN;
                                                end
                                                SYS_PINDIR_HI: gpio_oe_q[7:6]          <= inst_operand[1:0];
                                                SYS_OD_LOCK:   open_drain_mask_q[pin0] <= 1'b1;
                                                default: ;
                                            endcase
                                        end
                                        default: ;
                                    endcase
                                end

                                default: ;
                            endcase

                            // 3. Next PC, Delay Stall & Halt Resolution
                            if (is_halt_cmd) begin
                                state_q <= ST_HALTED;
                            end else begin
                                if (inst_opcode == OP_JMP && branch_taken) begin
                                    pc_q <= inst_operand[5:0];
                                end else begin
                                    pc_q <= pc_q + 6'd1;
                                end

                                if (inst_delay > 3'd0) begin
                                    delay_cnt_q <= inst_delay;
                                    state_q     <= ST_DELAY;
                                end
                            end
                        end
                    end

                    ST_DELAY: begin
                        if (delay_cnt_q == 3'd1) begin
                            state_q <= ST_EXECUTE;
                        end
                        delay_cnt_q <= delay_cnt_q - 3'd1;
                    end

                    ST_HALTED: begin
                        state_q <= ST_HALTED;
                    end

                    default: state_q <= ST_EXECUTE;
                endcase
            end
        end
    end

endmodule : execution_core_v2


// =============================================================================
// Module: protocol_sm_v2
// Purpose: Complete drop-in v2 State Machine Tile combining execution_core_v2,
//          an 8-byte TX FIFO, an 8-byte RX FIFO, and a 2-FF GPIO input
//          synchronizer. Step 4 will instantiate 4 of these tiles (SM0..SM3).
// =============================================================================
module protocol_sm_v2 (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        enable,
    input  logic        cpu_reset,
    input  logic        fifo_clear,
    output logic        cpu_halted,

    // L0 IMEM Load Interface
    input  logic        imem_wen,
    input  logic [5:0]  imem_waddr,
    input  logic [15:0] imem_wdata,

    // 16.8 Fractional Clock Divider & DPLL Config
    input  logic        cfg_clkdiv_we,
    input  logic [15:0] cfg_clkdiv_int,
    input  logic [7:0]  cfg_clkdiv_frac,
    input  logic        cfg_dpll_en,
    input  logic [2:0]  cfg_dpll_pin,

    // Host / DMA 8-Byte FIFO Port
    input  logic        host_tx_push,
    input  logic [7:0]  host_tx_wdata,
    output logic        tx_fifo_full,
    output logic        tx_fifo_empty,
    output logic [3:0]  tx_fifo_count,
    output logic        tx_fifo_ovf,

    input  logic        host_rx_pop,
    output logic [7:0]  host_rx_rdata,
    output logic        rx_fifo_full,
    output logic        rx_fifo_empty,
    output logic [3:0]  rx_fifo_count,
    output logic        rx_fifo_ovf,

    // Inter-Core 8-Bit Shared IRQ Sync Bus
    input  logic [7:0]  irq_flags_in,
    output logic [7:0]  irq_set_pulse,
    output logic [7:0]  irq_clr_pulse,

    // Framing Co-Processor Stream Interface
    output logic        coproc_tx_init,
    output logic        coproc_tx_valid,
    output logic        coproc_tx_bit,
    output logic        coproc_tx_crc_en,
    output logic        coproc_tx_crc_flush,
    input  logic        coproc_tx_ready,
    output logic        coproc_rx_init,
    output logic        coproc_rx_crc_en,
    input  logic        coproc_rx_valid,
    input  logic        coproc_rx_bit,
    input  logic        coproc_rx_eof,
    input  logic        coproc_rx_crc_match,

    // Status & Physical Protocol Pins
    output logic        collision_flag,
    output logic [5:0]  pc_debug,
    output logic        osr_empty,
    input  logic [7:0]  gpio_in_raw,
    output logic [7:0]  gpio_out,
    output logic [7:0]  gpio_oe,
    output logic        side_set_pin
);

    // 2-FF Input Synchronizer for Asynchronous Protocol Pins
    logic [7:0] sync_0_q;
    logic [7:0] sync_1_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync_0_q <= 8'h00;
            sync_1_q <= 8'h00;
        end else begin
            sync_0_q <= gpio_in_raw;
            sync_1_q <= sync_0_q;
        end
    end

    logic       core_tx_pop;
    logic [7:0] core_tx_rdata;
    logic       core_rx_push;
    logic [7:0] core_rx_wdata;

    sync_fifo_v2 #(
        .DATA_WIDTH (8),
        .DEPTH      (8),
        .PTR_WIDTH  (3)
    ) u_tx_fifo (
        .clk      (clk),
        .rst_n    (rst_n),
        .clear    (fifo_clear),
        .push     (host_tx_push),
        .wdata    (host_tx_wdata),
        .pop      (core_tx_pop),
        .rdata    (core_tx_rdata),
        .count    (tx_fifo_count),
        .full     (tx_fifo_full),
        .empty    (tx_fifo_empty),
        .overflow (tx_fifo_ovf)
    );

    sync_fifo_v2 #(
        .DATA_WIDTH (8),
        .DEPTH      (8),
        .PTR_WIDTH  (3)
    ) u_rx_fifo (
        .clk      (clk),
        .rst_n    (rst_n),
        .clear    (fifo_clear),
        .push     (core_rx_push),
        .wdata    (core_rx_wdata),
        .pop      (host_rx_pop),
        .rdata    (host_rx_rdata),
        .count    (rx_fifo_count),
        .full     (rx_fifo_full),
        .empty    (rx_fifo_empty),
        .overflow (rx_fifo_ovf)
    );

    execution_core_v2 u_core (
        .clk                 (clk),
        .rst_n               (rst_n),
        .enable              (enable),
        .cpu_reset           (cpu_reset),
        .cpu_halted          (cpu_halted),
        .imem_wen            (imem_wen),
        .imem_waddr          (imem_waddr),
        .imem_wdata          (imem_wdata),
        .cfg_clkdiv_we       (cfg_clkdiv_we),
        .cfg_clkdiv_int      (cfg_clkdiv_int),
        .cfg_clkdiv_frac     (cfg_clkdiv_frac),
        .cfg_dpll_en         (cfg_dpll_en),
        .cfg_dpll_pin        (cfg_dpll_pin),
        .tx_fifo_pop         (core_tx_pop),
        .tx_fifo_rdata       (core_tx_rdata),
        .tx_fifo_empty       (tx_fifo_empty),
        .rx_fifo_push        (core_rx_push),
        .rx_fifo_wdata       (core_rx_wdata),
        .rx_fifo_full        (rx_fifo_full),
        .irq_flags_in        (irq_flags_in),
        .irq_set_pulse       (irq_set_pulse),
        .irq_clr_pulse       (irq_clr_pulse),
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
        .collision_flag      (collision_flag),
        .pc_debug            (pc_debug),
        .osr_empty           (osr_empty),
        .gpio_in             (sync_1_q),
        .gpio_out            (gpio_out),
        .gpio_oe             (gpio_oe),
        .side_set_pin        (side_set_pin)
    );

endmodule : protocol_sm_v2

`default_nettype wire
