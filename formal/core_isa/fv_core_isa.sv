`default_nettype none

module fv_core_isa (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,
    input  wire        cpu_reset,

    input  wire        imem_wen,
    input  wire [5:0]  imem_waddr,
    input  wire [15:0] imem_wdata,

    input  wire        cfg_clkdiv_we,
    input  wire [15:0] cfg_clkdiv_int,
    input  wire [7:0]  cfg_clkdiv_frac,
    input  wire        cfg_dpll_en,
    input  wire [2:0]  cfg_dpll_pin,

    input  wire [7:0]  tx_fifo_rdata,
    input  wire        tx_fifo_empty,
    input  wire        rx_fifo_full,

    input  wire [7:0]  irq_flags_in,

    input  wire        coproc_tx_ready,
    input  wire        coproc_rx_valid,
    input  wire        coproc_rx_bit,
    input  wire        coproc_rx_eof,
    input  wire        coproc_rx_crc_match,

    input  wire [7:0]  gpio_in
);

    wire        cpu_halted;
    wire        tx_fifo_pop;
    wire        rx_fifo_push;
    wire [7:0]  rx_fifo_wdata;
    wire [7:0]  irq_set_pulse;
    wire [7:0]  irq_clr_pulse;
    wire        coproc_tx_init;
    wire        coproc_tx_valid;
    wire        coproc_tx_bit;
    wire        coproc_tx_crc_en;
    wire        coproc_tx_crc_flush;
    wire        coproc_rx_init;
    wire        coproc_rx_crc_en;
    wire        collision_flag;
    wire [5:0]  pc_debug;
    wire        osr_empty;
    wire [7:0]  gpio_out;
    wire [7:0]  gpio_oe;
    wire        side_set_pin;

    execution_core_v2 dut (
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
        .tx_fifo_pop         (tx_fifo_pop),
        .tx_fifo_rdata       (tx_fifo_rdata),
        .tx_fifo_empty       (tx_fifo_empty),
        .rx_fifo_push        (rx_fifo_push),
        .rx_fifo_wdata       (rx_fifo_wdata),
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
        .gpio_in             (gpio_in),
        .gpio_out            (gpio_out),
        .gpio_oe             (gpio_oe),
        .side_set_pin        (side_set_pin)
    );

    // -------------------------------------------------------------------------
    // ISA v2 Constants
    // -------------------------------------------------------------------------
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
    localparam logic [1:0] JSRC_TX_DONE    = 2'b11;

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

    localparam logic [1:0] ST_EXECUTE      = 2'd0;
    localparam logic [1:0] ST_DELAY        = 2'd1;
    localparam logic [1:0] ST_HALTED       = 2'd2;

    // Start from power-on reset at cycle 0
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
    // Independent Golden Reference ISA Model
    // -------------------------------------------------------------------------
    reg [15:0] g_imem [0:31];
    reg [31:0] g_imem_valid = 32'd0;

    always @(posedge clk) begin
        if (imem_wen) begin
            g_imem[imem_waddr[4:0]]       <= imem_wdata;
            g_imem_valid[imem_waddr[4:0]] <= 1'b1;
        end
    end

    reg [1:0]  g_state;
    reg [5:0]  g_pc;
    reg [2:0]  g_jmp_pin;
    reg [1:0]  g_jmp_src;
    reg [7:0]  g_osr;
    reg [3:0]  g_osr_cnt;
    reg [7:0]  g_isr;
    reg [3:0]  g_isr_cnt;
    reg [5:0]  g_reg_x;
    reg [2:0]  g_delay_cnt;
    reg        g_autopull;
    reg        g_autopush;
    reg        g_coll;
    reg        g_rx_eof_latch;
    reg [7:0]  g_gpio_out_q;
    reg [7:0]  g_gpio_oe_q;
    reg [7:0]  g_od_mask;
    reg        g_side_set;
    reg [15:0] g_clkdiv_int;
    reg [7:0]  g_clkdiv_frac;
    reg [15:0] g_int_cnt;
    reg [7:0]  g_frac_acc;
    reg        g_dpll_prev;
    reg        g_tx_pop;
    reg        g_rx_push;
    reg [7:0]  g_rx_wdata;
    reg [7:0]  g_irq_set;
    reg [7:0]  g_irq_clr;
    reg        g_cp_tx_init;
    reg        g_cp_rx_init;

    wire [7:0] g_gpio_out = g_gpio_out_q & ~g_od_mask;
    wire [7:0] g_gpio_oe  = g_gpio_oe_q  & (~g_od_mask | ~g_gpio_out_q);

    // Assume firmware only executes initialized L0 IMEM slots (host bootloader contract)
    // and framing co-processor never emits payload bits simultaneously with/after EOF.
    always @(*) begin
        if (enable) begin
            assume (g_imem_valid[g_pc[4:0]]);
        end
        assume (!(coproc_rx_valid && (coproc_rx_eof || g_rx_eof_latch)));
    end

    wire [15:0] g_eff_div_int      = (g_clkdiv_int == 16'd0) ? 16'd1 : g_clkdiv_int;
    wire [8:0]  g_frac_sum         = {1'b0, g_frac_acc} + {1'b0, g_clkdiv_frac};
    wire [15:0] g_normal_reload    = (g_eff_div_int - 16'd1) + {15'd0, g_frac_sum[8]};
    wire [15:0] g_dpll_half_reload = (g_eff_div_int >= 16'd2) ? ({1'b0, g_eff_div_int[15:1]} - 16'd1) : 16'd0;
    wire        g_dpll_edge        = cfg_dpll_en && (gpio_in[cfg_dpll_pin] != g_dpll_prev);
    wire        g_tick_en          = (g_int_cnt == 16'd0);

    wire [15:0] g_inst       = g_imem[g_pc[4:0]];
    wire [2:0]  g_op         = g_inst[15:13];
    wire        g_ss_en      = g_inst[12];
    wire        g_ss_val     = g_inst[11];
    wire [2:0]  g_delay      = g_inst[10:8];
    wire [7:0]  g_operand    = g_inst[7:0];
    wire [1:0]  g_jmp_cond   = g_operand[7:6];
    wire [1:0]  g_mov_dest   = g_operand[7:6];
    wire [2:0]  g_sys_subop  = g_operand[5:3];
    wire [1:0]  g_out_mode   = g_operand[5:4];
    wire        g_out_msb    = g_operand[6];
    wire        g_out_od     = g_operand[7];
    wire        g_out_cp     = (g_out_mode == SHIFT_COPROC);
    wire        g_cp_flush   = g_out_cp && g_operand[1];
    wire [1:0]  g_in_mode    = g_operand[5:4];
    wire        g_in_msb     = g_operand[7];
    wire        g_in_cp      = (g_in_mode == SHIFT_COPROC);
    wire [2:0]  g_pin0       = g_operand[2:0];
    wire [2:0]  g_pin1       = g_operand[2:0] + 3'd1;
    wire [2:0]  g_pin2       = g_operand[2:0] + 3'd2;
    wire [2:0]  g_pin3       = g_operand[2:0] + 3'd3;

    wire g_out_b0 = (g_out_mode == SHIFT_1BIT || g_out_cp) ? (g_out_msb ? g_osr[7] : g_osr[0]) :
                    (g_out_mode == SHIFT_2BIT)             ? (g_out_msb ? g_osr[6] : g_osr[0]) :
                                                             (g_out_msb ? g_osr[4] : g_osr[0]);
    wire g_out_b1 = (g_out_mode == SHIFT_2BIT)             ? (g_out_msb ? g_osr[7] : g_osr[1]) :
                                                             (g_out_msb ? g_osr[5] : g_osr[1]);
    wire g_out_b2 = g_out_msb ? g_osr[6] : g_osr[2];
    wire g_out_b3 = g_out_msb ? g_osr[7] : g_osr[3];

    wire [7:0] g_osr_shifted =
        (g_out_mode == SHIFT_2BIT) ? (g_out_msb ? {g_osr[5:0], 2'b00}   : {2'b00, g_osr[7:2]}) :
        (g_out_mode == SHIFT_4BIT) ? (g_out_msb ? {g_osr[3:0], 4'b0000} : {4'b0000, g_osr[7:4]}) :
                                     (g_out_msb ? {g_osr[6:0], 1'b0}    : {1'b0, g_osr[7:1]});
    wire [3:0] g_out_amt     = (g_out_mode == SHIFT_2BIT) ? 4'd2 :
                               (g_out_mode == SHIFT_4BIT) ? 4'd4 : 4'd1;
    wire [3:0] g_next_osr_cnt = g_osr_cnt + g_out_amt;

    wire g_in_b0 = g_in_cp ? coproc_rx_bit : gpio_in[g_pin0];
    wire g_in_b1 = gpio_in[g_pin1];
    wire g_in_b2 = gpio_in[g_pin2];
    wire g_in_b3 = gpio_in[g_pin3];

    wire [7:0] g_isr_next =
        (g_in_mode == SHIFT_2BIT) ? (g_in_msb ? {g_isr[5:0], g_in_b1, g_in_b0} : {g_in_b1, g_in_b0, g_isr[7:2]}) :
        (g_in_mode == SHIFT_4BIT) ? (g_in_msb ? {g_isr[3:0], g_in_b3, g_in_b2, g_in_b1, g_in_b0}
                                              : {g_in_b3, g_in_b2, g_in_b1, g_in_b0, g_isr[7:4]}) :
                                    (g_in_msb ? {g_isr[6:0], g_in_b0} : {g_in_b0, g_isr[7:1]});
    wire [3:0] g_in_amt      = (g_in_mode == SHIFT_2BIT) ? 4'd2 :
                               (g_in_mode == SHIFT_4BIT) ? 4'd4 : 4'd1;
    wire [3:0] g_next_isr_cnt = g_isr_cnt + g_in_amt;

    wire g_wait_match = g_operand[6] ? (irq_flags_in[g_pin0] == g_operand[7])
                                     : (gpio_in[g_pin0]      == g_operand[7]);

    wire g_jmp_src_val = (g_jmp_src == JSRC_GPIO_PIN)  ? gpio_in[g_jmp_pin] :
                         (g_jmp_src == JSRC_COLLISION) ? g_coll :
                         (g_jmp_src == JSRC_RX_EOF)    ? (g_rx_eof_latch | coproc_rx_eof) :
                                                         coproc_rx_crc_match;

    wire g_branch_taken = (g_jmp_cond == JMP_ALWAYS)    ? 1'b1 :
                          (g_jmp_cond == JMP_COND_LOW)  ? !g_jmp_src_val :
                          (g_jmp_cond == JMP_COND_HIGH) ?  g_jmp_src_val :
                                                          (g_reg_x != 6'd0);

    wire g_is_halt = (g_op == OP_MOV) && (g_mov_dest == MOV_DEST_SYS) && (g_sys_subop == SYS_HALT);

    wire g_exec_active       = enable && g_tick_en && (g_state == ST_EXECUTE);
    wire g_out_need_autopull = (g_op == OP_OUT) && !g_cp_flush && g_autopull && (g_osr_cnt >= 4'd8);
    wire g_in_need_push_stall= (g_op == OP_IN) && g_autopush && (g_next_isr_cnt >= 4'd8) &&
                               rx_fifo_full && !(g_in_cp && (coproc_rx_eof || g_rx_eof_latch));

    wire g_stalled =
        (g_op == OP_WAIT && !g_wait_match) ||
        (g_op == OP_PULL && !g_operand[7] && tx_fifo_empty) ||
        (g_op == OP_PUSH && rx_fifo_full) ||
        (g_op == OP_OUT  && g_out_need_autopull) ||
        (g_op == OP_OUT  && g_out_cp && !g_out_need_autopull && !coproc_tx_ready) ||
        (g_op == OP_IN   && g_in_cp && !coproc_rx_valid && !coproc_rx_eof && !g_rx_eof_latch) ||
        g_in_need_push_stall;

    wire g_cp_tx_valid = g_exec_active && (g_op == OP_OUT) && g_out_cp && !g_out_need_autopull;
    wire g_cp_tx_crc   = g_cp_tx_valid && g_operand[0];
    wire g_cp_tx_flush = g_cp_tx_valid && g_operand[1];
    wire g_cp_rx_crc   = g_exec_active && (g_op == OP_IN) && g_in_cp && g_operand[0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            g_state        <= ST_EXECUTE;
            g_pc           <= 6'd0;
            g_jmp_pin      <= 3'd0;
            g_jmp_src      <= JSRC_GPIO_PIN;
            g_osr          <= 8'd0;
            g_osr_cnt      <= 4'd0;
            g_isr          <= 8'd0;
            g_isr_cnt      <= 4'd0;
            g_reg_x        <= 6'd0;
            g_delay_cnt    <= 3'd0;
            g_autopull     <= 1'b0;
            g_autopush     <= 1'b0;
            g_coll         <= 1'b0;
            g_rx_eof_latch <= 1'b0;
            g_gpio_out_q   <= 8'h00;
            g_gpio_oe_q    <= 8'h00;
            g_od_mask      <= 8'h00;
            g_side_set     <= 1'b0;
            g_clkdiv_int   <= 16'd1;
            g_clkdiv_frac  <= 8'd0;
            g_int_cnt      <= 16'd0;
            g_frac_acc     <= 8'd0;
            g_dpll_prev    <= 1'b0;
            g_tx_pop       <= 1'b0;
            g_rx_push      <= 1'b0;
            g_rx_wdata     <= 8'd0;
            g_irq_set      <= 8'h00;
            g_irq_clr      <= 8'h00;
            g_cp_tx_init   <= 1'b0;
            g_cp_rx_init   <= 1'b0;
        end else if (cpu_reset) begin
            g_state        <= ST_EXECUTE;
            g_pc           <= 6'd0;
            g_jmp_pin      <= 3'd0;
            g_jmp_src      <= JSRC_GPIO_PIN;
            g_osr          <= 8'd0;
            g_osr_cnt      <= 4'd0;
            g_isr          <= 8'd0;
            g_isr_cnt      <= 4'd0;
            g_reg_x        <= 6'd0;
            g_delay_cnt    <= 3'd0;
            g_autopull     <= 1'b0;
            g_autopush     <= 1'b0;
            g_coll         <= 1'b0;
            g_rx_eof_latch <= 1'b0;
            g_gpio_out_q   <= 8'h00;
            g_gpio_oe_q    <= 8'h00;
            g_od_mask      <= 8'h00;
            g_side_set     <= 1'b0;
            g_clkdiv_int   <= 16'd1;
            g_clkdiv_frac  <= 8'd0;
            g_int_cnt      <= 16'd0;
            g_frac_acc     <= 8'd0;
            g_dpll_prev    <= gpio_in[cfg_dpll_pin];
            g_tx_pop       <= 1'b0;
            g_rx_push      <= 1'b0;
            g_rx_wdata     <= 8'd0;
            g_irq_set      <= 8'h00;
            g_irq_clr      <= 8'h00;
            g_cp_tx_init   <= 1'b0;
            g_cp_rx_init   <= 1'b0;
        end else begin
            g_tx_pop     <= 1'b0;
            g_rx_push    <= 1'b0;
            g_irq_set    <= 8'h00;
            g_irq_clr    <= 8'h00;
            g_cp_tx_init <= 1'b0;
            g_cp_rx_init <= 1'b0;
            g_dpll_prev  <= gpio_in[cfg_dpll_pin];

            if (coproc_rx_eof) g_rx_eof_latch <= 1'b1;

            if (cfg_clkdiv_we) begin
                g_clkdiv_int  <= cfg_clkdiv_int;
                g_clkdiv_frac <= cfg_clkdiv_frac;
                g_int_cnt     <= 16'd0;
                g_frac_acc    <= 8'd0;
            end else if (enable && (g_state != ST_HALTED)) begin
                if (g_dpll_edge) begin
                    g_int_cnt  <= g_dpll_half_reload;
                    g_frac_acc <= 8'd0;
                end else if (g_tick_en) begin
                    if (g_state == ST_EXECUTE && g_op == OP_MOV && g_mov_dest == MOV_DEST_CLKDIV) begin
                        g_int_cnt  <= (g_operand[5:0] <= 6'd1) ? 16'd0 : ({10'd0, g_operand[5:0]} - 16'd1);
                        g_frac_acc <= 8'd0;
                    end else begin
                        g_int_cnt  <= g_normal_reload;
                        g_frac_acc <= g_frac_sum[7:0];
                    end
                end else begin
                    g_int_cnt <= g_int_cnt - 16'd1;
                end
            end

            if (enable && g_tick_en) begin
                case (g_state)
                    ST_EXECUTE: begin
                        if (g_out_need_autopull) begin
                            if (!tx_fifo_empty) begin
                                g_osr     <= tx_fifo_rdata;
                                g_tx_pop  <= 1'b1;
                                g_osr_cnt <= 4'd0;
                            end
                        end else if (!g_stalled) begin
                            if (g_ss_en) g_side_set <= g_ss_val;
                            case (g_op)
                                OP_SET: begin
                                    g_gpio_out_q[3:0] <= (g_gpio_out_q[3:0] & ~g_operand[7:4]) |
                                                         (g_operand[3:0]    &  g_operand[7:4]);
                                end
                                OP_WAIT: begin
                                    if (g_operand[6] && g_operand[5]) g_irq_clr[g_pin0] <= 1'b1;
                                end
                                OP_OUT: begin
                                    if (!g_out_cp) begin
                                        if (g_out_od || g_od_mask[g_pin0]) begin
                                            g_od_mask[g_pin0]    <= 1'b1;
                                            g_gpio_out_q[g_pin0] <= 1'b0;
                                            g_gpio_oe_q[g_pin0]  <= ~g_out_b0;
                                        end else begin
                                            g_gpio_out_q[g_pin0] <= g_out_b0;
                                        end
                                        if (g_out_mode == SHIFT_2BIT || g_out_mode == SHIFT_4BIT) begin
                                            if (g_out_od || g_od_mask[g_pin1]) begin
                                                g_od_mask[g_pin1]    <= 1'b1;
                                                g_gpio_out_q[g_pin1] <= 1'b0;
                                                g_gpio_oe_q[g_pin1]  <= ~g_out_b1;
                                            end else begin
                                                g_gpio_out_q[g_pin1] <= g_out_b1;
                                            end
                                        end
                                        if (g_out_mode == SHIFT_4BIT) begin
                                            if (g_out_od || g_od_mask[g_pin2]) begin
                                                g_od_mask[g_pin2]    <= 1'b1;
                                                g_gpio_out_q[g_pin2] <= 1'b0;
                                                g_gpio_oe_q[g_pin2]  <= ~g_out_b2;
                                            end else begin
                                                g_gpio_out_q[g_pin2] <= g_out_b2;
                                            end
                                            if (g_out_od || g_od_mask[g_pin3]) begin
                                                g_od_mask[g_pin3]    <= 1'b1;
                                                g_gpio_out_q[g_pin3] <= 1'b0;
                                                g_gpio_oe_q[g_pin3]  <= ~g_out_b3;
                                            end else begin
                                                g_gpio_out_q[g_pin3] <= g_out_b3;
                                            end
                                        end
                                    end
                                    if (!g_cp_flush) begin
                                        if (g_autopull && (g_next_osr_cnt >= 4'd8)) begin
                                            if (!tx_fifo_empty) begin
                                                g_osr     <= tx_fifo_rdata;
                                                g_tx_pop  <= 1'b1;
                                                g_osr_cnt <= 4'd0;
                                            end else begin
                                                g_osr     <= g_osr_shifted;
                                                g_osr_cnt <= 4'd8;
                                            end
                                        end else begin
                                            g_osr     <= g_osr_shifted;
                                            g_osr_cnt <= (g_next_osr_cnt >= 4'd8) ? 4'd8 : g_next_osr_cnt;
                                        end
                                    end
                                end
                                OP_IN: begin
                                    if (!(g_in_cp && !coproc_rx_valid)) begin
                                        if ((g_in_mode == SHIFT_1BIT) && g_od_mask[g_pin0] &&
                                            !g_gpio_oe[g_pin0] && !g_in_b0) begin
                                            g_coll <= 1'b1;
                                        end
                                        if (g_autopush && (g_next_isr_cnt >= 4'd8)) begin
                                            g_rx_wdata <= g_isr_next;
                                            g_rx_push  <= 1'b1;
                                            g_isr      <= 8'd0;
                                            g_isr_cnt  <= 4'd0;
                                        end else begin
                                            g_isr     <= g_isr_next;
                                            g_isr_cnt <= (g_next_isr_cnt >= 4'd8) ? 4'd8 : g_next_isr_cnt;
                                        end
                                    end
                                end
                                OP_JMP: begin
                                    if (g_jmp_cond == JMP_X_NZ_DEC && g_reg_x != 6'd0)
                                        g_reg_x <= g_reg_x - 6'd1;
                                end
                                OP_PULL: begin
                                    if (g_operand[7]) begin
                                        g_osr     <= {1'b0, g_operand[6:0]};
                                        g_osr_cnt <= 4'd0;
                                    end else begin
                                        g_osr     <= tx_fifo_rdata;
                                        g_tx_pop  <= 1'b1;
                                        g_osr_cnt <= 4'd0;
                                    end
                                end
                                OP_PUSH: begin
                                    g_rx_wdata <= g_isr;
                                    g_rx_push  <= 1'b1;
                                    g_isr      <= 8'd0;
                                    g_isr_cnt  <= 4'd0;
                                end
                                OP_MOV: begin
                                    case (g_mov_dest)
                                        MOV_DEST_X:      g_reg_x         <= g_operand[5:0];
                                        MOV_DEST_PINDIR: g_gpio_oe_q[5:0] <= g_operand[5:0];
                                        MOV_DEST_CLKDIV: begin
                                            g_clkdiv_int  <= {10'd0, g_operand[5:0]};
                                            g_clkdiv_frac <= 8'd0;
                                        end
                                        MOV_DEST_SYS: begin
                                            case (g_sys_subop)
                                                SYS_IRQ_SET: g_irq_set[g_pin0] <= 1'b1;
                                                SYS_IRQ_CLR: g_irq_clr[g_pin0] <= 1'b1;
                                                SYS_JMP_CFG: begin
                                                    g_jmp_src <= g_operand[1:0];
                                                    if (g_operand[2]) begin
                                                        g_coll         <= 1'b0;
                                                        g_rx_eof_latch <= 1'b0;
                                                    end
                                                end
                                                SYS_COPROC_CFG: begin
                                                    if (!g_operand[2]) begin
                                                        g_cp_tx_init <= g_operand[0];
                                                        g_cp_rx_init <= g_operand[1];
                                                        if (g_operand[1]) g_rx_eof_latch <= 1'b0;
                                                    end else begin
                                                        g_autopull <= g_operand[0];
                                                        g_autopush <= g_operand[1];
                                                    end
                                                end
                                                SYS_JMP_PIN: begin
                                                    g_jmp_pin <= g_pin0;
                                                    g_jmp_src <= JSRC_GPIO_PIN;
                                                end
                                                SYS_PINDIR_HI: g_gpio_oe_q[7:6]  <= g_operand[1:0];
                                                SYS_OD_LOCK:   g_od_mask[g_pin0] <= 1'b1;
                                                default: ;
                                            endcase
                                        end
                                    endcase
                                end
                            endcase

                            if (g_is_halt) begin
                                g_state <= ST_HALTED;
                            end else begin
                                g_pc <= (g_op == OP_JMP && g_branch_taken) ? g_operand[5:0] : (g_pc + 6'd1);
                                if (g_delay > 3'd0) begin
                                    g_delay_cnt <= g_delay;
                                    g_state     <= ST_DELAY;
                                end
                            end
                        end
                    end
                    ST_DELAY: begin
                        if (g_delay_cnt == 3'd1) g_state <= ST_EXECUTE;
                        g_delay_cnt <= g_delay_cnt - 3'd1;
                    end
                    ST_HALTED: g_state <= ST_HALTED;
                    default:   g_state <= ST_EXECUTE;
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // Pillar 2 Assertions: Full Symbolic ISA Lockstep + Electrical Safety
    // -------------------------------------------------------------------------
    integer b;
    always @(posedge clk) begin
        // P2.1: Exact Golden ISA output contract across all 65,536 opcodes
        a_halted_eq:       assert (cpu_halted          == (g_state == ST_HALTED));
        a_pc_eq:           assert (pc_debug            == g_pc);
        a_osr_empty_eq:    assert (osr_empty           == (g_osr_cnt >= 4'd8));
        a_osr_cnt_bound:   assert (g_osr_cnt           <= 4'd8);
        a_gpio_out_eq:     assert (gpio_out            == g_gpio_out);
        a_gpio_oe_eq:      assert (gpio_oe             == g_gpio_oe);
        a_side_set_eq:     assert (side_set_pin        == g_side_set);
        a_collision_eq:    assert (collision_flag      == g_coll);
        a_tx_pop_eq:       assert (tx_fifo_pop         == g_tx_pop);
        a_rx_push_eq:      assert (rx_fifo_push        == g_rx_push);
        a_rx_wdata_eq:     assert (rx_fifo_wdata       == g_rx_wdata);
        a_irq_set_eq:      assert (irq_set_pulse       == g_irq_set);
        a_irq_clr_eq:      assert (irq_clr_pulse       == g_irq_clr);
        a_cp_tx_init_eq:   assert (coproc_tx_init      == g_cp_tx_init);
        a_cp_rx_init_eq:   assert (coproc_rx_init      == g_cp_rx_init);
        a_cp_tx_valid_eq:  assert (coproc_tx_valid     == g_cp_tx_valid);
        a_cp_tx_crc_eq:    assert (coproc_tx_crc_en    == g_cp_tx_crc);
        a_cp_tx_flush_eq:  assert (coproc_tx_crc_flush == g_cp_tx_flush);
        a_cp_rx_crc_eq:    assert (coproc_rx_crc_en    == g_cp_rx_crc);
        if (coproc_tx_valid) begin
            a_cp_tx_bit_eq: assert (coproc_tx_bit == g_out_b0);
        end

        // P2.2: Hardware Open-Drain Electrical Safety Interlock (never drive high!)
        for (b = 0; b < 8; b = b + 1) begin
            if (g_od_mask[b]) begin
                a_od_no_drive_hi: assert (!(gpio_oe[b] && gpio_out[b]));
                a_od_out_zero:    assert (gpio_out[b] == 1'b0);
            end
        end

        // P2.3: Monotonic Open-Drain Lock persistence & FIFO handshake safety
        if (f_past_valid && rst_n && $past(rst_n) && !$past(cpu_reset)) begin
            a_od_monotonic: assert ((g_od_mask & $past(g_od_mask)) == $past(g_od_mask));
            if ($past(tx_fifo_empty)) begin
                a_no_pop_empty: assert (!tx_fifo_pop);
            end
            if ($past(rx_fifo_full)) begin
                a_no_push_full: assert (!rx_fifo_push);
            end
            // Sticky HALT freeze
            if ($past(cpu_halted)) begin
                a_halt_sticky:   assert (cpu_halted);
                a_halt_pc_hold:  assert (pc_debug == $past(pc_debug));
                a_halt_out_hold: assert (gpio_out == $past(gpio_out));
                a_halt_oe_hold:  assert (gpio_oe  == $past(gpio_oe));
                a_halt_no_pop:   assert (!tx_fifo_pop);
                a_halt_no_push:  assert (!rx_fifo_push);
            end
        end

        // P2.4: Non-vacuity cover witnesses for key architectural paths
        c_od_lock_active:    cover (rst_n && (g_od_mask != 8'h00) && ((gpio_oe & g_od_mask) != 8'h00));
        c_osr_empty_reached: cover (rst_n && osr_empty);
        c_tx_done_branch:    cover (rst_n && g_exec_active && (g_op == OP_JMP) &&
                                    (g_jmp_src == JSRC_TX_DONE) && (g_jmp_cond == JMP_COND_HIGH) &&
                                    coproc_rx_crc_match);
        c_collision_detect:  cover (rst_n && collision_flag);
        c_coproc_stream:     cover (rst_n && coproc_tx_valid && coproc_tx_crc_en);
        c_halt_entered:      cover (rst_n && cpu_halted);
        c_delay_active:      cover (rst_n && (g_state == ST_DELAY));
    end

endmodule
`default_nettype wire
