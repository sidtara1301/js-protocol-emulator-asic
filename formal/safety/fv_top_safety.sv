`default_nettype none

module fv_top_safety (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire [7:0] ui_in,
    input  wire [7:0] uio_in
);

    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    tt_um_protocol_emulator dut (
        .ui_in   (ui_in),
        .uo_out  (uo_out),
        .uio_in  (uio_in),
        .uio_out (uio_out),
        .uio_oe  (uio_oe),
        .ena     (ena),
        .clk     (clk),
        .rst_n   (rst_n)
    );

    reg f_past_valid = 1'b0;
    always @(posedge clk) begin
        f_past_valid <= 1'b1;
    end

    // -------------------------------------------------------------------------
    // Pillar 1A: Silicon Power-On Hygiene & Tiny Tapeout Pad Isolation
    //   No initial constraint on DUT flip-flops or SRAM blackbox outputs:
    //   proves properties hold from arbitrary silicon power-up states.
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        // P1.1: Immediate active-low reset quiescence (even from arbitrary power-on state)
        if (!rst_n) begin
            a_rst_uio_oe_zero:  assert (uio_oe  == 8'h00);
            a_rst_uio_out_zero: assert (uio_out == 8'h00);
            a_rst_uo_out_zero:  assert (uo_out  == 8'h00);
        end

        // P1.2: Zero glitch on the first cycle after reset de-assertion
        if (f_past_valid && !$past(rst_n)) begin
            a_post_rst_uio_oe_zero:  assert (uio_oe  == 8'h00);
            a_post_rst_uio_out_zero: assert (uio_out == 8'h00);
            a_post_rst_uo_out_zero:  assert (uo_out  == 8'h00);
        end

        // P1.3: Tiny Tapeout deselect quiescence (1-cycle registered ena_q clamp)
        if (f_past_valid && !$past(ena)) begin
            a_desel_uio_oe_zero:  assert (uio_oe  == 8'h00);
            a_desel_uio_out_zero: assert (uio_out == 8'h00);
            a_desel_uo_out_zero:  assert (uo_out  == 8'h00);
        end

        // Non-vacuity reachability witnesses (verified by `cover` task)
        c_in_reset:        cover (!rst_n && (uio_oe == 8'h00) && (uo_out == 8'h00));
        c_reset_release:   cover (f_past_valid && rst_n && !$past(rst_n) && (uio_oe == 8'h00));
        c_tile_active:     cover (f_past_valid && rst_n && $past(rst_n) && $past(ena) && ena);
        c_deselect_clamp:  cover (f_past_valid && rst_n && $past(rst_n) && !$past(ena) && (uio_oe == 8'h00) && (uo_out == 8'h00));
    end

endmodule
`default_nettype wire
