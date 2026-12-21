`default_nettype none

// Physical SRAM Macro Pin-Level Spy Stub for Unbounded Spatial Isolation Proof
module RM_IHPSG13_1P_1024x32_c2_bm_bist (
    input  wire        A_CLK,
    input  wire        A_MEN,
    input  wire        A_WEN,
    input  wire        A_REN,
    input  wire [9:0]  A_ADDR,
    input  wire [31:0] A_DIN,
    input  wire        A_DLY,
    output wire [31:0] A_DOUT,
    input  wire [31:0] A_BM,
    input  wire        A_BIST_CLK,
    input  wire        A_BIST_EN,
    input  wire        A_BIST_MEN,
    input  wire        A_BIST_WEN,
    input  wire        A_BIST_REN,
    input  wire [9:0]  A_BIST_ADDR,
    input  wire [31:0] A_BIST_DIN,
    input  wire [31:0] A_BIST_BM
);
    (* anyseq *) reg [31:0] f_dout;
    assign A_DOUT = f_dout;

    always @(posedge A_CLK) begin
        // P4.7: Physical SRAM Electrical & BIST Safety
        a_sram_no_rw_conflict: assert (!(A_REN && A_WEN));
        a_sram_men_exact:      assert (A_MEN == (A_REN || A_WEN));
        a_sram_bist_tied_off:  assert (!A_BIST_EN && !A_BIST_MEN && !A_BIST_WEN && !A_BIST_REN);

        // P4.8: Strict 2 KB Spatial Memory Isolation (Host SPI & RLE idle in fv_dma_iso)
        //   TX Packet DMA reads  -> strictly Lower 2 KB (Words   0..511, 0x000..0x7FF)
        //   RX Ring   DMA writes -> strictly Upper 2 KB (Words 512..1023, 0x800..0xFFF)
        if (A_REN) begin
            a_tx_dma_lower_2kb_only: assert (A_ADDR[9] == 1'b0);
        end
        if (A_WEN) begin
            a_rx_dma_upper_2kb_only: assert (A_ADDR[9] == 1'b1);
            a_rx_dma_single_byte_bm: assert (
                (A_BM == 32'h0000_00FF) ||
                (A_BM == 32'h0000_FF00) ||
                (A_BM == 32'h00FF_0000) ||
                (A_BM == 32'hFF00_0000)
            );
        end

        // Non-vacuity cover witnesses across both 2 KB partitions
        c_sram_tx_read_low:      cover (A_MEN && A_REN && (A_ADDR[9] == 1'b0));
        c_sram_tx_read_boundary: cover (A_MEN && A_REN && (A_ADDR == 10'h1FF));
        c_sram_rx_write_high:    cover (A_MEN && A_WEN && (A_ADDR[9] == 1'b1));
        c_sram_rx_byte_lane3:    cover (A_MEN && A_WEN && (A_ADDR[9] == 1'b1) && (A_BM == 32'hFF00_0000));
    end
endmodule

`default_nettype wire
