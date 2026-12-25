//=============================================================================
// sdp_bram_19200x8.v -- Dual-clock Simple Dual-Port BRAM (19,200 x 8-bit)
// 100% pure Verilog-2001 synchronous BRAM template for Pango PDS DRM36K
//=============================================================================
module sdp_bram_19200x8 (
    input  wire        wr_clk,
    input  wire        wr_en,
    input  wire [14:0] wr_addr,
    input  wire [7:0]  wr_din,
    input  wire        rd_clk,
    input  wire [14:0] rd_addr,
    output reg  [7:0]  rd_dout
);
    (* syn_ramstyle = "block_ram" *) reg [7:0] mem [0:19199];

    always @(posedge wr_clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_din;
    end

    always @(posedge rd_clk) begin
        rd_dout <= mem[rd_addr];
    end
endmodule
