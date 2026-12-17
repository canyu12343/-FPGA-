//=============================================================================
// dvp_cam_model.v -- behavioural OV5640 DVP source for the testbench only
//-----------------------------------------------------------------------------
//  Generates PCLK (= clk/2), VSYNC (high during the vertical blanking, so the
//  rising edge marks the frame boundary), HREF (high during the active pixels)
//  and a deterministic byte pattern, for a small WxH frame.
//  Timing follows the same convention as the vendor dual camera demo:
//  VSYNC rising edge -> frame start, one byte per PCLK while HREF is high.
//=============================================================================
module dvp_cam_model #(
    parameter integer W       = 64,
    parameter integer H       = 32,
    parameter integer HBLANK  = 8,
    parameter integer VBLANK  = 4,
    parameter [7:0]   SEED    = 8'h00
)(
    input  wire       clk,        // system clock, drives PCLK = clk/2
    input  wire       rst,
    output reg        pclk,
    output reg        vsync,
    output reg        href,
    output reg  [7:0] data
);
    localparam integer PW   = 2 * W;        // bytes per line (RGB565)
    localparam integer LTOT = PW + HBLANK;  // pclk per line
    localparam integer FTOT = H + VBLANK;   // lines per frame

    reg [15:0] x;      // pixel position inside the line
    reg [15:0] y;      // line position inside the frame

    always @(posedge clk) begin
        if (rst) begin
            pclk  <= 1'b0;
            x     <= 16'd0;
            y     <= 16'd0;
            vsync <= 1'b0;
            href  <= 1'b0;
            data  <= 8'd0;
        end else begin
            pclk <= ~pclk;
            if (pclk) begin              // falling edge of PCLK: update the bus
                if (x == LTOT - 1) begin
                    x <= 16'd0;
                    y <= (y == FTOT - 1) ? 16'd0 : y + 16'd1;
                end else begin
                    x <= x + 16'd1;
                end
                vsync <= (y >= H);
                href  <= (y <  H) && (x < PW);
                // two identical bytes per pixel: byte0 == byte1 so that the
                // receiver's (byte0+byte1)>>1 recovers the pattern
                data  <= (x[7:1] ^ y[7:0]) + SEED;
            end
        end
    end

endmodule
