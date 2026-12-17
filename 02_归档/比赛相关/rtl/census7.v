//=============================================================================
// census7.v -- 7x7 Census transform
//-----------------------------------------------------------------------------
//  Streams one column of seven rows per clock.  Internally each row keeps a
//  7 tap shift register, so the descriptor that comes out belongs to the pixel
//  three columns and (implicitly) three rows back: the centre of the window is
//  sr[3][3] *before* the current shift.
//
//  Bit k of the 48 bit descriptor is 1 when neighbour k is darker than the
//  centre, exactly like the usual Census definition (order of the neighbours is
//  irrelevant as long as left and right use the same mapping).
//=============================================================================
module census7 (
    input  wire        clk,
    input  wire        rst,
    input  wire        valid,
    input  wire [55:0] win_in,      // 7 rows x 8 bit, row 0 = top row
    output reg  [47:0] desc,
    output reg         out_valid
);
    reg [7:0] sr [0:6][0:6];        // [row][tap], tap 0 = newest column
    reg [7:0] centre;
    integer r, c, k;

    always @(posedge clk) begin
        if (rst) begin
            desc      <= 48'd0;
            out_valid <= 1'b0;
            for (r = 0; r < 7; r = r + 1)
                for (c = 0; c < 7; c = c + 1)
                    sr[r][c] <= 8'd0;
        end else begin
            out_valid <= valid;
            if (valid) begin
                for (r = 0; r < 7; r = r + 1) begin
                    for (c = 6; c > 0; c = c - 1)
                        sr[r][c] <= sr[r][c - 1];
                    sr[r][0] <= win_in[8*r +: 8];
                end

                centre = sr[3][3];
                k = 0;
                for (r = 0; r < 7; r = r + 1) begin
                    for (c = 0; c < 7; c = c + 1) begin
                        if (!((r == 3) && (c == 3))) begin
                            desc[k] <= (sr[r][c] < centre);
                            k = k + 1;
                        end
                    end
                end
            end
        end
    end

endmodule
