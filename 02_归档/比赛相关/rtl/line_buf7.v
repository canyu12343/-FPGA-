//=============================================================================
// line_buf7.v -- seven row buffers for the stereo matcher
//-----------------------------------------------------------------------------
//  Seven single row RAMs (W bytes each).  The row fetch engine writes one row at
//  a time into the buffer selected by row_sel; the matcher reads the same
//  column of all seven rows in one cycle (that is the vertical part of a 7x7
//  Census window).  A separate read port lets the CPU inspect any byte, which
//  is how the frame grab path is verified without a camera.
//
//  All ports are in the DDR3 core clock domain.
//=============================================================================
module line_buf7 #(
    parameter integer W  = 1024,
    parameter integer AW = 10
)(
    input  wire          clk,
    input  wire          rst,
    // write port (row fetch)
    input  wire          we,
    input  wire [2:0]    wrow,
    input  wire [AW-1:0] wcol,
    input  wire [7:0]    wdata,
    // CPU read port
    input  wire [2:0]    rrow,
    input  wire [AW-1:0] rcol,
    output reg  [7:0]    rdata,
    // sliding window: same column of rows 0..6, rotated so that slot rot is
    // the top row (the matcher uses rotating slots = row % 7)
    input  wire [AW-1:0] wincol,
    input  wire [2:0]    rot,
    output reg  [55:0]   window
);
    reg [7:0] r0 [0:W-1];
    reg [7:0] r1 [0:W-1];
    reg [7:0] r2 [0:W-1];
    reg [7:0] r3 [0:W-1];
    reg [7:0] r4 [0:W-1];
    reg [7:0] r5 [0:W-1];
    reg [7:0] r6 [0:W-1];

    // ---- write ------------------------------------------------------
    always @(posedge clk) begin
        if (we) begin
            case (wrow)
              3'd0: r0[wcol] <= wdata;
              3'd1: r1[wcol] <= wdata;
              3'd2: r2[wcol] <= wdata;
              3'd3: r3[wcol] <= wdata;
              3'd4: r4[wcol] <= wdata;
              3'd5: r5[wcol] <= wdata;
              default: r6[wcol] <= wdata;
            endcase
        end
    end

    // ---- CPU read port (registered) ---------------------------------
    always @(posedge clk) begin
        case (rrow)
          3'd0: rdata <= r0[rcol];
          3'd1: rdata <= r1[rcol];
          3'd2: rdata <= r2[rcol];
          3'd3: rdata <= r3[rcol];
          3'd4: rdata <= r4[rcol];
          3'd5: rdata <= r5[rcol];
          default: rdata <= r6[rcol];
        endcase
    end

    // ---- window output (combinational read of the same column) ------
    // rot = index of the logical top row; rows are slot (rot+k) % 7.
    always @(posedge clk) begin
        case (rot)
          3'd0: window = {r6[wincol], r5[wincol], r4[wincol], r3[wincol],
                          r2[wincol], r1[wincol], r0[wincol]};
          3'd1: window = {r0[wincol], r6[wincol], r5[wincol], r4[wincol],
                          r3[wincol], r2[wincol], r1[wincol]};
          3'd2: window = {r1[wincol], r0[wincol], r6[wincol], r5[wincol],
                          r4[wincol], r3[wincol], r2[wincol]};
          3'd3: window = {r2[wincol], r1[wincol], r0[wincol], r6[wincol],
                          r5[wincol], r4[wincol], r3[wincol]};
          3'd4: window = {r3[wincol], r2[wincol], r1[wincol], r0[wincol],
                          r6[wincol], r5[wincol], r4[wincol]};
          3'd5: window = {r4[wincol], r3[wincol], r2[wincol], r1[wincol],
                          r0[wincol], r6[wincol], r5[wincol]};
          3'd6: window = {r5[wincol], r4[wincol], r3[wincol], r2[wincol],
                          r1[wincol], r0[wincol], r6[wincol]};
          default: window = 56'd0;
        endcase
    end

endmodule
