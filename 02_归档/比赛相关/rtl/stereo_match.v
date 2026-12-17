//=============================================================================
// stereo_match.v -- Census + Hamming + winner takes all (no aggregation yet)
//-----------------------------------------------------------------------------
//  Both images stream in the same order (row by row, column by column), seven
//  rows of the current column per clock.  Every valid pixel produces the Census
//  descriptor of the pixel three columns back; the right descriptor goes into a
//  DMAX deep history, so disparity d lines up with history entry d.
//
//  For each left pixel the Hamming distance to all DMAX right descriptors is
//  computed in parallel, the minimum wins, and the result is pushed out with
//  one pixel of latency (plus the fixed window delay).
//
//  No cost aggregation yet: raw Census + WTA is enough to prove the chain and
//  is already usable on textured scenes.  Aggregation (box or 4 path SGM) is the
//  next step and only changes the cost stage.
//=============================================================================
module stereo_match #(
    parameter integer DMAX = 16,
    parameter integer DW   = 6           // disparity width (log2 DMAX)
)(
    input  wire          clk,
    input  wire          rst,
    input  wire          valid,          // one pixel per clock
    input  wire [55:0]   win_l,          // 7 rows x 8 bit, current column
    input  wire [55:0]   win_r,
    // results: (u-3, v) of the left image
    output reg  [DW-1:0] disp,
    output reg  [11:0]   cost,           // Hamming distance of the winner
    output reg           out_valid
);
    // ---- Census on both images --------------------------------------
    wire [47:0] ldesc, rdesc;
    wire        lvalid, rvalid;

    census7 u_cl (
        .clk(clk), .rst(rst), .valid(valid), .win_in(win_l),
        .desc(ldesc), .out_valid(lvalid));

    census7 u_cr (
        .clk(clk), .rst(rst), .valid(valid), .win_in(win_r),
        .desc(rdesc), .out_valid(rvalid));

    // ---- right descriptor history ------------------------------------
    reg [47:0] rh [0:DMAX-1];
    integer i;

    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < DMAX; i = i + 1)
                rh[i] <= 48'd0;
        end else if (valid) begin
            for (i = DMAX-1; i > 0; i = i - 1)
                rh[i] <= rh[i-1];
            rh[0] <= rdesc;
        end
    end

    // ---- comparison window -------------------------------------------
    // rh[] is one pixel behind (it is shifted when the descriptor appears), so
    // disparity 0 must use the live descriptor and disparity k the history k-1.
    wire [47:0] rwin [0:DMAX-1];
    genvar g;
    generate
        for (g = 0; g < DMAX; g = g + 1) begin : hist_win
            if (g == 0) assign rwin[g] = rdesc;
            else        assign rwin[g] = rh[g-1];
        end
    endgenerate

    // ---- population count --------------------------------------------
    // balanced tree: 8 groups of 6 bits (3 bit sums) -> 4 -> 5 -> 6 bits
    function [5:0] pop48;
        input [47:0] v;
        reg [2:0] g0, g1, g2, g3, g4, g5, g6, g7;
        reg [3:0] h0, h1, h2, h3;
        reg [4:0] j0, j1;
        begin
            g0 = v[0] + v[1] + v[2] + v[3] + v[4] + v[5];
            g1 = v[6] + v[7] + v[8] + v[9] + v[10] + v[11];
            g2 = v[12] + v[13] + v[14] + v[15] + v[16] + v[17];
            g3 = v[18] + v[19] + v[20] + v[21] + v[22] + v[23];
            g4 = v[24] + v[25] + v[26] + v[27] + v[28] + v[29];
            g5 = v[30] + v[31] + v[32] + v[33] + v[34] + v[35];
            g6 = v[36] + v[37] + v[38] + v[39] + v[40] + v[41];
            g7 = v[42] + v[43] + v[44] + v[45] + v[46] + v[47];
            h0 = g0 + g1;
            h1 = g2 + g3;
            h2 = g4 + g5;
            h3 = g6 + g7;
            j0 = h0 + h1;
            j1 = h2 + h3;
            pop48 = j0 + j1;
        end
    endfunction

    // ---- stage 1: costs (registered) ---------------------------------
    // The 16 Hamming distances are computed in one cycle and stored, so the
    // winner-takes-all tree gets its own cycle (this was the 125 MHz critical
    // path before: popcount + 16 way minimum in the same cycle).
    reg [5:0]  c_q [0:DMAX-1];
    reg        lvalid_q;
    integer d;

    always @(posedge clk) begin
        if (rst) begin
            lvalid_q <= 1'b0;
            for (d = 0; d < DMAX; d = d + 1)
                c_q[d] <= 6'd0;
        end else begin
            lvalid_q <= lvalid;
            if (lvalid)
                for (d = 0; d < DMAX; d = d + 1)
                    c_q[d] <= pop48(ldesc ^ rwin[d]);
        end
    end

    // ---- stage 2a: minimum of each group of four (balanced tree) -----
    function [DW+5:0] m2;
        input [DW+5:0] a;
        input [DW+5:0] b;
        begin
            m2 = (b[DW+5:0] < a[DW+5:0]) ? b : a;   // {cost[5:0], index[DW-1:0]}
        end
    endfunction

    localparam [DW-1:0] I0  = 0,  I1  = 1,  I2  = 2,  I3  = 3,
                        I4  = 4,  I5  = 5,  I6  = 6,  I7  = 7,
                        I8  = 8,  I9  = 9,  I10 = 10, I11 = 11,
                        I12 = 12, I13 = 13, I14 = 14, I15 = 15;

    wire [DW+5:0] p0 = m2({c_q[0],  I0 }, {c_q[1],  I1 });
    wire [DW+5:0] p1 = m2({c_q[2],  I2 }, {c_q[3],  I3 });
    wire [DW+5:0] p2 = m2({c_q[4],  I4 }, {c_q[5],  I5 });
    wire [DW+5:0] p3 = m2({c_q[6],  I6 }, {c_q[7],  I7 });
    wire [DW+5:0] p4 = m2({c_q[8],  I8 }, {c_q[9],  I9 });
    wire [DW+5:0] p5 = m2({c_q[10], I10}, {c_q[11], I11});
    wire [DW+5:0] p6 = m2({c_q[12], I12}, {c_q[13], I13});
    wire [DW+5:0] p7 = m2({c_q[14], I14}, {c_q[15], I15});

    wire [DW+5:0] g0 = m2(p0, p1);
    wire [DW+5:0] g1 = m2(p2, p3);
    wire [DW+5:0] g2 = m2(p4, p5);
    wire [DW+5:0] g3 = m2(p6, p7);

    reg [DW+5:0] g0_q, g1_q, g2_q, g3_q;
    reg          gv;

    always @(posedge clk) begin
        if (rst) begin
            g0_q <= {(DW+6){1'b0}};
            g1_q <= {(DW+6){1'b0}};
            g2_q <= {(DW+6){1'b0}};
            g3_q <= {(DW+6){1'b0}};
            gv   <= 1'b0;
        end else begin
            gv <= lvalid_q;
            if (lvalid_q) begin
                g0_q <= g0;
                g1_q <= g1;
                g2_q <= g2;
                g3_q <= g3;
            end
        end
    end

    // ---- stage 2b: final 4 way minimum -------------------------------
    wire [DW+5:0] h0 = m2(g0_q, g1_q);
    wire [DW+5:0] h1 = m2(g2_q, g3_q);
    wire [DW+5:0] best = m2(h0, h1);

    always @(posedge clk) begin
        if (rst) begin
            disp      <= {DW{1'b0}};
            cost      <= 12'd0;
            out_valid <= 1'b0;
        end else begin
            out_valid <= gv;
            if (gv) begin
                disp <= best[DW-1:0];
                cost <= {6'd0, best[DW+5:DW]};
            end
        end
    end
endmodule
