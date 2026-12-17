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

    localparam integer NG = DMAX / 4;

    wire [DW+5:0] g_w [0:NG-1];
    generate
        for (g = 0; g < NG; g = g + 1) begin : wta_g
            localparam [31:0] B0 = 4*g + 0, B1 = 4*g + 1,
                              B2 = 4*g + 2, B3 = 4*g + 3;
            wire [DW+5:0] p0 = m2({c_q[4*g + 0], B0[DW-1:0]}, {c_q[4*g + 1], B1[DW-1:0]});
            wire [DW+5:0] p1 = m2({c_q[4*g + 2], B2[DW-1:0]}, {c_q[4*g + 3], B3[DW-1:0]});
            assign g_w[g] = m2(p0, p1);
        end
    endgenerate

    reg [DW+5:0] g_q [0:NG-1];
    reg          gv;
    integer k;

    always @(posedge clk) begin
        if (rst) begin
            for (k = 0; k < NG; k = k + 1)
                g_q[k] <= {(DW+6){1'b0}};
            gv <= 1'b0;
        end else begin
            gv <= lvalid_q;
            if (lvalid_q)
                for (k = 0; k < NG; k = k + 1)
                    g_q[k] <= g_w[k];
        end
    end

    generate
        if (DMAX <= 16) begin : wta_16
            // ---- stage 2b: final 4 way minimum -----------------------
            wire [DW+5:0] h0 = m2(g_q[0], g_q[1]);
            wire [DW+5:0] h1 = m2(g_q[2], g_q[3]);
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
        end else begin : wta_32
            // ---- stage 2b: 8 -> 2 (4 way minimum per group) ----------
            wire [DW+5:0] h0 = m2(m2(g_q[0], g_q[1]), m2(g_q[2], g_q[3]));
            wire [DW+5:0] h1 = m2(m2(g_q[4], g_q[5]), m2(g_q[6], g_q[7]));
            reg [DW+5:0] h0_q, h1_q;
            reg          hv;

            always @(posedge clk) begin
                if (rst) begin
                    h0_q <= {(DW+6){1'b0}};
                    h1_q <= {(DW+6){1'b0}};
                    hv   <= 1'b0;
                end else begin
                    hv <= gv;
                    if (gv) begin
                        h0_q <= h0;
                        h1_q <= h1;
                    end
                end
            end

            // ---- stage 2c: final 2 way minimum -----------------------
            wire [DW+5:0] best = m2(h0_q, h1_q);

            always @(posedge clk) begin
                if (rst) begin
                    disp      <= {DW{1'b0}};
                    cost      <= 12'd0;
                    out_valid <= 1'b0;
                end else begin
                    out_valid <= hv;
                    if (hv) begin
                        disp <= best[DW-1:0];
                        cost <= {6'd0, best[DW+5:DW]};
                    end
                end
            end
        end
    endgenerate
endmodule
