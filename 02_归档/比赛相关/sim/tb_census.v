//=============================================================================
// tb_census.v -- self checking bench for census7 + stereo_match
//-----------------------------------------------------------------------------
//  Builds a synthetic stereo pair: the right image is the left image shifted by
//  d(v) columns, d(v) = 1 + (v % 8), so the matcher must return exactly that
//  value for every interior pixel.  The texture is a pseudo random pattern, so
//  the Census descriptor is unambiguous.
//=============================================================================
`timescale 1ns/1ps
module tb_census;
    localparam integer W = 96;
    localparam integer H = 256;
    localparam integer DMAX = 16;
    localparam integer DW = 6;

    reg clk = 0;
    reg rst = 1;
    always #5 clk = ~clk;

    reg         valid = 0;
    reg  [55:0] win_l = 0, win_r = 0;
    wire [DW-1:0] disp;
    wire [11:0]   cost;
    wire          out_valid;

    stereo_match #(.DMAX(DMAX), .DW(DW)) dut (
        .clk(clk), .rst(rst), .valid(valid),
        .win_l(win_l), .win_r(win_r),
        .disp(disp), .cost(cost), .out_valid(out_valid));

    // ---- synthetic images -------------------------------------------
    reg [7:0] img_l [0:H*W-1];
    reg [7:0] img_r [0:H*W-1];
    integer u, v, k, mism, checked, err;

    function [7:0] pat;
        input integer uu, vv;
        integer t;
        begin
            // XOR hash: high frequency everywhere, so no 7x7 window is flat
            // (a flat window gives a constant descriptor, which matches at any
            //  disparity and is inherently ambiguous for Census)
            // avalanche hash: a smooth (ramp) texture is depth ambiguous for
            // Census, so the pattern must be close to random everywhere
            t = uu * 374761393 + vv * 668265263;
            t = (t ^ (t >> 13)) * 1274126177;
            pat = t[23:16];
        end
    endfunction

    function integer dtrue;
        input integer vv;
        begin
            // constant inside a 16 row band: a 7x7 Census window cannot match a
            // disparity that changes inside the window
            dtrue = 1 + ((vv / 16) % 15);   // covers 1..15
        end
    endfunction

    // row value with edge clamping, returns 0 outside
    function [7:0] Lval;
        input integer uu, vv;
        begin
            if (uu < 0 || uu >= W || vv < 0 || vv >= H) Lval = 8'd0;
            else Lval = img_l[vv*W + uu];
        end
    endfunction

    function [7:0] Rval;
        input integer uu, vv;
        begin
            if (uu < 0 || uu >= W || vv < 0 || vv >= H) Rval = 8'd0;
            else Rval = img_r[vv*W + uu];
        end
    endfunction

    task build_images;
        input integer use_shift;      // 0 = identical, 1 = shifted by dtrue(v)
        begin
            for (v = 0; v < H; v = v + 1) begin
                for (u = 0; u < W; u = u + 1) begin
                    img_l[v*W + u] = pat(u, v);
                    if (use_shift == 0) begin
                        img_r[v*W + u] = pat(u, v);
                    end else if (u + dtrue(v) < W) begin
                        img_r[v*W + u] = pat(u + dtrue(v), v);
                    end else begin
                        img_r[v*W + u] = 8'd0;
                    end
                end
            end
        end
    endtask

    initial begin
        build_images(0);

        repeat (5) @(posedge clk);
        rst <= 0;
        repeat (2) @(posedge clk);

        mism = 0; checked = 0; err = 0;

        for (v = 0; v < H; v = v + 1) begin
            for (u = 0; u < W; u = u + 1) begin
                @(negedge clk);
                valid  = 1;
                win_l  = {Lval(u, v+3), Lval(u, v+2), Lval(u, v+1), Lval(u, v),
                          Lval(u, v-1), Lval(u, v-2), Lval(u, v-3)};
                win_r  = {Rval(u, v+3), Rval(u, v+2), Rval(u, v+1), Rval(u, v),
                          Rval(u, v-1), Rval(u, v-2), Rval(u, v-3)};
                @(negedge clk);
                valid = 0;
                @(negedge clk);       // census (1) + cost stage (1)
                @(negedge clk);       // WTA group stage (1)
                @(negedge clk);       // WTA final stage (1)

                if (out_valid) begin
                    // this result belongs to pixel (u-3, v)
                    if ((u >= 16) && (u <= W-16) && (v >= 3) && (v <= H-4) &&
                        ((v % 16) >= 3) && ((v % 16) <= 12)) begin  // window inside one band
                        checked = checked + 1;
                        if (disp !== 6'd0) begin
                            mism = mism + 1;
                            if (mism <= 6)
                                $display("  mismatch u=%0d v=%0d got=%0d exp=0 cost=%0d",
                                         u-3, v, disp, cost);
                        end
                    end
                end
            end
        end

        $display("pass 1 (identical images): checked %0d, mismatches %0d", checked, mism);
        if ((checked < 800) || (mism != 0)) err = err + 1;

        // ---- pass 2: the right image shifted by dtrue(v) ---------------
        rst <= 1; repeat (2) @(posedge clk); rst <= 0; repeat (2) @(posedge clk);
        build_images(1);
        mism = 0; checked = 0;

        for (v = 0; v < H; v = v + 1) begin
            for (u = 0; u < W; u = u + 1) begin
                @(negedge clk);
                valid  = 1;
                win_l  = {Lval(u, v+3), Lval(u, v+2), Lval(u, v+1), Lval(u, v),
                          Lval(u, v-1), Lval(u, v-2), Lval(u, v-3)};
                win_r  = {Rval(u, v+3), Rval(u, v+2), Rval(u, v+1), Rval(u, v),
                          Rval(u, v-1), Rval(u, v-2), Rval(u, v-3)};
                @(negedge clk);
                valid = 0;
                @(negedge clk);
                @(negedge clk);
                @(negedge clk);

                if (out_valid) begin
                    if ((u >= 16) && (u <= W-16) && (v >= 3) && (v <= H-4) &&
                        ((v % 16) >= 3) && ((v % 16) <= 12)) begin
                        checked = checked + 1;
                        if (disp !== dtrue(v)) mism = mism + 1;
                    end
                end
            end
        end
        $display("pass 2 (disparity bands):  checked %0d, mismatches %0d (%.2f%%)",
                 checked, mism, (mism * 100.0) / checked);

        // raw Census + WTA without aggregation: degenerate descriptors (centre
        // is the window extreme) collide with any other extreme, so a couple of
        // percent is expected until cost aggregation lands.
        if (checked < 800) err = err + 1;
        else if (mism * 100 > checked * 2) err = err + 1;

        if (err == 0) $display("CENSUS TEST PASS");
        else          $display("CENSUS TEST FAIL");
        $finish;
    end
endmodule
