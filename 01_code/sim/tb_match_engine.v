//=============================================================================
// tb_match_engine.v -- standalone bench for match_engine
//-----------------------------------------------------------------------------
//  Fake DDR3 read responder + a generated stereo pair (left = texture,
//  right = left shifted by 5 columns).  f3_ready is tied high and the disparity
//  beats are collected into a small array, then the interior pixels are checked
//  against 5.
//=============================================================================
`timescale 1ns/1ps
module tb_match_engine;
    localparam integer W  = 64;
    localparam integer H  = 32;
    localparam integer SH = 5;

    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg         go_tog = 0;
    wire        busy, done_tog;
    wire        ln_req;
    wire [27:0] ln_addr;
    reg         ln_ack = 0;
    reg  [255:0] ln_data = 0;
    reg         ln_valid = 0;
    wire        f3_valid;
    wire [271:0] f3_data;
    reg         f3_ready = 1;

    match_engine dut (
        .clk(clk), .rst(rst),
        .go_tog(go_tog), .img_w(W[9:0]), .img_h(H[9:0]),
        .left_base(28'h000000), .right_base(28'h200000), .disp_base(28'h400000),
        .busy(busy), .done_tog(done_tog),
        .ln_req(ln_req), .ln_addr(ln_addr), .ln_ack(ln_ack),
        .ln_data(ln_data), .ln_valid(ln_valid),
        .f3_valid(f3_valid), .f3_data(f3_data), .f3_ready(f3_ready),
        .f3_busy(1'b0));

    // ---- texture (same hash as the other benches) --------------------
    function [7:0] pat;
        input integer uu, vv;
        integer t;
        begin
            t = uu * 374761393 + vv * 668265263;
            t = (t ^ (t >> 13)) * 1274126177;
            pat = t[23:16];
        end
    endfunction

    function [7:0] img;
        input [27:0] a;
        integer x, y, base;
        begin
            base = a[21];
            x = a[5:0];
            y = a[11:6];
            if (base != 0)                    // right image: shifted by SH
                img = pat(x + SH, y);
            else
                img = pat(x, y);
        end
    endfunction

    // ---- fake DDR3 read responder ------------------------------------
    reg        pend = 0;
    reg [27:0] addr_r = 0;
    integer k;
    always @(posedge clk) begin
        if (rst) begin
            pend <= 0; ln_ack <= 0; ln_valid <= 0;
        end else begin
            ln_ack   <= 0;
            ln_valid <= 0;
            if (ln_req && !pend) begin
                pend   <= 1;
                ln_ack <= 1;
                addr_r <= ln_addr;
            end else if (pend) begin
                for (k = 0; k < 32; k = k + 1)
                    ln_data[8*k +: 8] <= img(addr_r + k);
                ln_valid <= 1;
                pend     <= 0;
            end
        end
    end

    // ---- collect disparity beats -------------------------------------
    reg [7:0] disp [0:2047];
    integer i, nbeats = 0;
    always @(posedge clk) begin
        if (f3_valid && f3_ready) begin
            for (i = 0; i < 32; i = i + 1)
                disp[{f3_data[261:256], 5'd0} + i] <= f3_data[8*i +: 8];
            nbeats <= nbeats + 1;
        end
    end

    integer x, y, ok, tot, cyc;
    initial begin
        for (i = 0; i < 2048; i = i + 1) disp[i] = 8'hEE;
        repeat (5) @(posedge clk);
        rst <= 0;
        repeat (2) @(posedge clk);
        go_tog <= 1;

        cyc = 0;
        while (!busy && cyc < 100) begin @(posedge clk); cyc = cyc + 1; end
        cyc = 0;
        while (busy && cyc < 200000) begin @(posedge clk); cyc = cyc + 1; end
        $display("engine finished after %0d cycles, %0d beats", cyc, nbeats);
        repeat (20) @(posedge clk);

        ok = 0; tot = 0;
        for (y = 4; y < H - 4; y = y + 1)
            for (x = 8; x < W - 8; x = x + 1) begin
                tot = tot + 1;
                if (disp[y*W + x] == SH[7:0]) ok = ok + 1;
                else if (tot < 12)
                    $display("  mismatch x=%0d y=%0d got=%0d exp=%0d", x, y, disp[y*W+x], SH);
            end
        $display("checked %0d pixels, %0d correct", tot, ok);
        if (ok * 10 >= tot * 9) $display("MATCH_ENGINE TEST PASS");
        else                    $display("MATCH_ENGINE TEST FAIL");
        $finish;
    end
endmodule
