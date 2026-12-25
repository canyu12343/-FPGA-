`timescale 1ns/1ps
module tb_fwd_swap_v5;
    localparam W = 16;
    localparam H = 8;
    localparam EW = 32;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n = 1'b0;
    reg in_v = 1'b0, in_sof = 1'b0;
    reg [EW-1:0] in_d = 0;

    wire o_v, o_sof, o_eol, b_dr;
    wire [11:0] o_rx, o_ry;
    wire [EW-1:0] o_d;

    fwd_line_swap_v5 #(.IMG_W(W), .IMG_H(H), .ENTRY_W(EW)) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_v), .in_sof(in_sof), .in_data(in_d),
        .out_valid(o_v), .out_sof(o_sof), .out_eol(o_eol),
        .out_rev_x(o_rx), .out_rev_y(o_ry), .out_data(o_d),
        .busy_drain(b_dr)
    );

    integer err_cnt = 0;
    integer out_cnt = 0;
    integer cur_frame = 0;
    integer exp_x = W - 1, exp_y = 0;
    reg [EW-1:0] exp_val;

    always @(posedge clk) begin
        if (rst_n && o_v) begin
            exp_val = {cur_frame[7:0], exp_y[11:0], exp_x[11:0]};
            if (o_rx !== exp_x[11:0] || o_ry !== exp_y[11:0] || o_d !== exp_val ||
                o_sof !== (exp_y == 0 && exp_x == W - 1) || o_eol !== (exp_x == 0)) begin
                $display("FAIL f=%0d idx=%0d got=(%0d,%0d) d=%h exp=(%0d,%0d) d=%h sof=%b eol=%b",
                         cur_frame, out_cnt, o_rx, o_ry, o_d, exp_x, exp_y, exp_val, o_sof, o_eol);
                err_cnt = err_cnt + 1;
            end
            out_cnt = out_cnt + 1;
            if (exp_x == 0) begin
                exp_x = W - 1;
                exp_y = (exp_y == H - 1) ? 0 : (exp_y + 1);
            end else begin
                exp_x = exp_x - 1;
            end
        end
    end

    task send_frame(input integer fid, input integer bubbles);
        integer y, x;
        begin
            cur_frame = fid;
            out_cnt = 0; exp_x = W - 1; exp_y = 0;
            for (y = 0; y < H; y = y + 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    if (bubbles && ((x + y) % 5 == 2)) begin
                        @(negedge clk);
                        in_v = 1'b0; in_sof = 1'b0;
                        repeat (1 + (x % 3)) @(negedge clk);
                    end
                    @(negedge clk);
                    in_v   = 1'b1;
                    in_sof = (y == 0 && x == 0);
                    in_d   = {fid[7:0], y[11:0], x[11:0]};
                end
            end
            @(negedge clk);
            in_v = 1'b0; in_sof = 1'b0;
            // Wait for final-row drain
            while (b_dr) @(posedge clk);
            repeat (6) @(posedge clk);
            if (out_cnt !== W * H) begin
                $display("FAIL frame %0d: expected %0d pixels, got %0d", fid, W * H, out_cnt);
                err_cnt = err_cnt + 1;
            end else begin
                $display("PASS frame %0d (bubbles=%0d): %0d/%0d reverse pixels exact 0-err!", fid, bubbles, out_cnt, W * H);
            end
        end
    endtask

    initial begin
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // T1: Gapless continuous frame (tests row-boundary pending-write bypass on every row!)
        send_frame(1, 0);
        // T2: Random bubbles throughout frame
        send_frame(2, 1);
        // T3: Second gapless frame (tests parity/epoch turnover!)
        send_frame(3, 0);

        if (err_cnt == 0)
            $display("ALL_PASS tb_fwd_swap_v5 (3/3 frames, 0 errors)");
        else
            $display("FAIL tb_fwd_swap_v5 (err_cnt=%0d)", err_cnt);
        $finish;
    end
endmodule
