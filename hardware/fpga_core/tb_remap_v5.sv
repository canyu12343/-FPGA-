`timescale 1ns/1ps
module tb_remap_v5;
    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n = 1'b0;
    reg in_v = 1'b0, in_sof = 1'b0, in_eol = 1'b0;
    reg [7:0] in_d = 8'd0;
    reg q_v = 1'b0, q_sof = 1'b0, q_eol = 1'b0;
    reg signed [15:0] q_px = 16'sd0, q_py = 16'sd0;

    wire o_v, o_sof, o_eol, o_rv;
    wire [7:0] o_d;
    wire [31:0] o_miss, o_poison, o_coll;

    remap_bilinear #(.IMG_W(8), .IMG_H(4), .BUF_ROWS(4)) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_v), .in_sof(in_sof), .in_eol(in_eol), .in_data(in_d),
        .qry_valid(q_v), .qry_sof(q_sof), .qry_eol(q_eol), .qry_px_q4(q_px), .qry_py_q4(q_py),
        .out_valid(o_v), .out_sof(o_sof), .out_eol(o_eol), .out_data(o_d),
        .out_rect_valid(o_rv), .out_miss_cnt(o_miss), .out_poison_cnt(o_poison), .out_coll_cnt(o_coll)
    );

    integer err_cnt = 0;
    integer i;
    reg got_v;
    reg got_rv;
    reg [7:0] got_d;

    task query_one(input signed [15:0] px, input signed [15:0] py, input do_coll_wr);
        integer w;
        begin
            @(negedge clk);
            q_v  = 1'b1; q_px = px; q_py = py;
            if (do_coll_wr) begin
                in_v = 1'b1; in_sof = 1'b0; in_eol = 1'b0; in_d = 8'd99;
            end
            @(negedge clk);
            q_v = 1'b0;
            if (do_coll_wr) in_v = 1'b0;
            got_v = 1'b0;
            for (w = 0; w < 8; w = w + 1) begin
                @(posedge clk);
                if (o_v) begin
                    got_v  = 1'b1;
                    got_rv = o_rv;
                    got_d  = o_d;
                end
            end
        end
    endtask

    initial begin
        repeat (4) @(negedge clk);
        rst_n = 1'b1;

        // Frame 1: fill full 8x4 frame with 55
        for (i = 0; i < 32; i = i + 1) begin
            @(negedge clk);
            in_v = 1'b1; in_sof = (i == 0); in_eol = ((i % 8) == 7); in_d = 8'd55;
        end
        @(negedge clk); in_v = 1'b0; in_sof = 1'b0; in_eol = 1'b0;

        // T1: Valid query in Frame 1 at (5,0) -> MUST return rect_valid=1, data=55
        query_one(16'sd80, 16'sd0, 1'b0);
        if (!got_v || got_rv !== 1'b1 || got_d !== 8'd55) begin
            $display("FAIL T1 (normal F1): rv=%b d=%0d", got_rv, got_d);
            err_cnt = err_cnt + 1;
        end else $display("PASS T1 (normal F1): rv=%b d=%0d", got_rv, got_d);

        // T2: Exact GPT counterexample — Frame 2 writes ONLY 3 pixels on row 0 (early EOL at i=2)
        //     then full row 1 (8 pixels, EOL at i=10) with 123, then query x=5, y=0 -> MUST be rect_valid=0!
        for (i = 0; i < 11; i = i + 1) begin
            @(negedge clk);
            in_v = 1'b1; in_sof = (i == 0); in_eol = (i == 2 || i == 10); in_d = 8'd123;
        end
        @(negedge clk); in_v = 1'b0; in_sof = 1'b0; in_eol = 1'b0;

        query_one(16'sd80, 16'sd0, 1'b0);
        if (!got_v || got_rv !== 1'b0 || got_d !== 8'd0 || o_poison < 32'd1) begin
            $display("FAIL T2 (short-row stale-55 counterexample): rv=%b d=%0d poison=%0d", got_rv, got_d, o_poison);
            err_cnt = err_cnt + 1;
        end else $display("PASS T2 (short-row poisoned, NO stale 55): rv=%b d=%0d poison=%0d", got_rv, got_d, o_poison);

        // T3: Frame 2 row 2 never written (epoch mismatch vs Frame 1!) -> query y=1 (needs rows 1 & 2) -> rect_valid=0!
        query_one(16'sd32, 16'sd16, 1'b0);
        if (!got_v || got_rv !== 1'b0) begin
            $display("FAIL T3 (missing-row epoch guard): rv=%b d=%0d", got_rv, got_d);
            err_cnt = err_cnt + 1;
        end else $display("PASS T3 (missing-row epoch guard): rv=%b", got_rv);

        // T4: Frame 3 writes rows 0 & 1 cleanly, then row 2 omits EOL on last pixel -> poisoned!
        for (i = 0; i < 16; i = i + 1) begin
            @(negedge clk);
            in_v = 1'b1; in_sof = (i == 0); in_eol = ((i % 8) == 7); in_d = 8'd200;
        end
        for (i = 0; i < 8; i = i + 1) begin
            @(negedge clk);
            in_v = 1'b1; in_sof = 1'b0; in_eol = 1'b0; in_d = 8'd77; // missing EOL!
        end
        @(negedge clk); in_v = 1'b0;
        // Row 0..1 valid -> (2,0) must be rect_valid=1, data=200
        query_one(16'sd32, 16'sd0, 1'b0);
        if (!got_v || got_rv !== 1'b1 || got_d !== 8'd200) begin
            $display("FAIL T4a (F3 valid rows 0-1): rv=%b d=%0d", got_rv, got_d);
            err_cnt = err_cnt + 1;
        end else $display("PASS T4a (F3 valid rows 0-1): rv=%b d=%0d", got_rv, got_d);
        // Row 1..2 -> row 2 missing EOL -> MUST be rect_valid=0!
        query_one(16'sd32, 16'sd16, 1'b0);
        if (!got_v || got_rv !== 1'b0) begin
            $display("FAIL T4b (F3 missing-EOL row 2 poisoned): rv=%b d=%0d", got_rv, got_d);
            err_cnt = err_cnt + 1;
        end else $display("PASS T4b (F3 missing-EOL row 2 poisoned): rv=%b", got_rv);

        // T5: Same-slot write/read collision -> wr_y is currently 3 (slot 3), write 1 full row 3 then wr_y wraps to 0 (slot 0)!
        for (i = 0; i < 8; i = i + 1) begin
            @(negedge clk);
            in_v = 1'b1; in_sof = 1'b0; in_eol = (i == 7); in_d = 8'd180;
        end
        @(negedge clk); in_v = 1'b0; in_eol = 1'b0;
        // Now wr_y == 0 (slot 0). Issue query for y=0 simultaneously with in_valid=1 writing slot 0!
        query_one(16'sd32, 16'sd0, 1'b1);
        if (!got_v || got_rv !== 1'b0 || o_coll < 32'd1) begin
            $display("FAIL T5 (same-slot RW collision): rv=%b coll=%0d", got_rv, o_coll);
            err_cnt = err_cnt + 1;
        end else $display("PASS T5 (same-slot RW collision blocked): rv=%b coll=%0d", got_rv, o_coll);

        // T6: Out-of-bounds 4-neighbor check (x=7.0 -> x+1=8 OOB!)
        query_one(16'sd112, 16'sd0, 1'b0);
        if (!got_v || got_rv !== 1'b0) begin
            $display("FAIL T6 (OOB 4-neighbor): rv=%b", got_rv);
            err_cnt = err_cnt + 1;
        end else $display("PASS T6 (OOB 4-neighbor): rv=%b", got_rv);

        if (err_cnt == 0)
            $display("ALL_PASS tb_remap_v5 (6/6 tests passed, 0 errors)");
        else
            $display("FAIL tb_remap_v5 (err_cnt=%0d)", err_cnt);
        $finish;
    end
endmodule
