// =============================================================================
// tb_sgm_5path_wta_fused.v — 180° 反扫融合左右 WTA 引擎逐比特 0-error 自校验仿真
//   验证 ad_census7_omni -> sgm_5path_wta_fused (零 out_buf!) 与 Python 黄金模型
//   p2b_omni_raw_q4.hex / p2b_omni_med_q4.hex 100% 逐像素 0 误差对齐!
// =============================================================================
`timescale 1ns/1ps
module tb_sgm_5path_wta_fused;
    localparam IMG_W = 64;
    localparam IMG_H = 24;
    localparam DMAX  = 32;
    localparam NPIX  = IMG_W * IMG_H;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n = 1'b0;
    reg in_v = 1'b0, in_sof = 1'b0, in_eol = 1'b0;
    reg [7:0] in_l = 8'd0, in_r = 8'd0;

    wire ad_v, ad_sof, ad_eol;
    wire [7:0] ad_luma;
    wire [DMAX*6-1:0] ad_cost;

    wire out_v, out_sof, out_eol;
    wire [7:0] out_luma;
    wire [15:0] out_raw_q4, out_med_q4;
    wire [19:0] out_raw_inv, out_med_inv;

    ad_census7_omni #(.IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX)) u_ad (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_v), .in_sof(in_sof), .in_eol(in_eol),
        .in_left(in_l), .in_right(in_r),
        .out_valid(ad_v), .out_sof(ad_sof), .out_eol(ad_eol),
        .out_luma(ad_luma), .out_cost_vec(ad_cost)
    );

    sgm_5path_wta_fused #(
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX),
        .LRC_THRESH(1), .UNIQ_MARGIN(4)
    ) u_dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(ad_v), .in_sof(ad_sof), .in_eol(ad_eol),
        .in_luma(ad_luma), .in_cost_vec(ad_cost),
        .out_valid(out_v), .out_sof(out_sof), .out_eol(out_eol),
        .out_luma(out_luma), .out_raw_q4(out_raw_q4), .out_disp_q4(out_med_q4),
        .out_raw_invalid_cnt(out_raw_inv), .out_invalid_cnt(out_med_inv)
    );

    reg [7:0]  mem_l   [0:NPIX-1];
    reg [7:0]  mem_r   [0:NPIX-1];
    reg [15:0] gold_rw [0:NPIX-1];
    reg [15:0] gold_md [0:NPIX-1];

    integer out_cnt = 0, raw_err = 0, med_err = 0;

    always @(posedge clk) begin
        if (rst_n && out_v) begin
            if (out_cnt < NPIX) begin
                if (out_raw_q4 !== gold_rw[out_cnt]) begin
                    if (raw_err < 10)
                        $display("[RAW ERR] idx=%0d (y=%0d,x=%0d) got=0x%04x exp=0x%04x",
                                 out_cnt, out_cnt/IMG_W, out_cnt%IMG_W, out_raw_q4, gold_rw[out_cnt]);
                    raw_err = raw_err + 1;
                end
                if (out_med_q4 !== gold_md[out_cnt]) begin
                    if (med_err < 10)
                        $display("[MED ERR] idx=%0d (y=%0d,x=%0d) got=0x%04x exp=0x%04x",
                                 out_cnt, out_cnt/IMG_W, out_cnt%IMG_W, out_med_q4, gold_md[out_cnt]);
                    med_err = med_err + 1;
                end
            end
            out_cnt = out_cnt + 1;
        end
    end

    integer y, x, idx;
    initial begin
        $readmemh("verification/sim_python/vectors/stereo_left.hex", mem_l);
        $readmemh("verification/sim_python/vectors/stereo_right.hex", mem_r);
        $readmemh("verification/sim_python/vectors/omni_raw_q4.hex", gold_rw);
        $readmemh("verification/sim_python/vectors/omni_med_q4.hex", gold_md);

        repeat (8) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        for (y = 0; y < IMG_H; y = y + 1) begin
            for (x = 0; x < IMG_W; x = x + 1) begin
                idx = y * IMG_W + x;
                @(posedge clk);
                in_v   <= 1'b1;
                in_sof <= (y == 0 && x == 0);
                in_eol <= (x == IMG_W - 1);
                in_l   <= mem_l[idx];
                in_r   <= mem_r[idx];
            end
            // 插入随机气泡模拟真实行消隐
            @(posedge clk);
            in_v <= 1'b0; in_sof <= 1'b0; in_eol <= 1'b0;
            repeat (3) @(posedge clk);
        end

        repeat (600) @(posedge clk);

        $display("[tb_sgm_5path_wta_fused] checked=%0d/%0d raw_err=%0d med_err=%0d raw_inv=%0d med_inv=%0d",
                 out_cnt, NPIX, raw_err, med_err, out_raw_inv, out_med_inv);
        if (out_cnt == NPIX && raw_err == 0 && med_err == 0)
            $display("PASS");
        else
            $display("FAIL");
        $finish;
    end
endmodule
