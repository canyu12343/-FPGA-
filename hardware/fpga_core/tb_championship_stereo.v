`timescale 1ns/1ps
// =============================================================================
// tb_championship_stereo.v — 冲冠版 4 级全链路 0-error Self-Checking Testbench
//   ad_census7_opt (5b) -> sgm_4path_opt (6b) -> subpixel_lrc_med_opt (独特性+LRC+中值)
//   -> hole_fill_guided (边缘引导空洞补全)
//   逐像素比对 sim_python/vectors/p2b_opt_{cost0,raw_q4,med_q4,fill_q4}.hex
// =============================================================================
module tb_championship_stereo;
    localparam W    = 64;
    localparam H    = 24;
    localparam DMAX = 32;
    localparam N    = W * H;

    reg clk, rst_n;
    reg in_valid, in_sof, in_eol;
    reg [7:0] in_left, in_right;

    wire              ad_v, ad_sof, ad_eol;
    wire [7:0]        ad_luma;
    wire [DMAX*5-1:0] ad_cost_vec;

    wire              sgm_v, sgm_sof, sgm_eol;
    wire [7:0]        sgm_luma;
    wire [DMAX*8-1:0] sgm_s_vec;

    wire        post_v, post_sof, post_eol;
    wire [7:0]  post_luma;
    wire [15:0] post_raw_q4, post_med_q4;
    wire [19:0] post_invalid_cnt;

    wire        fill_v, fill_sof, fill_eol;
    wire [15:0] fill_disp_q4;
    wire [7:0]  fill_luma;

    reg [7:0]  mem_l        [0:N-1];
    reg [7:0]  mem_r        [0:N-1];
    reg [7:0]  mem_cost0    [0:N-1];
    reg [15:0] mem_raw_gold [0:N-1];
    reg [15:0] mem_med_gold [0:N-1];
    reg [15:0] mem_fil_gold [0:N-1];

    ad_census7_opt #(.IMG_W(W), .IMG_H(H), .DMAX(DMAX)) u_ad (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .in_sof(in_sof), .in_eol(in_eol),
        .in_left(in_left), .in_right(in_right),
        .out_valid(ad_v), .out_sof(ad_sof), .out_eol(ad_eol),
        .out_left_luma(ad_luma), .out_cost_vec(ad_cost_vec)
    );

    sgm_4path_opt #(.IMG_W(W), .IMG_H(H), .DMAX(DMAX)) u_sgm (
        .clk(clk), .rst_n(rst_n),
        .in_valid(ad_v), .in_sof(ad_sof), .in_eol(ad_eol),
        .in_luma(ad_luma), .in_cost_vec(ad_cost_vec),
        .out_valid(sgm_v), .out_sof(sgm_sof), .out_eol(sgm_eol),
        .out_luma(sgm_luma), .out_s_vec(sgm_s_vec)
    );

    subpixel_lrc_med_opt #(.IMG_W(W), .IMG_H(H), .DMAX(DMAX), .LRC_THRESH(1), .UNIQ_MARGIN(2)) u_post (
        .clk(clk), .rst_n(rst_n),
        .in_valid(sgm_v), .in_sof(sgm_sof), .in_eol(sgm_eol),
        .in_luma(sgm_luma), .in_s_vec(sgm_s_vec),
        .out_valid(post_v), .out_sof(post_sof), .out_eol(post_eol),
        .out_luma(post_luma), .out_raw_q4(post_raw_q4), .out_disp_q4(post_med_q4),
        .out_invalid_cnt(post_invalid_cnt)
    );

    hole_fill_guided #(.IMG_W(W), .IMG_H(H), .LUMA_MARGIN(8)) u_fill (
        .clk(clk), .rst_n(rst_n),
        .in_valid(post_v), .in_sof(post_sof), .in_eol(post_eol),
        .in_disp_q4(post_med_q4), .in_luma(post_luma),
        .out_valid(fill_v), .out_sof(fill_sof), .out_eol(fill_eol),
        .out_disp_q4(fill_disp_q4), .out_luma(fill_luma),
        .out_src_tag(), .out_fill_inv_cnt()
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer i, ad_cnt, post_cnt, fill_cnt;
    integer cost_errs, raw_errs, med_errs, fill_errs, luma_errs;

    initial begin
        $readmemh("verification/sim_python/vectors/stereo_left.hex", mem_l);
        $readmemh("verification/sim_python/vectors/stereo_right.hex", mem_r);
        $readmemh("verification/sim_python/vectors/p2b_opt_cost0.hex", mem_cost0);
        $readmemh("verification/sim_python/vectors/p2b_opt_raw_q4.hex", mem_raw_gold);
        $readmemh("verification/sim_python/vectors/p2b_opt_med_q4.hex", mem_med_gold);
        $readmemh("verification/sim_python/vectors/p2b_opt_fill_q4.hex", mem_fil_gold);

        rst_n = 1'b0;
        in_valid = 1'b0; in_sof = 1'b0; in_eol = 1'b0; in_left = 8'd0; in_right = 8'd0;
        ad_cnt = 0; post_cnt = 0; fill_cnt = 0;
        cost_errs = 0; raw_errs = 0; med_errs = 0; fill_errs = 0; luma_errs = 0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        for (i = 0; i < N; i = i + 1) begin
            @(posedge clk);
            in_valid <= 1'b1;
            in_sof   <= (i == 0);
            in_eol   <= ((i % W) == (W - 1));
            in_left  <= mem_l[i];
            in_right <= mem_r[i];
        end
        @(posedge clk);
        in_valid <= 1'b0; in_sof <= 1'b0; in_eol <= 1'b0;

        repeat (14 * W + 2 * DMAX + 60) @(posedge clk);
        if (ad_cnt !== N || post_cnt !== N || fill_cnt !== N ||
            cost_errs !== 0 || raw_errs !== 0 || med_errs !== 0 || fill_errs !== 0 || luma_errs !== 0) begin
            $display("FAIL tb_championship_stereo: cnt=(%0d,%0d,%0d)/%0d err=(cost:%0d raw:%0d med:%0d fill:%0d luma:%0d)",
                     ad_cnt, post_cnt, fill_cnt, N, cost_errs, raw_errs, med_errs, fill_errs, luma_errs);
            $finish;
        end
        $display("PASS tb_championship_stereo: 4-stage 5b/6b SGM+Uniq+LRC+Med+GuidedFill %0d/%0d pixels 0 error (pre_inv=%0d->0)!",
                 fill_cnt, N, post_invalid_cnt);
        $finish;
    end

    always @(posedge clk) begin
        if (rst_n && ad_v) begin
            if ({3'b000, ad_cost_vec[4:0]} !== mem_cost0[ad_cnt]) begin
                if (cost_errs < 6) $display("COST0 ERR idx=%0d got=%0d exp=%0d", ad_cnt, ad_cost_vec[4:0], mem_cost0[ad_cnt]);
                cost_errs = cost_errs + 1;
            end
            ad_cnt = ad_cnt + 1;
        end
        if (rst_n && post_v) begin
            if (post_raw_q4 !== mem_raw_gold[post_cnt]) begin
                if (raw_errs < 6) $display("RAW ERR idx=%0d got=%04x exp=%04x", post_cnt, post_raw_q4, mem_raw_gold[post_cnt]);
                raw_errs = raw_errs + 1;
            end
            if (post_med_q4 !== mem_med_gold[post_cnt]) begin
                if (med_errs < 6) $display("MED ERR idx=%0d got=%04x exp=%04x", post_cnt, post_med_q4, mem_med_gold[post_cnt]);
                med_errs = med_errs + 1;
            end
            post_cnt = post_cnt + 1;
        end
        if (rst_n && fill_v) begin
            if (fill_disp_q4 !== mem_fil_gold[fill_cnt]) begin
                if (fill_errs < 6) $display("FILL ERR idx=%0d got=%04x exp=%04x", fill_cnt, fill_disp_q4, mem_fil_gold[fill_cnt]);
                fill_errs = fill_errs + 1;
            end
            if (fill_luma !== mem_l[fill_cnt]) begin
                if (luma_errs < 6) $display("LUMA ERR idx=%0d got=%02x exp=%02x", fill_cnt, fill_luma, mem_l[fill_cnt]);
                luma_errs = luma_errs + 1;
            end
            fill_cnt = fill_cnt + 1;
        end
    end
endmodule
