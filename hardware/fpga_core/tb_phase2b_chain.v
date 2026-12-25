`timescale 1ns/1ps
// =============================================================================
// tb_phase2b_chain.v — Phase 2B 全链路 0-error Self-Checking Testbench
//   ad_census7 -> sgm_4path -> subpixel_lrc_med 与 Python 黄金向量对拍
// =============================================================================
module tb_phase2b_chain;
    localparam W    = 64;
    localparam H    = 24;
    localparam DMAX = 32;
    localparam N    = W * H;

    reg clk, rst_n;
    reg in_valid, in_sof, in_eol;
    reg [7:0] in_left, in_right;

    wire              ad_valid, ad_sof, ad_eol;
    wire [7:0]        ad_luma;
    wire [DMAX*6-1:0] ad_cost_vec;

    wire               sgm_valid, sgm_sof, sgm_eol;
    wire [DMAX*10-1:0] sgm_s_vec;

    wire        out_valid, out_sof, out_eol;
    wire [15:0] out_raw_q4, out_disp_q4;
    wire [19:0] out_invalid_cnt;

    reg [7:0]  mem_l         [0:N-1];
    reg [7:0]  mem_r         [0:N-1];
    reg [7:0]  mem_cost0     [0:N-1];
    reg [15:0] mem_gold_raw  [0:N-1];
    reg [15:0] mem_gold_med  [0:N-1];

    ad_census7 #(.IMG_W(W), .IMG_H(H), .DMAX(DMAX)) u_ad (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .in_sof(in_sof), .in_eol(in_eol),
        .in_left(in_left), .in_right(in_right),
        .out_valid(ad_valid), .out_sof(ad_sof), .out_eol(ad_eol),
        .out_left_luma(ad_luma), .out_cost_vec(ad_cost_vec)
    );

    sgm_4path #(.IMG_W(W), .IMG_H(H), .DMAX(DMAX)) u_sgm (
        .clk(clk), .rst_n(rst_n),
        .in_valid(ad_valid), .in_sof(ad_sof), .in_eol(ad_eol),
        .in_luma(ad_luma), .in_cost_vec(ad_cost_vec),
        .out_valid(sgm_valid), .out_sof(sgm_sof), .out_eol(sgm_eol),
        .out_s_vec(sgm_s_vec)
    );

    subpixel_lrc_med #(.IMG_W(W), .IMG_H(H), .DMAX(DMAX), .LRC_THRESH(1)) u_post (
        .clk(clk), .rst_n(rst_n),
        .in_valid(sgm_valid), .in_sof(sgm_sof), .in_eol(sgm_eol),
        .in_s_vec(sgm_s_vec),
        .out_valid(out_valid), .out_sof(out_sof), .out_eol(out_eol),
        .out_raw_q4(out_raw_q4), .out_disp_q4(out_disp_q4),
        .out_invalid_cnt(out_invalid_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer i, ad_cnt, rx_cnt, cost_errs, raw_errs, med_errs;
    initial begin
        $readmemh("verification/sim_python/vectors/stereo_left.hex", mem_l);
        $readmemh("verification/sim_python/vectors/stereo_right.hex", mem_r);
        $readmemh("verification/sim_python/vectors/p2b_gold_cost0.hex", mem_cost0);
        $readmemh("verification/sim_python/vectors/p2b_gold_raw_q4.hex", mem_gold_raw);
        $readmemh("verification/sim_python/vectors/p2b_gold_med_q4.hex", mem_gold_med);

        rst_n = 1'b0;
        in_valid = 1'b0; in_sof = 1'b0; in_eol = 1'b0;
        in_left = 8'd0; in_right = 8'd0;
        ad_cnt = 0; rx_cnt = 0; cost_errs = 0; raw_errs = 0; med_errs = 0;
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

        repeat (10 * W + 2 * DMAX + 40) @(posedge clk);
        if (ad_cnt !== N || rx_cnt !== N || cost_errs !== 0 || raw_errs !== 0 || med_errs !== 0) begin
            $display("FAIL tb_phase2b_chain: ad_cnt=%0d rx_cnt=%0d/%0d cost_errs=%0d raw_errs=%0d med_errs=%0d",
                     ad_cnt, rx_cnt, N, cost_errs, raw_errs, med_errs);
            $finish;
        end
        $display("PASS tb_phase2b_chain: %0d/%0d pixels matched 0 error (invalid_cnt=%0d)!",
                 rx_cnt, N, out_invalid_cnt);
        $finish;
    end

    always @(posedge clk) begin
        if (rst_n && ad_valid) begin
            if ({2'b00, ad_cost_vec[5:0]} !== mem_cost0[ad_cnt]) begin
                if (cost_errs < 8)
                    $display("COST0 MISMATCH idx=%0d got=%0d exp=%0d", ad_cnt, ad_cost_vec[5:0], mem_cost0[ad_cnt]);
                cost_errs = cost_errs + 1;
            end
            ad_cnt = ad_cnt + 1;
        end
        if (rst_n && out_valid) begin
            if (out_raw_q4 !== mem_gold_raw[rx_cnt]) begin
                if (raw_errs < 8)
                    $display("RAW MISMATCH idx=%0d got=%04x exp=%04x", rx_cnt, out_raw_q4, mem_gold_raw[rx_cnt]);
                raw_errs = raw_errs + 1;
            end
            if (out_disp_q4 !== mem_gold_med[rx_cnt]) begin
                if (med_errs < 8)
                    $display("MED MISMATCH idx=%0d got=%04x exp=%04x", rx_cnt, out_disp_q4, mem_gold_med[rx_cnt]);
                med_errs = med_errs + 1;
            end
            rx_cnt = rx_cnt + 1;
        end
    end
endmodule
