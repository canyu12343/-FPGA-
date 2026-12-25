`timescale 1ns/1ps
// =============================================================================
// tb_hyperstereo_pg200.v — HyperStereo-PG200 四级全链路 0-error Self-Checking Testbench
//   ad_census7_hyper -> sgm_4path_hyper -> subpixel_lrc_med_hyper -> hole_fill_guided
//   逐像素比对 sim_python/vectors/hyper_*.hex 黄金向量，要求 1536/1536 像素 0 error!
// =============================================================================
module tb_hyperstereo_pg200;
    localparam IMG_W = 64;
    localparam IMG_H = 24;
    localparam DMAX  = 32;
    localparam TOTAL = IMG_W * IMG_H;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg        rst_n;
    reg        in_valid, in_sof, in_eol;
    reg [7:0]  in_left, in_right;

    wire              c_v, c_sof, c_eol;
    wire [7:0]        c_luma;
    wire [DMAX*6-1:0] c_vec;

    wire              s_v, s_sof, s_eol;
    wire [7:0]        s_luma;
    wire [DMAX*9-1:0] s_vec;

    wire        m_v, m_sof, m_eol;
    wire [7:0]  m_luma;
    wire [15:0] m_raw_q4, m_disp_q4;
    wire [19:0] m_inv_cnt;

    wire        f_v, f_sof, f_eol;
    wire [15:0] f_disp_q4;
    wire [7:0]  f_luma;

    ad_census7_hyper #(.IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX)) u_cost (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .in_sof(in_sof), .in_eol(in_eol),
        .in_left(in_left), .in_right(in_right),
        .out_valid(c_v), .out_sof(c_sof), .out_eol(c_eol),
        .out_luma(c_luma), .out_cost_vec(c_vec)
    );

    sgm_4path_hyper #(.IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX)) u_sgm (
        .clk(clk), .rst_n(rst_n),
        .in_valid(c_v), .in_sof(c_sof), .in_eol(c_eol),
        .in_luma(c_luma), .in_cost_vec(c_vec),
        .out_valid(s_v), .out_sof(s_sof), .out_eol(s_eol),
        .out_luma(s_luma), .out_s_vec(s_vec)
    );

    subpixel_lrc_med_hyper #(.IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .LRC_THRESH(1), .UNIQ_MARGIN(3)) u_post (
        .clk(clk), .rst_n(rst_n),
        .in_valid(s_v), .in_sof(s_sof), .in_eol(s_eol),
        .in_luma(s_luma), .in_s_vec(s_vec),
        .out_valid(m_v), .out_sof(m_sof), .out_eol(m_eol),
        .out_luma(m_luma), .out_raw_q4(m_raw_q4), .out_disp_q4(m_disp_q4),
        .out_invalid_cnt(m_inv_cnt)
    );

    hole_fill_guided #(.IMG_W(IMG_W), .IMG_H(IMG_H), .LUMA_MARGIN(8)) u_fill (
        .clk(clk), .rst_n(rst_n),
        .in_valid(m_v), .in_sof(m_sof), .in_eol(m_eol),
        .in_disp_q4(m_disp_q4), .in_luma(m_luma),
        .out_valid(f_v), .out_sof(f_sof), .out_eol(f_eol),
        .out_disp_q4(f_disp_q4), .out_luma(f_luma),
        .out_src_tag(), .out_fill_inv_cnt()
    );

    reg [7:0]  mem_l    [0:TOTAL-1];
    reg [7:0]  mem_r    [0:TOTAL-1];
    reg [7:0]  gold_c0  [0:TOTAL-1];
    reg [15:0] gold_raw [0:TOTAL-1];
    reg [15:0] gold_med [0:TOTAL-1];
    reg [15:0] gold_fil [0:TOTAL-1];

    integer idx_c, idx_m, idx_f;
    integer err_c, err_raw, err_med, err_fil, post_inv;

    always @(posedge clk) begin
        if (!rst_n) begin
            idx_c <= 0; idx_m <= 0; idx_f <= 0;
            err_c <= 0; err_raw <= 0; err_med <= 0; err_fil <= 0; post_inv <= 0;
        end else begin
            if (c_v) begin
                if (c_vec[5:0] !== gold_c0[idx_c][5:0]) begin
                    if (err_c < 8)
                        $display("ERR cost0[%0d]: got=%0d exp=%0d", idx_c, c_vec[5:0], gold_c0[idx_c][5:0]);
                    err_c <= err_c + 1;
                end
                idx_c <= idx_c + 1;
            end
            if (m_v) begin
                if (m_raw_q4 !== gold_raw[idx_m]) begin
                    if (err_raw < 8)
                        $display("ERR raw[%0d]: got=%04x exp=%04x", idx_m, m_raw_q4, gold_raw[idx_m]);
                    err_raw <= err_raw + 1;
                end
                if (m_disp_q4 !== gold_med[idx_m]) begin
                    if (err_med < 8)
                        $display("ERR med[%0d]: got=%04x exp=%04x", idx_m, m_disp_q4, gold_med[idx_m]);
                    err_med <= err_med + 1;
                end
                idx_m <= idx_m + 1;
            end
            if (f_v) begin
                if (f_disp_q4 !== gold_fil[idx_f]) begin
                    if (err_fil < 8)
                        $display("ERR fill[%0d]: got=%04x exp=%04x", idx_f, f_disp_q4, gold_fil[idx_f]);
                    err_fil <= err_fil + 1;
                end
                if (f_disp_q4 == 16'hFFFF)
                    post_inv <= post_inv + 1;
                idx_f <= idx_f + 1;
            end
        end
    end

    integer y, x;
    initial begin
        $readmemh("verification/sim_python/vectors/stereo_left.hex",  mem_l);
        $readmemh("verification/sim_python/vectors/stereo_right.hex", mem_r);
        $readmemh("verification/sim_python/vectors/hyper_cost0.hex",  gold_c0);
        $readmemh("verification/sim_python/vectors/hyper_raw_q4.hex", gold_raw);
        $readmemh("verification/sim_python/vectors/hyper_med_q4.hex", gold_med);
        $readmemh("verification/sim_python/vectors/hyper_fill_q4.hex", gold_fil);

        rst_n = 1'b0; in_valid = 1'b0; in_sof = 1'b0; in_eol = 1'b0;
        in_left = 8'd0; in_right = 8'd0;
        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        for (y = 0; y < IMG_H; y = y + 1) begin
            for (x = 0; x < IMG_W; x = x + 1) begin
                in_valid <= 1'b1;
                in_sof   <= (y == 0 && x == 0);
                in_eol   <= (x == IMG_W - 1);
                in_left  <= mem_l[y * IMG_W + x];
                in_right <= mem_r[y * IMG_W + x];
                @(posedge clk);
            end
        end
        in_valid <= 1'b0; in_sof <= 1'b0; in_eol <= 1'b0;
        repeat (1024) @(posedge clk);

        if (idx_c == TOTAL && idx_m == TOTAL && idx_f == TOTAL &&
            err_c == 0 && err_raw == 0 && err_med == 0 && err_fil == 0) begin
            $display("PASS tb_hyperstereo_pg200: 6bGrad+7bSGM+Equiangular+TrimMed+GuidedFill %0d/%0d pixels 0 error (inv %0d->%0d)!",
                     idx_f, TOTAL, m_inv_cnt, post_inv);
        end else begin
            $display("FAIL tb_hyperstereo_pg200: cnt=(%0d,%0d,%0d)/%0d err=(c:%0d, raw:%0d, med:%0d, fill:%0d)",
                     idx_c, idx_m, idx_f, TOTAL, err_c, err_raw, err_med, err_fil);
        end
        $finish;
    end
endmodule
