`timescale 1ns/1ps
module tb_legacy_exact_v7;
    localparam W = 64;
    localparam H = 24;
    localparam N = W * H;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n = 1'b0;

    // -------------------------------------------------------------------------
    // Chain A: v5 Single-Line Swap + Parallel-II1 Q4 (matches v4 Q4 0-error!)
    // -------------------------------------------------------------------------
    reg a_v = 1'b0, a_sof = 1'b0, a_eol = 1'b0;
    reg [7:0] a_l = 8'd0, a_r = 8'd0;
    wire a_adv, a_adsof, a_adeol, a_ov, a_osof, a_oeol;
    wire [7:0] a_adlum, a_olum;
    wire [32*6-1:0] a_cost;
    wire [15:0] a_raw, a_med;

    ad_census7_omni #(.IMG_W(W), .IMG_H(H), .DMAX(32)) u_ad_a (
        .clk(clk), .rst_n(rst_n),
        .in_valid(a_v), .in_sof(a_sof), .in_eol(a_eol),
        .in_left(a_l), .in_right(a_r), .in_left_ok(1'b1), .in_right_ok(1'b1),
        .out_valid(a_adv), .out_sof(a_adsof), .out_eol(a_adeol),
        .out_luma(a_adlum), .out_cost_vec(a_cost)
    );

    sgm_5path_wta_fused #(
        .IMG_W(W), .IMG_H(H), .DMAX(32), .FRAC(4),
        .STRICT_C63(0), .USE_SWAP_BUF(1), .USE_V5_FB(1), .FB_MODE_II2(0)
    ) u_sgm_a (
        .clk(clk), .rst_n(rst_n),
        .in_valid(a_adv), .in_sof(a_adsof), .in_eol(a_adeol),
        .in_luma(a_adlum), .in_cost_vec(a_cost),
        .out_valid(a_ov), .out_sof(a_osof), .out_eol(a_oeol),
        .out_luma(a_olum), .out_raw_q4(a_raw), .out_disp_q4(a_med)
    );

    // -------------------------------------------------------------------------
    // Chain B: Full v5 Performance Pipeline!
    //   ad_census7_omni -> sgm_5path_wta_fused (Swap + II=2 FB + Q6)
    //   -> zncc11_refine_v5 (363-APM) -> plane_gate_v5 (SOF dual-bank!)
    // -------------------------------------------------------------------------
    reg b_v = 1'b0, b_sof = 1'b0, b_eol = 1'b0;
    reg [7:0] b_l = 8'd0, b_r = 8'd0;
    wire b_adv, b_adsof, b_adeol, b_sgmv, b_sgmsof, b_sgmeol;
    wire [7:0] b_adlum, b_sgmlum, b_sgmconf;
    wire [32*6-1:0] b_cost;
    wire [15:0] b_raw_q6, b_med_q6;

    ad_census7_omni #(.IMG_W(W), .IMG_H(H), .DMAX(32), .DRAIN_STRIDE(2)) u_ad_b (
        .clk(clk), .rst_n(rst_n),
        .in_valid(b_v), .in_sof(b_sof), .in_eol(b_eol),
        .in_left(b_l), .in_right(b_r), .in_left_ok(1'b1), .in_right_ok(1'b1),
        .out_valid(b_adv), .out_sof(b_adsof), .out_eol(b_adeol),
        .out_luma(b_adlum), .out_cost_vec(b_cost)
    );

    sgm_5path_wta_fused #(
        .IMG_W(W), .IMG_H(H), .DMAX(32), .FRAC(6),
        .STRICT_C63(0), .USE_SWAP_BUF(1), .USE_V5_FB(1), .FB_MODE_II2(1)
    ) u_sgm_b (
        .clk(clk), .rst_n(rst_n),
        .in_valid(b_adv), .in_sof(b_adsof), .in_eol(b_adeol),
        .in_luma(b_adlum), .in_cost_vec(b_cost),
        .out_valid(b_sgmv), .out_sof(b_sgmsof), .out_eol(b_sgmeol),
        .out_luma(b_sgmlum), .out_raw_q4(b_raw_q6), .out_disp_q4(b_med_q6),
        .out_conf(b_sgmconf)
    );

    // Feed aligned (left, right, med_q6) into zncc11_refine_v5 -> plane_gate_v5
    reg [7:0]  mem_l    [0:N-1];
    reg [7:0]  mem_r    [0:N-1];
    reg [15:0] mem_r4   [0:N-1];
    reg [15:0] mem_m4   [0:N-1];
    reg [15:0] mem_r6   [0:N-1];
    reg [15:0] mem_m6   [0:N-1];
    reg [15:0] mem_ref6 [0:N-1];

    reg [15:0] b_idx = 16'd0;
    wire [7:0] z_in_l = (b_idx < N) ? mem_l[b_idx] : 8'd0;
    wire [7:0] z_in_r = (b_idx < N) ? mem_r[b_idx] : 8'd0;

    wire z_v, z_sof, z_eol, z_ref, z_tex, z_curv, z_brd;
    wire [15:0] z_q6;
    zncc11_refine_v5 #(.IMG_W(W), .IMG_H(H), .DMAX(32)) u_zncc (
        .clk(clk), .rst_n(rst_n),
        .in_valid(b_sgmv), .in_sof(b_sgmsof), .in_eol(b_sgmeol),
        .in_left(z_in_l), .in_right(z_in_r), .in_med_q6(b_med_q6),
        .out_valid(z_v), .out_sof(z_sof), .out_eol(z_eol),
        .out_disp_q6(z_q6), .out_refined(z_ref),
        .out_tex_ok(z_tex), .out_curv_ok(z_curv), .out_border(z_brd)
    );

    reg        pg_wr = 1'b0;
    wire       pg_v, pg_sof, pg_eol, pg_fg;
    wire [15:0] pg_q6, pg_ep;
    wire signed [15:0] pg_res;
    wire [19:0] pg_fg_cnt;
    plane_gate_v5 #(.IMG_W(W), .IMG_H(H)) u_pg (
        .clk(clk), .rst_n(rst_n),
        .cfg_wr_en(pg_wr), .cfg_plane_en(1'b1),
        .cfg_a_q22(32'sd0), .cfg_b_q22(32'sd0), .cfg_c_q22(32'sd512 <<< 16), // plane at d=8.0 (512 Q6)
        .cfg_margin_q6(16'sd128), .cfg_d_min_q6(16'd64), .cfg_d_max_q6(16'd2048), .cfg_epoch_in(16'd5),
        .in_valid(z_v), .in_sof(z_sof), .in_eol(z_eol), .in_frame_id(32'd1),
        .in_disp_q6(z_q6), .in_conf(8'h3F),
        .out_valid(pg_v), .out_sof(pg_sof), .out_eol(pg_eol),
        .out_cfg_epoch(pg_ep), .out_disp_q6(pg_q6), .out_res_q6(pg_res),
        .out_fg_valid(pg_fg), .out_fg_cnt(pg_fg_cnt)
    );

    integer a_cnt = 0, a_rerr = 0, a_merr = 0;
    integer b_cnt = 0, b_rerr = 0, b_merr = 0;
    integer z_cnt = 0, z_err  = 0, z_refc = 0;
    integer pg_cnt = 0, pg_err = 0, pg_fg_exp = 0;

    always @(posedge clk) begin
        if (rst_n) begin
            if (a_ov) begin
                if (a_cnt < N) begin
                    if (a_raw !== mem_r4[a_cnt]) a_rerr = a_rerr + 1;
                    if (a_med !== mem_m4[a_cnt]) a_merr = a_merr + 1;
                end
                a_cnt = a_cnt + 1;
            end
            if (b_sgmv) begin
                if (b_cnt < N) begin
                    if (b_raw_q6 !== mem_r6[b_cnt]) begin
                        if (b_rerr < 8) $display("B_RAW_MIS idx=%0d got=%04x exp=%04x", b_cnt, b_raw_q6, mem_r6[b_cnt]);
                        b_rerr = b_rerr + 1;
                    end
                    if (b_med_q6 !== mem_m6[b_cnt]) begin
                        if (b_merr < 8) $display("B_MED_MIS idx=%0d got=%04x exp=%04x", b_cnt, b_med_q6, mem_m6[b_cnt]);
                        b_merr = b_merr + 1;
                    end
                end
                b_cnt = b_cnt + 1;
                b_idx <= b_idx + 16'd1;
            end
            if (z_v) begin
                if (z_cnt < N) begin
                    if (z_q6 !== mem_ref6[z_cnt]) begin
                        if (z_err < 8) $display("Z_MIS idx=%0d got=%04x exp=%04x", z_cnt, z_q6, mem_ref6[z_cnt]);
                        z_err = z_err + 1;
                    end
                    if (z_ref) z_refc = z_refc + 1;
                end
                z_cnt = z_cnt + 1;
            end
            if (pg_v) begin
                if (pg_cnt < N) begin
                    if (pg_ep !== 16'd5) pg_err = pg_err + 1;
                    if (mem_ref6[pg_cnt] != 16'hFFFF && mem_ref6[pg_cnt] >= 16'd640 && mem_ref6[pg_cnt] <= 16'd2048) begin
                        pg_fg_exp = pg_fg_exp + 1;
                        if (!pg_fg || pg_res !== ($signed({1'b0, mem_ref6[pg_cnt]}) - 17'sd512)) pg_err = pg_err + 1;
                    end else begin
                        if (pg_fg) pg_err = pg_err + 1;
                    end
                end
                pg_cnt = pg_cnt + 1;
            end
        end
    end

    integer i;
    initial begin
        $readmemh(".sim_out/v5_verify/v5_vec_q4/left.hex",    mem_l);
        $readmemh(".sim_out/v5_verify/v5_vec_q4/right.hex",   mem_r);
        $readmemh(".sim_out/v5_verify/v5_vec_q4/raw.hex",     mem_r4);
        $readmemh(".sim_out/v5_verify/v5_vec_q4/med.hex",     mem_m4);
        $readmemh(".sim_out/v5_verify/v5_vec_q6/raw.hex",     mem_r6);
        $readmemh(".sim_out/v5_verify/v5_vec_q6/med.hex",     mem_m6);
        $readmemh(".sim_out/v5_verify/v5_vec_q6/refined.hex", mem_ref6);

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        @(negedge clk); pg_wr = 1'b1;
        @(negedge clk); pg_wr = 1'b0;
        repeat (2) @(posedge clk);

        // Drive Chain A at II=1 and Chain B at II=2 simultaneously!
        for (i = 0; i < N; i = i + 1) begin
            @(negedge clk);
            a_v = 1'b1; a_sof = (i == 0); a_eol = ((i % W) == (W - 1)); a_l = mem_l[i]; a_r = mem_r[i];
            b_v = 1'b1; b_sof = (i == 0); b_eol = ((i % W) == (W - 1)); b_l = mem_l[i]; b_r = mem_r[i];
            @(negedge clk);
            a_v = 1'b0; a_sof = 1'b0; a_eol = 1'b0;
            b_v = 1'b0; b_sof = 1'b0; b_eol = 1'b0;
        end

        repeat (W * 24 + 800) @(posedge clk);

        $display("Chain A (v5 Swap + II1 Q4): rx=%0d/%0d raw_err=%0d med_err=%0d", a_cnt, N, a_rerr, a_merr);
        $display("Chain B (v5 Swap + II2 Q6): rx=%0d/%0d raw_err=%0d med_err=%0d", b_cnt, N, b_rerr, b_merr);
        $display("Chain B (+363-APM ZNCC):    rx=%0d/%0d zncc_err=%0d refined=%0d", z_cnt, N, z_err, z_refc);
        $display("Chain B (+plane_gate_v5):   rx=%0d/%0d pg_err=%0d fg=%0d(exp %0d)", pg_cnt, N, pg_err, pg_fg_cnt, pg_fg_exp);

        if (a_cnt == N && a_rerr == 0 && a_merr == 0 &&
            b_cnt == N && b_rerr == 0 && b_merr == 0 &&
            z_cnt == N && z_err == 0 && z_refc > 0 &&
            pg_cnt == N && pg_err == 0 && pg_fg_cnt == pg_fg_exp) begin
            $display("ALL_PASS tb_legacy_exact_v7: FULL v5 SGM(Swap+II2+Q6)+ZNCC+PlaneGate BIT-EXACT 0-ERROR!");
        end else begin
            $display("FAIL tb_stereo_v5!");
        end
        $finish;
    end
endmodule
