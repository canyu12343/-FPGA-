`timescale 1ns/1ps
// =============================================================================
// tb_v6_p0_repro.sv -- Directed pre-fix reproduction of all 5 P0 v5 counterexamples
// =============================================================================
module tb_v6_p0_repro;
    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rst_n = 1'b0;

    // -------------------------------------------------------------------------
    // Repro 1: plane_gate_v5 slope B skips C+B on row 1 (computes C+2B!)
    // -------------------------------------------------------------------------
    reg pg_wr = 1'b0, pg_iv = 1'b0, pg_isof = 1'b0, pg_ieol = 1'b0;
    reg [15:0] pg_id = 16'd0;
    wire pg_ov, pg_osof, pg_oeol, pg_fg;
    wire [15:0] pg_od, pg_ep;
    wire signed [15:0] pg_res;
    wire [19:0] pg_fg_cnt;

    plane_gate_v5 #(.IMG_W(8), .IMG_H(4)) u_pg_repro (
        .clk(clk), .rst_n(rst_n),
        .cfg_wr_en(pg_wr), .cfg_plane_en(1'b1),
        .cfg_a_q22(32'sd1 <<< 16), .cfg_b_q22(32'sd3 <<< 16), .cfg_c_q22(32'sd100 <<< 16),
        .cfg_margin_q6(16'sd0), .cfg_d_min_q6(16'd0), .cfg_d_max_q6(16'd6144), .cfg_epoch_in(16'd1),
        .in_valid(pg_iv), .in_sof(pg_isof), .in_eol(pg_ieol), .in_frame_id(32'd1),
        .in_disp_q6(pg_id), .in_conf(8'hFF),
        .out_valid(pg_ov), .out_sof(pg_osof), .out_eol(pg_oeol),
        .out_cfg_epoch(pg_ep), .out_disp_q6(pg_od), .out_res_q6(pg_res),
        .out_fg_valid(pg_fg), .out_fg_cnt(pg_fg_cnt)
    );

    // -------------------------------------------------------------------------
    // Repro 2: Double-gate (plane_gate_v5 + ccl_3d_locator USE_PLANE_SUB=1)
    //          board constants C=512<<16, margin=128, dmax=6144 -> q=768 swallowed!
    // -------------------------------------------------------------------------
    reg dg_wr = 1'b0, dg_iv = 1'b0, dg_isof = 1'b0, dg_ieol = 1'b0;
    reg [15:0] dg_id = 16'd0;
    wire dg_ov, dg_osof, dg_oeol, dg_fg;
    wire [15:0] dg_od;
    wire signed [15:0] dg_res;
    wire [19:0] dg_fg_cnt;

    plane_gate_v5 #(.IMG_W(16), .IMG_H(8)) u_dg_pg (
        .clk(clk), .rst_n(rst_n),
        .cfg_wr_en(dg_wr), .cfg_plane_en(1'b1),
        .cfg_a_q22(32'sd0), .cfg_b_q22(32'sd0), .cfg_c_q22(32'sd512 <<< 16),
        .cfg_margin_q6(16'sd128), .cfg_d_min_q6(16'd320), .cfg_d_max_q6(16'd6144), .cfg_epoch_in(16'd1),
        .in_valid(dg_iv), .in_sof(dg_isof), .in_eol(dg_ieol), .in_frame_id(32'd1),
        .in_disp_q6(dg_id), .in_conf(8'hFF),
        .out_valid(dg_ov), .out_sof(dg_osof), .out_eol(dg_oeol),
        .out_disp_q6(dg_od), .out_res_q6(dg_res), .out_fg_valid(dg_fg), .out_fg_cnt(dg_fg_cnt)
    );

    wire ccl_v, ccl_found;
    wire [19:0] ccl_area, ccl_fg_cnt;
    wire signed [31:0] ccl_z;
    ccl_3d_locator #(.IMG_W(16), .IMG_H(8), .FB_MM_Q4(2250240), .USE_PLANE_SUB(1)) u_dg_ccl (
        .clk(clk), .rst_n(rst_n),
        .in_valid(dg_ov), .in_sof(dg_osof), .in_eol(dg_oeol),
        .in_disp_q4(dg_fg ? dg_od : 16'hFFFF),
        .cfg_d_min_q4(16'd320), .cfg_d_max_q4(16'd6144), .cfg_min_area(16'd4), .cfg_iir_en(1'b0),
        .cfg_plane_en(1'b1), .cfg_plane_a_q16(24'sd0), .cfg_plane_b_q16(24'sd0),
        .cfg_plane_c_q16(32'sd512 <<< 16), .cfg_plane_margin_q4(16'd128),
        .out_valid(ccl_v), .out_found(ccl_found), .out_area(ccl_area),
        .out_z_mm(ccl_z), .out_fg_pix_cnt(ccl_fg_cnt)
    );

    // -------------------------------------------------------------------------
    // Repro 3: C=63 invalid candidate beats valid lane in sgm_5path_wta_fused
    // -------------------------------------------------------------------------
    reg sgm_v = 1'b0, sgm_sof = 1'b0, sgm_eol = 1'b0;
    reg [8*6-1:0] sgm_cost = 0;
    wire sgm_ov, sgm_osof, sgm_oeol;
    wire [15:0] sgm_raw, sgm_med;

    sgm_5path_wta_fused #(
        .IMG_W(16), .IMG_H(8), .DMAX(8), .FRAC(6),
        .USE_SWAP_BUF(1), .USE_V5_FB(1), .FB_MODE_II2(0), .UNIQ_MARGIN(0)
    ) u_sgm_repro (
        .clk(clk), .rst_n(rst_n),
        .in_valid(sgm_v), .in_sof(sgm_sof), .in_eol(sgm_eol),
        .in_luma(8'd100), .in_cost_vec(sgm_cost),
        .out_valid(sgm_ov), .out_sof(sgm_osof), .out_eol(sgm_oeol),
        .out_raw_q4(sgm_raw), .out_disp_q4(sgm_med)
    );

    // -------------------------------------------------------------------------
    // Repro 4: static_pair_accum_v5 u16 SAD wrap (256 * (128+128) = 65536 -> 0!)
    // -------------------------------------------------------------------------
    reg sa_v = 1'b0, sa_sof = 1'b0, sa_eol = 1'b0;
    reg [31:0] sa_fid = 32'd1;
    reg [7:0] sa_l = 8'd0, sa_r = 8'd0, sa_rl = 8'd0, sa_rr = 8'd0;
    wire sa_ov, sa_fused, sa_abort;
    wire [3:0] sa_reas;
    static_pair_accum_v5 #(.IMG_W(16), .IMG_H(16)) u_sa_repro (
        .clk(clk), .rst_n(rst_n),
        .cfg_static_en(1'b1), .cfg_blk_sad_thresh(16'd2048), .cfg_exp_delta_max(16'd64),
        .in_frame_id(sa_fid), .in_cfg_epoch(16'd1), .in_calib_id(32'd1), .in_exposure(20'd100),
        .in_valid(sa_v), .in_sof(sa_sof), .in_eol(sa_eol),
        .in_left_y(sa_l), .in_right_y(sa_r),
        .ddr_rd_acc_l(16'd0), .ddr_rd_acc_r(16'd0),
        .ddr_rd_ref_l(sa_rl), .ddr_rd_ref_r(sa_rr),
        .out_valid(sa_ov), .out_is_fused(sa_fused),
        .out_motion_abort(sa_abort), .out_abort_reason(sa_reas)
    );

    integer pg_idx = 0;
    reg signed [15:0] row1_x0_res = 0;
    integer sgm_idx = 0, sgm_inv_won = 0;
    reg ccl_seen = 0, ccl_found_cap = 0;
    reg [19:0] ccl_area_cap = 0;
    integer sa_fused_cnt = 0, sa_abort_cnt = 0;

    always @(posedge clk) begin
        if (rst_n) begin
            if (pg_ov) begin
                if (pg_idx == 8) row1_x0_res <= pg_res; // (x=0, y=1), input q=200 -> expected res=200-103=97, buggy=200-106=94!
                pg_idx <= pg_idx + 1;
            end
            if (ccl_v) begin
                ccl_seen <= 1'b1;
                ccl_found_cap <= ccl_found;
                ccl_area_cap  <= ccl_area;
            end
            if (sgm_ov) begin
                // d=3 has C=63 (invalid), all others C=62; at x>=6 invalid d=3 wins if not masked!
                if (sgm_raw != 16'hFFFF && (sgm_raw >> 6) == 3) sgm_inv_won <= sgm_inv_won + 1;
                sgm_idx <= sgm_idx + 1;
            end
            if (sa_ov) begin
                if (sa_fused) sa_fused_cnt <= sa_fused_cnt + 1;
                if (sa_abort) sa_abort_cnt <= sa_abort_cnt + 1;
            end
        end
    end

    integer i, f, x, y;
    initial begin
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        @(negedge clk); pg_wr = 1'b1; dg_wr = 1'b1;
        @(negedge clk); pg_wr = 1'b0; dg_wr = 1'b0;
        repeat (2) @(posedge clk);

        // 1. Run Repro 1 (PlaneGate slope B=3)
        for (i = 0; i < 32; i = i + 1) begin
            @(negedge clk);
            pg_iv = 1'b1; pg_isof = (i == 0); pg_ieol = ((i % 8) == 7); pg_id = 16'd200;
        end
        @(negedge clk); pg_iv = 1'b0; pg_isof = 1'b0; pg_ieol = 1'b0;

        // 2. Run Repro 2 (Double-gate board constants with q=768 block)
        for (y = 0; y < 8; y = y + 1) begin
            for (x = 0; x < 16; x = x + 1) begin
                @(negedge clk);
                dg_iv = 1'b1; dg_isof = (x == 0 && y == 0); dg_ieol = (x == 15);
                dg_id = (x >= 4 && x <= 11 && y >= 2 && y <= 5) ? 16'd768 : 16'd400;
            end
        end
        @(negedge clk); dg_iv = 1'b0; dg_isof = 1'b0; dg_ieol = 1'b0;

        // 3. Run Repro 3 (C=63 invalid lane on d=3, previous pixels had d=3 cost=0 -> then d=3 becomes C=63 while d=4 has C=62)
        //    Wait: even simpler - make ALL lanes C=63! Valid system must output 0xFFFF; buggy v5 picks d=1 (or d=0)!
        for (i = 0; i < 128; i = i + 1) begin
            @(negedge clk);
            sgm_v = 1'b1; sgm_sof = (i == 0); sgm_eol = ((i % 16) == 15);
            // Set d=3 to C=63 (invalid), all other lanes to C=63 -> ALL invalid! Or d=3=63, others=63 except d=3
            sgm_cost = {6'd63, 6'd63, 6'd63, 6'd63, 6'd63, 6'd63, 6'd63, 6'd63};
            // On x=0..7 make d=3 low (C=0), on x=8..15 make d=3 invalid (C=63) and d=5 valid (C=62):
            // S5(d=3) gets 0 history -> 63+0... < S5(d=5) -> invalid d=3 WINS!
            if ((i % 16) < 8) begin
                sgm_cost[3*6 +: 6] = 6'd0;
                sgm_cost[5*6 +: 6] = 6'd62;
            end else begin
                sgm_cost[3*6 +: 6] = 6'd63; // INVALID!
                sgm_cost[5*6 +: 6] = 6'd62; // VALID!
            end
        end
        @(negedge clk); sgm_v = 1'b0; sgm_sof = 1'b0; sgm_eol = 1'b0;

        // 4. Run Repro 4 (static_pair_accum_v5 8 frames, frame 7 has |dL|=128, |dR|=128 on all 256 px -> SAD=65536 wraps u16 to 0!)
        for (f = 1; f <= 8; f = f + 1) begin
            for (i = 0; i < 256; i = i + 1) begin
                @(negedge clk);
                sa_v = 1'b1; sa_sof = (i == 0); sa_eol = ((i % 16) == 15);
                sa_fid = f;
                sa_rl = 8'd0; sa_rr = 8'd0;
                sa_l = (f == 8) ? 8'd128 : 8'd0;
                sa_r = (f == 8) ? 8'd128 : 8'd0;
            end
        end
        @(negedge clk); sa_v = 1'b0; sa_sof = 1'b0; sa_eol = 1'b0;

        repeat (600) @(posedge clk);

        $display("REPRO_1_PLANEGATE_SLOPE: row1_x0 res=%0d (expected=97 if C+B=103; buggy=94 if C+2B=106)", row1_x0_res);
        $display("REPRO_2_DOUBLE_GATE_CCL: pg_fg_cnt=%0d ccl_seen=%0d ccl_found=%0d ccl_area=%0d (buggy if pg>0 & ccl_found=0)", dg_fg_cnt, ccl_seen, ccl_found_cap, ccl_area_cap);
        $display("REPRO_3_INVALID_C63_WTA: sgm_rx=%0d invalid_d3_won_cnt=%0d (buggy if >0)", sgm_idx, sgm_inv_won);
        $display("REPRO_4_STATIC_SAD_WRAP: fused_px=%0d abort_px=%0d (buggy if fused>0 & abort=0 on 65536 SAD!)", sa_fused_cnt, sa_abort_cnt);
        $finish;
    end
endmodule
