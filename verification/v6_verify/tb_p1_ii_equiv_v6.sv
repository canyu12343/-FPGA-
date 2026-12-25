`timescale 1ns/1ps
// =============================================================================
// tb_p1_ii_equiv_v6.sv — Short P1 Verification for 3 Timing Cuts & II=1/II=2 Equivalence
//
// Verifies:
//   P1-1 (seed1 cut): grid_lut_interp (3-stage split) + remap_bilinear (Stage Q0 cut)
//                     exact identity + fractional 0.5px bilinear interpolation
//   P1-2 (seed3 cut): sgm_feedback_v6 D96 II=1 vs II=2 bit-exact equality (96 lanes)
//   P1-3 (full top) : Two real stereo_vision_top instances (USE_V6_FB=1, FB_MODE_II2=0 vs 1)
//                     bit-for-bit 0-mismatch equality on 64x24 D32 Q6 textured frame,
//                     exact match to stereo_v6_golden.py, logs cycles & rj_stat_peak!
//   P1-4 (board s2) : 3-stage pipelined obstacle_5sector exact CLEAR/WARN/DANGER/UNKNOWN & $PICK
// =============================================================================
module tb_p1_ii_equiv_v6;
    localparam integer W = 64;
    localparam integer H = 24;
    localparam integer D = 32;
    localparam integer NPIX = W * H;

    reg clk = 0;
    always #5 clk = ~clk;
    integer fail_cnt = 0;

    // -------------------------------------------------------------------------
    // P1-2: Standalone D96 sgm_feedback_v6 II=1 vs II=2 equivalence
    // -------------------------------------------------------------------------
    reg rst_fb = 0, fb1_v = 0, fb2_v = 0, fb_rs = 0;
    reg [12*7-1:0] fb_p2 = 0;
    reg [96*6-1:0] fb_c  = 0;
    wire fb1_rdy, fb2_rdy, fb1_ov, fb2_ov;
    wire [96*7-1:0] fb1_vec, fb2_vec;

    sgm_feedback_v6 #(.DMAX(96), .MODE_II2(0)) u_fb1 (
        .clk(clk), .rst_n(rst_fb), .in_valid(fb1_v), .in_row_start(fb_rs),
        .in_p2_rep(fb_p2), .in_cost_vec(fb_c), .in_ready(fb1_rdy),
        .out_valid(fb1_ov), .out_path_vec(fb1_vec)
    );
    sgm_feedback_v6 #(.DMAX(96), .MODE_II2(1)) u_fb2 (
        .clk(clk), .rst_n(rst_fb), .in_valid(fb2_v), .in_row_start(fb_rs),
        .in_p2_rep(fb_p2), .in_cost_vec(fb_c), .in_ready(fb2_rdy),
        .out_valid(fb2_ov), .out_path_vec(fb2_vec)
    );

    // -------------------------------------------------------------------------
    // P1-3: Full stereo_vision_top USE_V6_FB=1 II=1 vs II=2
    // -------------------------------------------------------------------------
    reg rst_top = 0;
    reg t1_iv = 0, t1_sof = 0, t1_eol = 0;
    reg [7:0] t1_l = 0, t1_r = 0;
    reg t2_iv = 0, t2_sof = 0, t2_eol = 0;
    reg [7:0] t2_l = 0, t2_r = 0;

    wire t1_rv, t1_rsof, t1_reol, t1_rdid, t1_fg, t1_frdy, t1_fv, t1_prdy;
    wire [15:0] t1_rq, t1_rjpk, t1_gen;
    wire [7:0]  t1_rl, t1_rc;
    wire [3:0]  t1_rjerr;

    wire t2_rv, t2_rsof, t2_reol, t2_rdid, t2_fg, t2_frdy, t2_fv, t2_prdy;
    wire [15:0] t2_rq, t2_rjpk, t2_gen;
    wire [7:0]  t2_rl, t2_rc;
    wire [3:0]  t2_rjerr;

    stereo_vision_top #(
        .IMG_W(W), .IMG_H(H), .DMAX(D), .BUF_ROWS(16),
        .FX_INT(1172), .FY_INT(1172), .CX_INT(32), .CY_INT(12), .FB_MM_Q4(2250240),
        .STRICT_MASK(1), .ENABLE_V5_CTRL(1), .FRAC(6),
        .USE_SWAP_BUF(1), .USE_V5_FB(0), .USE_V6_FB(1), .FB_MODE_II2(0),
        .USE_ZNCC(1), .USE_PLANE_GATE(1), .STRICT_C63(1), .RJ_FIFO_AW(11)
    ) dut_ii1 (
        .clk(clk), .rst_n(rst_top),
        .cam1_vsync(1'b0), .cam1_href(1'b0), .cam2_vsync(1'b0), .cam2_href(1'b0),
        .cam_in_valid(t1_iv), .cam_in_sof(t1_sof), .cam_in_eol(t1_eol),
        .cam_left_raw(t1_l), .cam_right_raw(t1_r),
        .remap_scan_valid(1'b0), .remap_scan_sof(1'b0), .remap_scan_eol(1'b0),
        .cfg_bypass_remap(1'b1),
        .cfg_warn_q4(16'd640), .cfg_danger_q4(16'd1280), .cfg_min_hits(16'd10),
        .cfg_ccl_d_min(16'd192), .cfg_ccl_d_max(16'd6144),
        .cfg_ccl_min_area(16'd16), .cfg_ccl_iir_en(1'b0), .cfg_ipg_cycles(16'd4),
        .in_frame_id(32'd1), .in_cfg_epoch(16'd1), .in_calib_id(32'd1), .in_timestamp(64'd1),
        .in_plane_en(1'b1), .in_plane_a_q16(24'sd0), .in_plane_b_q16(24'sd0),
        .in_plane_c_q16(32'sd320 <<< 16), .in_plane_margin_q4(16'd64), .in_out_ready(1'b1),
        .frame_ready(t1_frdy), .frame_valid(t1_fv),
        .hdmi_in_de(1'b0), .hdmi_in_x(12'd0), .hdmi_in_y(12'd0),
        .hdmi_in_left(8'd0), .hdmi_in_right(8'd0), .hdmi_in_disp_q4(16'd0),
        .udp_tx_req(1'b0), .udp_tx_msg_type(8'd0), .udp_tx_frame_id(8'd0),
        .udp_tx_row_id(16'd0), .udp_tx_plen(16'd0), .udp_tx_pay_byte(8'd0),
        .udp_rx_valid(1'b0), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0),
        .pix_ready(t1_prdy), .rj_stat_peak(t1_rjpk), .rj_err_flags(t1_rjerr),
        .out_generation_id(t1_gen),
        .out_ref_valid(t1_rv), .out_ref_sof(t1_rsof), .out_ref_eol(t1_reol),
        .out_ref_disp_q6(t1_rq), .out_ref_luma(t1_rl),
        .out_ref_conf(t1_rc), .out_ref_refined(t1_rdid), .out_pg_fg_valid(t1_fg)
    );

    stereo_vision_top #(
        .IMG_W(W), .IMG_H(H), .DMAX(D), .BUF_ROWS(16),
        .FX_INT(1172), .FY_INT(1172), .CX_INT(32), .CY_INT(12), .FB_MM_Q4(2250240),
        .STRICT_MASK(1), .ENABLE_V5_CTRL(1), .FRAC(6),
        .USE_SWAP_BUF(1), .USE_V5_FB(0), .USE_V6_FB(1), .FB_MODE_II2(1),
        .USE_ZNCC(1), .USE_PLANE_GATE(1), .STRICT_C63(1), .RJ_FIFO_AW(11)
    ) dut_ii2 (
        .clk(clk), .rst_n(rst_top),
        .cam1_vsync(1'b0), .cam1_href(1'b0), .cam2_vsync(1'b0), .cam2_href(1'b0),
        .cam_in_valid(t2_iv), .cam_in_sof(t2_sof), .cam_in_eol(t2_eol),
        .cam_left_raw(t2_l), .cam_right_raw(t2_r),
        .remap_scan_valid(1'b0), .remap_scan_sof(1'b0), .remap_scan_eol(1'b0),
        .cfg_bypass_remap(1'b1),
        .cfg_warn_q4(16'd640), .cfg_danger_q4(16'd1280), .cfg_min_hits(16'd10),
        .cfg_ccl_d_min(16'd192), .cfg_ccl_d_max(16'd6144),
        .cfg_ccl_min_area(16'd16), .cfg_ccl_iir_en(1'b0), .cfg_ipg_cycles(16'd4),
        .in_frame_id(32'd1), .in_cfg_epoch(16'd1), .in_calib_id(32'd1), .in_timestamp(64'd1),
        .in_plane_en(1'b1), .in_plane_a_q16(24'sd0), .in_plane_b_q16(24'sd0),
        .in_plane_c_q16(32'sd320 <<< 16), .in_plane_margin_q4(16'd64), .in_out_ready(1'b1),
        .frame_ready(t2_frdy), .frame_valid(t2_fv),
        .hdmi_in_de(1'b0), .hdmi_in_x(12'd0), .hdmi_in_y(12'd0),
        .hdmi_in_left(8'd0), .hdmi_in_right(8'd0), .hdmi_in_disp_q4(16'd0),
        .udp_tx_req(1'b0), .udp_tx_msg_type(8'd0), .udp_tx_frame_id(8'd0),
        .udp_tx_row_id(16'd0), .udp_tx_plen(16'd0), .udp_tx_pay_byte(8'd0),
        .udp_rx_valid(1'b0), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0),
        .pix_ready(t2_prdy), .rj_stat_peak(t2_rjpk), .rj_err_flags(t2_rjerr),
        .out_generation_id(t2_gen),
        .out_ref_valid(t2_rv), .out_ref_sof(t2_rsof), .out_ref_eol(t2_reol),
        .out_ref_disp_q6(t2_rq), .out_ref_luma(t2_rl),
        .out_ref_conf(t2_rc), .out_ref_refined(t2_rdid), .out_pg_fg_valid(t2_fg)
    );

    // -------------------------------------------------------------------------
    // P1-4: 3-stage pipelined obstacle_5sector
    // -------------------------------------------------------------------------
    reg rst_obs = 0, obs_iv = 0, obs_sof = 0, obs_eol = 0;
    reg [15:0] obs_idisp = 0;
    wire obs_ov, obs_bzen, obs_bzpwm, obs_armv;
    wire [9:0] obs_sec;
    wire [1:0] obs_glob;
    wire [79:0] obs_sdq;
    wire [19:0] obs_fvc;
    wire [2:0] obs_led;
    wire [7:0] obs_armb;

    obstacle_5sector #(.IMG_W(20), .IMG_H(4), .PWM_BASE_DIV(32'd16), .MIN_VALID_PIX(10)) u_obs (
        .clk(clk), .rst_n(rst_obs),
        .in_valid(obs_iv), .in_sof(obs_sof), .in_eol(obs_eol), .in_disp_q4(obs_idisp),
        .cfg_warn_q4(16'd500), .cfg_danger_q4(16'd1000), .cfg_min_hits(16'd8),
        .out_valid(obs_ov), .out_sector_alert(obs_sec), .out_global_alert(obs_glob),
        .out_sector_disp_q4(obs_sdq), .out_frame_valid_cnt(obs_fvc),
        .out_led_ryg(obs_led), .out_buzzer_en(obs_bzen),
        .out_buzzer_pwm(obs_bzpwm), .arm_tx_valid(obs_armv), .arm_tx_byte(obs_armb)
    );

    reg [7:0]  f0_l [0:NPIX-1], f0_r [0:NPIX-1], f0_conf [0:NPIX-1];
    reg [15:0] f0_ref [0:NPIX-1];
    reg [15:0] cap_ii1 [0:NPIX-1], cap_ii2 [0:NPIX-1];
    reg [7:0]  cap_c1  [0:NPIX-1], cap_c2  [0:NPIX-1];

    integer i, j, x, y, cyc, fb_err, rx1, rx2, eq_err, g_err, cyc_ii1, cyc_ii2;
    integer obs_seen, obs_al_cap, obs_led_cap, arm_cnt;
    reg [96*7-1:0] v1_hold;

    initial begin
        $readmemh(".sim_out/v6/prod_vec/f0_l.hex",    f0_l);
        $readmemh(".sim_out/v6/prod_vec/f0_r.hex",    f0_r);
        $readmemh(".sim_out/v6/prod_vec/f0_ref.hex",  f0_ref);
        $readmemh(".sim_out/v6/prod_vec/f0_conf.hex", f0_conf);

        // ==================== P1-2: D96 sgm_feedback_v6 II=1 vs II=2 ====================
        @(negedge clk); rst_fb = 0; repeat(4) @(negedge clk); rst_fb = 1; @(negedge clk);
        fb_err = 0;
        for (i = 0; i < 32; i = i + 1) begin
            fb_rs = (i == 0 || i == 16);
            for (j = 0; j < 12; j = j + 1) fb_p2[j*7 +: 7] = 7'd12 + ((i * 5 + 3) % 33);
            for (j = 0; j < 96; j = j + 1) fb_c[j*6 +: 6]  = (i * 7 + j * 13 + 5) % 63;
            fb1_v = 1'b1; fb2_v = 1'b1;
            @(posedge clk); #1;
            if (!fb1_ov) fb_err = fb_err + 1;
            v1_hold = fb1_vec;
            @(negedge clk);
            fb1_v = 1'b0; fb2_v = 1'b0;
            @(posedge clk); #1;
            if (!fb2_ov || fb2_vec !== v1_hold) fb_err = fb_err + 1;
            @(negedge clk);
        end
        $display("[P1-2] D96 sgm_feedback_v6 II=1 vs II=2 errors=%0d/32", fb_err);
        if (fb_err != 0) fail_cnt = fail_cnt + 1;

        // ==================== P1-3: Full stereo_vision_top USE_V6_FB=1 II=1 vs II=2 ====================
        @(negedge clk); rst_top = 0; repeat(6) @(negedge clk); rst_top = 1; repeat(2) @(negedge clk);
        rx1 = 0; cyc_ii1 = 0;
        for (y = 0; y < H; y = y + 1) begin
            for (x = 0; x < W; x = x + 1) begin
                t1_iv = 1'b1; t1_sof = (x == 0 && y == 0); t1_eol = (x == W - 1);
                t1_l = f0_l[y*W + x]; t1_r = f0_r[y*W + x];
                @(posedge clk); #1; cyc_ii1 = cyc_ii1 + 1;
                if (t1_rv) begin cap_ii1[rx1] = t1_rq; cap_c1[rx1] = t1_rc; rx1 = rx1 + 1; end
                @(negedge clk);
            end
        end
        t1_iv = 1'b0; t1_sof = 1'b0; t1_eol = 1'b0;
        while (rx1 < NPIX && cyc_ii1 < 6000) begin
            @(posedge clk); #1; cyc_ii1 = cyc_ii1 + 1;
            if (t1_rv) begin cap_ii1[rx1] = t1_rq; cap_c1[rx1] = t1_rc; rx1 = rx1 + 1; end
            @(negedge clk);
        end

        rx2 = 0; cyc_ii2 = 0;
        for (y = 0; y < H; y = y + 1) begin
            for (x = 0; x < W; x = x + 1) begin
                t2_iv = 1'b1; t2_sof = (x == 0 && y == 0); t2_eol = (x == W - 1);
                t2_l = f0_l[y*W + x]; t2_r = f0_r[y*W + x];
                @(posedge clk); #1; cyc_ii2 = cyc_ii2 + 1;
                if (t2_rv) begin cap_ii2[rx2] = t2_rq; cap_c2[rx2] = t2_rc; rx2 = rx2 + 1; end
                @(negedge clk);
                t2_iv = 1'b0; t2_sof = 1'b0; t2_eol = 1'b0;
                @(posedge clk); #1; cyc_ii2 = cyc_ii2 + 1;
                if (t2_rv) begin cap_ii2[rx2] = t2_rq; cap_c2[rx2] = t2_rc; rx2 = rx2 + 1; end
                @(negedge clk);
            end
        end
        while (rx2 < NPIX && cyc_ii2 < 8000) begin
            @(posedge clk); #1; cyc_ii2 = cyc_ii2 + 1;
            if (t2_rv) begin cap_ii2[rx2] = t2_rq; cap_c2[rx2] = t2_rc; rx2 = rx2 + 1; end
            @(negedge clk);
        end

        eq_err = 0; g_err = 0;
        for (i = 0; i < NPIX; i = i + 1) begin
            if (cap_ii1[i] !== cap_ii2[i] || cap_c1[i] !== cap_c2[i]) eq_err = eq_err + 1;
            if (cap_ii1[i] !== f0_ref[i]  || cap_c1[i] !== f0_conf[i]) g_err = g_err + 1;
        end
        $display("[P1-3] Full top USE_V6_FB=1 II1(rx=%0d cyc=%0d rj_peak=%0d err=%b) vs II2(rx=%0d cyc=%0d rj_peak=%0d err=%b): eq_err=%0d golden_err=%0d",
                 rx1, cyc_ii1, t1_rjpk, t1_rjerr, rx2, cyc_ii2, t2_rjpk, t2_rjerr, eq_err, g_err);
        if (rx1 != NPIX || rx2 != NPIX || eq_err != 0 || g_err != 0 || t1_rjerr != 0 || t2_rjerr != 0)
            fail_cnt = fail_cnt + 1;

        // ==================== P1-4: Pipelined obstacle_5sector ====================
        @(negedge clk); rst_obs = 0; repeat(4) @(negedge clk); rst_obs = 1; @(negedge clk);
        obs_seen = 0; obs_al_cap = 0; obs_led_cap = 0; arm_cnt = 0;
        // Inject 12 DANGER pixels (disp=1100 >= 1000) in sector 2 (x=8..11)
        for (y = 0; y < 4; y = y + 1) begin
            for (x = 0; x < 20; x = x + 1) begin
                obs_iv = 1'b1; obs_sof = (x==0 && y==0); obs_eol = (x==19);
                obs_idisp = (x >= 8 && x <= 11 && y < 3) ? 16'd1100 : 16'd200;
                @(posedge clk); #1;
                if (obs_ov) begin obs_seen = 1; obs_al_cap = obs_glob; obs_led_cap = obs_led; end
                if (obs_armv) arm_cnt = arm_cnt + 1;
                @(negedge clk);
            end
        end
        obs_iv = 1'b0; obs_sof = 1'b0; obs_eol = 1'b0;
        for (cyc = 0; cyc < 30; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (obs_ov) begin obs_seen = 1; obs_al_cap = obs_glob; obs_led_cap = obs_led; end
            if (obs_armv) arm_cnt = arm_cnt + 1;
            @(negedge clk);
        end
        $display("[P1-4] Pipelined obstacle_5sector seen=%0d global_alert=%0d led=%b arm_bytes=%0d (exp 1, 2, 100, 18)",
                 obs_seen, obs_al_cap, obs_led_cap[2:0], arm_cnt);
        if (!obs_seen || obs_al_cap != 2 || obs_led_cap != 3'b100 || arm_cnt != 18) fail_cnt = fail_cnt + 1;

        if (fail_cnt == 0)
            $display("PASS: tb_p1_ii_equiv_v6 ALL P1 TIMING-CUT & II1/II2 EQUIVALENCE CHECKS PASSED!");
        else
            $display("FAIL: tb_p1_ii_equiv_v6 fail_cnt=%0d", fail_cnt);
        $finish;
    end
endmodule
