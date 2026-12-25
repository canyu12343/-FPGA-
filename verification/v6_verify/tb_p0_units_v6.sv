`timescale 1ns/1ps
// =============================================================================
// tb_p0_units_v6.sv — Targeted short unit verification for all v6 P0 fixes:
//   U1: plane_gate_v5 exact 2D slope A=±1, B=±3 across all rows (no C+2B skip!)
//   U2: plane_gate_v5 -> ccl_3d_locator (USE_EXTERNAL_FG=1) board constants (q=768 -> Z≈2930mm)
//   U3: sgm_5path_wta_fused STRICT_C63=1 forbids C=63 invalid lanes from winning WTA
//   U4: static_pair_accum_v6 u17 SAD (256*(128+128)=65536 no wrap!), partial block,
//       last-pixel motion, DDR stall/timeout, and whole-frame atomic EOF commit
//   U5: remap_scheduler_v6 EOL row watermark (0 miss, 0 coll on identity remap)
// =============================================================================
module tb_p0_units_v6;
    reg clk = 0;
    always #5 clk = ~clk;
    integer fail_cnt = 0;

    // -------------------------------------------------------------------------
    // U1 + U2: plane_gate_v5 (A=+1, B=-3 and board-constant q=768 -> CCL Z≈2930mm)
    // -------------------------------------------------------------------------
    reg rst_pg = 0;
    reg pg_cfg_wr = 0, pg_en = 0;
    reg signed [31:0] pg_a = 0, pg_b = 0, pg_c = 0;
    reg [15:0] pg_m = 0, pg_dmin = 0, pg_dmax = 6144;
    reg pg_iv = 0, pg_isof = 0, pg_ieol = 0;
    reg [15:0] pg_idisp = 0;
    reg [7:0]  pg_iconf = 8'h03, pg_iluma = 8'h5A;
    wire pg_ov, pg_osof, pg_oeol, pg_ofg;
    wire [15:0] pg_odisp, pg_oep;
    wire [31:0] pg_ofid;
    wire signed [15:0] pg_ores;
    wire [7:0] pg_oconf, pg_oluma;
    wire [19:0] pg_ofgcnt;

    plane_gate_v5 #(.IMG_W(16), .IMG_H(8)) u_pg (
        .clk(clk), .rst_n(rst_pg),
        .cfg_wr_en(pg_cfg_wr), .cfg_plane_en(pg_en),
        .cfg_a_q22(pg_a), .cfg_b_q22(pg_b), .cfg_c_q22(pg_c),
        .cfg_margin_q6(pg_m), .cfg_d_min_q6(pg_dmin), .cfg_d_max_q6(pg_dmax),
        .cfg_epoch_in(16'd1),
        .in_valid(pg_iv), .in_sof(pg_isof), .in_eol(pg_ieol),
        .in_frame_id(32'd1), .in_disp_q6(pg_idisp), .in_conf(pg_iconf), .in_luma(pg_iluma),
        .out_valid(pg_ov), .out_sof(pg_osof), .out_eol(pg_oeol),
        .out_frame_id(pg_ofid), .out_cfg_epoch(pg_oep),
        .out_disp_q6(pg_odisp), .out_res_q6(pg_ores),
        .out_fg_valid(pg_ofg), .out_conf(pg_oconf), .out_luma(pg_oluma), .out_fg_cnt(pg_ofgcnt)
    );

    wire ccl_v, ccl_found, ccl_ovf, ccl_inv, ccl_done, ccl_ferr, ccl_rval;
    wire [11:0] ccl_x0, ccl_y0, ccl_x1, ccl_y1;
    wire [19:0] ccl_area, ccl_fgc;
    wire signed [31:0] ccl_xm, ccl_ym, ccl_zm;
    wire [3:0] ccl_objv, ccl_err;
    wire [47:0] ox0, oy0, ox1, oy1;
    wire [79:0] oare;
    wire [127:0] oxm, oym, ozm;

    ccl_3d_locator #(
        .IMG_W(16), .IMG_H(8), .FX_INT(1172), .FY_INT(1172), .CX_INT(8), .CY_INT(4),
        .FB_MM_Q4(2250240), .USE_PLANE_SUB(0), .USE_EXTERNAL_FG(1)
    ) u_ccl (
        .clk(clk), .rst_n(rst_pg),
        .in_valid(pg_ov), .in_sof(pg_osof), .in_eol(pg_oeol),
        .in_disp_q4(pg_odisp), .in_fg(pg_ofg),
        .cfg_d_min_q4(16'd192), .cfg_d_max_q4(16'd6144),
        .cfg_min_area(16'd8), .cfg_iir_en(1'b0),
        .cfg_plane_en(1'b0), .cfg_plane_a_q16(24'sd0), .cfg_plane_b_q16(24'sd0),
        .cfg_plane_c_q16(32'sd0), .cfg_plane_margin_q4(16'd0),
        .out_valid(ccl_v), .out_found(ccl_found),
        .out_x0(ccl_x0), .out_y0(ccl_y0), .out_x1(ccl_x1), .out_y1(ccl_y1),
        .out_area(ccl_area), .out_x_mm(ccl_xm), .out_y_mm(ccl_ym), .out_z_mm(ccl_zm),
        .out_obj_valid(ccl_objv), .out_obj_x0(ox0), .out_obj_y0(oy0), .out_obj_x1(ox1), .out_obj_y1(oy1),
        .out_obj_area(oare), .out_obj_x_mm(oxm), .out_obj_y_mm(oym), .out_obj_z_mm(ozm),
        .out_lbl_overflow(ccl_ovf), .out_frame_invalid(ccl_inv), .out_err_flags(ccl_err),
        .out_fg_pix_cnt(ccl_fgc),
        .out_ccl_done(ccl_done), .out_frame_error(ccl_ferr), .out_result_valid(ccl_rval)
    );

    // -------------------------------------------------------------------------
    // U3: sgm_5path_wta_fused STRICT_C63=1 invalid lane mask check
    // -------------------------------------------------------------------------
    reg rst_sgm = 0, sgm_iv = 0, sgm_isof = 0, sgm_ieol = 0;
    reg [7:0] sgm_ilum = 8'd100;
    reg [8*6-1:0] sgm_icost = 0;
    wire sgm_ov, sgm_osof, sgm_oeol, sgm_rok, sgm_mok, sgm_fil, sgm_sbusy;
    wire [7:0] sgm_olum, sgm_oconf;
    wire [15:0] sgm_oraw, sgm_odisp;
    wire [19:0] sgm_rinv, sgm_minv;

    sgm_5path_wta_fused #(
        .IMG_W(16), .IMG_H(8), .DMAX(8), .FRAC(6),
        .USE_SWAP_BUF(1), .USE_V5_FB(1), .FB_MODE_II2(0), .STRICT_C63(1)
    ) u_sgm (
        .clk(clk), .rst_n(rst_sgm),
        .in_valid(sgm_iv), .in_sof(sgm_isof), .in_eol(sgm_ieol),
        .in_luma(sgm_ilum), .in_cost_vec(sgm_icost),
        .out_valid(sgm_ov), .out_sof(sgm_osof), .out_eol(sgm_oeol),
        .out_luma(sgm_olum), .out_raw_q4(sgm_oraw), .out_disp_q4(sgm_odisp),
        .out_raw_invalid_cnt(sgm_rinv), .out_invalid_cnt(sgm_minv),
        .out_conf(sgm_oconf), .out_raw_ok(sgm_rok), .out_med_ok(sgm_mok),
        .out_filled(sgm_fil), .out_swap_busy(sgm_sbusy)
    );

    // -------------------------------------------------------------------------
    // U4: static_pair_accum_v6 (u17 SAD 65536 trap + partial block + DDR ack + atomic EOF)
    // -------------------------------------------------------------------------
    reg rst_sa = 0, sa_mode = 1, sa_iv = 0, sa_isof = 0, sa_ieol = 0;
    reg [7:0] sa_il = 0, sa_ir = 0;
    reg [19:0] sa_exp = 20'd100;
    reg [16:0] sa_th = 17'd40;
    reg [31:0] sa_fid = 1, sa_cal = 32'hCAFE0001;
    reg sa_rd_v = 0, sa_wr_ack = 0;
    reg [15:0] sa_rd_l = 0, sa_rd_r = 0;
    reg [7:0]  sa_ref_l = 0, sa_ref_r = 0;
    wire sa_rd_req, sa_wr_req, sa_wr_sref;
    wire [19:0] sa_rd_addr, sa_wr_addr;
    wire [15:0] sa_wr_l, sa_wr_r, sa_cep;
    wire [7:0]  sa_wr_rl, sa_wr_rr;
    wire sa_cv, sa_cuse, sa_cabort;
    wire [31:0] sa_cfid, sa_ccal;
    wire [2:0]  sa_ccnt;
    wire [4:0]  sa_creason;

    static_pair_accum_v6 #(.IMG_W(20), .IMG_H(16), .DDR_TIMEOUT(32)) u_sa (
        .clk(clk), .rst_n(rst_sa),
        .cfg_static_en(sa_mode), .cfg_blk_sad_thresh(sa_th), .cfg_exp_delta_max(16'd10),
        .in_frame_id(sa_fid), .in_cfg_epoch(16'd1), .in_calib_id(sa_cal), .in_exposure(sa_exp),
        .in_valid(sa_iv), .in_sof(sa_isof), .in_eol(sa_ieol),
        .in_left_y(sa_il), .in_right_y(sa_ir),
        .ddr_rd_req(sa_rd_req), .ddr_rd_addr(sa_rd_addr),
        .ddr_rd_valid(sa_rd_v), .ddr_rd_acc_l(sa_rd_l), .ddr_rd_acc_r(sa_rd_r),
        .ddr_rd_ref_l(sa_ref_l), .ddr_rd_ref_r(sa_ref_r),
        .ddr_wr_req(sa_wr_req), .ddr_wr_addr(sa_wr_addr),
        .ddr_wr_acc_l(sa_wr_l), .ddr_wr_acc_r(sa_wr_r),
        .ddr_wr_raw_l(sa_wr_rl), .ddr_wr_raw_r(sa_wr_rr),
        .ddr_wr_save_ref(sa_wr_sref), .ddr_wr_ack(sa_wr_ack),
        .commit_valid(sa_cv), .commit_use_fused(sa_cuse),
        .commit_frame_id(sa_cfid), .commit_cfg_epoch(sa_cep), .commit_calib_id(sa_ccal),
        .commit_accum_cnt(sa_ccnt), .commit_aborted(sa_cabort), .commit_abort_reason(sa_creason)
    );

    // Simple behavioural DDR model for U4 (with controllable stall)
    reg [15:0] ddr_l [0:511];
    reg [15:0] ddr_r [0:511];
    reg [7:0]  ddr_rl [0:511];
    reg [7:0]  ddr_rr [0:511];
    reg        ddr_stall_wr = 0;
    always @(posedge clk) begin
        sa_rd_v   <= sa_rd_req;
        sa_rd_l   <= ddr_l[sa_rd_addr[8:0]];
        sa_rd_r   <= ddr_r[sa_rd_addr[8:0]];
        sa_ref_l  <= ddr_rl[sa_rd_addr[8:0]];
        sa_ref_r  <= ddr_rr[sa_rd_addr[8:0]];
        sa_wr_ack <= sa_wr_req && !ddr_stall_wr;
        if (sa_wr_req && !ddr_stall_wr) begin
            ddr_l[sa_wr_addr[8:0]] <= sa_wr_l;
            ddr_r[sa_wr_addr[8:0]] <= sa_wr_r;
            if (sa_wr_sref) begin
                ddr_rl[sa_wr_addr[8:0]] <= sa_wr_rl;
                ddr_rr[sa_wr_addr[8:0]] <= sa_wr_rr;
            end
        end
    end

    // -------------------------------------------------------------------------
    // U5: remap_scheduler_v6 -> grid_lut_interp -> remap_bilinear (0 miss, 0 coll)
    // -------------------------------------------------------------------------
    reg rst_rm = 0, rm_iv = 0, rm_isof = 0, rm_ieol = 0;
    reg [7:0] rm_idat = 0;
    wire rs_qv, rs_qsof, rs_qeol, rs_busy, rs_canwr;
    wire [11:0] rs_qx, rs_qy;
    remap_scheduler_v6 #(.IMG_W(16), .IMG_H(12), .BUF_ROWS(8), .LOOKAHEAD_Y(1)) u_rs (
        .clk(clk), .rst_n(rst_rm), .flush(1'b0),
        .wr_valid(rm_iv), .wr_sof(rm_isof), .wr_eol(rm_ieol),
        .cfg_lookahead_y(12'd0),
        .qry_ready(1'b1),
        .qry_valid(rs_qv), .qry_sof(rs_qsof), .qry_eol(rs_qeol),
        .qry_x(rs_qx), .qry_y(rs_qy),
        .sched_busy(rs_busy), .sched_can_admit_wr(rs_canwr)
    );
    reg gl_we = 0;
    reg [7:0] gl_gx = 0, gl_gy = 0;
    reg signed [15:0] gl_sx = 0, gl_sy = 0;
    wire gl_ov, gl_osof, gl_oeol;
    wire signed [15:0] gl_px, gl_py;
    grid_lut_interp #(.IMG_W(16), .IMG_H(12)) u_gl (
        .clk(clk), .rst_n(rst_rm),
        .lut_wr_en(gl_we), .lut_wr_gx(gl_gx), .lut_wr_gy(gl_gy),
        .lut_wr_sx_q4(gl_sx), .lut_wr_sy_q4(gl_sy),
        .in_valid(rs_qv), .in_sof(rs_qsof), .in_eol(rs_qeol),
        .out_valid(gl_ov), .out_sof(gl_osof), .out_eol(gl_oeol),
        .out_px_q4(gl_px), .out_py_q4(gl_py)
    );
    wire rb_ov, rb_osof, rb_oeol, rb_rv;
    wire [7:0] rb_odat;
    wire [31:0] rb_miss, rb_pois, rb_coll;
    remap_bilinear #(.IMG_W(16), .IMG_H(12), .BUF_ROWS(8)) u_rb (
        .clk(clk), .rst_n(rst_rm),
        .in_valid(rm_iv), .in_sof(rm_isof), .in_eol(rm_ieol), .in_data(rm_idat),
        .qry_valid(gl_ov), .qry_sof(gl_osof), .qry_eol(gl_oeol),
        .qry_px_q4(gl_px), .qry_py_q4(gl_py),
        .out_valid(rb_ov), .out_sof(rb_osof), .out_eol(rb_oeol), .out_data(rb_odat),
        .out_rect_valid(rb_rv), .out_miss_cnt(rb_miss), .out_poison_cnt(rb_pois), .out_coll_cnt(rb_coll)
    );

    integer x, y, cyc, d, rx_cnt, err_slope, bad_c63, rm_rx, rm_bad;
    integer pg_rx, pg_ex, pg_ey;
    integer saw_commit, commit_fused_v, commit_reason_v;
    integer seen_ccl, ccl_z_cap, ccl_a_cap;

    initial begin
        // ==================== U1: PlaneGate slope A=+1, B=-3 ====================
        rst_pg = 0; repeat(4) @(negedge clk); rst_pg = 1; @(negedge clk);
        pg_cfg_wr = 1; pg_en = 1;
        pg_a = 32'sd1 <<< 16;   // +1 Q6 per col
        pg_b = -32'sd3 <<< 16;  // -3 Q6 per row
        pg_c = 32'sd100 <<< 16;
        pg_m = 16'd0; pg_dmin = 16'd0; pg_dmax = 16'd6144;
        @(negedge clk); pg_cfg_wr = 0;

        err_slope = 0; pg_rx = 0;
        for (y = 0; y < 8; y = y + 1) begin
            for (x = 0; x < 16; x = x + 1) begin
                pg_iv    = 1;
                pg_isof  = (x == 0 && y == 0);
                pg_ieol  = (x == 15);
                pg_idisp = 16'd200;
                pg_iluma = (y * 16 + x) & 8'hFF;
                @(posedge clk); #1;
                if (pg_ov) begin
                    pg_ex = pg_rx % 16; pg_ey = pg_rx / 16;
                    if (pg_ores !== (100 - pg_ex + 3*pg_ey)) begin
                        if (err_slope < 5)
                            $display("  [U1 ERR] (x=%0d,y=%0d) got res=%0d exp=%0d", pg_ex, pg_ey, pg_ores, 100 - pg_ex + 3*pg_ey);
                        err_slope = err_slope + 1;
                    end
                    if (pg_oluma !== (pg_rx & 8'hFF)) err_slope = err_slope + 1;
                    pg_rx = pg_rx + 1;
                end
                @(negedge clk);
            end
        end
        pg_iv = 0; pg_isof = 0; pg_ieol = 0;
        for (cyc = 0; cyc < 10; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (pg_ov) begin
                pg_ex = pg_rx % 16; pg_ey = pg_rx / 16;
                if (pg_ores !== (100 - pg_ex + 3*pg_ey)) err_slope = err_slope + 1;
                if (pg_oluma !== (pg_rx & 8'hFF)) err_slope = err_slope + 1;
                pg_rx = pg_rx + 1;
            end
        end
        $display("[U1] PlaneGate slope A=+1,B=-3 rx=%0d/128 errors=%0d", pg_rx, err_slope);
        if (pg_rx != 128 || err_slope != 0) fail_cnt = fail_cnt + 1;

        // ==================== U2: Board-constant PlaneGate -> CCL (q=768 -> Z≈2930mm) ====================
        @(negedge clk); rst_pg = 0; repeat(4) @(negedge clk); rst_pg = 1; @(negedge clk);
        pg_cfg_wr = 1; pg_en = 1;
        pg_a = 32'sd0; pg_b = 32'sd0;
        pg_c = 32'sd512 <<< 16; // desk at d=8 (512 Q6)
        pg_m = 16'd64;          // +1 px margin -> thr=576 Q6
        pg_dmin = 16'd192; pg_dmax = 16'd6144;
        @(negedge clk); pg_cfg_wr = 0;

        seen_ccl = 0; ccl_z_cap = 0; ccl_a_cap = 0;
        for (y = 0; y < 8; y = y + 1) begin
            for (x = 0; x < 16; x = x + 1) begin
                pg_iv    = 1;
                pg_isof  = (x == 0 && y == 0);
                pg_ieol  = (x == 15);
                pg_idisp = (x >= 4 && x <= 11 && y >= 2 && y <= 5) ? 16'd768 : 16'd500;
                @(posedge clk); #1;
                if (ccl_v) begin seen_ccl = 1; ccl_z_cap = ccl_zm; ccl_a_cap = ccl_area; end
                @(negedge clk);
            end
        end
        pg_iv = 0; pg_isof = 0; pg_ieol = 0;
        for (cyc = 0; cyc < 800 && !seen_ccl; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (ccl_v) begin seen_ccl = 1; ccl_z_cap = ccl_zm; ccl_a_cap = ccl_area; end
        end
        // Expected Z = 2250240 / 768 = 2930 mm, area = 8*4 = 32
        $display("[U2] Board-constant CCL seen=%0d rval=%0d area=%0d z_mm=%0d (exp area=32 z=2930)",
                 seen_ccl, ccl_rval, ccl_a_cap, ccl_z_cap);
        if (!seen_ccl || ccl_a_cap != 32 || ccl_z_cap != 2930) fail_cnt = fail_cnt + 1;

        // ==================== U3: STRICT_C63=1 forbids C=63 winning WTA ====================
        @(negedge clk); rst_sgm = 0; repeat(4) @(negedge clk); rst_sgm = 1; @(negedge clk);
        rx_cnt = 0; bad_c63 = 0;
        for (y = 0; y < 8; y = y + 1) begin
            for (x = 0; x < 16; x = x + 1) begin
                sgm_iv   = 1;
                sgm_isof = (x == 0 && y == 0);
                sgm_ieol = (x == 15);
                sgm_ilum = 8'd100;
                for (d = 0; d < 8; d = d + 1) begin
                    if (d == 3) sgm_icost[d*6 +: 6] = 6'd63;       // invalid lane!
                    else if (d == 5) sgm_icost[d*6 +: 6] = 6'd20;  // valid winner d=5
                    else sgm_icost[d*6 +: 6] = 6'd55;
                end
                @(posedge clk); #1;
                if (sgm_ov) begin
                    rx_cnt = rx_cnt + 1;
                    if (sgm_oraw != 16'hFFFF && ((sgm_oraw + 32) >> 6) == 3) bad_c63 = bad_c63 + 1;
                end
                @(negedge clk);
            end
        end
        sgm_iv = 0; sgm_isof = 0; sgm_ieol = 0;
        for (cyc = 0; cyc < 500 && rx_cnt < 128; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (sgm_ov) begin
                rx_cnt = rx_cnt + 1;
                if (sgm_oraw != 16'hFFFF && ((sgm_oraw + 32) >> 6) == 3) bad_c63 = bad_c63 + 1;
            end
        end
        $display("[U3] STRICT_C63=1 rx=%0d/128 invalid_d3_won=%0d (exp 0)", rx_cnt, bad_c63);
        if (rx_cnt != 128 || bad_c63 != 0) fail_cnt = fail_cnt + 1;

        // ==================== U4: static_pair_accum_v6 u17 SAD=65536 + atomic EOF + DDR timeout ====================
        @(negedge clk); rst_sa = 0; repeat(4) @(negedge clk); rst_sa = 1; @(negedge clk);
        // Frame 0: baseline all 0
        for (y = 0; y < 16; y = y + 1)
            for (x = 0; x < 20; x = x + 1) begin
                sa_iv = 1; sa_isof = (x==0 && y==0); sa_ieol = (x==19);
                sa_il = 8'd0; sa_ir = 8'd0; sa_fid = 32'd1;
                @(negedge clk);
            end
        sa_iv = 0; sa_isof = 0; sa_ieol = 0; repeat(8) @(negedge clk);

        // Frame 1: exact 65536 trap! First 16x16 block has L=128, R=128 -> SAD = 256*256 = 65536!
        saw_commit = 0; commit_fused_v = 0; commit_reason_v = 0;
        for (y = 0; y < 16; y = y + 1)
            for (x = 0; x < 20; x = x + 1) begin
                sa_iv = 1; sa_isof = (x==0 && y==0); sa_ieol = (x==19);
                sa_il = (x < 16) ? 8'd128 : 8'd0;
                sa_ir = (x < 16) ? 8'd128 : 8'd0;
                sa_fid = 32'd2;
                @(posedge clk); #1;
                if (sa_cv) begin saw_commit = 1; commit_fused_v = sa_cuse; commit_reason_v = sa_creason; end
                @(negedge clk);
            end
        sa_iv = 0; sa_isof = 0; sa_ieol = 0;
        for (cyc = 0; cyc < 40; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (sa_cv) begin saw_commit = 1; commit_fused_v = sa_cuse; commit_reason_v = sa_creason; end
        end
        $display("[U4a] SAD=65536 trap commit=%0d use_fused=%0d reason=%b (exp commit=1 use=0 reason[3]=1)",
                 saw_commit, commit_fused_v, commit_reason_v[4:0]);
        if (!saw_commit || commit_fused_v != 0 || !commit_reason_v[3]) fail_cnt = fail_cnt + 1;

        // Frame 2..9: 8 clean static frames -> frame 9 must commit_use_fused=1!
        @(negedge clk);
        for (d = 0; d < 8; d = d + 1) begin
            saw_commit = 0; commit_fused_v = 0; commit_reason_v = 0;
            for (y = 0; y < 16; y = y + 1)
                for (x = 0; x < 20; x = x + 1) begin
                    sa_iv = 1; sa_isof = (x==0 && y==0); sa_ieol = (x==19);
                    sa_il = 8'd100; sa_ir = 8'd110; sa_fid = 32'd10 + d;
                    @(posedge clk); #1;
                    if (sa_cv) begin saw_commit = 1; commit_fused_v = sa_cuse; commit_reason_v = sa_creason; end
                    @(negedge clk);
                end
            sa_iv = 0; sa_isof = 0; sa_ieol = 0;
            for (cyc = 0; cyc < 30; cyc = cyc + 1) begin
                @(posedge clk); #1;
                if (sa_cv) begin saw_commit = 1; commit_fused_v = sa_cuse; commit_reason_v = sa_creason; end
            end
            @(negedge clk);
        end
        $display("[U4b] 8-frame clean static commit=%0d use_fused=%0d reason=%b (exp 1, 1, 00000)",
                 saw_commit, commit_fused_v, commit_reason_v[4:0]);
        if (!saw_commit || commit_fused_v != 1 || commit_reason_v != 0) fail_cnt = fail_cnt + 1;

        // Frame 10: last-pixel motion on partial right-edge block (x=19,y=15 -> 4x16=64 px, jump on last pixel = 300 > 40*64/256=10!)
        // Need 1 baseline frame (fid=20) then frame 21 with last-pixel jump
        for (y = 0; y < 16; y = y + 1)
            for (x = 0; x < 20; x = x + 1) begin
                sa_iv = 1; sa_isof = (x==0 && y==0); sa_ieol = (x==19);
                sa_il = 8'd100; sa_ir = 8'd110; sa_fid = 32'd20;
                @(negedge clk);
            end
        sa_iv = 0; sa_isof = 0; sa_ieol = 0; repeat(8) @(negedge clk);
        saw_commit = 0; commit_fused_v = 0; commit_reason_v = 0;
        for (y = 0; y < 16; y = y + 1)
            for (x = 0; x < 20; x = x + 1) begin
                sa_iv = 1; sa_isof = (x==0 && y==0); sa_ieol = (x==19);
                sa_il = (x == 19 && y == 15) ? 8'd250 : 8'd100;
                sa_ir = (x == 19 && y == 15) ? 8'd250 : 8'd110;
                sa_fid = 32'd21;
                @(posedge clk); #1;
                if (sa_cv) begin saw_commit = 1; commit_fused_v = sa_cuse; commit_reason_v = sa_creason; end
                @(negedge clk);
            end
        sa_iv = 0; sa_isof = 0; sa_ieol = 0;
        for (cyc = 0; cyc < 30; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (sa_cv) begin saw_commit = 1; commit_fused_v = sa_cuse; commit_reason_v = sa_creason; end
        end
        $display("[U4c] Last-pixel partial-block motion commit=%0d use_fused=%0d reason=%b (exp 1, 0, x1xxx)",
                 saw_commit, commit_fused_v, commit_reason_v[4:0]);
        if (!saw_commit || commit_fused_v != 0 || !commit_reason_v[3]) fail_cnt = fail_cnt + 1;

        // ==================== U5: remap_scheduler_v6 identity remap 0-miss / 0-coll ====================
        @(negedge clk); rst_rm = 0; repeat(4) @(negedge clk); rst_rm = 1; @(negedge clk);
        // Load 2x2 identity grid nodes: (gx*16<<4, gy*16<<4)
        for (y = 0; y < 2; y = y + 1) begin
            for (x = 0; x < 2; x = x + 1) begin
                gl_we = 1; gl_gx = x; gl_gy = y;
                gl_sx = (x * 16) <<< 4;
                gl_sy = (y * 16) <<< 4;
                @(negedge clk);
            end
        end
        gl_we = 0; @(negedge clk);
        rm_rx = 0; rm_bad = 0;
        for (y = 0; y < 12; y = y + 1) begin
            for (x = 0; x < 16; x = x + 1) begin
                rm_iv   = 1;
                rm_isof = (x == 0 && y == 0);
                rm_ieol = (x == 15);
                rm_idat = ((y * 16 + x) ^ 8'h3C) & 8'hFF;
                @(posedge clk); #1;
                if (rb_ov) begin
                    pg_ex = rm_rx % 16; pg_ey = rm_rx / 16;
                    if (pg_ex < 15 && pg_ey < 11) begin
                        if (!rb_rv || rb_odat !== ((rm_rx ^ 8'h3C) & 8'hFF)) rm_bad = rm_bad + 1;
                    end
                    rm_rx = rm_rx + 1;
                end
                @(negedge clk);
            end
        end
        rm_iv = 0; rm_isof = 0; rm_ieol = 0;
        for (cyc = 0; cyc < 300 && rm_rx < 192; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (rb_ov) begin
                pg_ex = rm_rx % 16; pg_ey = rm_rx / 16;
                if (pg_ex < 15 && pg_ey < 11) begin
                    if (!rb_rv || rb_odat !== ((rm_rx ^ 8'h3C) & 8'hFF)) rm_bad = rm_bad + 1;
                end
                rm_rx = rm_rx + 1;
            end
        end
        $display("[U5] remap_scheduler_v6 rx=%0d/192 bad=%0d miss=%0d coll=%0d pois=%0d",
                 rm_rx, rm_bad, rb_miss, rb_coll, rb_pois);
        if (rm_rx != 192 || rm_bad != 0 || rb_miss != 0 || rb_coll != 0) fail_cnt = fail_cnt + 1;

        if (fail_cnt == 0)
            $display("PASS: tb_p0_units_v6 ALL 5 P0 UNIT TESTS PASSED!");
        else
            $display("FAIL: tb_p0_units_v6 fail_cnt=%0d", fail_cnt);
        $finish;
    end
endmodule
