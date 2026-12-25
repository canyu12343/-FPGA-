`timescale 1ns/1ps
module tb_ccl_v5;
    reg clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt = 0;

    // -------------------------------------------------------------------------
    // Instance 1: 512x16 general stress (254/255/256 labels, 240x16 stripes,
    //             long-chain UF, snake, back-to-back same-label, >512 eq bridges)
    // -------------------------------------------------------------------------
    reg rst1 = 1'b0, v1 = 1'b0, sof1 = 1'b0, eol1 = 1'b0;
    reg [15:0] d1 = 16'hFFFF;
    reg iir1 = 1'b0;
    wire ov1, of1, olov1, ofinv1;
    wire [3:0] oov1, oerr1;
    wire [11:0] ox0_1, oy0_1, ox1_1, oy1_1;
    wire [19:0] oa1, ofg1;
    wire signed [31:0] oxm1, oym1, ozm1;
    wire [47:0] oox0_1, ooy0_1, oox1_1, ooy1_1;
    wire [79:0] ooa1;
    wire [127:0] ooxm1, ooym1, oozm1;

    ccl_3d_locator #(
        .IMG_W(512), .IMG_H(16),
        .FX_INT(586), .FY_INT(586), .CX_INT(256), .CY_INT(8),
        .FB_MM_Q4(281280), .USE_PLANE_SUB(0)
    ) u_main (
        .clk(clk), .rst_n(rst1),
        .in_valid(v1), .in_sof(sof1), .in_eol(eol1), .in_disp_q4(d1),
        .cfg_d_min_q4(16'd16), .cfg_d_max_q4(16'd65000), .cfg_min_area(16'd1), .cfg_iir_en(iir1),
        .cfg_plane_en(1'b0), .cfg_plane_a_q16(24'sd0), .cfg_plane_b_q16(24'sd0),
        .cfg_plane_c_q16(32'sd0), .cfg_plane_margin_q4(16'd0),
        .out_valid(ov1), .out_found(of1),
        .out_x0(ox0_1), .out_y0(oy0_1), .out_x1(ox1_1), .out_y1(oy1_1),
        .out_area(oa1), .out_x_mm(oxm1), .out_y_mm(oym1), .out_z_mm(ozm1),
        .out_obj_valid(oov1), .out_obj_x0(oox0_1), .out_obj_y0(ooy0_1),
        .out_obj_x1(oox1_1), .out_obj_y1(ooy1_1), .out_obj_area(ooa1),
        .out_obj_x_mm(ooxm1), .out_obj_y_mm(ooym1), .out_obj_z_mm(oozm1),
        .out_lbl_overflow(olov1), .out_frame_invalid(ofinv1),
        .out_err_flags(oerr1), .out_fg_pix_cnt(ofg1)
    );

    // -------------------------------------------------------------------------
    // Instance 2: Full 1280x720 Q6 D96 (tests u34 sumD & u20 area & FB_MM_Q6)
    // -------------------------------------------------------------------------
    reg rst2 = 1'b0, v2 = 1'b0, sof2 = 1'b0, eol2 = 1'b0;
    reg [15:0] d2 = 16'hFFFF;
    wire ov2, of2, olov2, ofinv2;
    wire [3:0] oov2, oerr2;
    wire [11:0] ox0_2, oy0_2, ox1_2, oy1_2;
    wire [19:0] oa2, ofg2;
    wire signed [31:0] oxm2, oym2, ozm2;

    ccl_3d_locator #(
        .IMG_W(1280), .IMG_H(720),
        .FX_INT(1172), .FY_INT(1172), .CX_INT(640), .CY_INT(360),
        .FB_MM_Q4(2250240), .USE_PLANE_SUB(0)
    ) u_720p (
        .clk(clk), .rst_n(rst2),
        .in_valid(v2), .in_sof(sof2), .in_eol(eol2), .in_disp_q4(d2),
        .cfg_d_min_q4(16'd16), .cfg_d_max_q4(16'd65000), .cfg_min_area(16'd1), .cfg_iir_en(1'b0),
        .cfg_plane_en(1'b0), .cfg_plane_a_q16(24'sd0), .cfg_plane_b_q16(24'sd0),
        .cfg_plane_c_q16(32'sd0), .cfg_plane_margin_q4(16'd0),
        .out_valid(ov2), .out_found(of2),
        .out_x0(ox0_2), .out_y0(oy0_2), .out_x1(ox1_2), .out_y1(oy1_2),
        .out_area(oa2), .out_x_mm(oxm2), .out_y_mm(oym2), .out_z_mm(ozm2),
        .out_obj_valid(oov2), .out_lbl_overflow(olov2), .out_frame_invalid(ofinv2),
        .out_err_flags(oerr2), .out_fg_pix_cnt(ofg2)
    );

    // -------------------------------------------------------------------------
    // Instance 3: Small EQ FIFO (16 deep) to force eq_fifo overflow explicitly
    // -------------------------------------------------------------------------
    reg rst3 = 1'b0, v3 = 1'b0, sof3 = 1'b0, eol3 = 1'b0;
    reg [15:0] d3 = 16'hFFFF;
    wire ov3, of3, olov3, ofinv3;
    wire [3:0] oov3, oerr3;

    ccl_3d_locator #(
        .IMG_W(128), .IMG_H(4),
        .FX_INT(586), .FY_INT(586), .CX_INT(64), .CY_INT(2),
        .FB_MM_Q4(281280), .USE_PLANE_SUB(0),
        .RUN_FIFO_AW(6), .EQ_FIFO_AW(4)
    ) u_ovf (
        .clk(clk), .rst_n(rst3),
        .in_valid(v3), .in_sof(sof3), .in_eol(eol3), .in_disp_q4(d3),
        .cfg_d_min_q4(16'd16), .cfg_d_max_q4(16'd65000), .cfg_min_area(16'd1), .cfg_iir_en(1'b0),
        .cfg_plane_en(1'b0), .cfg_plane_a_q16(24'sd0), .cfg_plane_b_q16(24'sd0),
        .cfg_plane_c_q16(32'sd0), .cfg_plane_margin_q4(16'd0),
        .out_valid(ov3), .out_found(of3),
        .out_obj_valid(oov3), .out_lbl_overflow(olov3), .out_frame_invalid(ofinv3),
        .out_err_flags(oerr3)
    );

    reg [15:0] img1 [0:15][0:511];

    task clear_img1;
        integer r, c;
        begin
            for (r = 0; r < 16; r = r + 1)
                for (c = 0; c < 512; c = c + 1)
                    img1[r][c] = 16'hFFFF;
        end
    endtask

    task run_img1(output integer cyc_done, output integer sum_ram_area);
        integer r, c, w, lbl;
        begin
            cyc_done = -1;
            for (r = 0; r < 16; r = r + 1) begin
                for (c = 0; c < 512; c = c + 1) begin
                    @(negedge clk);
                    v1   = 1'b1;
                    sof1 = (r == 0 && c == 0);
                    eol1 = (c == 511);
                    d1   = img1[r][c];
                end
            end
            @(negedge clk);
            v1 = 1'b0; sof1 = 1'b0; eol1 = 1'b0; d1 = 16'hFFFF;
            for (w = 0; w < 20000; w = w + 1) begin
                @(posedge clk);
                if (ov1) begin
                    cyc_done = w;
                    w = 20000;
                end
            end
            sum_ram_area = 0;
            for (lbl = 1; lbl <= 255; lbl = lbl + 1) begin
                if (u_main.lbl_inited[lbl])
                    sum_ram_area = sum_ram_area + u_main.stats_ram[lbl][115:96];
            end
        end
    endtask

    integer cyc, s_area, r, c, exp_area, exp_sx, exp_sy, exp_sd;
    integer z_prev;

    initial begin
        rst1 = 1'b0; rst2 = 1'b0; rst3 = 1'b0;
        repeat (5) @(posedge clk);
        rst1 = 1'b1; rst2 = 1'b1; rst3 = 1'b1;
        repeat (2) @(posedge clk);

        // ---- TEST 1: 254 isolated labels ----
        clear_img1();
        for (c = 0; c < 254; c = c + 1) img1[0][c*2] = 16'd180;
        run_img1(cyc, s_area);
        if (cyc < 0 || ofinv1 !== 1'b0 || of1 !== 1'b1 || s_area !== 254 || ofg1 !== 20'd254) begin
            $display("FAIL T1 (254 labels): cyc=%0d inv=%b found=%b s_area=%0d fg=%0d", cyc, ofinv1, of1, s_area, ofg1);
            err_cnt = err_cnt + 1;
        end else $display("PASS T1 (254 labels): cyc=%0d s_area=%0d", cyc, s_area);

        // ---- TEST 2: 255 isolated labels (MUST NOT hang!) + B=30mm scale check (d=180 -> Z=1562mm) ----
        clear_img1();
        for (c = 0; c < 255; c = c + 1) img1[0][c*2] = 16'd180;
        run_img1(cyc, s_area);
        if (cyc < 0 || ofinv1 !== 1'b0 || of1 !== 1'b1 || s_area !== 255 || (ozm1 < 1562 || ozm1 > 1563)) begin
            $display("FAIL T2 (255 labels + B30 Z): cyc=%0d inv=%b found=%b s_area=%0d Z=%0d", cyc, ofinv1, of1, s_area, ozm1);
            err_cnt = err_cnt + 1;
        end else $display("PASS T2 (255 labels + B30 Z=1562mm): cyc=%0d s_area=%0d Z=%0d", cyc, s_area, ozm1);
        z_prev = ozm1;

        // ---- TEST 3: 256 labels -> sticky overflow, NO valid publish, NO IIR history corruption ----
        iir1 = 1'b1;
        clear_img1();
        for (c = 0; c < 256; c = c + 1) img1[0][c*2] = 16'd400;
        run_img1(cyc, s_area);
        if (cyc < 0 || ofinv1 !== 1'b1 || olov1 !== 1'b1 || oerr1[0] !== 1'b1 || of1 !== 1'b0 || oov1 !== 4'd0 || u_main.prev_zm[0] !== z_prev) begin
            $display("FAIL T3 (256 overflow): cyc=%0d inv=%b ov=%b err=%b found=%b objv=%b prev_z=%0d(exp %0d)",
                     cyc, ofinv1, olov1, oerr1, of1, oov1, u_main.prev_zm[0], z_prev);
            err_cnt = err_cnt + 1;
        end else $display("PASS T3 (256 overflow cleanly suppressed): cyc=%0d err=%b", cyc, oerr1);
        iir1 = 1'b0;

        // ---- TEST 4: 240 vertical stripes x 16 rows (exact 3840 area, zero FIFO drop!) ----
        clear_img1();
        for (r = 0; r < 16; r = r + 1)
            for (c = 0; c < 240; c = c + 1)
                img1[r][c*2] = 16'd200;
        run_img1(cyc, s_area);
        if (cyc < 0 || ofinv1 !== 1'b0 || s_area !== 3840 || ofg1 !== 20'd3840 || oa1 !== 20'd16) begin
            $display("FAIL T4 (240x16 stripes): cyc=%0d inv=%b s_area=%0d fg=%0d oa1=%0d", cyc, ofinv1, s_area, ofg1, oa1);
            err_cnt = err_cnt + 1;
        end else $display("PASS T4 (240x16 stripes exact 3840): cyc=%0d s_area=%0d oa1=%0d", cyc, s_area, oa1);

        // ---- TEST 5: Long-chain Union-Find + Serpentine Snake + Consecutive Same-Label Forwarding ----
        clear_img1();
        exp_area = 0; exp_sx = 0; exp_sy = 0; exp_sd = 0;
        // Row 0: 40 teeth at even cols x=2..80; Row 1: bridge connecting pairs; Row 2: full bridge joining all!
        // Plus serpentine snake hanging down rows 3..14!
        for (c = 0; c < 40; c = c + 1) img1[0][2 + c*2] = 16'd160;
        for (c = 2; c <= 80; c = c + 1) img1[1][c] = 16'd160;
        // Serpentine U-turns
        for (r = 2; r <= 5; r = r + 1) img1[r][80] = 16'd160;
        for (c = 10; c <= 80; c = c + 1) img1[5][c] = 16'd160;
        for (r = 5; r <= 9; r = r + 1) img1[r][10] = 16'd160;
        for (c = 10; c <= 120; c = c + 1) img1[9][c] = 16'd160;
        for (r = 9; r <= 14; r = r + 1) img1[r][120] = 16'd160;
        // Back-to-back same-label single-pixel runs on row 15? Actually add 50 isolated columns all bridging to row 14
        for (c = 120; c <= 200; c = c + 1) img1[14][c] = 16'd160;
        for (r = 0; r < 16; r = r + 1)
            for (c = 0; c < 512; c = c + 1)
                if (img1[r][c] != 16'hFFFF) begin
                    exp_area = exp_area + 1;
                    exp_sx   = exp_sx + c;
                    exp_sy   = exp_sy + r;
                    exp_sd   = exp_sd + img1[r][c];
                end
        run_img1(cyc, s_area);
        if (cyc < 0 || ofinv1 !== 1'b0 || oa1 !== exp_area || s_area !== exp_area ||
            ox0_1 !== 12'd2 || oy0_1 !== 12'd0 || ox1_1 !== 12'd200 || oy1_1 !== 12'd14 ||
            u_main.stats_ram[1][95:64] !== exp_sx || u_main.stats_ram[1][63:32] !== exp_sy ||
            {u_main.stats_ram[1][165:164], u_main.stats_ram[1][31:0]} !== exp_sd) begin
            $display("FAIL T5 (snake+UF): cyc=%0d inv=%b oa1=%0d(exp %0d) bbox=(%0d,%0d)-(%0d,%0d) sx=%0d(%0d) sy=%0d(%0d) sd=%0d(%0d)",
                     cyc, ofinv1, oa1, exp_area, ox0_1, oy0_1, ox1_1, oy1_1,
                     u_main.stats_ram[1][95:64], exp_sx, u_main.stats_ram[1][63:32], exp_sy,
                     {u_main.stats_ram[1][165:164], u_main.stats_ram[1][31:0]}, exp_sd);
            err_cnt = err_cnt + 1;
        end else $display("PASS T5 (snake+UF exact stats): area=%0d sx=%0d sy=%0d sd=%0d", oa1, exp_sx, exp_sy, exp_sd);

        // ---- TEST 6: >512 eq_fifo bridges (100 stripes bridged on 6 alternating rows = 600 eq pairs!) ----
        clear_img1();
        exp_area = 0;
        for (r = 0; r < 12; r = r + 2) begin
            for (c = 0; c < 100; c = c + 1) img1[r][c*2] = 16'd256;       // 100 vertical teeth
            for (c = 0; c < 200; c = c + 1) img1[r+1][c] = 16'd256;       // solid bridge -> 99 eq bridges per pair = 594 > 512!
        end
        for (r = 0; r < 16; r = r + 1)
            for (c = 0; c < 512; c = c + 1)
                if (img1[r][c] != 16'hFFFF) exp_area = exp_area + 1;
        run_img1(cyc, s_area);
        if (cyc < 0 || ofinv1 !== 1'b0 || oa1 !== exp_area || s_area !== exp_area) begin
            $display("FAIL T6 (>512 eq bridges): cyc=%0d inv=%b err=%b oa1=%0d(exp %0d) s_area=%0d",
                     cyc, ofinv1, oerr1, oa1, exp_area, s_area);
            err_cnt = err_cnt + 1;
        end else $display("PASS T6 (>512 eq bridges, 594 bridges): cyc=%0d area=%0d", cyc, oa1);

        // ---- TEST 7: Back-to-back same-label consecutive updates (tests C3/C4 forwarding!) ----
        // Row 0: full solid bar (label 1); Row 1: 200 separate 1-pixel dots ALL touching label 1 above!
        // That generates 200 consecutive runs ALL targeting label 1 at 1 run / 2 clocks -> hits c3 & c4 fwd!
        clear_img1();
        exp_area = 0; exp_sx = 0; exp_sy = 0; exp_sd = 0;
        for (c = 0; c < 400; c = c + 1) img1[0][c] = 16'd300;
        for (c = 0; c < 200; c = c + 1) img1[1][c*2] = 16'd320;
        for (r = 0; r < 16; r = r + 1)
            for (c = 0; c < 512; c = c + 1)
                if (img1[r][c] != 16'hFFFF) begin
                    exp_area = exp_area + 1;
                    exp_sx   = exp_sx + c;
                    exp_sy   = exp_sy + r;
                    exp_sd   = exp_sd + img1[r][c];
                end
        run_img1(cyc, s_area);
        if (cyc < 0 || ofinv1 !== 1'b0 || oa1 !== exp_area ||
            u_main.stats_ram[1][95:64] !== exp_sx || u_main.stats_ram[1][63:32] !== exp_sy ||
            {u_main.stats_ram[1][165:164], u_main.stats_ram[1][31:0]} !== exp_sd) begin
            $display("FAIL T7 (same-label fwd): oa1=%0d(%0d) sx=%0d(%0d) sy=%0d(%0d) sd=%0d(%0d)",
                     oa1, exp_area, u_main.stats_ram[1][95:64], exp_sx,
                     u_main.stats_ram[1][63:32], exp_sy, {u_main.stats_ram[1][165:164], u_main.stats_ram[1][31:0]}, exp_sd);
            err_cnt = err_cnt + 1;
        end else $display("PASS T7 (same-label consecutive forwarding): area=%0d sd=%0d", oa1, exp_sd);

        // ---- TEST 8: Forced eq_fifo overflow (16-deep FIFO, 40 bridges) -> sticky err[2]=1, found=0 ----
        for (r = 0; r < 4; r = r + 1) begin
            for (c = 0; c < 128; c = c + 1) begin
                @(negedge clk);
                v3   = 1'b1;
                sof3 = (r == 0 && c == 0);
                eol3 = (c == 127);
                if (r == 0 && (c % 2 == 0) && c < 80) d3 = 16'd100;
                else if (r == 1 && c < 80)            d3 = 16'd100;
                else                                  d3 = 16'hFFFF;
            end
        end
        @(negedge clk); v3 = 1'b0; sof3 = 1'b0; eol3 = 1'b0;
        cyc = -1;
        for (r = 0; r < 5000; r = r + 1) begin
            @(posedge clk);
            if (ov3) begin cyc = r; r = 5000; end
        end
        if (cyc < 0 || ofinv3 !== 1'b1 || oerr3[2] !== 1'b1 || of3 !== 1'b0 || oov3 !== 4'd0) begin
            $display("FAIL T8 (eq_fifo overflow): cyc=%0d inv=%b err=%b found=%b objv=%b", cyc, ofinv3, oerr3, of3, oov3);
            err_cnt = err_cnt + 1;
        end else $display("PASS T8 (eq_fifo overflow cleanly trapped): cyc=%0d err=%b", cyc, oerr3);

        // ---- TEST 9: Full 1280x720 Q6 D96 foreground (921,600 px, disp=6080 -> sumD=5,603,328,000!) ----
        for (r = 0; r < 720; r = r + 1) begin
            for (c = 0; c < 1280; c = c + 1) begin
                @(negedge clk);
                v2   = 1'b1;
                sof2 = (r == 0 && c == 0);
                eol2 = (c == 1279);
                d2   = 16'd6080; // 95.0 px in Q6
            end
        end
        @(negedge clk); v2 = 1'b0; sof2 = 1'b0; eol2 = 1'b0;
        cyc = -1;
        for (r = 0; r < 5000; r = r + 1) begin
            @(posedge clk);
            if (ov2) begin cyc = r; r = 5000; end
        end
        // Expected Z = floor(2250240 * 921600 / (921600 * 6080)) = floor(2250240 / 6080) = 370 mm
        if (cyc < 0 || ofinv2 !== 1'b0 || oa2 !== 20'd921600 || ofg2 !== 20'd921600 || ozm2 !== 32'sd370 ||
            ox0_2 !== 12'd0 || oy0_2 !== 12'd0 || ox1_2 !== 12'd1279 || oy1_2 !== 12'd719) begin
            $display("FAIL T9 (720p full FG Q6): cyc=%0d inv=%b area=%0d fg=%0d Z=%0d(exp 370) bbox=(%0d,%0d)-(%0d,%0d)",
                     cyc, ofinv2, oa2, ofg2, ozm2, ox0_2, oy0_2, ox1_2, oy1_2);
            err_cnt = err_cnt + 1;
        end else $display("PASS T9 (720p full FG Q6 D96): area=%0d sumD=%0d Z=%0d mm", oa2, {u_720p.stats_ram[1][165:164], u_720p.stats_ram[1][31:0]}, ozm2);

        if (err_cnt == 0)
            $display("ALL_PASS tb_ccl_v5 (9/9 tests passed, 0 errors)");
        else
            $display("FAIL tb_ccl_v5 (err_cnt=%0d)", err_cnt);
        $finish;
    end
endmodule
