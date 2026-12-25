// =============================================================================
// tb_v3_features.v — 全面验证 v3 硅片架构全部新增高阶特性:
//   1) ccl_3d_locator (USE_PLANE_SUB=1): 2D 倾斜视差平面 d_table(u,v)=A*u+B*v+C 硬件扣桌 + 精确宽位 Z 除法
//   2) obstacle_5sector (MIN_VALID_PIX=100): 全无效帧拒报绿灯 -> 4态 UNKNOWN=3 + 抗单点飞点报距
//   3) remap_bilinear: 环形行覆盖保护 (读取未写入/被覆盖行 -> out_rect_valid=0 & out_miss_cnt++)
//   4) hole_fill_guided (MAX_SPAN=4): 限跨度补洞绝不污染整行 + 2-bit out_src_tag 证据来源标签
//   5) udp_ipg_pacer: EOP 同拍严禁二次 grant 竞争
// =============================================================================
`timescale 1ns/1ps
module tb_v3_features;
    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rst_n = 1'b0;

    // 1) 2D 倾斜视差平面扣桌 CCL
    reg        ccl_v = 1'b0, ccl_sof = 1'b0, ccl_eol = 1'b0;
    reg [15:0] ccl_d = 16'd0;
    wire       ccl_out_v, ccl_found, ccl_ovf;
    wire [11:0] ccl_x0, ccl_y0, ccl_x1, ccl_y1;
    wire [19:0] ccl_area;
    wire signed [31:0] ccl_x, ccl_y, ccl_z;
    wire [3:0]   ccl_ov;
    wire [47:0]  ccl_ox0, ccl_oy0, ccl_ox1, ccl_oy1;
    wire [79:0]  ccl_oar;
    wire [127:0] ccl_oxm, ccl_oym, ccl_ozm;
    ccl_3d_locator #(
        .IMG_W(32), .IMG_H(16), .FX_INT(500), .FY_INT(500), .CX_INT(16), .CY_INT(8),
        .FB_MM_Q4(320000), .USE_PLANE_SUB(1)
    ) u_ccl (
        .clk(clk), .rst_n(rst_n),
        .in_valid(ccl_v), .in_sof(ccl_sof), .in_eol(ccl_eol), .in_disp_q4(ccl_d),
        .cfg_d_min_q4(16'd0), .cfg_d_max_q4(16'd2000), .cfg_min_area(16'd8), .cfg_iir_en(1'b0),
        .cfg_plane_en(1'b1),
        .cfg_plane_a_q16(24'sd16384), .cfg_plane_b_q16(24'sd32768),
        .cfg_plane_c_q16(32'sd655360), .cfg_plane_margin_q4(16'd32),
        .out_valid(ccl_out_v), .out_found(ccl_found),
        .out_x0(ccl_x0), .out_y0(ccl_y0), .out_x1(ccl_x1), .out_y1(ccl_y1),
        .out_area(ccl_area), .out_x_mm(ccl_x), .out_y_mm(ccl_y), .out_z_mm(ccl_z),
        .out_obj_valid(ccl_ov), .out_obj_x0(ccl_ox0), .out_obj_y0(ccl_oy0),
        .out_obj_x1(ccl_ox1), .out_obj_y1(ccl_oy1), .out_obj_area(ccl_oar),
        .out_obj_x_mm(ccl_oxm), .out_obj_y_mm(ccl_oym), .out_obj_z_mm(ccl_ozm),
        .out_lbl_overflow(ccl_ovf)
    );

    // 2) 4 态安全避障 (MIN_VALID_PIX=100)
    reg        obs_v = 1'b0, obs_sof = 1'b0, obs_eol = 1'b0;
    reg [15:0] obs_d = 16'hFFFF;
    wire       obs_out_v, obs_ben, obs_bpwm, obs_av;
    wire [9:0] obs_sal;
    wire [1:0] obs_gal;
    wire [79:0] obs_sd;
    wire [19:0] obs_fvc;
    wire [2:0] obs_led;
    wire [7:0] obs_ab;
    obstacle_5sector #(
        .IMG_W(20), .IMG_H(10), .PWM_BASE_DIV(32'd8), .CARRIER_DIV(32'd2), .MIN_VALID_PIX(100)
    ) u_obs (
        .clk(clk), .rst_n(rst_n),
        .in_valid(obs_v), .in_sof(obs_sof), .in_eol(obs_eol), .in_disp_q4(obs_d),
        .cfg_warn_q4(16'd200), .cfg_danger_q4(16'd400), .cfg_min_hits(16'd5),
        .out_valid(obs_out_v), .out_sector_alert(obs_sal), .out_global_alert(obs_gal),
        .out_sector_disp_q4(obs_sd), .out_frame_valid_cnt(obs_fvc),
        .out_led_ryg(obs_led), .out_buzzer_en(obs_ben), .out_buzzer_pwm(obs_bpwm),
        .arm_tx_valid(obs_av), .arm_tx_byte(obs_ab)
    );

    // 3) Remap 环形行覆盖安全检查 (BUF_ROWS=4 < IMG_H=8)
    reg        rm_iv = 1'b0, rm_isof = 1'b0, rm_ieol = 1'b0;
    reg [7:0]  rm_id = 8'd0;
    reg        rm_qv = 1'b0, rm_qsof = 1'b0, rm_qeol = 1'b0;
    reg signed [15:0] rm_qx = 16'sd0, rm_qy = 16'sd0;
    wire       rm_ov, rm_osof, rm_oeol, rm_rv;
    wire [7:0] rm_od;
    wire [31:0] rm_miss;
    remap_bilinear #(.IMG_W(8), .IMG_H(8), .BUF_ROWS(4)) u_rm (
        .clk(clk), .rst_n(rst_n),
        .in_valid(rm_iv), .in_sof(rm_isof), .in_eol(rm_ieol), .in_data(rm_id),
        .qry_valid(rm_qv), .qry_sof(rm_qsof), .qry_eol(rm_qeol), .qry_px_q4(rm_qx), .qry_py_q4(rm_qy),
        .out_valid(rm_ov), .out_sof(rm_osof), .out_eol(rm_oeol), .out_data(rm_od),
        .out_rect_valid(rm_rv), .out_miss_cnt(rm_miss)
    );

    // 4) 有界跨度补洞 (MAX_SPAN=4)
    reg        hf_v = 1'b0, hf_sof = 1'b0, hf_eol = 1'b0;
    reg [15:0] hf_d = 16'hFFFF;
    wire       hf_ov, hf_osof, hf_oeol;
    wire [15:0] hf_od;
    wire [7:0]  hf_olum;
    wire [1:0]  hf_tag;
    wire [19:0] hf_inv;
    hole_fill_guided #(.IMG_W(16), .IMG_H(1), .LUMA_MARGIN(8), .MAX_SPAN(4)) u_hf (
        .clk(clk), .rst_n(rst_n),
        .in_valid(hf_v), .in_sof(hf_sof), .in_eol(hf_eol), .in_disp_q4(hf_d), .in_luma(8'd128),
        .out_valid(hf_ov), .out_sof(hf_osof), .out_eol(hf_oeol),
        .out_disp_q4(hf_od), .out_luma(hf_olum), .out_src_tag(hf_tag), .out_fill_inv_cnt(hf_inv)
    );

    // 5) UDP IPG Pacer EOP 竞争保护
    reg p_req = 1'b1, p_eop = 1'b1, p_busy = 1'b0;
    wire p_grant, p_wait;
    udp_ipg_pacer u_pacer (
        .clk(clk), .rst_n(rst_n), .cfg_ipg_cycles(16'd8),
        .in_tx_req(p_req), .in_udp_eop(p_eop), .in_tx_busy(p_busy),
        .out_tx_grant(p_grant), .out_pacer_wait(p_wait)
    );

    integer x, y, t, errs = 0, hf_valid_cnt = 0, hf_fill_cnt = 0, hf_inv_cnt = 0;
    integer table_q4, box_q4;
    always @(posedge clk) begin
        if (rst_n && hf_ov) begin
            if (hf_tag == 2'd1) hf_valid_cnt = hf_valid_cnt + 1;
            else if (hf_tag == 2'd2) hf_fill_cnt = hf_fill_cnt + 1;
            else hf_inv_cnt = hf_inv_cnt + 1;
        end
    end

    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // Test 5: IPG Pacer EOP同拍严禁 grant
        #1;
        if (p_grant !== 1'b0) begin
            $display("FAIL [IPG]: expected grant=0 when eop=1, got %b", p_grant);
            errs = errs + 1;
        end else $display("PASS [IPG]: EOP same-cycle grant suppressed");

        // Test 1: 2D 倾斜桌面 + 盒子 (x=10..17, y=4..9 -> 8x6=48px, d = table + 80 Q4)
        for (y = 0; y < 16; y = y + 1) begin
            for (x = 0; x < 32; x = x + 1) begin
                table_q4 = 160 + x * 4 + y * 8; // 精确对应 (10 + 0.25*x + 0.5*y) * 16
                box_q4   = (x >= 10 && x <= 17 && y >= 4 && y <= 9) ? (table_q4 + 80) : table_q4;
                @(posedge clk);
                ccl_v <= 1'b1; ccl_sof <= (x == 0 && y == 0); ccl_eol <= (x == 31);
                ccl_d <= box_q4[15:0];
            end
        end
        @(posedge clk); ccl_v <= 1'b0; ccl_sof <= 1'b0; ccl_eol <= 1'b0;
        t = 0;
        while (!ccl_out_v && t < 1500) begin @(posedge clk); t = t + 1; end
        if (!ccl_found || ccl_area != 20'd48 || ccl_x0 != 12'd10 || ccl_x1 != 12'd17 || ccl_y0 != 12'd4 || ccl_y1 != 12'd9 || ccl_z < 32'sd900 || ccl_z > 32'sd1000) begin
            $display("FAIL [CCL-2DPlane]: found=%b area=%0d box=(%0d,%0d)-(%0d,%0d) z=%0d (exp ~925..955mm)",
                     ccl_found, ccl_area, ccl_x0, ccl_y0, ccl_x1, ccl_y1, ccl_z);
            errs = errs + 1;
        end else $display("PASS [CCL-2DPlane]: sloped table subtracted! area=%0d box=(%0d,%0d)-(%0d,%0d) Z=%0dmm",
                          ccl_area, ccl_x0, ccl_y0, ccl_x1, ccl_y1, ccl_z);

        // Test 2A: 全无效帧 -> 必须报 UNKNOWN (3), 绝不报 CLEAR (0)
        for (y = 0; y < 10; y = y + 1) begin
            for (x = 0; x < 20; x = x + 1) begin
                @(posedge clk);
                obs_v <= 1'b1; obs_sof <= (x == 0 && y == 0); obs_eol <= (x == 19);
                obs_d <= (x == 0 && y == 0) ? 16'd900 : 16'hFFFF; // 仅1个飞点
            end
        end
        @(posedge clk); obs_v <= 1'b0; obs_sof <= 1'b0; obs_eol <= 1'b0;
        @(posedge clk);
        if (obs_gal !== 2'd3 || obs_led !== 3'b110 || obs_sd[15:0] !== 16'd0) begin
            $display("FAIL [OBS-UNKNOWN]: got gal=%0d led=%b sec0_d=%0d", obs_gal, obs_led, obs_sd[15:0]);
            errs = errs + 1;
        end else $display("PASS [OBS-UNKNOWN]: low-valid frame triggers UNKNOWN=3 & single outlier rejected!");

        // Test 3: Remap 写满 6 行 (行 0,1 已被行 4,5 覆盖) 后查询 y=0 -> 必须报 out_rect_valid=0, miss_cnt>0
        for (y = 0; y < 6; y = y + 1) begin
            for (x = 0; x < 8; x = x + 1) begin
                @(posedge clk);
                rm_iv <= 1'b1; rm_isof <= (x == 0 && y == 0); rm_ieol <= (x == 7); rm_id <= 8'd100;
            end
        end
        @(posedge clk); rm_iv <= 1'b0; rm_isof <= 1'b0; rm_ieol <= 1'b0;
        @(posedge clk);
        rm_qv <= 1'b1; rm_qx <= 16'sd32; rm_qy <= 16'sd0; // 查询已被覆盖的第 0 行
        @(posedge clk); rm_qv <= 1'b0;
        repeat (6) @(posedge clk);
        if (rm_miss == 32'd0) begin
            $display("FAIL [REMAP-COV]: expected miss_cnt > 0 for overwritten row 0, got 0");
            errs = errs + 1;
        end else $display("PASS [REMAP-COV]: overwritten row 0 caught! miss_cnt=%0d", rm_miss);

        // Test 4: Hole fill MAX_SPAN=4: 仅 x=0 有效 -> 仅 x=0(MED) + x=1..4(FILL), x=5..15 必须仍 INVALID!
        for (x = 0; x < 16; x = x + 1) begin
            @(posedge clk);
            hf_v <= 1'b1; hf_sof <= (x == 0); hf_eol <= (x == 15);
            hf_d <= (x == 0) ? 16'd160 : 16'hFFFF;
        end
        @(posedge clk); hf_v <= 1'b0; hf_sof <= 1'b0; hf_eol <= 1'b0;
        repeat (60) @(posedge clk);
        if (hf_valid_cnt != 1 || hf_fill_cnt != 4 || hf_inv_cnt != 11) begin
            $display("FAIL [HOLE-SPAN]: got valid=%0d fill=%0d inv=%0d (exp 1,4,11)",
                     hf_valid_cnt, hf_fill_cnt, hf_inv_cnt);
            errs = errs + 1;
        end else $display("PASS [HOLE-SPAN]: bounded span MAX_SPAN=4 exact (1 med + 4 filled + 11 invalid)");

        if (errs == 0) $display("ALL V3 FEATURE TESTS PASS!");
        else $display("V3 FEATURE TESTS FAILED: %0d errors", errs);
        $finish;
    end
endmodule
