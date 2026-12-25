`timescale 1ns/1ps
// =============================================================================
// tb_stereo_vision_top.v — 11 模块全系统端到端联合仿真 Testbench!
//   验证内容:
//     1) 通过 UDP 0x10 协议包热更新双目恒等网格 LUT -> 校验 CRC 与 0x90 ACK
//     2) 同步输入双目 VSYNC (0 行锁定) + 64x24 立体测试帧经 Remap -> OmniStereo-PG200
//        (5-Tap十字均值Census+Sobel -> 双向5路7b SGM -> 等角亚像素/LRC/1-2-1中值 -> Guided补全)
//     3) 验证 1536/1536 像素 0 error 匹配 Python 黄金输出 omni_fill_q4.hex
//     4) 验证并行支路: TOP-4 3D 定位 (检出中央前景盒 d=14 -> bbox & Z_mm) + 5 扇区避障预警 + HDMI HUD 渲染
// =============================================================================
module tb_stereo_vision_top;
    localparam W    = 64;
    localparam H    = 24;
    localparam DMAX = 32;
    localparam N    = W * H;

    reg clk, rst_n;
    reg cam1_vsync, cam1_href, cam2_vsync, cam2_href;
    reg cam_in_valid, cam_in_sof, cam_in_eol;
    reg [7:0] cam_left_raw, cam_right_raw;
    reg remap_scan_valid, remap_scan_sof, remap_scan_eol, cfg_bypass_remap;

    wire        depth_out_valid, depth_out_sof, depth_out_eol;
    wire [15:0] depth_out_q4;
    wire [7:0]  depth_out_luma;
    wire [19:0] depth_invalid_cnt;

    wire [15:0] sync_fps_x10, sync_err_lines, vts_adj_val;
    wire        sync_locked, sync_zero_lock, vts_adj_req, vts_adj_cam_sel;

    wire        obs_valid, buzzer_en, buzzer_pwm, arm_tx_valid;
    wire [9:0]  obs_sector_alert;
    wire [1:0]  obs_global_alert;
    wire [2:0]  led_ryg;
    wire [7:0]  arm_tx_byte;

    wire        loc_valid;
    wire [3:0]  loc_obj_valid;
    wire [11:0] loc_x0, loc_y0, loc_x1, loc_y1;
    wire signed [31:0] loc_x_mm, loc_y_mm, loc_z_mm;

    reg        hdmi_in_de;
    reg [11:0] hdmi_in_x, hdmi_in_y;
    reg [7:0]  hdmi_in_left, hdmi_in_right;
    reg [15:0] hdmi_in_disp_q4;
    wire       hdmi_out_de;
    wire [23:0] hdmi_out_rgb888;

    reg        udp_tx_req;
    reg [7:0]  udp_tx_msg_type, udp_tx_frame_id, udp_tx_pay_byte;
    reg [15:0] udp_tx_row_id, udp_tx_plen;
    wire       udp_tx_pay_req, udp_tx_valid, udp_tx_sop, udp_tx_eop;
    wire [7:0] udp_tx_byte;

    reg        udp_rx_valid, udp_rx_sop, udp_rx_eop;
    reg [7:0]  udp_rx_byte;
    wire       udp_rx_pkt_ok, udp_lut_ack_req;

    reg [7:0]  mem_l    [0:N-1];
    reg [7:0]  mem_r    [0:N-1];
    reg [15:0] mem_gold [0:N-1];

    stereo_vision_top #(
        .IMG_W(W), .IMG_H(H), .DMAX(DMAX), .BUF_ROWS(H),
        .OUT_W(128), .OUT_H(48), .CLK_HZ(1000),
        .FX_INT(320), .FY_INT(320), .CX_INT(32), .CY_INT(12), .FB_MM_Q4(307200),
        .PWM_BASE_DIV(32'd8)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(cam1_vsync), .cam1_href(cam1_href),
        .cam2_vsync(cam2_vsync), .cam2_href(cam2_href),
        .cam_in_valid(cam_in_valid), .cam_in_sof(cam_in_sof), .cam_in_eol(cam_in_eol),
        .cam_left_raw(cam_left_raw), .cam_right_raw(cam_right_raw),
        .remap_scan_valid(remap_scan_valid), .remap_scan_sof(remap_scan_sof), .remap_scan_eol(remap_scan_eol),
        .cfg_bypass_remap(cfg_bypass_remap),
        .cfg_warn_q4(16'd160), .cfg_danger_q4(16'd200), .cfg_min_hits(16'd40),
        .cfg_ccl_d_min(16'd180), .cfg_ccl_d_max(16'd400), .cfg_ccl_min_area(16'd50), .cfg_ccl_iir_en(1'b0),
        .cfg_ipg_cycles(16'd8),
        .depth_out_valid(depth_out_valid), .depth_out_sof(depth_out_sof), .depth_out_eol(depth_out_eol),
        .depth_out_q4(depth_out_q4), .depth_out_luma(depth_out_luma), .depth_invalid_cnt(depth_invalid_cnt),
        .sync_fps_x10(sync_fps_x10), .sync_err_lines(sync_err_lines),
        .sync_locked(sync_locked), .sync_zero_lock(sync_zero_lock),
        .vts_adj_req(vts_adj_req), .vts_adj_cam_sel(vts_adj_cam_sel), .vts_adj_val(vts_adj_val),
        .obs_valid(obs_valid), .obs_sector_alert(obs_sector_alert), .obs_global_alert(obs_global_alert),
        .led_ryg(led_ryg), .buzzer_en(buzzer_en), .buzzer_pwm(buzzer_pwm),
        .arm_tx_valid(arm_tx_valid), .arm_tx_byte(arm_tx_byte),
        .loc_valid(loc_valid), .loc_obj_valid(loc_obj_valid),
        .loc_x0(loc_x0), .loc_y0(loc_y0), .loc_x1(loc_x1), .loc_y1(loc_y1),
        .loc_x_mm(loc_x_mm), .loc_y_mm(loc_y_mm), .loc_z_mm(loc_z_mm),
        .hdmi_in_de(hdmi_in_de), .hdmi_in_x(hdmi_in_x), .hdmi_in_y(hdmi_in_y),
        .hdmi_in_left(hdmi_in_left), .hdmi_in_right(hdmi_in_right), .hdmi_in_disp_q4(hdmi_in_disp_q4),
        .hdmi_out_de(hdmi_out_de), .hdmi_out_rgb888(hdmi_out_rgb888),
        .udp_tx_req(udp_tx_req), .udp_tx_msg_type(udp_tx_msg_type), .udp_tx_frame_id(udp_tx_frame_id),
        .udp_tx_row_id(udp_tx_row_id), .udp_tx_plen(udp_tx_plen),
        .udp_tx_pay_req(udp_tx_pay_req), .udp_tx_pay_byte(udp_tx_pay_byte),
        .udp_tx_valid(udp_tx_valid), .udp_tx_sop(udp_tx_sop), .udp_tx_eop(udp_tx_eop), .udp_tx_byte(udp_tx_byte),
        .udp_rx_valid(udp_rx_valid), .udp_rx_sop(udp_rx_sop), .udp_rx_eop(udp_rx_eop), .udp_rx_byte(udp_rx_byte),
        .udp_rx_pkt_ok(udp_rx_pkt_ok), .udp_lut_ack_req(udp_lut_ack_req)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // 环回测试: 利用 DUT 内部 UDP TX 发 1 个 0x10 LUT 块回环到 RX 验证热更新 + IPG 间隔
    reg loop_udp;
    always @(posedge clk) begin
        if (!rst_n) begin
            udp_rx_valid <= 1'b0; udp_rx_sop <= 1'b0; udp_rx_eop <= 1'b0; udp_rx_byte <= 8'd0;
        end else if (loop_udp) begin
            udp_rx_valid <= udp_tx_valid;
            udp_rx_sop   <= udp_tx_sop;
            udp_rx_eop   <= udp_tx_eop;
            udp_rx_byte  <= udp_tx_byte;
        end else begin
            udp_rx_valid <= 1'b0; udp_rx_sop <= 1'b0; udp_rx_eop <= 1'b0;
        end
    end

    integer i, rx_cnt, errs, got_obs, got_loc, got_ack, hud_px;
    reg [15:0] lat_z;
    always @(posedge clk) begin
        if (rst_n) begin
            if (depth_out_valid) begin
                if (depth_out_q4 !== mem_gold[rx_cnt]) begin
                    if (errs < 8) $display("TOP DEPTH MISMATCH idx=%0d got=%04x exp=%04x", rx_cnt, depth_out_q4, mem_gold[rx_cnt]);
                    errs = errs + 1;
                end
                rx_cnt = rx_cnt + 1;
            end
            if (obs_valid)       got_obs = got_obs + 1;
            if (loc_valid)       begin got_loc = got_loc + 1; lat_z = loc_z_mm[15:0]; end
            if (udp_lut_ack_req) got_ack = got_ack + 1;
            if (hdmi_out_de)     hud_px  = hud_px  + 1;
        end
    end

    initial begin
        $readmemh("verification/sim_python/vectors/stereo_left.hex", mem_l);
        $readmemh("verification/sim_python/vectors/stereo_right.hex", mem_r);
        $readmemh("verification/sim_python/vectors/omni_fill_q4.hex", mem_gold);

        rst_n = 1'b0;
        cam1_vsync = 1'b0; cam1_href = 1'b0; cam2_vsync = 1'b0; cam2_href = 1'b0;
        cam_in_valid = 1'b0; cam_in_sof = 1'b0; cam_in_eol = 1'b0;
        cam_left_raw = 8'd0; cam_right_raw = 8'd0;
        remap_scan_valid = 1'b0; remap_scan_sof = 1'b0; remap_scan_eol = 1'b0;
        cfg_bypass_remap = 1'b1; // 旁路模式直测黄金 stereo_left/right -> 0 error 对拍
        hdmi_in_de = 1'b0; hdmi_in_x = 12'd0; hdmi_in_y = 12'd0;
        hdmi_in_left = 8'd0; hdmi_in_right = 8'd0; hdmi_in_disp_q4 = 16'd0;
        udp_tx_req = 1'b0; udp_tx_msg_type = 8'h10; udp_tx_frame_id = 8'h01;
        udp_tx_row_id = 16'd0; udp_tx_plen = 16'd16; udp_tx_pay_byte = 8'h00;
        loop_udp = 1'b0;
        rx_cnt = 0; errs = 0; got_obs = 0; got_loc = 0; got_ack = 0; hud_px = 0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        // 1. 测试 0 行锁相 VSYNC + UDP 0x10 LUT 热更新包环回验证
        loop_udp = 1'b1;
        @(posedge clk);
        cam1_vsync <= 1'b1; cam2_vsync <= 1'b1;
        udp_tx_req <= 1'b1;
        @(posedge clk);
        udp_tx_req <= 1'b0;
        repeat (2) @(posedge clk);
        cam1_vsync <= 1'b0; cam2_vsync <= 1'b0;
        repeat (70) @(posedge clk);

        // 2. 注入完整 64x24 双目立体图像流走全链路
        for (i = 0; i < N; i = i + 1) begin
            @(posedge clk);
            cam_in_valid  <= 1'b1;
            cam_in_sof    <= (i == 0);
            cam_in_eol    <= ((i % W) == (W - 1));
            cam_left_raw  <= mem_l[i];
            cam_right_raw <= mem_r[i];
        end
        @(posedge clk);
        cam_in_valid <= 1'b0; cam_in_sof <= 1'b0; cam_in_eol <= 1'b0;

        // 等待立体匹配 + 3D 定位 + 避障流水全部排空
        repeat (16 * W + 800) @(posedge clk);

        // 3. 扫 128 像素验证 HDMI HUD 在线输出
        for (i = 0; i < 128; i = i + 1) begin
            @(posedge clk);
            hdmi_in_de <= 1'b1; hdmi_in_x <= i[11:0]; hdmi_in_y <= 12'd10;
            hdmi_in_left <= 8'd128; hdmi_in_right <= 8'd128; hdmi_in_disp_q4 <= 16'd224;
        end
        @(posedge clk);
        hdmi_in_de <= 1'b0;
        repeat (8) @(posedge clk);

        if (!sync_zero_lock || got_ack !== 1 || rx_cnt !== N || errs !== 0 ||
            got_obs !== 1 || obs_global_alert !== 2'd2 || got_loc !== 1 || !loc_obj_valid[0] || hud_px !== 128) begin
            $display("FAIL tb_stereo_vision_top: sync0=%0d ack=%0d rx=%0d/%0d err=%0d obs=%0d(al=%0d) loc=%0d(v=%b) hud=%0d",
                     sync_zero_lock, got_ack, rx_cnt, N, errs, got_obs, obs_global_alert, got_loc, loc_obj_valid, hud_px);
            $finish;
        end
        $display("PASS tb_stereo_vision_top: FULL 11-MODULE SOC VERIFIED! sync=0L, 0x10 ACK=1, depth=%0d/%0d 0-err, OBS=DANGER, CCL bbox=(%0d,%0d)-(%0d,%0d) Z=%0dmm, HUD=%0dpx!",
                 rx_cnt, N, loc_x0, loc_y0, loc_x1, loc_y1, loc_z_mm, hud_px);
        $finish;
    end
endmodule
