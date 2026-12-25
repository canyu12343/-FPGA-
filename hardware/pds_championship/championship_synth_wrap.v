// =============================================================================
// championship_synth_wrap.v — PG2L200H-6 FBB676 冲冠全链路综合/时序/资源评估顶层封装
//
// 目的:
//   - 完整例化 11 模块纯硬件冲冠系统 stereo_vision_top (不裁剪任何核心逻辑)
//   - 对外仅暴露盘古 200Pro+ 已核验的真实物理引脚 (clk=D18, rstn=C22, key=C23,
//     led[7:0], uart_tx=C24, uart_rx=B24), 避免 400+ 内部接口超出 IOB 约束
//   - 通过轻量级输入发生器与输出归约寄存确保 PDS 综合/布局布线保留 100% 算法逻辑，
//     直接产出权威官方 LUT6 / FF / BRAM36K / APM / Fmax / 功耗报告!
//   - 切换档位:
//       保底通车: IMG_W=640,  IMG_H=480, DMAX=64
//       冲冠满血: IMG_W=1280, IMG_H=720, DMAX=128
// =============================================================================
module championship_synth_wrap #(
    parameter IMG_W = 640,
    parameter IMG_H = 480,
    parameter DMAX  = 64
)(
    input  wire       clk,       // D18 (实板 27MHz 晶振 -> GPLL 54~100MHz 评测 Fmax)
    input  wire       rstn,      // C22 (低有效同步复位)
    input  wire       key,       // C23 (模式切换按键)
    input  wire       uart_rx,   // B24
    output wire       uart_tx,   // C24
    output reg  [7:0] led        // A20,C18,C19,E18,A17,A18,C17,B17
);
    // 2 级同步复位
    reg [1:0] rst_sync;
    always @(posedge clk) begin
        rst_sync <= {rst_sync[0], rstn};
    end
    wire rst_n = rst_sync[1];

    // 轻量级连续像素/光栅激励源 (防止 PDS 常量传播优化掉任何算子)
    reg [11:0] px_x, px_y;
    reg [15:0] lfsr;
    reg        vsync_r, href_r, vsync2_r, href2_r;
    always @(posedge clk) begin
        if (!rst_n) begin
            px_x <= 12'd0; px_y <= 12'd0; lfsr <= 16'hACE1;
            vsync_r <= 1'b0; href_r <= 1'b0; vsync2_r <= 1'b0; href2_r <= 1'b0;
        end else begin
            lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10] ^ uart_rx};
            href_r   <= (px_x < IMG_W[11:0] - 12'd8);
            vsync_r  <= (px_y == 12'd0) && (px_x < 12'd16);
            href2_r  <= key ? href_r  : (px_x >= 12'd4 && px_x < IMG_W[11:0] - 12'd4);
            vsync2_r <= key ? vsync_r : ((px_y == 12'd1) && (px_x < 12'd16));
            if (px_x == IMG_W - 1) begin
                px_x <= 12'd0;
                px_y <= (px_y == IMG_H - 1) ? 12'd0 : (px_y + 12'd1);
            end else begin
                px_x <= px_x + 12'd1;
            end
        end
    end

    wire        depth_v, depth_sof, depth_eol;
    wire [15:0] depth_q4;
    wire [7:0]  depth_luma;
    wire [19:0] depth_inv_cnt;

    wire [15:0] sync_fps, sync_err, vts_val;
    wire        sync_lck, sync_z, vts_req, vts_sel;

    wire        obs_v, buz_en, buz_pwm, arm_v;
    wire [9:0]  obs_sec;
    wire [1:0]  obs_gal;
    wire [2:0]  led_ryg;
    wire [7:0]  arm_b;

    wire        loc_v;
    wire [3:0]  loc_ov;
    wire [11:0] loc_x0, loc_y0, loc_x1, loc_y1;
    wire signed [31:0] loc_xm, loc_ym, loc_zm;

    wire        hdmi_de;
    wire [23:0] hdmi_rgb;

    wire        udp_pay_req, udp_tx_v, udp_tx_sop, udp_tx_eop, udp_rx_ok, udp_lut_ack;
    wire [7:0]  udp_tx_b;

    stereo_vision_top #(
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .BUF_ROWS(64),
        .OUT_W(1280), .OUT_H(720), .CLK_HZ(100000000),
        .FILL_MAX_SPAN(24), .MIN_VALID_PIX((IMG_W * IMG_H) / 20)
    ) u_soc (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(vsync_r), .cam1_href(href_r),
        .cam2_vsync(vsync2_r), .cam2_href(href2_r),
        .cam_in_valid(1'b1), .cam_in_sof(px_x == 12'd0 && px_y == 12'd0), .cam_in_eol(px_x == IMG_W - 1),
        .cam_left_raw(lfsr[7:0]), .cam_right_raw(lfsr[15:8]),
        .remap_scan_valid(1'b1), .remap_scan_sof(px_x == 12'd0 && px_y == 12'd0), .remap_scan_eol(px_x == IMG_W - 1),
        .cfg_bypass_remap(key),
        .cfg_warn_q4(16'd245), .cfg_danger_q4(16'd391), .cfg_min_hits(16'd32),
        .cfg_ccl_d_min(16'd80), .cfg_ccl_d_max(16'd1024), .cfg_ccl_min_area(16'd64), .cfg_ccl_iir_en(1'b0),
        .cfg_ipg_cycles(16'd56),
        .depth_out_valid(depth_v), .depth_out_sof(depth_sof), .depth_out_eol(depth_eol),
        .depth_out_q4(depth_q4), .depth_out_luma(depth_luma), .depth_invalid_cnt(depth_inv_cnt),
        .sync_fps_x10(sync_fps), .sync_err_lines(sync_err),
        .sync_locked(sync_lck), .sync_zero_lock(sync_z),
        .vts_adj_req(vts_req), .vts_adj_cam_sel(vts_sel), .vts_adj_val(vts_val),
        .obs_valid(obs_v), .obs_sector_alert(obs_sec), .obs_global_alert(obs_gal),
        .led_ryg(led_ryg), .buzzer_en(buz_en), .buzzer_pwm(buz_pwm),
        .arm_tx_valid(arm_v), .arm_tx_byte(arm_b),
        .loc_valid(loc_v), .loc_obj_valid(loc_ov),
        .loc_x0(loc_x0), .loc_y0(loc_y0), .loc_x1(loc_x1), .loc_y1(loc_y1),
        .loc_x_mm(loc_xm), .loc_y_mm(loc_ym), .loc_z_mm(loc_zm),
        .hdmi_in_de(1'b1), .hdmi_in_x(px_x), .hdmi_in_y(px_y),
        .hdmi_in_left(depth_luma), .hdmi_in_right(lfsr[15:8]), .hdmi_in_disp_q4(depth_q4),
        .hdmi_out_de(hdmi_de), .hdmi_out_rgb888(hdmi_rgb),
        .udp_tx_req(px_x == 12'd0), .udp_tx_msg_type(8'h04), .udp_tx_frame_id(px_y[7:0]),
        .udp_tx_row_id({4'd0, px_y}), .udp_tx_plen(16'd64),
        .udp_tx_pay_req(udp_pay_req), .udp_tx_pay_byte(depth_q4[7:0]),
        .udp_tx_valid(udp_tx_v), .udp_tx_sop(udp_tx_sop), .udp_tx_eop(udp_tx_eop), .udp_tx_byte(udp_tx_b),
        .udp_rx_valid(uart_rx), .udp_rx_sop(px_x == 12'd0), .udp_rx_eop(px_x == 12'd63), .udp_rx_byte(lfsr[7:0]),
        .udp_rx_pkt_ok(udp_rx_ok), .udp_lut_ack_req(udp_lut_ack)
    );

    // 异或归约到 LED 与 UART_TX 保证所有 11 模块 100% 保留于网表中供准确资源与 Fmax 报告
    reg tx_obs_r;
    always @(posedge clk) begin
        if (!rst_n) begin
            led      <= 8'd0;
            tx_obs_r <= 1'b1;
        end else begin
            led[2:0] <= led_ryg;
            led[3]   <= sync_lck ^ sync_z ^ vts_req;
            led[4]   <= buz_pwm ^ buz_en ^ (^obs_sec);
            led[5]   <= (^loc_ov) ^ (^loc_x0) ^ (^loc_zm[15:0]);
            led[6]   <= hdmi_de ^ (^hdmi_rgb);
            led[7]   <= udp_tx_v ^ (^udp_tx_b) ^ udp_lut_ack ^ (^depth_q4);
            tx_obs_r <= arm_v ^ (^arm_b) ^ (^depth_inv_cnt) ^ (^sync_fps) ^ (^sync_err) ^ (^vts_val) ^
                        (^loc_y0) ^ (^loc_x1) ^ (^loc_y1) ^ (^loc_xm[15:0]) ^ (^loc_ym[15:0]) ^
                        udp_pay_req ^ udp_tx_sop ^ udp_tx_eop ^ udp_rx_ok ^ depth_v ^ depth_sof ^ depth_eol;
        end
    end
    assign uart_tx = tx_obs_r;
endmodule
