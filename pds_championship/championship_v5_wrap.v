// =============================================================================
// championship_v5_wrap.v — PG2L200H-6 FBB676 v5 性能优先架构全量 PDS 评估顶层 (P2.3)
//
// 支持通过 V5_MODE 宏 / 参数切换所有增量消融档位 (无任何裁剪、全逻辑保留):
//   - vga64_q4    : 640x480  D64 Q4 baseline (v4 对照)
//   - 720p96_q4   : 1280x720 D96 Q4 (原始双行 fwd_buf)
//   - 720p96_swap : 1280x720 D96 Q4 + 单行交替 fwd_line_swap_v5
//   - 720p96_fb   : 1280x720 D96 Q4 + 单行交替 + 12簇 II=2 sgm_feedback_v5
//   - 720p96_q6   : 1280x720 D96 Q6 + 单行交替 + 12簇 II=2
//   - 720p96_zncc : 1280x720 D96 Q6 + 单行交替 + 12簇 II=2 + 363-APM log2-ZNCC
//   - 720p96_full : 1280x720 D96 Q6 + 全套 (Swap + II=2 + ZNCC + PlaneGate + StaticAccum + UDPv5)
//   - 720p96_ii1  : 1280x720 D96 Q6 + II=1 并行 h/m 冲刺版
// =============================================================================
module championship_v5_wrap #(
    parameter IMG_W            = 1280,
    parameter IMG_H            = 720,
    parameter DMAX             = 96,
    parameter FRAC             = 6,
    parameter BUF_ROWS         = 64,
    parameter USE_SWAP_BUF     = 1,
    parameter USE_V5_FB        = 1,
    parameter FB_MODE_II2      = 1,
    parameter USE_ZNCC         = 1,
    parameter ZNCC_FOLD_II2    = 0,
    parameter USE_PLANE_GATE   = 1,
    parameter USE_STATIC_ACCUM = 1,
    parameter USE_UDP_V5       = 1,
    parameter FX_INT           = 1172,
    parameter FY_INT           = 1172,
    parameter CX_INT           = 640,
    parameter CY_INT           = 360,
    parameter FB_MM_Q4         = 2250240  // 1172 * 30 * 64 (Q6 B=30mm)
)(
    input  wire       clk,       // D18
    input  wire       rstn,      // C22
    input  wire       key,       // C23
    input  wire       uart_rx,   // B24
    output wire       uart_tx,   // C24
    output reg  [7:0] led        // A20,C18,C19,E18,A17,A18,C17,B17
);
    // 2-stage sync reset
    reg [1:0] rst_sync;
    always @(posedge clk) rst_sync <= {rst_sync[0], rstn};
    wire rst_n = rst_sync[1];

    // Non-constant full-rate / II=2 paced video stimulus (prevents constant propagation)
    reg [11:0] px_x, px_y;
    reg [31:0] fid_cnt;
    reg [15:0] lfsr;
    reg        ii2_tog;
    reg        vsync_r, href_r, vsync2_r, href2_r;

    wire pix_ce = (USE_V5_FB != 0 && FB_MODE_II2 != 0) ? ii2_tog : 1'b1;

    always @(posedge clk) begin
        if (!rst_n) begin
            px_x <= 12'd0; px_y <= 12'd0; fid_cnt <= 32'd1; lfsr <= 16'hACE1;
            ii2_tog <= 1'b0; vsync_r <= 1'b0; href_r <= 1'b0; vsync2_r <= 1'b0; href2_r <= 1'b0;
        end else begin
            ii2_tog <= ~ii2_tog;
            lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10] ^ uart_rx};
            href_r   <= (px_x < IMG_W[11:0] - 12'd8);
            vsync_r  <= (px_y == 12'd0) && (px_x < 12'd16);
            href2_r  <= key ? href_r  : (px_x >= 12'd4 && px_x < IMG_W[11:0] - 12'd4);
            vsync2_r <= key ? vsync_r : ((px_y == 12'd1) && (px_x < 12'd16));
            if (pix_ce) begin
                if (px_x == IMG_W - 1) begin
                    px_x <= 12'd0;
                    if (px_y == IMG_H - 1) begin
                        px_y    <= 12'd0;
                        fid_cnt <= fid_cnt + 32'd1;
                    end else begin
                        px_y <= px_y + 12'd1;
                    end
                end else begin
                    px_x <= px_x + 12'd1;
                end
            end
        end
    end

    wire cam_sof = pix_ce && (px_x == 12'd0) && (px_y == 12'd0);
    wire cam_eol = pix_ce && (px_x == IMG_W - 1);

    // Optional P2.1 Static 8-Frame Dual-Eye Accumulator
    wire       st_acc_v, st_acc_sof, st_acc_eol, st_acc_mot, st_acc_rdy;
    wire [7:0] st_acc_l, st_acc_r;
    wire [2:0] st_acc_cnt;
    wire [3:0] st_acc_reas;
    wire [19:0] ddr_wr_addr_u;
    wire [15:0] ddr_wr_l_u, ddr_wr_r_u;
    wire       ddr_wr_en_u;

    generate
        if (USE_STATIC_ACCUM != 0) begin : gen_static_accum
            static_pair_accum_v5 #(.IMG_W(IMG_W), .IMG_H(IMG_H)) u_accum (
                .clk(clk), .rst_n(rst_n),
                .cfg_static_en(key), .cfg_blk_sad_thresh(16'd2048), .cfg_exp_delta_max(16'd64),
                .in_frame_id(fid_cnt), .in_cfg_epoch(16'd1), .in_calib_id(32'h20260501), .in_exposure({12'd0, lfsr[7:0]}),
                .in_valid(pix_ce), .in_sof(cam_sof), .in_eol(cam_eol),
                .in_left_y(lfsr[7:0]), .in_right_y(lfsr[15:8]),
                .ddr_rd_acc_l({5'd0, lfsr[10:0]}), .ddr_rd_acc_r({5'd0, lfsr[15:5]}),
                .ddr_rd_ref_l(lfsr[7:0]), .ddr_rd_ref_r(lfsr[15:8]),
                .ddr_wr_en(ddr_wr_en_u), .ddr_wr_addr(ddr_wr_addr_u),
                .ddr_wr_acc_l(ddr_wr_l_u), .ddr_wr_acc_r(ddr_wr_r_u),
                .out_valid(st_acc_v), .out_sof(st_acc_sof), .out_eol(st_acc_eol),
                .out_left_y(st_acc_l), .out_right_y(st_acc_r),
                .out_is_fused(st_acc_rdy), .out_accum_cnt(st_acc_cnt),
                .out_motion_abort(st_acc_mot), .out_abort_reason(st_acc_reas)
            );
        end else begin : gen_static_byp
            assign st_acc_v = pix_ce; assign st_acc_sof = cam_sof; assign st_acc_eol = cam_eol;
            assign st_acc_l = lfsr[7:0]; assign st_acc_r = lfsr[15:8];
            assign st_acc_cnt = 3'd0; assign st_acc_mot = 1'b0; assign st_acc_rdy = 1'b0; assign st_acc_reas = 4'd0;
            assign ddr_wr_en_u = 1'b0; assign ddr_wr_addr_u = 20'd0; assign ddr_wr_l_u = 16'd0; assign ddr_wr_r_u = 16'd0;
        end
    endgenerate

    wire        depth_v, depth_sof, depth_eol;
    wire [15:0] depth_q;
    wire [7:0]  depth_luma;
    wire [19:0] depth_inv_cnt;
    wire        f_ready, f_valid;
    wire [31:0] out_fid, out_cid, s_adm, s_done, s_drop;
    wire [15:0] out_ep;
    wire [63:0] out_ts;
    wire [3:0]  s_dreas;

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
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .BUF_ROWS(BUF_ROWS),
        .OUT_W(1280), .OUT_H(720), .CLK_HZ(100000000),
        .FX_INT(FX_INT), .FY_INT(FY_INT), .CX_INT(CX_INT), .CY_INT(CY_INT),
        .FB_MM_Q4(FB_MM_Q4),
        .FILL_MAX_SPAN(24), .MIN_VALID_PIX((IMG_W * IMG_H) / 20),
        .USE_PLANE_SUB(1), .STRICT_MASK(1), .ENABLE_V5_CTRL(1),
        .FRAC(FRAC), .USE_SWAP_BUF(USE_SWAP_BUF),
        .USE_V5_FB(USE_V5_FB), .FB_MODE_II2(FB_MODE_II2),
        .USE_ZNCC(USE_ZNCC), .ZNCC_FOLD_II2(ZNCC_FOLD_II2),
        .USE_PLANE_GATE(USE_PLANE_GATE)
    ) u_soc (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(vsync_r), .cam1_href(href_r),
        .cam2_vsync(vsync2_r), .cam2_href(href2_r),
        .cam_in_valid(st_acc_v), .cam_in_sof(st_acc_sof), .cam_in_eol(st_acc_eol),
        .cam_left_raw(st_acc_l), .cam_right_raw(st_acc_r),
        .remap_scan_valid(st_acc_v), .remap_scan_sof(st_acc_sof), .remap_scan_eol(st_acc_eol),
        .cfg_bypass_remap(key),
        .cfg_warn_q4(16'd980), .cfg_danger_q4(16'd1564), .cfg_min_hits(16'd32),
        .cfg_ccl_d_min(16'd320), .cfg_ccl_d_max(16'd6144), .cfg_ccl_min_area(16'd64), .cfg_ccl_iir_en(1'b0),
        .cfg_ipg_cycles(16'd56),
        .in_frame_id(fid_cnt), .in_cfg_epoch(16'd1), .in_calib_id(32'h20260501), .in_timestamp({32'd0, fid_cnt}),
        .in_plane_en(key ^ lfsr[0]),
        .in_plane_a_q16($signed({8'd0, lfsr[15:0]})),
        .in_plane_b_q16($signed({8'd0, lfsr[11:0], lfsr[15:12]})),
        .in_plane_c_q16($signed({lfsr[15:0], 16'd0})),
        .in_plane_margin_q4({8'd0, lfsr[7:0]}),
        .in_out_ready(1'b1),
        .frame_ready(f_ready), .frame_valid(f_valid),
        .out_frame_id(out_fid), .out_cfg_epoch(out_ep), .out_calib_id(out_cid), .out_timestamp(out_ts),
        .stat_admit_cnt(s_adm), .stat_done_cnt(s_done), .stat_drop_cnt(s_drop), .stat_drop_reason(s_dreas),
        .depth_out_valid(depth_v), .depth_out_sof(depth_sof), .depth_out_eol(depth_eol),
        .depth_out_q4(depth_q), .depth_out_luma(depth_luma), .depth_invalid_cnt(depth_inv_cnt),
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
        .hdmi_in_left(depth_luma), .hdmi_in_right(lfsr[15:8]), .hdmi_in_disp_q4(depth_q),
        .hdmi_out_de(hdmi_de), .hdmi_out_rgb888(hdmi_rgb),
        .udp_tx_req(px_x == 12'd0), .udp_tx_msg_type(8'h04), .udp_tx_frame_id(px_y[7:0]),
        .udp_tx_row_id({4'd0, px_y}), .udp_tx_plen(16'd64),
        .udp_tx_pay_req(udp_pay_req), .udp_tx_pay_byte(depth_q[7:0]),
        .udp_tx_valid(udp_tx_v), .udp_tx_sop(udp_tx_sop), .udp_tx_eop(udp_tx_eop), .udp_tx_byte(udp_tx_b),
        .udp_rx_valid(uart_rx), .udp_rx_sop(px_x == 12'd0), .udp_rx_eop(px_x == 12'd63), .udp_rx_byte(lfsr[7:0]),
        .udp_rx_pkt_ok(udp_rx_ok), .udp_lut_ack_req(udp_lut_ack)
    );

    // Optional P2.2 UDP v5 22B-Header MTU-1280 Framer
    wire       u5_busy, u5_preq, u5_tv, u5_tsop, u5_teop;
    wire [7:0] u5_tb;
    generate
        if (USE_UDP_V5 != 0) begin : gen_udp_v5
            udp_v5_framer u_udp_v5 (
                .clk(clk), .rst_n(rst_n),
                .tx_start(depth_v && depth_eol), .tx_busy(u5_busy),
                .tx_type(8'h03), .tx_flags({st_acc_rdy, 1'b1, 1'b1, 1'b1, st_acc_reas}),
                .tx_frame_id(out_fid), .tx_cfg_epoch(out_ep),
                .tx_row_id({4'd0, px_y}), .tx_offset(16'd0), .tx_len(16'd1280),
                .tx_width(IMG_W[15:0]), .tx_height(IMG_H[15:0]), .tx_frac(FRAC[7:0]),
                .tx_pay_req(u5_preq), .tx_pay_byte(depth_q[7:0]),
                .udp_tx_valid(u5_tv), .udp_tx_sop(u5_tsop), .udp_tx_eop(u5_teop), .udp_tx_byte(u5_tb)
            );
        end else begin : gen_udp_v5_byp
            assign u5_busy = 1'b0; assign u5_preq = 1'b0;
            assign u5_tv = 1'b0; assign u5_tsop = 1'b0; assign u5_teop = 1'b0; assign u5_tb = 8'd0;
        end
    endgenerate

    // Observable XOR reduction (ensures 100% logic retention across all modes)
    reg tx_obs_r;
    always @(posedge clk) begin
        if (!rst_n) begin
            led      <= 8'd0;
            tx_obs_r <= 1'b1;
        end else begin
            led[2:0] <= led_ryg;
            led[3]   <= sync_lck ^ sync_z ^ vts_req ^ f_ready ^ f_valid;
            led[4]   <= buz_pwm ^ buz_en ^ (^obs_sec) ^ st_acc_mot ^ st_acc_rdy;
            led[5]   <= (^loc_ov) ^ (^loc_x0) ^ (^loc_zm[15:0]) ^ ddr_wr_en_u ^ (^ddr_wr_addr_u);
            led[6]   <= hdmi_de ^ (^hdmi_rgb) ^ (^ddr_wr_l_u) ^ (^ddr_wr_r_u);
            led[7]   <= udp_tx_v ^ (^udp_tx_b) ^ udp_lut_ack ^ (^depth_q) ^ u5_tv ^ (^u5_tb);
            tx_obs_r <= arm_v ^ (^arm_b) ^ (^depth_inv_cnt) ^ (^sync_fps) ^ (^sync_err) ^ (^vts_val) ^
                        (^loc_y0) ^ (^loc_x1) ^ (^loc_y1) ^ (^loc_xm[15:0]) ^ (^loc_ym[15:0]) ^
                        udp_pay_req ^ udp_tx_sop ^ udp_tx_eop ^ udp_rx_ok ^ depth_v ^ depth_sof ^ depth_eol ^
                        (^out_fid) ^ (^out_ep) ^ (^out_cid) ^ (^out_ts[15:0]) ^ (^s_adm[7:0]) ^ (^s_done[7:0]) ^
                        (^s_drop[7:0]) ^ (^s_dreas) ^ (^st_acc_cnt) ^ u5_busy ^ u5_preq ^ u5_tsop ^ u5_teop;
        end
    end
    assign uart_tx = tx_obs_r;
endmodule
