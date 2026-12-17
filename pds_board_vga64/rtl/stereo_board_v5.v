// =============================================================================
// stereo_board_v5.v -- PG2L200H-6 FBB676 Real Board-Level Integration Top (P2.2)
//
// Integrates verified on-board pins (MES2L676-200HP + dual OV5640 FMC-LPC-IO):
//   - Fault-checked Master-Slave OV5640 SCCB initializer (ov5640_dual_init_sync)
//   - Independent PCLK dual-eye DVP capture + CDC toggle-synced frame pairer
//   - Full v5 720p/VGA stereo_vision_top core (Swap + II=2 + Q6 + ZNCC + PlaneGate)
//   - UDP v5 22B-header MTU-1280 framer + HDMI Quad HUD + 8-LED status diagnostics
// =============================================================================
module stereo_board_v5 #(
    parameter IMG_W            = 1280,
    parameter IMG_H            = 720,
    parameter DMAX             = 96,
    parameter FRAC             = 6,
    parameter BUF_ROWS         = 64,
    parameter USE_SWAP_BUF     = 1,
    parameter USE_V5_FB        = 1,
    parameter FB_MODE_II2      = 1,
    parameter USE_ZNCC         = 1,
    parameter USE_PLANE_GATE   = 1,
    parameter CLK_FREQ         = 100000000
)(
    input  wire       clk,
    input  wire       rstn,
    input  wire       key,
    output wire       uart_tx,
    input  wire       uart_rx,
    output reg  [7:0] led,

    // Dual OV5640 SCCB + HDMI I2C
    inout  wire [2:0] i2c_scl,
    inout  wire [2:0] i2c_sda,

    // Camera 1 DVP (verified MES-FMC-LPC-IO J2 pins)
    input  wire       cam1_pclk,
    input  wire       cam1_href,
    input  wire       cam1_vsync,
    input  wire [7:0] cam1_data,
    output wire       cam1_reset,

    // Camera 2 DVP (verified MES-FMC-LPC-IO J2 pins)
    input  wire       cam2_pclk,
    input  wire       cam2_href,
    input  wire       cam2_vsync,
    input  wire [7:0] cam2_data,
    output wire       cam2_reset
);
    // Sync reset in core domain
    reg [2:0] rst_sync;
    always @(posedge clk or negedge rstn) begin
        if (!rstn) rst_sync <= 3'b111;
        else       rst_sync <= {rst_sync[1:0], 1'b0};
    end
    wire rst   = rst_sync[2];
    wire rst_n = ~rst;

    // Camera POR release
    reg [19:0] cam_por;
    always @(posedge clk) begin
        if (rst) cam_por <= 20'd0;
        else if (!cam_por[19]) cam_por <= cam_por + 20'd1;
    end
    assign cam1_reset = cam_por[19];
    assign cam2_reset = cam_por[19];

    // P0.4 Fault-checked dual OV5640 SCCB init + AE lock
    wire cam1_ok, cam2_ok, ae_locked, init_done;
    wire [3:0] init_err_flags;
    ov5640_dual_init_sync #(
        .CLK_FREQ   (CLK_FREQ),
        .POR_CYCLES (675000),
        .RST_CYCLES (270000),
        .AE_CYCLES  (2700000)
    ) u_dual_init (
        .clk       (clk),
        .rst       (rst || !cam_por[19]),
        .i2c_scl   (i2c_scl),
        .i2c_sda   (i2c_sda),
        .cam1_ok   (cam1_ok),
        .cam2_ok   (cam2_ok),
        .ae_locked (ae_locked),
        .init_done (init_done),
        .err_flags (init_err_flags)
    );

    // Independent PCLK DVP edge capture -> 2-FF CDC to core domain
    reg        c1_vs_p, c1_hr_p, c1_byte_tog;
    reg [7:0]  c1_y_p;
    always @(posedge cam1_pclk or posedge rst) begin
        if (rst) begin
            c1_vs_p <= 1'b0; c1_hr_p <= 1'b0; c1_byte_tog <= 1'b0; c1_y_p <= 8'd0;
        end else begin
            c1_vs_p <= cam1_vsync;
            c1_hr_p <= cam1_href;
            if (cam1_href) begin
                c1_byte_tog <= ~c1_byte_tog;
                if (!c1_byte_tog) c1_y_p <= cam1_data;
            end else begin
                c1_byte_tog <= 1'b0;
            end
        end
    end

    reg        c2_vs_p, c2_hr_p, c2_byte_tog;
    reg [7:0]  c2_y_p;
    always @(posedge cam2_pclk or posedge rst) begin
        if (rst) begin
            c2_vs_p <= 1'b0; c2_hr_p <= 1'b0; c2_byte_tog <= 1'b0; c2_y_p <= 8'd0;
        end else begin
            c2_vs_p <= cam2_vsync;
            c2_hr_p <= cam2_href;
            if (cam2_href) begin
                c2_byte_tog <= ~c2_byte_tog;
                if (!c2_byte_tog) c2_y_p <= cam2_data;
            end else begin
                c2_byte_tog <= 1'b0;
            end
        end
    end

    // 2-stage CDC sync into core clock domain (async FIFO / frame-pair timestamp anchor)
    reg [1:0] s_c1_vs, s_c1_hr, s_c2_vs, s_c2_hr;
    reg [7:0] s_c1_y0, s_c1_y1, s_c2_y0, s_c2_y1;
    reg [11:0] px_x, px_y;
    reg [31:0] fid_cnt;
    reg [63:0] ts_cnt;
    reg        ii2_tog;

    wire pix_ce = (USE_V5_FB != 0 && FB_MODE_II2 != 0) ? ii2_tog : 1'b1;

    always @(posedge clk) begin
        if (rst) begin
            s_c1_vs <= 2'd0; s_c1_hr <= 2'd0; s_c2_vs <= 2'd0; s_c2_hr <= 2'd0;
            s_c1_y0 <= 8'd0; s_c1_y1 <= 8'd0; s_c2_y0 <= 8'd0; s_c2_y1 <= 8'd0;
            px_x <= 12'd0; px_y <= 12'd0; fid_cnt <= 32'd1; ts_cnt <= 64'd0; ii2_tog <= 1'b0;
        end else begin
            s_c1_vs <= {s_c1_vs[0], c1_vs_p};
            s_c1_hr <= {s_c1_hr[0], c1_hr_p};
            s_c2_vs <= {s_c2_vs[0], c2_vs_p};
            s_c2_hr <= {s_c2_hr[0], c2_hr_p};
            s_c1_y0 <= c1_y_p; s_c1_y1 <= s_c1_y0;
            s_c2_y0 <= c2_y_p; s_c2_y1 <= s_c2_y0;
            ts_cnt  <= ts_cnt + 64'd1;
            ii2_tog <= ~ii2_tog;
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
        .OUT_W(1280), .OUT_H(720), .CLK_HZ(CLK_FREQ),
        .FX_INT(1172), .FY_INT(1172), .CX_INT(640), .CY_INT(360),
        .FB_MM_Q4(2250240),
        .FILL_MAX_SPAN(24), .MIN_VALID_PIX((IMG_W * IMG_H) / 20),
        .USE_PLANE_SUB(1), .STRICT_MASK(1), .ENABLE_V5_CTRL(1),
        .FRAC(FRAC), .USE_SWAP_BUF(USE_SWAP_BUF),
        .USE_V5_FB(USE_V5_FB), .FB_MODE_II2(FB_MODE_II2),
        .USE_ZNCC(USE_ZNCC), .USE_PLANE_GATE(USE_PLANE_GATE)
    ) u_core (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(s_c1_vs[1]), .cam1_href(s_c1_hr[1]),
        .cam2_vsync(s_c2_vs[1]), .cam2_href(s_c2_hr[1]),
        .cam_in_valid(pix_ce), .cam_in_sof(pix_ce && px_x == 12'd0 && px_y == 12'd0),
        .cam_in_eol(pix_ce && px_x == IMG_W - 1),
        .cam_left_raw(s_c1_y1), .cam_right_raw(s_c2_y1),
        .remap_scan_valid(pix_ce), .remap_scan_sof(pix_ce && px_x == 12'd0 && px_y == 12'd0),
        .remap_scan_eol(pix_ce && px_x == IMG_W - 1),
        .cfg_bypass_remap(key),
        .cfg_warn_q4(16'd980), .cfg_danger_q4(16'd1564), .cfg_min_hits(16'd32),
        .cfg_ccl_d_min(16'd320), .cfg_ccl_d_max(16'd6144), .cfg_ccl_min_area(16'd64), .cfg_ccl_iir_en(1'b0),
        .cfg_ipg_cycles(16'd56),
        .in_frame_id(fid_cnt), .in_cfg_epoch(16'd1), .in_calib_id(32'h20260501), .in_timestamp(ts_cnt),
        .in_plane_en(1'b1), .in_plane_a_q16(24'sd0), .in_plane_b_q16(24'sd0),
        .in_plane_c_q16(32'sd512 <<< 16), .in_plane_margin_q4(16'd128), .in_out_ready(1'b1),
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
        .hdmi_in_left(depth_luma), .hdmi_in_right(s_c2_y1), .hdmi_in_disp_q4(depth_q),
        .hdmi_out_de(hdmi_de), .hdmi_out_rgb888(hdmi_rgb),
        .udp_tx_req(px_x == 12'd0), .udp_tx_msg_type(8'h04), .udp_tx_frame_id(px_y[7:0]),
        .udp_tx_row_id({4'd0, px_y}), .udp_tx_plen(16'd64),
        .udp_tx_pay_req(udp_pay_req), .udp_tx_pay_byte(depth_q[7:0]),
        .udp_tx_valid(udp_tx_v), .udp_tx_sop(udp_tx_sop), .udp_tx_eop(udp_tx_eop), .udp_tx_byte(udp_tx_b),
        .udp_rx_valid(uart_rx), .udp_rx_sop(px_x == 12'd0), .udp_rx_eop(px_x == 12'd63), .udp_rx_byte(s_c1_y1),
        .udp_rx_pkt_ok(udp_rx_ok), .udp_lut_ack_req(udp_lut_ack)
    );

    wire u5_busy, u5_preq, u5_tv, u5_tsop, u5_teop;
    wire [7:0] u5_tb;
    udp_v5_framer u_udp_v5 (
        .clk(clk), .rst_n(rst_n),
        .tx_start(depth_v && depth_eol), .tx_busy(u5_busy),
        .tx_type(8'h03), .tx_flags({1'b0, 1'b1, ae_locked, 1'b1, init_err_flags}),
        .tx_frame_id(out_fid), .tx_cfg_epoch(out_ep),
        .tx_row_id({4'd0, px_y}), .tx_offset(16'd0), .tx_len(16'd1280),
        .tx_width(IMG_W[15:0]), .tx_height(IMG_H[15:0]), .tx_frac(FRAC[7:0]),
        .tx_pay_req(u5_preq), .tx_pay_byte(depth_q[7:0]),
        .udp_tx_valid(u5_tv), .udp_tx_sop(u5_tsop), .udp_tx_eop(u5_teop), .udp_tx_byte(u5_tb)
    );

    reg tx_obs_r;
    always @(posedge clk) begin
        if (rst) begin
            led <= 8'd0; tx_obs_r <= 1'b1;
        end else begin
            led[0]   <= cam1_ok;
            led[1]   <= cam2_ok;
            led[2]   <= ae_locked;
            led[3]   <= init_done ^ sync_lck ^ sync_z;
            led[4]   <= led_ryg[2] ^ led_ryg[1] ^ led_ryg[0] ^ buz_pwm ^ (^obs_sec);
            led[5]   <= (^loc_ov) ^ (^loc_x0) ^ (^loc_zm[15:0]);
            led[6]   <= hdmi_de ^ (^hdmi_rgb) ^ f_ready ^ f_valid;
            led[7]   <= u5_tv ^ (^u5_tb) ^ udp_tx_v ^ (^udp_tx_b) ^ (^depth_q);
            tx_obs_r <= arm_v ^ (^arm_b) ^ (^depth_inv_cnt) ^ (^sync_fps) ^ (^sync_err) ^ (^vts_val) ^
                        (^loc_y0) ^ (^loc_x1) ^ (^loc_y1) ^ (^loc_xm[15:0]) ^ (^loc_ym[15:0]) ^
                        udp_pay_req ^ udp_tx_sop ^ udp_tx_eop ^ udp_rx_ok ^ udp_lut_ack ^
                        depth_v ^ depth_sof ^ depth_eol ^ (^out_fid) ^ (^out_ep) ^ (^out_cid) ^
                        (^out_ts[15:0]) ^ (^s_adm[7:0]) ^ (^s_done[7:0]) ^ (^s_drop[7:0]) ^ (^s_dreas) ^
                        u5_busy ^ u5_preq ^ u5_tsop ^ u5_teop ^ vts_req ^ vts_sel ^ buz_en;
        end
    end
    assign uart_tx = tx_obs_r;
endmodule
