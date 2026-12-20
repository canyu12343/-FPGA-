// =============================================================================
// stereo_vision_top.v — OmniStereo-PG200 v5 纯硬件全流水顶层 (P0.2/P0.3/P0.5)
//
// v5 关键加固:
//   1) P0.2 Remap 左右独立有效掩码 (rm_l_rect_v / rm_r_rect_v) 贯通至 ad_census7_omni
//   2) P0.3 完整帧契约与多支路排空信用:
//      - frame_ready / frame_valid / frame_id[31:0] / cfg_epoch[15:0] / calib_id[31:0] / timestamp[63:0]
//      - SOF 原子双缓冲锁存运行参数与 2D 平面系数 (帧中改参绝不撕裂当前帧!)
//      - 独立追踪 post / fill / ccl / obs 四支路完成信用 + 短帧/死锁 Watchdog 自动恢复 + drop_reason
//      - 完整采集/准入/完成/丢弃统计计数器
//   3) P0.5 物理基线 B=30mm 统一默认值 (VGA fx=586 FB_Q4=281280; 支持 Q6 FB_MM_Q6 参数覆盖)
//      + 解除 cfg_plane_en 硬绑 0 (ENABLE_PLANE_PORTS=1 时由双缓冲端口动态驱动)
//   4) 100% 向下兼容 v4 Testbench 与既有端口!
// =============================================================================
module stereo_vision_top #(
    parameter IMG_W               = 640,
    parameter IMG_H               = 480,
    parameter DMAX                = 128,
    parameter BUF_ROWS            = 64,
    parameter OUT_W               = 1280,
    parameter OUT_H               = 720,
    parameter CLK_HZ              = 100000000,
    parameter FX_INT              = 586,
    parameter FY_INT              = 586,
    parameter CX_INT              = 320,
    parameter CY_INT              = 240,
    parameter FB_MM_Q4            = 281280,     // VGA B=30 Q4: 586*30*16; 720p Q6: 2250240
    parameter PWM_BASE_DIV        = 32'd5000000,
    parameter FILL_MAX_SPAN       = 0,
    parameter MIN_VALID_PIX       = 0,
    parameter USE_PLANE_SUB       = 1,
    parameter STRICT_MASK         = 0,          // 1: 启用 7x7 左右独立有效掩码传播
    parameter ENABLE_V5_CTRL      = 0,          // 1: 启用外部 frame_id/cfg_plane/out_ready 端口 (0 兼容旧 TB)
    parameter WATCHDOG_CYCLES     = 2000000,
    parameter FRAME_DEADLINE_CYC  = 0,          // 0 -> IMG_W*IMG_H*6 + WATCHDOG_CYCLES (hard deadline)
    parameter FRAC                = 4,          // 4: Q4 (v4 compat); 6: Q6 (v5 performance)
    parameter USE_SWAP_BUF        = 0,          // 1: v5 single-line alternating reverse buffer
    parameter USE_V5_FB           = 0,          // 1: v5 12-cluster x 8-lane SGM feedback
    parameter USE_V6_FB           = 0,          // 1: v6 P1 precomputed-P2 12-cluster SGM feedback
    parameter FB_MODE_II2         = 0,          // 1: v5/v6 H0/H1 II=2 feedback
    parameter USE_ZNCC            = 0,          // 1: v5 363-APM 11x11 log2-ZNCC refiner
    parameter ZNCC_FOLD_II2       = 0,          // 0: 363-APM II=1; 1: folded II=2
    parameter USE_PLANE_GATE      = 0,          // 1: v5/v6 dedicated Q6+16 plane_gate_v5
    parameter STRICT_C63          = 1,          // 1: v6 P0 forbid C=63 invalid lanes from winning WTA
    parameter USE_REMAP_SCHED     = 0,          // 1: v6 internal EOL-watermark remap_scheduler_v6
    parameter LOOKAHEAD_Y         = 1,          // remap_scheduler_v6 forward lookahead rows
    parameter LOOKBACK_Y          = 0,          // remap_scheduler_v6 backward lookback rows
    parameter RJ_FIFO_AW          = 14,         // v6 rect_join_v6 FIFO_AW (14 -> 16384x18b = 8 DRM36K)
    parameter GRID_VERIFY_V9      = 0,          // 1: require a verified grid and matching descriptor
    parameter [31:0] GRID_CRC32_V9= 32'd0,
    parameter [31:0] GRID_ID_V9   = 32'd0,
    parameter [15:0] GRID_EPOCH_V9= 16'd0
)(
    input  wire        clk,
    input  wire        rst_n,

    // 双目同步监控输入
    input  wire        cam1_vsync,
    input  wire        cam1_href,
    input  wire        cam2_vsync,
    input  wire        cam2_href,

    // 原始双目像素输入流 (契约 1)
    input  wire        cam_in_valid,
    input  wire        cam_in_sof,
    input  wire        cam_in_eol,
    input  wire [7:0]  cam_left_raw,
    input  wire [7:0]  cam_right_raw,

    // 校正查询扫描触发
    input  wire        remap_scan_valid,
    input  wire        remap_scan_sof,
    input  wire        remap_scan_eol,
    input  wire        cfg_bypass_remap,

    // 运行配置寄存器
    input  wire [15:0] cfg_warn_q4,
    input  wire [15:0] cfg_danger_q4,
    input  wire [15:0] cfg_min_hits,
    input  wire [15:0] cfg_ccl_d_min,
    input  wire [15:0] cfg_ccl_d_max,
    input  wire [15:0] cfg_ccl_min_area,
    input  wire        cfg_ccl_iir_en,
    input  wire [15:0] cfg_ipg_cycles,

    // v5 P0.3/P0.5 帧描述符、双缓冲 2D 平面参数与下游背压
    input  wire [31:0]        in_frame_id,
    input  wire [15:0]        in_cfg_epoch,
    input  wire [31:0]        in_calib_id,
    input  wire [63:0]        in_timestamp,
    input  wire               in_plane_en,
    input  wire signed [23:0] in_plane_a_q16,
    input  wire signed [23:0] in_plane_b_q16,
    input  wire signed [31:0] in_plane_c_q16,
    input  wire [15:0]        in_plane_margin_q4,
    input  wire               in_out_ready,

    // v5 P0.3 帧握手与诊断统计输出
    output wire        frame_ready,
    output wire        frame_valid,
    output reg  [31:0] out_frame_id,
    output reg  [15:0] out_cfg_epoch,
    output reg  [31:0] out_calib_id,
    output reg  [63:0] out_timestamp,
    output reg  [31:0] stat_admit_cnt,
    output reg  [31:0] stat_done_cnt,
    output reg  [31:0] stat_drop_cnt,
    output reg  [3:0]  stat_drop_reason, // [3]=watchdog, [2]=short_frame, [1]=ccl_busy, [0]=pipe_busy

    // 深度流直出观测端口
    output wire        depth_out_valid,
    output wire        depth_out_sof,
    output wire        depth_out_eol,
    output wire [15:0] depth_out_q4,
    output wire [7:0]  depth_out_luma,
    output wire [19:0] depth_invalid_cnt,

    // 双目同步锁相与 VTS 自动微调输出
    output wire [15:0] sync_fps_x10,
    output wire [15:0] sync_err_lines,
    output wire        sync_locked,
    output wire        sync_zero_lock,
    output wire        vts_adj_req,
    output wire        vts_adj_cam_sel,
    output wire [15:0] vts_adj_val,

    // 硬件避障声光 + 机械臂串口引导输出
    output wire        obs_valid,
    output wire [9:0]  obs_sector_alert,
    output wire [1:0]  obs_global_alert,
    output wire [2:0]  led_ryg,
    output wire        buzzer_en,
    output wire        buzzer_pwm,
    output wire        arm_tx_valid,
    output wire [7:0]  arm_tx_byte,

    // TOP-4 硬件 3D 目标定位输出
    output wire        loc_valid,
    output wire [3:0]  loc_obj_valid,
    output wire [11:0] loc_x0,
    output wire [11:0] loc_y0,
    output wire [11:0] loc_x1,
    output wire [11:0] loc_y1,
    output wire signed [31:0] loc_x_mm,
    output wire signed [31:0] loc_y_mm,
    output wire signed [31:0] loc_z_mm,

    // HDMI 四分屏 HUD 光栅输入/输出
    input  wire        hdmi_in_de,
    input  wire [11:0] hdmi_in_x,
    input  wire [11:0] hdmi_in_y,
    input  wire [7:0]  hdmi_in_left,
    input  wire [7:0]  hdmi_in_right,
    input  wire [15:0] hdmi_in_disp_q4,
    output wire        hdmi_out_de,
    output wire [23:0] hdmi_out_rgb888,

    // 千兆网 UDP 契约 3 双向字节流
    input  wire        udp_tx_req,
    input  wire [7:0]  udp_tx_msg_type,
    input  wire [7:0]  udp_tx_frame_id,
    input  wire [15:0] udp_tx_row_id,
    input  wire [15:0] udp_tx_plen,
    output wire        udp_tx_pay_req,
    input  wire [7:0]  udp_tx_pay_byte,
    output wire        udp_tx_valid,
    output wire        udp_tx_sop,
    output wire        udp_tx_eop,
    output wire [7:0]  udp_tx_byte,

    input  wire        udp_rx_valid,
    input  wire        udp_rx_sop,
    input  wire        udp_rx_eop,
    input  wire [7:0]  udp_rx_byte,
    output wire        udp_rx_pkt_ok,
    output wire        udp_lut_ack_req,

    // v6 P0 诊断、对齐流与显式语义输出 (向下兼容旧 TB, 可悬空)
    output wire        pix_ready,
    output wire [15:0] rj_stat_peak,
    output wire [3:0]  rj_err_flags,
    output wire        loc_ccl_done,
    output wire        loc_frame_error,
    output wire        loc_result_valid,
    output reg  [15:0] out_generation_id,
    output wire        out_ref_valid,
    output wire        out_ref_sof,
    output wire        out_ref_eol,
    output wire [15:0] out_ref_disp_q6,
    output wire [7:0]  out_ref_luma,
    output wire [7:0]  out_ref_right_luma,
    output wire [7:0]  out_ref_conf,
    output wire        out_ref_refined,
    output wire        out_pg_fg_valid,
    output wire        grid_installed_v9,
    output wire        grid_fault_v9,
    output wire        grid_committed_v9
);
    // A live change to bypass must never reroute an in-flight calibrated frame.
    wire bypass_i = (GRID_VERIFY_V9 != 0) ? 1'b0 : cfg_bypass_remap;
    localparam GW = (IMG_W + 15) / 16 + 1;

    // -------------------------------------------------------------------------
    // 1. 双目 0 行同步监控与 VTS 自动追赶
    // -------------------------------------------------------------------------
    wire [31:0] cam1_fcnt_unused, cam2_fcnt_unused;
    stereo_sync_align #(.CLK_HZ(CLK_HZ)) u_sync (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(cam1_vsync), .cam1_href(cam1_href),
        .cam2_vsync(cam2_vsync), .cam2_href(cam2_href),
        .out_fps_x10(sync_fps_x10), .out_sync_err_lines(sync_err_lines),
        .out_sync_locked(sync_locked), .out_sync_zero_lock(sync_zero_lock),
        .out_cam1_frames(cam1_fcnt_unused), .out_cam2_frames(cam2_fcnt_unused),
        .vts_adj_req(vts_adj_req), .vts_adj_cam_sel(vts_adj_cam_sel), .vts_adj_val(vts_adj_val)
    );

    // -------------------------------------------------------------------------
    // 2. UDP 收发 + IPG 零丢包整形 + 0x10 压缩双目 LUT 热更新解包
    // -------------------------------------------------------------------------
    wire        tx_grant, tx_busy, pacer_wait_unused;
    wire        rx_pkt_err_unused, lut_wr_en_b;
    wire [7:0]  rx_mtype_u, rx_fid_u, lut_wr_data_b;
    wire [15:0] rx_rowid_u;
    wire [23:0] lut_wr_addr_b;

    udp_ipg_pacer u_pacer (
        .clk(clk), .rst_n(rst_n),
        .cfg_ipg_cycles(cfg_ipg_cycles),
        .in_tx_req(udp_tx_req), .in_udp_eop(udp_tx_eop), .in_tx_busy(tx_busy),
        .out_tx_grant(tx_grant), .out_pacer_wait(pacer_wait_unused)
    );

    udp_packet_framer #(.STRICT_LUT_V9(GRID_VERIFY_V9), .LUT_EPOCH_V9(GRID_EPOCH_V9[7:0])) u_udp (
        .clk(clk), .rst_n(rst_n),
        .tx_start(tx_grant),
        .tx_msg_type(udp_tx_msg_type), .tx_frame_id(udp_tx_frame_id),
        .tx_row_id(udp_tx_row_id), .tx_payload_len(udp_tx_plen),
        .tx_pay_req(udp_tx_pay_req), .tx_pay_byte(udp_tx_pay_byte),
        .udp_tx_valid(udp_tx_valid), .udp_tx_sop(udp_tx_sop), .udp_tx_eop(udp_tx_eop),
        .udp_tx_byte(udp_tx_byte), .tx_busy(tx_busy),
        .udp_rx_valid(udp_rx_valid), .udp_rx_sop(udp_rx_sop), .udp_rx_eop(udp_rx_eop),
        .udp_rx_byte(udp_rx_byte),
        .rx_pkt_ok(udp_rx_pkt_ok), .rx_pkt_err(rx_pkt_err_unused),
        .rx_msg_type(rx_mtype_u), .rx_frame_id(rx_fid_u), .rx_row_id(rx_rowid_u),
        .lut_wr_en(lut_wr_en_b), .lut_wr_addr(lut_wr_addr_b), .lut_wr_data(lut_wr_data_b),
        .lut_ack_req(udp_lut_ack_req)
    );

    reg [7:0]  lut_b0, lut_b1, lut_b2, lut_b3, lut_b4, lut_b5, lut_b6;
    reg        lut_node_wr;
    reg [7:0]  lut_node_gx, lut_node_gy;
    reg [7:0]  lut_cnt_x, lut_cnt_y;
    reg signed [15:0] lut_lx_q4, lut_ly_q4, lut_rx_q4, lut_ry_q4;

    always @(posedge clk) begin
        if (!rst_n) begin
            lut_node_wr <= 1'b0; lut_node_gx <= 8'd0; lut_node_gy <= 8'd0;
            lut_cnt_x <= 8'd0; lut_cnt_y <= 8'd0;
            lut_b0 <= 8'd0; lut_b1 <= 8'd0; lut_b2 <= 8'd0; lut_b3 <= 8'd0;
            lut_b4 <= 8'd0; lut_b5 <= 8'd0; lut_b6 <= 8'd0;
            lut_lx_q4 <= 16'sd0; lut_ly_q4 <= 16'sd0; lut_rx_q4 <= 16'sd0; lut_ry_q4 <= 16'sd0;
        end else begin
            lut_node_wr <= 1'b0;
            if (lut_wr_en_b) begin
                if (lut_wr_addr_b == 24'd0) begin
                    lut_cnt_x <= 8'd0;
                    lut_cnt_y <= 8'd0;
                end
                case (lut_wr_addr_b[2:0])
                    3'd0: lut_b0 <= lut_wr_data_b;
                    3'd1: lut_b1 <= lut_wr_data_b;
                    3'd2: lut_b2 <= lut_wr_data_b;
                    3'd3: lut_b3 <= lut_wr_data_b;
                    3'd4: lut_b4 <= lut_wr_data_b;
                    3'd5: lut_b5 <= lut_wr_data_b;
                    3'd6: lut_b6 <= lut_wr_data_b;
                    3'd7: begin
                        lut_node_wr <= 1'b1;
                        lut_node_gx <= lut_cnt_x;
                        lut_node_gy <= lut_cnt_y;
                        lut_lx_q4   <= $signed({lut_b1, lut_b0});
                        lut_ly_q4   <= $signed({lut_b3, lut_b2});
                        lut_rx_q4   <= $signed({lut_b5, lut_b4});
                        lut_ry_q4   <= $signed({lut_wr_data_b, lut_b6});
                        if (lut_cnt_x == GW - 1) begin
                            lut_cnt_x <= 8'd0;
                            lut_cnt_y <= lut_cnt_y + 8'd1;
                        end else begin
                            lut_cnt_x <= lut_cnt_x + 8'd1;
                        end
                    end
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // 3. 左右双目在线热更新极线校正引擎 (可选 remap_scheduler_v6 -> grid_lut_interp -> remap_bilinear)
    // -------------------------------------------------------------------------
    wire sched_qry_v, sched_qry_sof, sched_qry_eol, sched_busy_u, sched_can_wr_u, sched_wr_win_ok;
    wire [11:0] sched_qx_u, sched_qy_u;
    wire        sgm_swap_busy;
    wire        rj_wr_near_full;
    reg         ii2_cooldown;
    reg         sched_ii2_cooldown;
    reg         wd_flush_pulse;
    reg  [2:0]  wd_lut_mask_cnt;
    wire        pipe_rst_n = rst_n && !wd_flush_pulse;
    wire        eff_out_ready = (ENABLE_V5_CTRL != 0) ? in_out_ready : 1'b1;
    wire        is_ii2_mode   = ((USE_V5_FB != 0 || USE_V6_FB != 0) && (FB_MODE_II2 != 0));
    wire        ii2_pace_ok   = !(is_ii2_mode && ii2_cooldown);
    // sched_qry_v is already registered inside remap_scheduler_v6 (qry_valid <= fire_qry),
    // so gating fire_qry directly with !sched_qry_v produces exact 1-on/1-off II=2 pacing!
    wire        sched_ii2_ok  = !(is_ii2_mode && sched_qry_v);
    // Bypass mode paces directly at st_in_v; non-bypass USE_REMAP_SCHED=1 paces at u_rsched so
    // the 9 in-flight tokens in u_lut+u_remap are NEVER dropped on random eff_out_ready deassertion!
    wire        sched_qry_rdy = eff_out_ready && sched_ii2_ok && !rj_wr_near_full && !sgm_swap_busy && !wd_flush_pulse && (wd_lut_mask_cnt == 3'd0);
    wire        entry_ready_w = (bypass_i || (USE_REMAP_SCHED == 0)) ?
                                (eff_out_ready && ii2_pace_ok && !rj_wr_near_full && !wd_flush_pulse) :
                                (!wd_flush_pulse);
    wire        grid_node_wr, grid_safe_idle, grid_admit;
    wire [7:0]  grid_x, grid_y;
    wire [63:0] grid_word;
    // Also reserve the interval between accepted camera SOF and rectified SOF.
    reg         awaiting_rect_sof;
    reg [31:0]  prep_stall, prep_age;
    reg         cam_open;
    reg [11:0]  cam_col, cam_row;
    wire        cam_slot_ok = cam_in_sof ? (sched_can_wr_u && frame_ready) :
                                ((GRID_VERIFY_V9 == 0) || (cam_open && !wd_flush_pulse));
    wire        cam_wr_accept = cam_in_valid && !bypass_i && sched_wr_win_ok && cam_slot_ok;
    generate
        if (GRID_VERIFY_V9 != 0) begin : gen_grid_v9
            grid_commit_v9 #(.IMG_W(IMG_W), .IMG_H(IMG_H), .EXPECT_CRC(GRID_CRC32_V9)) u_grid (
                .clk(clk),.rst_n(rst_n),.byte_valid(lut_wr_en_b),.chunk_last(udp_lut_ack_req),
                .packet_bad(rx_pkt_err_unused),.byte_address(lut_wr_addr_b),.byte_data(lut_wr_data_b),
                .idle(grid_safe_idle),.admit(grid_admit),.installed(grid_installed_v9),
                .fault(grid_fault_v9),.commit_pulse(grid_committed_v9),
                .node_valid(grid_node_wr),.node_x(grid_x),.node_y(grid_y),.node_data(grid_word));
        end else begin : gen_legacy_grid
            assign grid_node_wr = lut_node_wr;
            assign grid_x = lut_node_gx;
            assign grid_y = lut_node_gy;
            assign grid_word = {lut_ry_q4,lut_rx_q4,lut_ly_q4,lut_lx_q4};
            assign grid_admit = 1'b1;
            assign grid_installed_v9 = 1'b0;
            assign grid_fault_v9 = 1'b0;
            assign grid_committed_v9 = 1'b0;
        end
    endgenerate

    generate
        if (USE_REMAP_SCHED != 0) begin : gen_rsched_v6
            remap_scheduler_v6 #(
                .IMG_W(IMG_W), .IMG_H(IMG_H), .BUF_ROWS(BUF_ROWS),
                .LOOKAHEAD_Y(LOOKAHEAD_Y), .LOOKBACK_Y(LOOKBACK_Y)
            ) u_rsched (
                .clk(clk), .rst_n(pipe_rst_n), .flush(wd_flush_pulse),
                .wr_valid(cam_wr_accept),
                .wr_sof(cam_in_sof), .wr_eol(cam_in_eol),
                .cfg_lookahead_y(12'd0),
                .qry_ready(sched_qry_rdy),
                .qry_valid(sched_qry_v), .qry_sof(sched_qry_sof), .qry_eol(sched_qry_eol),
                .qry_x(sched_qx_u), .qry_y(sched_qy_u),
                .sched_busy(sched_busy_u), .sched_can_admit_wr(sched_can_wr_u),
                .wr_window_ok(sched_wr_win_ok)
            );
        end else begin : gen_rsched_ext
            assign sched_qry_v     = remap_scan_valid;
            assign sched_qry_sof   = remap_scan_sof;
            assign sched_qry_eol   = remap_scan_eol;
            assign sched_qx_u      = 12'd0;
            assign sched_qy_u      = 12'd0;
            assign sched_busy_u    = 1'b0;
            assign sched_can_wr_u  = 1'b1;
            assign sched_wr_win_ok = 1'b1;
        end
    endgenerate

    wire c_lv, c_lsof, c_leol, c_rv, c_rsof, c_reol;
    wire signed [15:0] c_lpx, c_lpy, c_rpx, c_rpy;

    grid_lut_interp #(.IMG_W(IMG_W), .IMG_H(IMG_H)) u_lut_l (
        .clk(clk), .rst_n(rst_n),
        .lut_wr_en(grid_node_wr), .lut_wr_gx(grid_x), .lut_wr_gy(grid_y),
        .lut_wr_sx_q4(grid_word[15:0]), .lut_wr_sy_q4(grid_word[31:16]),
        .in_valid(sched_qry_v), .in_sof(sched_qry_sof), .in_eol(sched_qry_eol),
        .out_valid(c_lv), .out_sof(c_lsof), .out_eol(c_leol),
        .out_px_q4(c_lpx), .out_py_q4(c_lpy)
    );

    grid_lut_interp #(.IMG_W(IMG_W), .IMG_H(IMG_H)) u_lut_r (
        .clk(clk), .rst_n(rst_n),
        .lut_wr_en(grid_node_wr), .lut_wr_gx(grid_x), .lut_wr_gy(grid_y),
        .lut_wr_sx_q4(grid_word[47:32]), .lut_wr_sy_q4(grid_word[63:48]),
        .in_valid(sched_qry_v), .in_sof(sched_qry_sof), .in_eol(sched_qry_eol),
        .out_valid(c_rv), .out_sof(c_rsof), .out_eol(c_reol),
        .out_px_q4(c_rpx), .out_py_q4(c_rpy)
    );

    wire rm_lv, rm_lsof, rm_leol, rm_rv, rm_rsof, rm_reol;
    wire rm_l_rect_v, rm_r_rect_v;
    wire [31:0] rm_l_miss_u, rm_r_miss_u, rm_l_pois_u, rm_r_pois_u, rm_l_coll_u, rm_r_coll_u;
    wire [7:0] rm_ldata, rm_rdata;

    wire c_lv_ok = c_lv && (wd_lut_mask_cnt == 3'd0);
    wire c_rv_ok = c_rv && (wd_lut_mask_cnt == 3'd0);

    remap_bilinear #(.IMG_W(IMG_W), .IMG_H(IMG_H), .BUF_ROWS(BUF_ROWS)) u_remap_l (
        .clk(clk), .rst_n(pipe_rst_n),
        .in_valid((USE_REMAP_SCHED != 0 && !bypass_i) ? cam_wr_accept : cam_in_valid),
        .in_sof(cam_in_sof), .in_eol(cam_in_eol), .in_data(cam_left_raw),
        .qry_valid(c_lv_ok), .qry_sof(c_lsof), .qry_eol(c_leol), .qry_px_q4(c_lpx), .qry_py_q4(c_lpy),
        .out_valid(rm_lv), .out_sof(rm_lsof), .out_eol(rm_leol), .out_data(rm_ldata),
        .out_rect_valid(rm_l_rect_v), .out_miss_cnt(rm_l_miss_u),
        .out_poison_cnt(rm_l_pois_u), .out_coll_cnt(rm_l_coll_u)
    );

    remap_bilinear #(.IMG_W(IMG_W), .IMG_H(IMG_H), .BUF_ROWS(BUF_ROWS)) u_remap_r (
        .clk(clk), .rst_n(pipe_rst_n),
        .in_valid((USE_REMAP_SCHED != 0 && !bypass_i) ? cam_wr_accept : cam_in_valid),
        .in_sof(cam_in_sof), .in_eol(cam_in_eol), .in_data(cam_right_raw),
        .qry_valid(c_rv_ok), .qry_sof(c_rsof), .qry_eol(c_reol), .qry_px_q4(c_rpx), .qry_py_q4(c_rpy),
        .out_valid(rm_rv), .out_sof(rm_rsof), .out_eol(rm_reol), .out_data(rm_rdata),
        .out_rect_valid(rm_r_rect_v), .out_miss_cnt(rm_r_miss_u),
        .out_poison_cnt(rm_r_pois_u), .out_coll_cnt(rm_r_coll_u)
    );

    // 预声明核心深度流水线线网
    wire               ad_v, ad_sof, ad_eol, ad_lok_u;
    wire [DMAX-1:0]    ad_cand_v_u;
    wire [7:0]         ad_luma;
    wire [DMAX*6-1:0]  ad_cost;
    wire               post_v, post_sof, post_eol;
    wire [7:0]         post_luma;
    wire [15:0]        post_raw_q4, post_med_q4;
    wire [19:0]        post_raw_inv_u;
    wire [1:0]         fill_src_tag_u;
    wire [19:0]        fill_inv_cnt_u;

    wire        raw_st_v   = bypass_i ? cam_in_valid  : (rm_lv && rm_rv);
    wire        raw_st_sof = bypass_i ? cam_in_sof    : (rm_lsof && rm_rsof);
    wire        raw_st_eol = bypass_i ? cam_in_eol    : (rm_leol && rm_reol);
    wire [7:0]  st_in_l    = bypass_i ? cam_left_raw  : (rm_l_rect_v ? rm_ldata : 8'd0);
    wire [7:0]  st_in_r    = bypass_i ? cam_right_raw : (rm_r_rect_v ? rm_rdata : 8'd0);
    wire        st_in_l_ok = bypass_i ? 1'b1          : rm_l_rect_v;
    wire        st_in_r_ok = bypass_i ? 1'b1          : rm_r_rect_v;

    // -------------------------------------------------------------------------
    // P0.3 v6 完整帧协议控制: cam_in_sof 描述符锁存 + swap_busy 互斥 + II=2 节拍 + Watchdog 同步 Flush
    // -------------------------------------------------------------------------
    reg         frame_admit_busy;
    reg         frame_accept_cur;
    reg         cr_post_done, cr_fill_done, cr_ccl_done, cr_obs_done;
    reg  [19:0] in_pix_cnt, out_pix_cnt, fill_pix_cnt;
    reg  [11:0] post_x_cnt, post_y_cnt;
    reg  [31:0] wd_cnt, frame_age_cnt;

    // 输入侧 cam_in_sof 描述符与平面参数暂存 (当 Remap 非旁路时避免 SOF 延迟期间外部改写撕裂!)
    reg               pend_desc_v;
    reg  [31:0]       pend_frame_id, pend_calib_id;
    reg  [15:0]       pend_cfg_epoch;
    reg  [63:0]       pend_timestamp;
    reg               pend_plane_en;
    reg signed [23:0] pend_plane_a, pend_plane_b;
    reg signed [31:0] pend_plane_c;
    reg  [15:0]       pend_plane_margin;

    // SOF 原子锁存参数 (帧中参数更新绝不撕裂在途帧!)
    reg               lat_plane_en;
    reg signed [23:0] lat_plane_a;
    reg signed [23:0] lat_plane_b;
    reg signed [31:0] lat_plane_c;
    reg [15:0]        lat_plane_margin;
    reg [15:0]        lat_ccl_d_min, lat_ccl_d_max, lat_ccl_min_area;
    reg               lat_ccl_iir_en;

    wire post_frame_done_now = post_v && (out_pix_cnt == (IMG_W * IMG_H - 1));
    wire fill_frame_done_now = depth_out_valid && (fill_pix_cnt == (IMG_W * IMG_H - 1));

    // 多支路全部排空判定 (ENABLE_V5_CTRL=1 时要求 post/fill/ccl/obs 全部归还信用; 0 时兼容 v4 单 post 信用)
    wire all_credits_done = (ENABLE_V5_CTRL != 0) ?
        ((cr_post_done || post_frame_done_now) &&
         (cr_fill_done || fill_frame_done_now) &&
         (cr_ccl_done  || loc_valid)           &&
         (cr_obs_done  || obs_valid)) :
        (cr_post_done || post_frame_done_now);

    localparam integer EFF_DEADLINE = (FRAME_DEADLINE_CYC > 0) ? FRAME_DEADLINE_CYC : (IMG_W * IMG_H * 6 + WATCHDOG_CYCLES);
    wire prep_expired = (GRID_VERIFY_V9 != 0) && !wd_flush_pulse && awaiting_rect_sof &&
                        ((prep_stall >= WATCHDOG_CYCLES) || (prep_age >= EFF_DEADLINE));
    wire wd_expired = prep_expired || (frame_admit_busy &&
                        ((wd_cnt >= WATCHDOG_CYCLES) || (frame_age_cnt >= EFF_DEADLINE)));
    assign grid_safe_idle = !frame_admit_busy && !sched_busy_u && !awaiting_rect_sof &&
                            !wd_flush_pulse && (wd_lut_mask_cnt==0) && !sched_qry_v && !cam_open;
    wire grid_descriptor_ok = (GRID_VERIFY_V9 == 0) ||
        (rst_n && (USE_REMAP_SCHED != 0) && (ENABLE_V5_CTRL != 0) &&
         !cfg_bypass_remap && grid_admit && !awaiting_rect_sof && !sched_busy_u && !cam_open &&
         (GRID_ID_V9 != 0) && (GRID_EPOCH_V9 != 0) &&
         in_calib_id==GRID_ID_V9 && in_cfg_epoch==GRID_EPOCH_V9);

    assign frame_ready = grid_descriptor_ok && (!frame_admit_busy || all_credits_done) && !sgm_swap_busy && eff_out_ready && !wd_flush_pulse && (bypass_i || (wd_lut_mask_cnt == 3'd0));
    assign frame_valid = frame_admit_busy;
    assign pix_ready   = (USE_REMAP_SCHED != 0 && !bypass_i) ?
                         (sched_wr_win_ok && cam_slot_ok) :
                         (entry_ready_w && (raw_st_sof ? frame_ready : frame_accept_cur));

    // In guarded mode the descriptor and credit belong to the original write
    // SOF. A new profile request or late backpressure only stops future work.
    wire rect_sof_ready = (GRID_VERIFY_V9 == 0) ? frame_ready :
                          (awaiting_rect_sof && pend_desc_v && !frame_admit_busy && !wd_flush_pulse);
    wire sof_fire_ok = raw_st_v && raw_st_sof && rect_sof_ready && entry_ready_w;
    wire sof_drop    = raw_st_v && raw_st_sof && !(rect_sof_ready && entry_ready_w);
    wire st_in_v     = raw_st_v && entry_ready_w && (raw_st_sof ? rect_sof_ready : frame_accept_cur);
    wire st_in_sof   = sof_fire_ok;
    wire st_in_eol   = raw_st_eol && st_in_v;
    always @(posedge clk) begin
        if (!rst_n || wd_flush_pulse || (GRID_VERIFY_V9 == 0)) begin
            awaiting_rect_sof <= 0; prep_age <= 0; prep_stall <= 0;
            cam_open <= 0; cam_row <= 0; cam_col <= 0;
        end else begin
            if (cam_wr_accept && cam_in_sof) begin
                awaiting_rect_sof <= 1; prep_age <= 0; prep_stall <= 0;
                cam_open <= 1; cam_col <= 1; cam_row <= 0;
            end else begin
                if (awaiting_rect_sof) begin
                    prep_age <= prep_age+1'b1;
                    prep_stall <= (cam_wr_accept || sched_qry_v) ? 0 : prep_stall+1'b1;
                end
                if (sof_fire_ok) awaiting_rect_sof <= 0;
                if (cam_wr_accept) begin
                    if (cam_in_eol || (cam_col == IMG_W-1)) begin
                        cam_col <= 0;
                        cam_row <= cam_row+1'b1;
                        if (cam_row == IMG_H-1) cam_open <= 0;
                    end else cam_col <= cam_col+1'b1;
                end
            end
        end
    end

    // 前向声明 ref_v / pg_v 用于真实进度喂狗
    wire        ref_v, ref_sof, ref_eol;
    wire        pg_v, pg_sof, pg_eol, pg_fg_u;

    wire [31:0]        use_fid_w     = (!bypass_i && pend_desc_v) ? pend_frame_id     : in_frame_id;
    wire [15:0]        use_ep_w      = (!bypass_i && pend_desc_v) ? pend_cfg_epoch    : in_cfg_epoch;
    wire [31:0]        use_cal_w     = (!bypass_i && pend_desc_v) ? pend_calib_id     : in_calib_id;
    wire [63:0]        use_ts_w      = (!bypass_i && pend_desc_v) ? pend_timestamp    : in_timestamp;
    wire               use_pen_w     = (!bypass_i && pend_desc_v) ? pend_plane_en     : in_plane_en;
    wire signed [23:0] use_pa_w      = (!bypass_i && pend_desc_v) ? pend_plane_a      : in_plane_a_q16;
    wire signed [23:0] use_pb_w      = (!bypass_i && pend_desc_v) ? pend_plane_b      : in_plane_b_q16;
    wire signed [31:0] use_pc_w      = (!bypass_i && pend_desc_v) ? pend_plane_c      : in_plane_c_q16;
    wire [15:0]        use_pm_w      = (!bypass_i && pend_desc_v) ? pend_plane_margin : in_plane_margin_q4;
    wire [31:0]        next_fid_w    = (ENABLE_V5_CTRL != 0) ? use_fid_w : (stat_admit_cnt + 32'd1);
    wire [15:0]        next_ep_w     = (ENABLE_V5_CTRL != 0) ? use_ep_w  : 16'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            frame_admit_busy  <= 1'b0;
            frame_accept_cur  <= 1'b0;
            cr_post_done      <= 1'b0; cr_fill_done <= 1'b0; cr_ccl_done <= 1'b0; cr_obs_done <= 1'b0;
            in_pix_cnt        <= 20'd0; out_pix_cnt <= 20'd0; fill_pix_cnt <= 20'd0;
            post_x_cnt        <= 12'd0; post_y_cnt  <= 12'd0;
            wd_cnt            <= 32'd0; frame_age_cnt <= 32'd0;
            wd_flush_pulse    <= 1'b0;
            wd_lut_mask_cnt   <= 3'd0;
            ii2_cooldown      <= 1'b0;
            sched_ii2_cooldown<= 1'b0;
            out_generation_id <= 16'd0;
            pend_desc_v       <= 1'b0;
            pend_frame_id     <= 32'd0; pend_cfg_epoch <= 16'd0; pend_calib_id <= 32'd0; pend_timestamp <= 64'd0;
            pend_plane_en     <= 1'b0;  pend_plane_a   <= 24'sd0; pend_plane_b <= 24'sd0; pend_plane_c <= 32'sd0; pend_plane_margin <= 16'd0;
            out_frame_id      <= 32'd0; out_cfg_epoch <= 16'd0; out_calib_id <= 32'd0; out_timestamp <= 64'd0;
            stat_admit_cnt    <= 32'd0; stat_done_cnt <= 32'd0; stat_drop_cnt <= 32'd0; stat_drop_reason <= 4'd0;
            lat_plane_en      <= 1'b0; lat_plane_a <= 24'sd0; lat_plane_b <= 24'sd0;
            lat_plane_c       <= 32'sd0; lat_plane_margin <= 16'd0;
            lat_ccl_d_min     <= 16'd0; lat_ccl_d_max <= 16'hFFFF; lat_ccl_min_area <= 16'd1; lat_ccl_iir_en <= 1'b0;
        end else begin
            wd_flush_pulse     <= 1'b0;
            if (wd_lut_mask_cnt != 3'd0)
                wd_lut_mask_cnt <= wd_lut_mask_cnt - 3'd1;
            ii2_cooldown       <= st_in_v;
            sched_ii2_cooldown <= sched_qry_v;

            // 输入端 cam_in_sof 捕获最新帧描述符与平面系数 (服务非旁路 Remap 场景, 仅在接纳帧首时更新)
            if (cam_in_valid && cam_in_sof && ((GRID_VERIFY_V9 != 0) ? cam_wr_accept :
                              (bypass_i || (USE_REMAP_SCHED == 0) || (sched_can_wr_u && frame_ready)))) begin
                pend_desc_v       <= 1'b1;
                pend_frame_id     <= in_frame_id;
                pend_cfg_epoch    <= in_cfg_epoch;
                pend_calib_id     <= in_calib_id;
                pend_timestamp    <= in_timestamp;
                pend_plane_en     <= in_plane_en;
                pend_plane_a      <= in_plane_a_q16;
                pend_plane_b      <= in_plane_b_q16;
                pend_plane_c      <= in_plane_c_q16;
                pend_plane_margin <= in_plane_margin_q4;
            end

            // 输出像素进度与坐标计数
            if (wd_flush_pulse) begin
                out_pix_cnt  <= 20'd0;
                fill_pix_cnt <= 20'd0;
                post_x_cnt   <= 12'd0;
                post_y_cnt   <= 12'd0;
            end else begin
                if (post_v) begin
                    if (post_sof) begin
                        out_pix_cnt <= 20'd1;
                        post_x_cnt  <= (IMG_W > 1) ? 12'd1 : 12'd0;
                        post_y_cnt  <= (IMG_W > 1) ? 12'd0 : 12'd1;
                    end else begin
                        out_pix_cnt <= (out_pix_cnt == (IMG_W * IMG_H - 1)) ? 20'd0 : (out_pix_cnt + 20'd1);
                        if (post_eol || post_x_cnt == IMG_W - 1) begin
                            post_x_cnt <= 12'd0;
                            post_y_cnt <= (post_y_cnt == IMG_H - 1) ? 12'd0 : (post_y_cnt + 12'd1);
                        end else begin
                            post_x_cnt <= post_x_cnt + 12'd1;
                        end
                    end
                end
                if (depth_out_valid) begin
                    if (depth_out_sof) fill_pix_cnt <= 20'd1;
                    else if (fill_pix_cnt == (IMG_W * IMG_H - 1)) fill_pix_cnt <= 20'd0;
                    else fill_pix_cnt <= fill_pix_cnt + 20'd1;
                end
            end

            // 各支路独立完成信用锁存 (仅用被接受帧的真实进度喂狗, 拒绝 raw_st_v 永不喂狗!)
            if (frame_admit_busy) begin
                if (post_frame_done_now) cr_post_done <= 1'b1;
                if (fill_frame_done_now) cr_fill_done <= 1'b1;
                if (loc_valid)           cr_ccl_done  <= 1'b1;
                if (obs_valid)           cr_obs_done  <= 1'b1;
                wd_cnt        <= (st_in_v || post_v || ref_v || pg_v || depth_out_valid || loc_valid || obs_valid) ? 32'd0 : (wd_cnt + 32'd1);
                frame_age_cnt <= frame_age_cnt + 32'd1;
            end else begin
                wd_cnt        <= 32'd0;
                frame_age_cnt <= 32'd0;
            end

            // 全部支路排空 -> 完成帧提交!
            if (frame_admit_busy && all_credits_done && !sof_fire_ok) begin
                frame_admit_busy <= 1'b0;
                frame_accept_cur <= 1'b0;
                stat_done_cnt    <= stat_done_cnt + 32'd1;
            end else if (wd_expired && !sof_fire_ok) begin
                // 短帧/死锁 Watchdog 同步 Flush 自动恢复 + generation_id 递增!
                frame_admit_busy    <= 1'b0;
                frame_accept_cur    <= 1'b0;
                wd_flush_pulse      <= 1'b1;
                wd_lut_mask_cnt     <= 3'd6;
                pend_desc_v         <= 1'b0;
                out_generation_id   <= out_generation_id + 16'd1;
                stat_drop_cnt       <= stat_drop_cnt + 32'd1;
                stat_drop_reason[3] <= 1'b1;
                if (prep_expired || (in_pix_cnt < (IMG_W * IMG_H)))
                    stat_drop_reason[2] <= 1'b1;
            end

            // 新帧 SOF 准入与原子锁存
            if (sof_fire_ok) begin
                if (frame_admit_busy && all_credits_done)
                    stat_done_cnt <= stat_done_cnt + 32'd1;
                frame_admit_busy <= 1'b1;
                frame_accept_cur <= 1'b1;
                cr_post_done     <= 1'b0; cr_fill_done <= 1'b0; cr_ccl_done <= 1'b0; cr_obs_done <= 1'b0;
                in_pix_cnt       <= 20'd1;
                wd_cnt           <= 32'd0;
                frame_age_cnt    <= 32'd0;
                stat_admit_cnt   <= stat_admit_cnt + 32'd1;
                out_frame_id     <= next_fid_w;
                out_cfg_epoch    <= next_ep_w;
                out_calib_id     <= (ENABLE_V5_CTRL != 0) ? use_cal_w : 32'd0;
                out_timestamp    <= (ENABLE_V5_CTRL != 0) ? use_ts_w  : 64'd0;
                lat_plane_en     <= (ENABLE_V5_CTRL != 0) ? use_pen_w : 1'b0;
                lat_plane_a      <= (ENABLE_V5_CTRL != 0) ? use_pa_w  : 24'sd0;
                lat_plane_b      <= (ENABLE_V5_CTRL != 0) ? use_pb_w  : 24'sd0;
                lat_plane_c      <= (ENABLE_V5_CTRL != 0) ? use_pc_w  : 32'sd0;
                lat_plane_margin <= (ENABLE_V5_CTRL != 0) ? use_pm_w  : 16'd0;
                lat_ccl_d_min    <= cfg_ccl_d_min;
                lat_ccl_d_max    <= cfg_ccl_d_max;
                lat_ccl_min_area <= cfg_ccl_min_area;
                lat_ccl_iir_en   <= cfg_ccl_iir_en;
            end else if (sof_drop) begin
                frame_accept_cur <= 1'b0;
                stat_drop_cnt    <= stat_drop_cnt + 32'd1;
                if (!cr_post_done && !post_frame_done_now) stat_drop_reason[0] <= 1'b1;
                if (!cr_ccl_done  && !loc_valid)           stat_drop_reason[1] <= 1'b1;
            end else if (st_in_v) begin
                in_pix_cnt <= in_pix_cnt + 20'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. 核心立体匹配引擎 (v4 兼容 / v5/v6 性能优先参数化贯通)
    // -------------------------------------------------------------------------
    ad_census7_omni #(
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .STRICT_MASK(STRICT_MASK),
        .DRAIN_STRIDE(((USE_V5_FB != 0 || USE_V6_FB != 0) && FB_MODE_II2 != 0) ? 2 : 1)
    ) u_ad (
        .clk(clk), .rst_n(pipe_rst_n),
        .in_valid(st_in_v), .in_sof(st_in_sof), .in_eol(st_in_eol),
        .in_left(st_in_l), .in_right(st_in_r),
        .in_left_ok(st_in_l_ok), .in_right_ok(st_in_r_ok),
        .out_valid(ad_v), .out_sof(ad_sof), .out_eol(ad_eol),
        .out_luma(ad_luma), .out_left_ok(ad_lok_u), .out_cand_valid(ad_cand_v_u),
        .out_cost_vec(ad_cost)
    );

    wire [7:0] post_conf_u;
    wire       post_raw_ok_u, post_med_ok_u, post_filled_u;
    sgm_5path_wta_fused #(
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .LRC_THRESH(1), .UNIQ_MARGIN(4),
        .FRAC(FRAC), .USE_SWAP_BUF(USE_SWAP_BUF), .USE_V5_FB(USE_V5_FB),
        .USE_V6_FB(USE_V6_FB), .FB_MODE_II2(FB_MODE_II2), .STRICT_C63(STRICT_C63)
    ) u_sgm_fused (
        .clk(clk), .rst_n(pipe_rst_n),
        .in_valid(ad_v), .in_sof(ad_sof), .in_eol(ad_eol),
        .in_luma(ad_luma), .in_cost_vec(ad_cost),
        .out_valid(post_v), .out_sof(post_sof), .out_eol(post_eol),
        .out_luma(post_luma), .out_raw_q4(post_raw_q4), .out_disp_q4(post_med_q4),
        .out_conf(post_conf_u), .out_raw_ok(post_raw_ok_u),
        .out_med_ok(post_med_ok_u), .out_filled(post_filled_u),
        .out_swap_busy(sgm_swap_busy),
        .out_raw_invalid_cnt(post_raw_inv_u), .out_invalid_cnt(depth_invalid_cnt)
    );

    // v6 P0: rect_join_v6 (exact same-source FIFO pairing) -> zncc11_refine_v6 (aligned luma + conf + source mask)
    wire [15:0] ref_disp;
    wire [7:0]  ref_luma, ref_conf;
    wire        ref_did_u, ref_tex_u, ref_curv_u, ref_brd_u, ref_rinv_u;
    wire [RJ_FIFO_AW:0] rj_used_u, rj_peak_raw;
    wire        rj_poison_u;

    generate
        if (USE_ZNCC != 0) begin : gen_zncc_v6
            wire        rj_ov, rj_osof, rj_oeol, rj_ok_l, rj_ok_r;
            wire [7:0]  rj_ol, rj_or, rj_oconf;
            wire [15:0] rj_odisp, rj_oep;
            wire [11:0] rj_ox, rj_oy;
            wire [31:0] rj_ofid;

            rect_join_v6 #(
                .IMG_W(IMG_W), .IMG_H(IMG_H), .FIFO_AW(RJ_FIFO_AW)
            ) u_rjoin (
                .clk(clk), .rst_n(pipe_rst_n), .flush(wd_flush_pulse),
                .wr_valid(st_in_v), .wr_sof(st_in_sof), .wr_eol(st_in_eol),
                .wr_frame_id(st_in_sof ? next_fid_w : out_frame_id),
                .wr_cfg_epoch(st_in_sof ? next_ep_w : out_cfg_epoch),
                .wr_left_y(st_in_l), .wr_right_y(st_in_r), .wr_left_ok(st_in_l_ok), .wr_right_ok(st_in_r_ok),
                .wr_near_full(rj_wr_near_full),
                .post_valid(post_v), .post_sof(post_sof), .post_eol(post_eol),
                .post_luma(post_luma), .post_disp_q(post_med_q4), .post_conf(post_conf_u),
                .out_valid(rj_ov), .out_sof(rj_osof), .out_eol(rj_oeol),
                .out_x(rj_ox), .out_y(rj_oy), .out_frame_id(rj_ofid), .out_cfg_epoch(rj_oep),
                .out_left_y(rj_ol), .out_right_y(rj_or), .out_left_ok(rj_ok_l), .out_right_ok(rj_ok_r),
                .out_disp_q(rj_odisp), .out_conf(rj_oconf),
                .out_frame_poison(rj_poison_u),
                .stat_used(rj_used_u), .stat_peak(rj_peak_raw), .stat_err_flags(rj_err_flags)
            );
            assign rj_stat_peak = {{(15-RJ_FIFO_AW){1'b0}}, rj_peak_raw};

            zncc11_refine_v6 #(
                .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .FOLD_II2(ZNCC_FOLD_II2)
            ) u_zncc (
                .clk(clk), .rst_n(pipe_rst_n), .flush(wd_flush_pulse),
                .in_valid(rj_ov), .in_sof(rj_osof), .in_eol(rj_oeol),
                .in_left(rj_ol), .in_right(rj_or), .in_left_ok(rj_ok_l), .in_right_ok(rj_ok_r),
                .in_med_q6(rj_odisp), .in_conf(rj_oconf),
                .out_valid(ref_v), .out_sof(ref_sof), .out_eol(ref_eol),
                .out_disp_q6(ref_disp), .out_luma(ref_luma), .out_right_luma(out_ref_right_luma), .out_conf(ref_conf),
                .out_refined(ref_did_u), .out_tex_ok(ref_tex_u),
                .out_curv_ok(ref_curv_u), .out_border(ref_brd_u), .out_rect_invalid(ref_rinv_u)
            );
        end else begin : gen_zncc_byp
            assign rj_wr_near_full = 1'b0;
            assign rj_poison_u     = 1'b0;
            assign rj_used_u       = {(RJ_FIFO_AW+1){1'b0}};
            assign rj_peak_raw     = {(RJ_FIFO_AW+1){1'b0}};
            assign rj_stat_peak    = 16'd0;
            assign rj_err_flags    = 4'd0;
            assign ref_v           = post_v;
            assign ref_sof         = post_sof;
            assign ref_eol         = post_eol;
            assign ref_disp        = post_med_q4;
            assign ref_luma        = post_luma;
            assign out_ref_right_luma = 0; // unavailable in bypass
            assign ref_conf        = post_conf_u;
            assign ref_did_u       = 1'b0;
            assign ref_tex_u       = 1'b0;
            assign ref_curv_u      = 1'b0;
            assign ref_brd_u       = 1'b0;
            assign ref_rinv_u      = 1'b0;
        end
    endgenerate

    assign out_ref_valid   = ref_v;
    assign out_ref_sof     = ref_sof;
    assign out_ref_eol     = ref_eol;
    assign out_ref_disp_q6 = ref_disp;
    assign out_ref_luma    = ref_luma;
    assign out_ref_conf    = ref_conf;
    assign out_ref_refined = ref_did_u;

    wire [15:0] pg_disp, pg_ep_u;
    wire [31:0] pg_fid_u;
    wire signed [15:0] pg_res_u;
    wire [7:0]  pg_conf_u, pg_luma;
    wire [19:0] pg_fg_cnt_u;

    generate
        if (USE_PLANE_GATE != 0) begin : gen_plane_gate_v5
            plane_gate_v5 #(.IMG_W(IMG_W), .IMG_H(IMG_H)) u_plane_gate (
                .clk(clk), .rst_n(pipe_rst_n),
                .cfg_wr_en(sof_fire_ok),
                .cfg_plane_en((ENABLE_V5_CTRL != 0) ? use_pen_w : 1'b0),
                .cfg_a_q22({{8{use_pa_w[23]}}, use_pa_w}),
                .cfg_b_q22({{8{use_pb_w[23]}}, use_pb_w}),
                .cfg_c_q22(use_pc_w),
                .cfg_margin_q6(use_pm_w),
                .cfg_d_min_q6(cfg_ccl_d_min),
                .cfg_d_max_q6(cfg_ccl_d_max),
                .cfg_epoch_in(next_ep_w),
                .in_valid(ref_v), .in_sof(ref_sof), .in_eol(ref_eol),
                .in_frame_id(out_frame_id),
                .in_disp_q6(ref_disp), .in_conf(ref_conf), .in_luma(ref_luma),
                .out_valid(pg_v), .out_sof(pg_sof), .out_eol(pg_eol),
                .out_frame_id(pg_fid_u), .out_cfg_epoch(pg_ep_u),
                .out_disp_q6(pg_disp), .out_res_q6(pg_res_u),
                .out_fg_valid(pg_fg_u), .out_conf(pg_conf_u), .out_luma(pg_luma),
                .out_fg_cnt(pg_fg_cnt_u)
            );
        end else begin : gen_plane_gate_byp
            assign pg_v = ref_v; assign pg_sof = ref_sof; assign pg_eol = ref_eol;
            assign pg_disp = ref_disp; assign pg_fg_u = 1'b0; assign pg_ep_u = 16'd0;
            assign pg_fid_u = 32'd0; assign pg_res_u = 16'sd0; assign pg_conf_u = ref_conf;
            assign pg_luma = ref_luma; assign pg_fg_cnt_u = 20'd0;
        end
    endgenerate

    assign out_pg_fg_valid = pg_fg_u;

    hole_fill_guided #(.IMG_W(IMG_W), .IMG_H(IMG_H), .LUMA_MARGIN(8), .MAX_SPAN(FILL_MAX_SPAN)) u_fill (
        .clk(clk), .rst_n(pipe_rst_n),
        .in_valid(pg_v), .in_sof(pg_sof), .in_eol(pg_eol),
        .in_disp_q4(pg_disp), .in_luma(pg_luma),
        .out_valid(depth_out_valid), .out_sof(depth_out_sof), .out_eol(depth_out_eol),
        .out_disp_q4(depth_out_q4), .out_luma(depth_out_luma),
        .out_src_tag(fill_src_tag_u), .out_fill_inv_cnt(fill_inv_cnt_u)
    );

    // -------------------------------------------------------------------------
    // 5. 证据/显示/安全分离并行支路 (单一平面门控: USE_PLANE_GATE=1 时 CCL 禁用内部重复扣桌!)
    // -------------------------------------------------------------------------
    wire        loc_found_u, loc_lbl_ovf_u, loc_finv_u;
    wire [3:0]  loc_err_u;
    wire [19:0] loc_area_u, loc_fg_u;
    wire [47:0] loc_ox0, loc_oy0, loc_ox1, loc_oy1;
    wire [79:0] loc_oare_u;
    wire [127:0] loc_oxm_u, loc_oym_u, loc_ozm_u;

    wire [15:0] eff_ccl_dmin = (ENABLE_V5_CTRL != 0) ? lat_ccl_d_min    : cfg_ccl_d_min;
    wire [15:0] eff_ccl_dmax = (ENABLE_V5_CTRL != 0) ? lat_ccl_d_max    : cfg_ccl_d_max;
    wire [15:0] eff_ccl_mina = (ENABLE_V5_CTRL != 0) ? lat_ccl_min_area : cfg_ccl_min_area;
    wire        eff_ccl_iir  = (ENABLE_V5_CTRL != 0) ? lat_ccl_iir_en   : cfg_ccl_iir_en;

    ccl_3d_locator #(
        .IMG_W(IMG_W), .IMG_H(IMG_H),
        .FX_INT(FX_INT), .FY_INT(FY_INT), .CX_INT(CX_INT), .CY_INT(CY_INT),
        .FB_MM_Q4(FB_MM_Q4),
        .USE_PLANE_SUB((USE_PLANE_GATE != 0) ? 0 : USE_PLANE_SUB),
        .USE_EXTERNAL_FG((USE_PLANE_GATE != 0) ? 1 : 0)
    ) u_ccl (
        .clk(clk), .rst_n(pipe_rst_n),
        .in_valid(pg_v), .in_sof(pg_sof), .in_eol(pg_eol),
        .in_disp_q4(pg_disp), .in_fg(pg_fg_u),
        .cfg_d_min_q4(eff_ccl_dmin), .cfg_d_max_q4(eff_ccl_dmax),
        .cfg_min_area(eff_ccl_mina), .cfg_iir_en(eff_ccl_iir),
        .cfg_plane_en((USE_PLANE_GATE != 0) ? 1'b0 : lat_plane_en),
        .cfg_plane_a_q16(lat_plane_a), .cfg_plane_b_q16(lat_plane_b),
        .cfg_plane_c_q16(lat_plane_c), .cfg_plane_margin_q4(lat_plane_margin),
        .out_valid(loc_valid), .out_found(loc_found_u),
        .out_x0(loc_x0), .out_y0(loc_y0), .out_x1(loc_x1), .out_y1(loc_y1),
        .out_area(loc_area_u), .out_x_mm(loc_x_mm), .out_y_mm(loc_y_mm), .out_z_mm(loc_z_mm),
        .out_obj_valid(loc_obj_valid),
        .out_obj_x0(loc_ox0), .out_obj_y0(loc_oy0), .out_obj_x1(loc_ox1), .out_obj_y1(loc_oy1),
        .out_obj_area(loc_oare_u),
        .out_obj_x_mm(loc_oxm_u), .out_obj_y_mm(loc_oym_u), .out_obj_z_mm(loc_ozm_u),
        .out_lbl_overflow(loc_lbl_ovf_u), .out_frame_invalid(loc_finv_u),
        .out_err_flags(loc_err_u), .out_fg_pix_cnt(loc_fg_u),
        .out_ccl_done(loc_ccl_done), .out_frame_error(loc_frame_error), .out_result_valid(loc_result_valid)
    );

    wire [79:0] obs_sec_dq4_u;
    wire [19:0] obs_fvcnt_u;
    obstacle_5sector #(.IMG_W(IMG_W), .IMG_H(IMG_H), .PWM_BASE_DIV(PWM_BASE_DIV), .MIN_VALID_PIX(MIN_VALID_PIX)) u_obs (
        .clk(clk), .rst_n(pipe_rst_n),
        .in_valid(pg_v), .in_sof(pg_sof), .in_eol(pg_eol),
        .in_disp_q4(pg_disp),
        .cfg_warn_q4(cfg_warn_q4), .cfg_danger_q4(cfg_danger_q4), .cfg_min_hits(cfg_min_hits),
        .out_valid(obs_valid), .out_sector_alert(obs_sector_alert), .out_global_alert(obs_global_alert),
        .out_sector_disp_q4(obs_sec_dq4_u), .out_frame_valid_cnt(obs_fvcnt_u),
        .out_led_ryg(led_ryg), .out_buzzer_en(buzzer_en),
        .out_buzzer_pwm(buzzer_pwm), .arm_tx_valid(arm_tx_valid), .arm_tx_byte(arm_tx_byte)
    );

    hdmi_hud_quad #(.OUT_W(OUT_W), .OUT_H(OUT_H), .SRC_W(IMG_W), .SRC_H(IMG_H), .DMAX(DMAX)) u_hud (
        .clk(clk), .rst_n(rst_n),
        .in_de(hdmi_in_de), .in_x(hdmi_in_x), .in_y(hdmi_in_y),
        .in_left_gray(hdmi_in_left), .in_right_gray(hdmi_in_right), .in_disp_q4(hdmi_in_disp_q4),
        .in_fps_x10(sync_fps_x10), .in_sync_err_lines(sync_err_lines), .in_sync_locked(sync_locked),
        .in_sector_alert(obs_sector_alert), .in_global_alert(obs_global_alert),
        .in_obj_valid(loc_obj_valid),
        .in_obj_x0(loc_ox0), .in_obj_y0(loc_oy0), .in_obj_x1(loc_ox1), .in_obj_y1(loc_oy1),
        .in_obj0_z_mm(loc_z_mm),
        .out_de(hdmi_out_de), .out_rgb888(hdmi_out_rgb888)
    );
`ifdef VERILATOR
    // Pre-edge events for cycle accounting. No synthesis ports or logic.
    wire [11:0] v7_events /* verilator public_flat_rd */ = {
        u_sgm_fused.lrc_rd_act, u_sgm_fused.sw_busy_u,
        u_sgm_fused.med_drain != 0, rj_wr_near_full, !sched_ii2_ok,
        sched_busy_u && !sched_qry_v, !sched_wr_win_ok,
        u_sgm_fused.rp_v && !u_sgm_fused.fb_bwd_rdy_u,
        u_sgm_fused.rp_v && u_sgm_fused.fb_bwd_rdy_u,
        u_sgm_fused.fp_v && u_sgm_fused.fb_fwd_rdy_u,
        st_in_v, cam_wr_accept};
`endif
endmodule
