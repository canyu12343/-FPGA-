// =============================================================================
// championship_v6_wrap.v — PG2L200H-6 FBB676 v6 全量 PDS 评估顶层 (P0+P1 完整落地)
//
// 相对 v5 的全部真实架构与时序升级 (保留 D96 Q6 5-path SGM + 3-cand 363-APM ZNCC):
//   - P0: rect_join_v6 (16384x18b 8 DRM36K 同源 FIFO) + zncc11_refine_v6 (luma/conf/mask 对齐)
//         + STRICT_C63=1 + PlaneGate 单一门控 (CCL USE_EXTERNAL_FG=1) + remap_scheduler_v6
//         + static_pair_accum_v6 (u17 SAD + EOF 原子提交)
//   - P1: grid_lut_interp 3A/3B + remap_bilinear Q0 (cut seed1)
//         + sgm_feedback_v6 + swap 出口 P2 12簇预计算 (cut seed3)
//         + obstacle_5sector 3 级流水 (cut board s2)
//         + 支持 FB_MODE_II2=1 (720p30) 与 FB_MODE_II2=0 (720p60 II=1 冲刺)
// =============================================================================
module championship_v6_wrap #(
    parameter IMG_W            = 1280,
    parameter IMG_H            = 720,
    parameter DMAX             = 96,
    parameter FRAC             = 6,
    parameter BUF_ROWS         = 64,
    parameter USE_SWAP_BUF     = 1,
    parameter USE_V6_FB        = 1,
    parameter FB_MODE_II2      = 1,
    parameter USE_ZNCC         = 1,
    parameter ZNCC_FOLD_II2    = 0,
    parameter USE_PLANE_GATE   = 1,
    parameter USE_REMAP_SCHED  = 1,
    parameter USE_STATIC_ACCUM = 1,
    parameter USE_UDP_V5       = 1,
    parameter FX_INT           = 1172,
    parameter FY_INT           = 1172,
    parameter CX_INT           = 640,
    parameter CY_INT           = 360,
    parameter FB_MM_Q4         = 2250240
)(
    input  wire       clk,       // D18 (note: real board needs PLL from 27MHz -> 100/105MHz!)
    input  wire       rstn,      // C22
    input  wire       key,       // C23
    input  wire       uart_rx,   // B24
    output wire       uart_tx,   // C24
    output reg  [7:0] led
);
    reg [1:0] rst_sync;
    always @(posedge clk) rst_sync <= {rst_sync[0], rstn};
    wire rst_n = rst_sync[1];

    reg [11:0] px_x, px_y;
    reg [31:0] fid_cnt;
    reg [15:0] lfsr;
    reg        ii2_tog;
    // Hold markers with the source word across the ready/valid boundary.
    // Do not decode a 24-bit SOF comparison on the remap BRAM write path.
    (* syn_preserve = 1 *) reg source_sof, source_eol;
    reg        vsync_r, href_r, vsync2_r, href2_r;

    wire pix_rdy;
    wire pix_ce = (USE_V6_FB != 0 && FB_MODE_II2 != 0) ? ii2_tog : 1'b1;

    always @(posedge clk) begin
        if (!rst_n) begin
            px_x <= 12'd0; px_y <= 12'd0; fid_cnt <= 32'd1; lfsr <= 16'hACE1;
            source_sof<=1'b1; source_eol<=1'b0;
            ii2_tog <= 1'b0; vsync_r <= 1'b0; href_r <= 1'b0; vsync2_r <= 1'b0; href2_r <= 1'b0;
        end else begin
            ii2_tog  <= ~ii2_tog;
            if (pix_ce && pix_rdy) lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10] ^ uart_rx};
            href_r   <= (px_x < IMG_W[11:0] - 12'd8);
            vsync_r  <= (px_y == 12'd0) && (px_x < 12'd16);
            href2_r  <= key ? href_r  : (px_x >= 12'd4 && px_x < IMG_W[11:0] - 12'd4);
            vsync2_r <= key ? vsync_r : ((px_y == 12'd1) && (px_x < 12'd16));
            if (pix_ce && pix_rdy) begin
                source_sof<=(px_x==IMG_W-1 && px_y==IMG_H-1);
                source_eol<=(px_x==IMG_W-2);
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

    wire cam_sof = pix_ce && source_sof;
    wire cam_eol = pix_ce && source_eol;
    wire [7:0] sim_l = lfsr[7:0];
    wire [7:0] sim_r = lfsr[15:8];

    // Optional P0.4 static_pair_accum_v6 (u17 SAD + whole-frame atomic EOF commit)
    wire       sa_rd_req, sa_wr_req, sa_wr_sref, sa_cv, sa_cuse, sa_cabort;
    wire [19:0] sa_rd_addr, sa_wr_addr;
    wire [15:0] sa_wr_l, sa_wr_r, sa_cep;
    wire [7:0]  sa_wr_rl, sa_wr_rr;
    wire [31:0] sa_cfid, sa_ccal;
    wire [2:0]  sa_ccnt;
    wire [4:0]  sa_creason;

    generate
        if (USE_STATIC_ACCUM != 0) begin : gen_sa_v6
            reg        ddr_rv_r, ddr_ack_r;
            reg [15:0] ddr_al_r, ddr_ar_r;
            reg [7:0]  ddr_rl_r, ddr_rr_r;
            always @(posedge clk) begin
                ddr_rv_r  <= sa_rd_req;
                ddr_ack_r <= sa_wr_req;
                ddr_al_r  <= {8'd0, lfsr[7:0]};
                ddr_ar_r  <= {8'd0, lfsr[15:8]};
                ddr_rl_r  <= lfsr[7:0];
                ddr_rr_r  <= lfsr[15:8];
            end
            static_pair_accum_v6 #(.IMG_W(IMG_W), .IMG_H(IMG_H)) u_sa (
                .clk(clk), .rst_n(rst_n),
                .cfg_static_en(key), .cfg_blk_sad_thresh(17'd4096), .cfg_exp_delta_max(16'd16),
                .in_frame_id(fid_cnt), .in_cfg_epoch(16'd1), .in_calib_id(32'h0600_0001), .in_exposure(20'd512),
                .in_valid(pix_ce && pix_rdy), .in_sof(cam_sof), .in_eol(cam_eol),
                .in_left_y(sim_l), .in_right_y(sim_r),
                .ddr_rd_req(sa_rd_req), .ddr_rd_addr(sa_rd_addr),
                .ddr_rd_valid(ddr_rv_r), .ddr_rd_acc_l(ddr_al_r), .ddr_rd_acc_r(ddr_ar_r),
                .ddr_rd_ref_l(ddr_rl_r), .ddr_rd_ref_r(ddr_rr_r),
                .ddr_wr_req(sa_wr_req), .ddr_wr_addr(sa_wr_addr),
                .ddr_wr_acc_l(sa_wr_l), .ddr_wr_acc_r(sa_wr_r),
                .ddr_wr_raw_l(sa_wr_rl), .ddr_wr_raw_r(sa_wr_rr),
                .ddr_wr_save_ref(sa_wr_sref), .ddr_wr_ack(ddr_ack_r),
                .commit_valid(sa_cv), .commit_use_fused(sa_cuse),
                .commit_frame_id(sa_cfid), .commit_cfg_epoch(sa_cep), .commit_calib_id(sa_ccal),
                .commit_accum_cnt(sa_ccnt), .commit_aborted(sa_cabort), .commit_abort_reason(sa_creason)
            );
        end else begin : gen_sa_off
            assign sa_rd_req = 1'b0; assign sa_wr_req = 1'b0; assign sa_wr_sref = 1'b0;
            assign sa_rd_addr = 20'd0; assign sa_wr_addr = 20'd0;
            assign sa_wr_l = 16'd0; assign sa_wr_r = 16'd0;
            assign sa_wr_rl = 8'd0; assign sa_wr_rr = 8'd0;
            assign sa_cv = 1'b0; assign sa_cuse = 1'b0; assign sa_cabort = 1'b0;
            assign sa_cfid = 32'd0; assign sa_cep = 16'd0; assign sa_ccal = 32'd0;
            assign sa_ccnt = 3'd0; assign sa_creason = 5'd0;
        end
    endgenerate

    wire        frame_rdy, frame_val;
    wire [31:0] out_fid, out_cal, st_adm, st_don, st_drp;
    wire [15:0] out_ep, out_gen, rj_pk;
    wire [63:0] out_ts;
    wire [3:0]  st_dr, rj_err;
    wire        d_v, d_sof, d_eol, obs_v, buz_en, buz_pwm, arm_v, loc_v, loc_cd, loc_fe, loc_rv;
    wire [15:0] d_q, sfps, serr, vval;
    wire [7:0]  d_lum, arm_b, u_tb;
    wire [19:0] d_inv;
    wire        slk, szlk, vreq, vcsel, h_ode, u_preq, u_tv, u_tsop, u_teop, u_rok, u_lack;
    wire [9:0]  obs_sec;
    wire [1:0]  obs_glob;
    wire [2:0]  led_ryg;
    wire [3:0]  loc_ov;
    wire [11:0] lx0, ly0, lx1, ly1;
    wire signed [31:0] lxm, lym, lzm;
    wire [23:0] h_rgb;
    wire        ref_v, ref_sof, ref_eol, ref_did, pg_fg;
    wire [15:0] ref_disp;
    wire [7:0]  ref_luma, ref_conf;

    stereo_vision_top #(
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .BUF_ROWS(BUF_ROWS),
        .FX_INT(FX_INT), .FY_INT(FY_INT), .CX_INT(CX_INT), .CY_INT(CY_INT), .FB_MM_Q4(FB_MM_Q4),
        .USE_PLANE_SUB(0), .STRICT_MASK(1), .ENABLE_V5_CTRL(1),
        .FRAC(FRAC), .USE_SWAP_BUF(USE_SWAP_BUF), .USE_V5_FB(0), .USE_V6_FB(USE_V6_FB),
        .FB_MODE_II2(FB_MODE_II2), .USE_ZNCC(USE_ZNCC), .ZNCC_FOLD_II2(ZNCC_FOLD_II2),
        .USE_PLANE_GATE(USE_PLANE_GATE), .STRICT_C63(1),
        .USE_REMAP_SCHED(USE_REMAP_SCHED), .RJ_FIFO_AW(14)
    ) u_top (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(vsync_r), .cam1_href(href_r), .cam2_vsync(vsync2_r), .cam2_href(href2_r),
        .cam_in_valid(pix_ce), .cam_in_sof(cam_sof), .cam_in_eol(cam_eol),
        .cam_left_raw(sim_l), .cam_right_raw(sim_r),
        .remap_scan_valid(pix_ce), .remap_scan_sof(cam_sof), .remap_scan_eol(cam_eol),
        .cfg_bypass_remap(1'b0),
        .cfg_warn_q4(16'd1280), .cfg_danger_q4(16'd2560), .cfg_min_hits(16'd64),
        .cfg_ccl_d_min(16'd192), .cfg_ccl_d_max(16'd6144),
        .cfg_ccl_min_area(16'd128), .cfg_ccl_iir_en(key), .cfg_ipg_cycles(16'd16),
        .in_frame_id(fid_cnt), .in_cfg_epoch(16'd1), .in_calib_id(32'h0600_0001), .in_timestamp({32'd0, fid_cnt}),
        // v6.1 anti-constant-folding: drive dynamic non-constant plane coefficients latched on SOF
        // so plane_gate_v5 s48 slope accumulators are 100% preserved in synthesis/PnR!
        .in_plane_en(1'b1),
        .in_plane_a_q16({{8{lfsr[15]}}, lfsr}),
        .in_plane_b_q16({{8{lfsr[7]}}, lfsr[7:0], lfsr[15:8]}),
        .in_plane_c_q16({{16{lfsr[15]}}, lfsr[15:8], 8'h00}),
        .in_plane_margin_q4({8'd0, lfsr[7:0]}), .in_out_ready(1'b1),
        .frame_ready(frame_rdy), .frame_valid(frame_val),
        .out_frame_id(out_fid), .out_cfg_epoch(out_ep), .out_calib_id(out_cal), .out_timestamp(out_ts),
        .stat_admit_cnt(st_adm), .stat_done_cnt(st_don), .stat_drop_cnt(st_drp), .stat_drop_reason(st_dr),
        .depth_out_valid(d_v), .depth_out_sof(d_sof), .depth_out_eol(d_eol),
        .depth_out_q4(d_q), .depth_out_luma(d_lum), .depth_invalid_cnt(d_inv),
        .sync_fps_x10(sfps), .sync_err_lines(serr), .sync_locked(slk), .sync_zero_lock(szlk),
        .vts_adj_req(vreq), .vts_adj_cam_sel(vcsel), .vts_adj_val(vval),
        .obs_valid(obs_v), .obs_sector_alert(obs_sec), .obs_global_alert(obs_glob),
        .led_ryg(led_ryg), .buzzer_en(buz_en), .buzzer_pwm(buz_pwm),
        .arm_tx_valid(arm_v), .arm_tx_byte(arm_b),
        .loc_valid(loc_v), .loc_obj_valid(loc_ov),
        .loc_x0(lx0), .loc_y0(ly0), .loc_x1(lx1), .loc_y1(ly1),
        .loc_x_mm(lxm), .loc_y_mm(lym), .loc_z_mm(lzm),
        .hdmi_in_de(d_v), .hdmi_in_x(px_x), .hdmi_in_y(px_y),
        .hdmi_in_left(d_lum), .hdmi_in_right(sim_r), .hdmi_in_disp_q4(d_q),
        .hdmi_out_de(h_ode), .hdmi_out_rgb888(h_rgb),
        .udp_tx_req(d_eol), .udp_tx_msg_type(8'h03), .udp_tx_frame_id(fid_cnt[7:0]),
        .udp_tx_row_id({4'd0, px_y}), .udp_tx_plen(16'd64), .udp_tx_pay_req(u_preq),
        .udp_tx_pay_byte(d_q[7:0]), .udp_tx_valid(u_tv), .udp_tx_sop(u_tsop),
        .udp_tx_eop(u_teop), .udp_tx_byte(u_tb),
        .udp_rx_valid(uart_rx), .udp_rx_sop(cam_sof), .udp_rx_eop(cam_eol), .udp_rx_byte(lfsr[7:0]),
        .udp_rx_pkt_ok(u_rok), .udp_lut_ack_req(u_lack),
        .pix_ready(pix_rdy), .rj_stat_peak(rj_pk), .rj_err_flags(rj_err),
        .loc_ccl_done(loc_cd), .loc_frame_error(loc_fe), .loc_result_valid(loc_rv),
        .out_generation_id(out_gen),
        .out_ref_valid(ref_v), .out_ref_sof(ref_sof), .out_ref_eol(ref_eol),
        .out_ref_disp_q6(ref_disp), .out_ref_luma(ref_luma),
        .out_ref_conf(ref_conf), .out_ref_refined(ref_did), .out_pg_fg_valid(pg_fg)
    );

    // Optional UDP v5 framer
    wire u5_v, u5_sop, u5_eop, u5_busy, u5_preq;
    wire [7:0] u5_b;
    generate
        if (USE_UDP_V5 != 0) begin : gen_u5
            udp_v5_framer u_u5 (
                .clk(clk), .rst_n(rst_n),
                .tx_start(ref_eol), .tx_type(8'h03), .tx_flags(8'h01),
                .tx_frame_id(out_fid), .tx_cfg_epoch(out_ep),
                .tx_row_id({4'd0, px_y}), .tx_offset(16'd0),
                .tx_len(16'd1280), .tx_width(IMG_W[15:0]), .tx_height(IMG_H[15:0]),
                .tx_frac(FRAC[7:0]),
                .tx_pay_req(u5_preq), .tx_pay_byte(ref_disp[7:0]),
                .udp_tx_valid(u5_v), .udp_tx_sop(u5_sop), .udp_tx_eop(u5_eop),
                .udp_tx_byte(u5_b), .tx_busy(u5_busy)
            );
        end else begin : gen_u5_off
            assign u5_v = 1'b0; assign u5_sop = 1'b0; assign u5_eop = 1'b0;
            assign u5_busy = 1'b0; assign u5_preq = 1'b0; assign u5_b = 8'd0;
        end
    endgenerate

    // Fold observable outputs to LEDs & uart_tx to prevent dead-logic trimming
    reg obs_fold;
    always @(posedge clk) begin
        if (!rst_n) begin
            led      <= 8'd0;
            obs_fold <= 1'b0;
        end else begin
            obs_fold <= (^d_q) ^ (^ref_disp) ^ (^ref_luma) ^ (^ref_conf) ^ (^h_rgb) ^ (^u_tb) ^ (^u5_b) ^
                        (^lxm) ^ (^lym) ^ (^lzm) ^ (^sa_wr_l) ^ (^sa_wr_r) ^ sa_cv ^ sa_cuse ^
                        (^rj_pk) ^ (^rj_err) ^ loc_rv ^ pg_fg ^ ref_did ^ u_rok ^ u_lack ^ arm_v ^ (^arm_b);
            led <= {obs_fold, led_ryg, obs_glob, slk, frame_rdy};
        end
    end
    assign uart_tx = obs_fold ^ buz_pwm ^ u5_v ^ u_tv;
endmodule
