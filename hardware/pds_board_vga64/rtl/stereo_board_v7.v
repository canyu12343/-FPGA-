// PnR observability harness only. No DDR PHY, HDMI or Ethernet pins. Do not flash.
module stereo_board_v7 #(
    parameter IMG_W          = 1280,
    parameter IMG_H          = 720,
    parameter DMAX           = 96,
    parameter FRAC           = 6,
    parameter BUF_ROWS       = 64,
    parameter USE_SWAP_BUF   = 1,
    parameter USE_V6_FB      = 1,
    parameter FB_MODE_II2    = 1,
    parameter USE_ZNCC       = 1,
    parameter USE_PLANE_GATE = 1
)(
    input  wire       clk,         // Core clock (from on-chip PLL derived from D18 27MHz on real board!)
    input  wire       rstn,        // C22
    input  wire       key,         // C23
    output wire       uart_tx,     // C24
    input  wire       uart_rx,     // B24
    output wire [7:0] led,
    inout  wire [2:0] i2c_scl,
    inout  wire [2:0] i2c_sda,
    input  wire       cam1_pclk,
    input  wire       cam1_href,
    input  wire       cam1_vsync,
    input  wire [7:0] cam1_data,
    output wire       cam1_reset,
    input  wire       cam2_pclk,
    input  wire       cam2_href,
    input  wire       cam2_vsync,
    input  wire [7:0] cam2_data,
    output wire       cam2_reset,
    // Connect to frame_dma_v7 on the controller integration build.
    output wire stream_valid,stream_sof,stream_eol,stream_poison,
    output wire [31:0] stream_pixel,stream_fid,
    output wire [15:0] stream_epoch,output wire [7:0] stream_flags
);
    reg [2:0] rst_sync;
    always @(posedge clk or negedge rstn) begin
        if (!rstn) rst_sync <= 3'b111;
        else       rst_sync <= {rst_sync[1:0], 1'b0};
    end
    wire rst   = rst_sync[2];
    wire rst_n = ~rst;

    reg [19:0] cam_por;
    always @(posedge clk) begin
        if (rst) cam_por <= 20'd0;
        else if (!cam_por[19]) cam_por <= cam_por + 20'd1;
    end
    assign cam1_reset = cam_por[19];
    assign cam2_reset = cam_por[19];

    // 1. Fault-checked dual OV5640 SCCB init + AE lock
    wire cam1_ok, cam2_ok, ae_locked, init_done;
    wire [3:0] init_err_flags;
    wire flip_hw_ok, vts_req,vts_eye,vts_ready,vts_done,vts_failed,vts_locked,vts_fault;
    wire [15:0] vts_value,vts_app,first_addr;
    wire [1:0] first_bus, retry_count;
    wire [7:0] first_expected, first_actual;
    wire [31:0] line_left, line_right;
    wire line_valid;
    ov5640_dual_init_sync #(.FRAME_SYNC(1),.CLK_FREQ(100000000)) u_init (
        .clk(clk), .rst(rst || !cam_por[19]),
        .i2c_scl(i2c_scl), .i2c_sda(i2c_sda),
        .cam1_ok(cam1_ok), .cam2_ok(cam2_ok),
        .vsync1(cam1_vsync),.vsync2(cam2_vsync),.flip_verified(flip_hw_ok),
        .first_bad_addr(first_addr),.first_bad_bus(first_bus),.retry_count(retry_count),
        .first_expected(first_expected),.first_actual(first_actual),
        .vts_valid(vts_req),.vts_eye(vts_eye),.vts_value(vts_value),
        .vts_ready(vts_ready),.vts_done(vts_done),.vts_failed(vts_failed),
        .ae_locked(ae_locked), .init_done(init_done), .err_flags(init_err_flags)
    );

    // 2. Dual independent PCLK async Gray-FIFO bridges -> core clock domain
    wire vs1_tog, vs2_tog, ovf1, ovf2;
    wire c1_v, c1_sof, c1_eol, c2_v, c2_sof, c2_eol;
    wire [7:0] c1_y, c2_y;
    wire       pix_rdy;
    wire pop1, pop2, pair_fire, pair_sof, pair_eol;

    dvp_async_v6 u_dvp1 (
        .pclk(cam1_pclk), .pclk_rst_n(rst_n),
        .cam_vsync(cam1_vsync), .cam_href(cam1_href), .cam_data(cam1_data),
        .vsync_tog_pclk(vs1_tog), .fifo_ovf_pclk(ovf1),
        .sys_clk(clk), .sys_rst_n(rst_n), .out_ready(pop1),
        .out_valid(c1_v), .out_sof(c1_sof), .out_eol(c1_eol), .out_y8(c1_y)
    );
    dvp_async_v6 u_dvp2 (
        .pclk(cam2_pclk), .pclk_rst_n(rst_n),
        .cam_vsync(cam2_vsync), .cam_href(cam2_href), .cam_data(cam2_data),
        .vsync_tog_pclk(vs2_tog), .fifo_ovf_pclk(ovf2),
        .sys_clk(clk), .sys_rst_n(rst_n), .out_ready(pop2),
        .out_valid(c2_v), .out_sof(c2_sof), .out_eol(c2_eol), .out_y8(c2_y)
    );

    // 3. Common-clock timestamp & 1-to-1 pair tracker + 3-slot frame store
    wire [63:0] mono_ts, pair_tL, pair_tR, rd_ts;
    wire        pair_valid, rd_has_rdy;
    wire [31:0] pair_id, c1_fc, c2_fc, pair_fc, st_drops, rd_pid, rd_cal;
    wire [31:0] fs_com, fs_ovw, fs_edrp;
    wire [15:0] rd_ep;
    wire [1:0]  wr_sidx, rd_sidx;
    wire [27:0] wr_sbase, rd_sbase;
    wire signed [31:0] pair_dt;
    wire signed [15:0] pair_dline;

    pair_timestamp_v6 #(.MEASURE_HREF(1), .LINE_CYCLES(4444), .MAX_SKEW_CYC(1666667)) u_pts (
        .line_left(line_left),.line_right(line_right),.line_valid(line_valid),
        .href_left_async(cam1_href), .href_right_async(cam2_href),
        .clk(clk), .rst_n(rst_n),
        .cam1_vs_tog_async(vs1_tog), .cam2_vs_tog_async(vs2_tog),
        .mono_time(mono_ts), .pair_valid(pair_valid), .pair_id(pair_id),
        .pair_t_left(pair_tL), .pair_t_right(pair_tR),
        .pair_dt_cyc(pair_dt), .pair_dline(pair_dline),
        .stat_cam1_frames(c1_fc), .stat_cam2_frames(c2_fc),
        .stat_paired_frames(pair_fc), .stat_stale_drops(st_drops)
    );
    wire line_ok = line_valid && line_left<=line_right+4 && line_right<=line_left+4;
    vts_servo_v7 #(.STALE_CYC(20000000)) servo(
        .clk(clk),.rst_n(rst_n),.enable(init_done && ae_locked),
        .line_ok(line_ok),.pair_valid(pair_valid),.dline(pair_dline),
        .cmd_valid(vts_req),.cmd_eye(vts_eye),.cmd_value(vts_value),
        .cmd_ready(vts_ready),.cmd_done(vts_done),.cmd_failed(vts_failed),
        .locked(vts_locked),.fault(vts_fault),.corrections(vts_app));


    wire frame_rdy, frame_val;
    // Streaming benchmark only. No DDR completion is implied by VSYNC.
    wire [31:0] accepted_pairs;
    pair_ingress_v7 #(.W(IMG_W),.H(IMG_H)) ingress(
        .clk(clk),.rst_n(rst_n),.enable(vts_locked && flip_hw_ok && ae_locked),
        .lv(c1_v),.rv(c2_v),.ls(c1_sof),.rs(c2_sof),.le(c1_eol),.re(c2_eol),
        .lp(pop1),.rp(pop2),.ready(pix_rdy),.fire(pair_fire),
        .sof(pair_sof),.eol(pair_eol),.completed(accepted_pairs));
    assign rd_pid=pair_id;
    assign rd_ts=pair_tL;
    assign rd_cal=0; // uncalibrated
    assign rd_ep=1;

    // 4. Full v6 stereo core
    wire [31:0] out_fid, out_cal, st_adm, st_don, st_drp;
    wire [15:0] out_ep, out_gen, rj_pk, sfps, serr, vval;
    wire [63:0] out_ts;
    wire [3:0]  st_dr, rj_err, loc_ov;
    wire        d_v, d_sof, d_eol, slk, szlk, vreq, vcsel, obs_v, buz_en, buz_pwm, arm_v;
    wire        loc_v, loc_cd, loc_fe, loc_rv, h_ode, u_preq, u_tv, u_tsop, u_teop, u_rok, u_lack;
    wire [15:0] d_q, ref_disp;
    wire [7:0]  d_lum, arm_b, u_tb, ref_luma, ref_right, ref_conf;
    wire [19:0] d_inv;
    wire [9:0]  obs_sec;
    wire [1:0]  obs_glob;
    wire [2:0]  led_ryg;
    wire [11:0] lx0, ly0, lx1, ly1;
    wire signed [31:0] lxm, lym, lzm;
    wire [23:0] h_rgb;
    wire        ref_v, ref_sof, ref_eol, ref_did, pg_fg;

    // Real output raster coordinate trackers for HDMI HUD & UDP v5 row tagging (zero placeholder 0s!)
    reg [11:0] ref_x_cnt, ref_y_cnt, d_x_cnt, d_y_cnt;
    always @(posedge clk) begin
        if (rst) begin
            ref_x_cnt <= 12'd0; ref_y_cnt <= 12'd0;
            d_x_cnt   <= 12'd0; d_y_cnt   <= 12'd0;
        end else begin
            if (ref_v) begin
                if (ref_sof) begin
                    ref_x_cnt <= 12'd1; ref_y_cnt <= 12'd0;
                end else if (ref_eol || ref_x_cnt == IMG_W - 1) begin
                    ref_x_cnt <= 12'd0;
                    ref_y_cnt <= (ref_y_cnt == IMG_H - 1) ? 12'd0 : (ref_y_cnt + 12'd1);
                end else begin
                    ref_x_cnt <= ref_x_cnt + 12'd1;
                end
            end
            if (d_v) begin
                if (d_sof) begin
                    d_x_cnt <= 12'd1; d_y_cnt <= 12'd0;
                end else if (d_eol || d_x_cnt == IMG_W - 1) begin
                    d_x_cnt <= 12'd0;
                    d_y_cnt <= (d_y_cnt == IMG_H - 1) ? 12'd0 : (d_y_cnt + 12'd1);
                end else begin
                    d_x_cnt <= d_x_cnt + 12'd1;
                end
            end
        end
    end

    // No authenticated plane coefficients are available on this test wrapper.
    wire [23:0] cfg_pa_r=0, cfg_pb_r=0;
    wire [31:0] cfg_pc_r=0;
    wire [15:0] cfg_pm_r=0;
    stereo_vision_top #(
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .BUF_ROWS(BUF_ROWS),
        .FX_INT(1172), .FY_INT(1172), .CX_INT(640), .CY_INT(360), .FB_MM_Q4(2250240),
        .USE_PLANE_SUB(0), .STRICT_MASK(1), .ENABLE_V5_CTRL(1),
        .FRAC(FRAC), .USE_SWAP_BUF(USE_SWAP_BUF), .USE_V5_FB(0), .USE_V6_FB(USE_V6_FB),
        .FB_MODE_II2(FB_MODE_II2), .USE_ZNCC(USE_ZNCC), .USE_PLANE_GATE(USE_PLANE_GATE),
        .STRICT_C63(1), .USE_REMAP_SCHED(1), .RJ_FIFO_AW(14)
    ) u_top (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(vs1_tog), .cam1_href(c1_v), .cam2_vsync(vs2_tog), .cam2_href(c2_v),
        .cam_in_valid(pair_fire), .cam_in_sof(pair_sof), .cam_in_eol(pair_eol),
        .cam_left_raw(c1_y), .cam_right_raw(c2_y),
        .remap_scan_valid(1'b0), .remap_scan_sof(1'b0), .remap_scan_eol(1'b0),
        .cfg_bypass_remap(1'b0),
        .cfg_warn_q4(16'd1280), .cfg_danger_q4(16'd2560), .cfg_min_hits(16'd64),
        .cfg_ccl_d_min(16'd192), .cfg_ccl_d_max(16'd6144),
        .cfg_ccl_min_area(16'd128), .cfg_ccl_iir_en(key), .cfg_ipg_cycles(16'd16),
        .in_frame_id(rd_pid), .in_cfg_epoch(rd_ep), .in_calib_id(rd_cal), .in_timestamp(rd_ts),
        .in_plane_en(1'b0), .in_plane_a_q16(cfg_pa_r), .in_plane_b_q16(cfg_pb_r),
        .in_plane_c_q16(cfg_pc_r), .in_plane_margin_q4(cfg_pm_r), .in_out_ready(1'b1),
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
        .hdmi_in_de(d_v), .hdmi_in_x(d_x_cnt), .hdmi_in_y(d_y_cnt),
        .hdmi_in_left(d_lum), .hdmi_in_right(c2_y), .hdmi_in_disp_q4(d_q),
        .hdmi_out_de(h_ode), .hdmi_out_rgb888(h_rgb),
        .udp_tx_req(d_eol), .udp_tx_msg_type(8'h03), .udp_tx_frame_id(out_fid[7:0]),
        .udp_tx_row_id({4'd0, d_y_cnt}), .udp_tx_plen(16'd64), .udp_tx_pay_req(u_preq),
        .udp_tx_pay_byte(d_q[7:0]), .udp_tx_valid(u_tv), .udp_tx_sop(u_tsop),
        .udp_tx_eop(u_teop), .udp_tx_byte(u_tb),
        .udp_rx_valid(uart_rx), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0),
        .udp_rx_pkt_ok(u_rok), .udp_lut_ack_req(u_lack),
        .pix_ready(pix_rdy), .rj_stat_peak(rj_pk), .rj_err_flags(rj_err),
        .loc_ccl_done(loc_cd), .loc_frame_error(loc_fe), .loc_result_valid(loc_rv),
        .out_generation_id(out_gen),
        .out_ref_valid(ref_v), .out_ref_sof(ref_sof), .out_ref_eol(ref_eol),
        .out_ref_disp_q6(ref_disp), .out_ref_luma(ref_luma),.out_ref_right_luma(ref_right),
        .out_ref_conf(ref_conf), .out_ref_refined(ref_did), .out_pg_fg_valid(pg_fg)
    );

    assign stream_valid=ref_v;
    assign stream_sof=ref_sof;
    assign stream_eol=ref_eol;
    assign stream_pixel={ref_disp,ref_right,ref_luma};
    assign stream_fid=out_fid;
    assign stream_epoch=out_ep;
    assign stream_flags={1'b0,flip_hw_ok,ae_locked,1'b1,4'b0};
    assign stream_poison=|rj_err || !ae_locked || !vts_locked || !flip_hw_ok || !USE_ZNCC;
    // Exercise the actual byte-wide framer in this timing harness. An unpaced
    // source cannot sustain 4 B/pixel. Never advertise these packets as live.
    wire u5_v,u5_sop,u5_eop,pay_ready;
    wire [7:0] u5_b;
    wire [31:0] reject_rows;
    reg suppress;
    always @(posedge clk) begin
        if(!rst_n) suppress<=1;
        else if(ref_v && (!pay_ready || stream_poison)) suppress<=1;
        else if(ref_v && ref_sof) suppress<=0;
    end
    row_sender_v7 #(.W(IMG_W),.H(IMG_H)) tx(
        .clk(clk),.rst_n(rst_n),.valid(ref_v && (!suppress || ref_sof) && !stream_poison),
        .sof(ref_sof),.eol(ref_eol),.ready(pay_ready),
        .left_y(ref_luma),.right_y(ref_right),.disp(ref_disp),
        .fid(out_fid),.epoch(out_ep),.flags(stream_flags),.grant(1'b1),
        .tx_v(u5_v),.tx_sop(u5_sop),.tx_eop(u5_eop),.tx_byte(u5_b),.rejected(reject_rows));

    reg obs_fold;
    always @(posedge clk) begin
        if (!rst_n) obs_fold <= 1'b0;
        else obs_fold <= (^d_q) ^ (^ref_disp) ^ (^ref_luma) ^ (^ref_conf) ^ (^h_rgb) ^ (^u_tb) ^ (^u5_b) ^ (^reject_rows) ^
                         (^lxm) ^ (^lym) ^ (^lzm) ^ (^pair_dline) ^ (^accepted_pairs) ^ (^vts_app) ^ (^rj_pk) ^
                         (^rj_err) ^ loc_rv ^ pg_fg ^ ref_did ^ arm_v ^ (^arm_b) ^ u_rok ^ u_lack;
    end
    assign uart_tx = obs_fold ^ buz_pwm ^ u5_v ^ u_tv;
    assign led = {obs_fold, init_done, ae_locked, cam2_ok, cam1_ok, led_ryg};
endmodule
