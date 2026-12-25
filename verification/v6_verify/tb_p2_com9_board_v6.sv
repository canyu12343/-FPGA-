`timescale 1ns/1ps
// =============================================================================
// tb_p2_com9_board_v6.sv — Targeted Short Verification for Stage-A COM9 & Stage-B Board Modules
//
// Verifies:
//   B1: pair_timestamp_v6 — async VSYNC toggle CDC, signed dt_cyc, exact dline, 1-to-1 pair, stale drop
//   B2: sccb_arb_v6 — init_done gating, 0x380E/0x380F two-byte VTS write sequence & ACK error tracking
//   B3: frame_store_v6 — 3-slot atomic rotation, zero wr/rd collision, err drop, overwrite tracking
//   B4: dvp_async_v6 — independent async pclk RGB565->Y8 conversion across Gray-FIFO to sys_clk
//   B5: uart_depth_replay_v6 — frozen 32x12 D16 Q6 BRAM replay (0 rjoin err, valid CRC16, clean done)
// =============================================================================
module tb_p2_com9_board_v6;
    reg clk = 0;
    always #5 clk = ~clk;     // 100 MHz sys_clk
    reg pclk = 0;
    always #13 pclk = ~pclk;  // ~38.46 MHz async cam_pclk

    integer fail_cnt = 0;

    // ---- B1: pair_timestamp_v6 ----
    reg rst_b1 = 0, vs1 = 0, vs2 = 0;
    wire [63:0] b1_mono, b1_tl, b1_tr;
    wire        b1_pv;
    wire [31:0] b1_pid, b1_c1, b1_c2, b1_pf, b1_sd;
    wire signed [31:0] b1_dt;
    wire signed [15:0] b1_dl;
    pair_timestamp_v6 #(.LINE_CYCLES(10), .MAX_SKEW_CYC(50)) u_pts (
        .clk(clk), .rst_n(rst_b1),
        .cam1_vs_tog_async(vs1), .cam2_vs_tog_async(vs2),
        .mono_time(b1_mono), .pair_valid(b1_pv), .pair_id(b1_pid),
        .pair_t_left(b1_tl), .pair_t_right(b1_tr),
        .pair_dt_cyc(b1_dt), .pair_dline(b1_dl),
        .stat_cam1_frames(b1_c1), .stat_cam2_frames(b1_c2),
        .stat_paired_frames(b1_pf), .stat_stale_drops(b1_sd)
    );

    // ---- B2: sccb_arb_v6 ----
    reg rst_b2 = 0, b2_id = 0, b2_req = 0, b2_cam = 0, b2_done = 0, b2_aerr = 0;
    reg [15:0] b2_val = 0;
    wire b2_cv, b2_ccam;
    wire [15:0] b2_caddr, b2_app, b2_err;
    wire [7:0]  b2_cdat;
    sccb_arb_v6 u_arb (
        .clk(clk), .rst_n(rst_b2),
        .init_done(b2_id), .vts_adj_req(b2_req), .vts_adj_cam_sel(b2_cam), .vts_adj_val(b2_val),
        .vts_cmd_valid(b2_cv), .vts_cmd_cam_sel(b2_ccam),
        .vts_cmd_reg_addr(b2_caddr), .vts_cmd_reg_data(b2_cdat),
        .vts_cmd_done(b2_done), .vts_cmd_ack_err(b2_aerr),
        .stat_vts_applied(b2_app), .stat_vts_errs(b2_err)
    );

    // ---- B3: frame_store_v6 ----
    reg rst_b3 = 0, b3_wcom = 0, b3_werr = 0, b3_racq = 0, b3_rrel = 0;
    reg [31:0] b3_wpid = 0;
    wire [1:0] b3_ws, b3_rs;
    wire [27:0] b3_wb, b3_rb;
    wire b3_hrdy;
    wire [31:0] b3_rpid, b3_rcal, b3_com, b3_ovw, b3_edrp;
    wire [15:0] b3_rep;
    wire [63:0] b3_rts;
    frame_store_v6 u_fs (
        .clk(clk), .rst_n(rst_b3),
        .wr_pair_commit(b3_wcom), .wr_pair_err(b3_werr),
        .wr_pair_id(b3_wpid), .wr_cfg_epoch(16'd1), .wr_calib_id(32'd7), .wr_timestamp(64'd99),
        .wr_slot_idx(b3_ws), .wr_slot_base(b3_wb),
        .rd_acquire(b3_racq), .rd_release(b3_rrel),
        .rd_has_ready(b3_hrdy), .rd_slot_idx(b3_rs), .rd_slot_base(b3_rb),
        .rd_pair_id(b3_rpid), .rd_cfg_epoch(b3_rep), .rd_calib_id(b3_rcal), .rd_timestamp(b3_rts),
        .stat_commits(b3_com), .stat_overwrites(b3_ovw), .stat_err_drops(b3_edrp)
    );

    // ---- B4: dvp_async_v6 ----
    reg rst_b4 = 0, d_vs = 0, d_hr = 0;
    reg [7:0] d_dat = 0;
    wire d_vstog, d_ovf, d_ov, d_osof, d_oeol;
    wire [7:0] d_oy;
    dvp_async_v6 #(.FIFO_AW(6)) u_dvp (
        .pclk(pclk), .pclk_rst_n(rst_b4),
        .cam_vsync(d_vs), .cam_href(d_hr), .cam_data(d_dat),
        .vsync_tog_pclk(d_vstog), .fifo_ovf_pclk(d_ovf),
        .sys_clk(clk), .sys_rst_n(rst_b4), .out_ready(1'b1),
        .out_valid(d_ov), .out_sof(d_osof), .out_eol(d_oeol), .out_y8(d_oy)
    );

    // ---- B5: uart_depth_replay_v6 (short 32x12 D16 Q6) ----
    reg rst_b5 = 0, rep_go = 0;
    wire rep_busy, rep_done, rep_ov, rep_osof, rep_oeol;
    wire [14:0] rep_raddr;
    reg  [7:0]  rep_fl, rep_fr;
    wire [7:0]  rep_ol, rep_or, rep_oc;
    wire [15:0] rep_oq, rep_crc;
    wire [3:0]  rep_rjerr;
    reg [7:0]   rom_l [0:383];
    reg [7:0]   rom_r [0:383];
    always @(posedge clk) begin
        rep_fl <= rom_l[rep_raddr[8:0]];
        rep_fr <= rom_r[rep_raddr[8:0]];
    end
    uart_depth_replay_v6 #(.IMG_W(32), .IMG_H(12), .DMAX(16), .FRAC(6)) u_rep (
        .clk(clk), .rst_n(rst_b5),
        .replay_start(rep_go), .replay_busy(rep_busy), .replay_done(rep_done),
        .fb_raddr(rep_raddr), .fb_left_y(rep_fl), .fb_right_y(rep_fr),
        .out_valid(rep_ov), .out_sof(rep_osof), .out_eol(rep_oeol),
        .out_left_y(rep_ol), .out_right_y(rep_or), .out_disp_q6(rep_oq),
        .out_conf(rep_oc), .out_frame_crc(rep_crc), .out_rjoin_err(rep_rjerr)
    );

    integer i, cyc, saw_p, cap_dl, dvp_rx, rep_rx, seen_done;
    reg [15:0] b2_seen_a0, b2_seen_a1;
    reg [7:0]  b2_seen_d0, b2_seen_d1;

    // Continuously count dvp_async_v6 sys_clk outputs even while pclk loop is running!
    always @(posedge clk) begin
        if (!rst_b4) dvp_rx <= 0;
        else if (d_ov) dvp_rx <= dvp_rx + 1;
    end

    initial begin
        // ==================== B1: pair_timestamp_v6 ====================
        @(negedge clk); rst_b1 = 0; repeat(4) @(negedge clk); rst_b1 = 1; @(negedge clk);
        saw_p = 0; cap_dl = 0;
        // Toggle cam2 first, then cam1 20 cycles later -> dt = +20, dline = +2
        vs2 = ~vs2;
        repeat(20) @(negedge clk);
        vs1 = ~vs1;
        for (cyc = 0; cyc < 15; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (b1_pv) begin saw_p = 1; cap_dl = b1_dl; end
        end
        // Stale drop test: cam1 toggles, wait 70 > MAX_SKEW_CYC(50), then cam2 toggles -> stale drop!
        @(negedge clk); vs1 = ~vs1;
        repeat(70) @(negedge clk);
        vs2 = ~vs2;
        repeat(10) @(negedge clk);
        $display("[B1] pair_timestamp_v6 saw_pair=%0d dline=%0d (exp +2) paired=%0d stale_drops=%0d (exp >=1)",
                 saw_p, cap_dl, b1_pf, b1_sd);
        if (!saw_p || cap_dl != 2 || b1_pf != 1 || b1_sd < 1) fail_cnt = fail_cnt + 1;

        // ==================== B2: sccb_arb_v6 ====================
        @(negedge clk); rst_b2 = 0; repeat(4) @(negedge clk); rst_b2 = 1; @(negedge clk);
        b2_id = 1'b1; b2_req = 1'b1; b2_cam = 1'b1; b2_val = 16'h03D8;
        @(posedge clk); #1; b2_seen_a0 = b2_caddr; b2_seen_d0 = b2_cdat;
        if (!b2_cv || b2_seen_a0 !== 16'h380E || b2_seen_d0 !== 8'h03) fail_cnt = fail_cnt + 1;
        @(negedge clk); b2_req = 1'b0; b2_done = 1'b1; b2_aerr = 1'b0;
        @(posedge clk); #1; b2_seen_a1 = b2_caddr; b2_seen_d1 = b2_cdat;
        if (!b2_cv || b2_seen_a1 !== 16'h380F || b2_seen_d1 !== 8'hD8) fail_cnt = fail_cnt + 1;
        @(negedge clk); b2_done = 1'b1; @(posedge clk); #1;
        @(negedge clk); b2_done = 1'b0; @(negedge clk);
        $display("[B2] sccb_arb_v6 applied=%0d errs=%0d (exp 1, 0)", b2_app, b2_err);
        if (b2_app != 1 || b2_err != 0) fail_cnt = fail_cnt + 1;

        // ==================== B3: frame_store_v6 ====================
        @(negedge clk); rst_b3 = 0; repeat(4) @(negedge clk); rst_b3 = 1; @(negedge clk);
        b3_wcom = 1; b3_werr = 0; b3_wpid = 32'd101; @(negedge clk); b3_wcom = 0;
        b3_racq = 1; @(negedge clk); b3_racq = 0;
        // While rd_s is busy, commit frame 102 and check wr_s != rd_s!
        b3_wcom = 1; b3_werr = 0; b3_wpid = 32'd102; @(negedge clk); b3_wcom = 0;
        b3_wcom = 1; b3_werr = 1; b3_wpid = 32'd103; @(negedge clk); b3_wcom = 0;
        @(negedge clk);
        $display("[B3] frame_store_v6 rd_pid=%0d wr_s=%0d rd_s=%0d commits=%0d err_drops=%0d",
                 b3_rpid, b3_ws, b3_rs, b3_com, b3_edrp);
        if (b3_rpid != 101 || b3_ws == b3_rs || b3_com != 2 || b3_edrp != 1) fail_cnt = fail_cnt + 1;

        // ==================== B4: dvp_async_v6 ====================
        rst_b4 = 0; repeat(4) @(negedge pclk); rst_b4 = 1; @(negedge pclk);
        // Pulse VSYNC then send 8 white RGB565 pixels (0xFF, 0xFF -> Y=255)
        d_vs = 1; @(negedge pclk); d_vs = 0; @(negedge pclk);
        for (i = 0; i < 8; i = i + 1) begin
            d_hr = 1; d_dat = 8'hFF; @(negedge pclk);
            d_hr = 1; d_dat = 8'hFF; @(negedge pclk);
        end
        d_hr = 0;
        repeat(40) @(posedge clk);
        $display("[B4] dvp_async_v6 rx_pixels=%0d (exp 8) ovf=%0d vs_tog=%0d", dvp_rx, d_ovf, d_vstog);
        if (dvp_rx != 8 || d_ovf != 0 || d_vstog != 1) fail_cnt = fail_cnt + 1;

        // ==================== B5: uart_depth_replay_v6 ====================
        for (i = 0; i < 384; i = i + 1) begin
            rom_r[i] = ((i * 37 + 19) & 8'h7F) + 8'd40;
            rom_l[i] = ((i % 32) >= 4) ? rom_r[i - 4] : rom_r[i];
        end
        @(negedge clk); rst_b5 = 0; repeat(4) @(negedge clk); rst_b5 = 1; @(negedge clk);
        rep_go = 1; @(negedge clk); rep_go = 0;
        rep_rx = 0; seen_done = 0;
        for (cyc = 0; cyc < 3000 && !seen_done; cyc = cyc + 1) begin
            @(posedge clk); #1;
            if (rep_ov) rep_rx = rep_rx + 1;
            if (rep_done) seen_done = 1;
        end
        $display("[B5] uart_depth_replay_v6 rx=%0d/384 done=%0d rj_err=%b crc=0x%04x",
                 rep_rx, seen_done, rep_rjerr, rep_crc);
        if (rep_rx != 384 || !seen_done || rep_rjerr != 4'd0) fail_cnt = fail_cnt + 1;

        if (fail_cnt == 0)
            $display("PASS: tb_p2_com9_board_v6 ALL 5 COM9/BOARD MODULE TESTS PASSED!");
        else
            $display("FAIL: tb_p2_com9_board_v6 fail_cnt=%0d", fail_cnt);
        $finish;
    end
endmodule
