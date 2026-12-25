// =============================================================================
// dual_uart_v6.v — OmniStereo-PG200 v6 Stage-A COM9 真机诊断与冻结帧重放顶层
//
// 物理板卡时钟核对 (MES2L676-200HP 原理图实证):
//   - Pin D18 = 27.000 MHz 板载有源晶振 (live_uart_dual 实测已验证!).
//   - 本 Stage-A 固件直接运行在 27 MHz 单时钟域 (零 PLL / 零 DDR3 / 零网线),
//     可直接用于现有 COM9 硬件验证:
//       1) 真实硬件 180° 翻转标志 flip_hw (来自 ov5640_dual_init_sync 成功读回, 防 PC 双重翻转!)
//       2) 连续双摄在线/曝光联锁监测 (cam1_ok, cam2_ok, ae_locked, err_flags)
//       3) pair_timestamp_v6 公共 27MHz 单调时间戳 tL/tR, 有符号 dt_cyc 与 dline
//       4) 触发冻结帧 160x120 D32 Q6 硬件重放 (uart_depth_replay_v6), 回传真实 FPGA 视差与 CRC16!
//   - 注: Stage-B 全速 100/105 MHz 720p 系统 (stereo_board_v6.v) 必须经片上 PLL 将 D18 27MHz 倍频!
// =============================================================================
module dual_uart_v6 #(
    parameter integer CLK_FREQ    = 27000000,
    parameter integer UART_DIV    = 29,        // ~931,034 baud 8N2 (verified with COM9 CP210x!)
    parameter integer POR_CYCLES  = 675000,
    parameter integer RST_CYCLES  = 270000,
    parameter integer AE_CYCLES   = 2700000,
    parameter integer IMG_W       = 160,
    parameter integer IMG_H       = 120,
    parameter integer DMAX        = 32,
    parameter integer DOWN_FACTOR = 4          // 4: real 640x480->160x120; 1: fast 1:1 sim mode
)(
    input  wire       clk,         // D18 = 27 MHz crystal!
    input  wire       rstn,        // C22
    input  wire       key,         // C23 (press low to trigger frozen-frame D32 Q6 replay!)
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
    output wire       cam2_reset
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

    // 1. Fault-checked dual OV5640 SCCB initializer (HW 180-deg flip + Master-Slave AE lock)
    wire cam1_ok, cam2_ok, ae_locked, init_done;
    wire [3:0] init_err_flags;
    ov5640_dual_init_sync #(
        .CLK_FREQ(CLK_FREQ), .POR_CYCLES(POR_CYCLES),
        .RST_CYCLES(RST_CYCLES), .AE_CYCLES(AE_CYCLES)
    ) u_init (
        .clk(clk), .rst(rst || !cam_por[19]),
        .i2c_scl(i2c_scl), .i2c_sda(i2c_sda),
        .cam1_ok(cam1_ok), .cam2_ok(cam2_ok),
        .ae_locked(ae_locked), .init_done(init_done),
        .err_flags(init_err_flags)
    );
    // Real HW flip status: true ONLY when both cameras completed ROM v4 init (with 0x3820/0x3821 flip)
    wire flip_hw_ok = init_done && cam1_ok && cam2_ok && (init_err_flags == 4'd0);

    // 2. Dual independent PCLK RGB565->Luma->4x4 Box-Avg Capture BRAMs + Toggle CDC (P3 complete write loop!)
    reg        cap_req_tog;
    wire       c1_cap_done_async, c2_cap_done_async;
    wire       c1_cap_err_async,  c2_cap_err_async;
    wire       c1_vs_tog,         c2_vs_tog;
    wire [15:0] c1_raw_fcnt,      c2_raw_fcnt;
    wire [14:0] rep_raddr;
    wire [7:0]  rep_ly, rep_ry;

    dvp_down4_fb_v61 #(
        .OUT_W(IMG_W), .OUT_H(IMG_H), .DOWN_FACTOR(DOWN_FACTOR)
    ) u_cap_l (
        .pclk(cam1_pclk), .rst_async(rst),
        .vsync(cam1_vsync), .href(cam1_href), .din(cam1_data),
        .cap_req_tog(cap_req_tog), .cap_done_tog(c1_cap_done_async),
        .cap_err_flag(c1_cap_err_async), .vsync_tog(c1_vs_tog), .frame_cnt(c1_raw_fcnt),
        .rd_clk(clk), .rd_addr(rep_raddr), .rd_dout(rep_ly)
    );

    dvp_down4_fb_v61 #(
        .OUT_W(IMG_W), .OUT_H(IMG_H), .DOWN_FACTOR(DOWN_FACTOR)
    ) u_cap_r (
        .pclk(cam2_pclk), .rst_async(rst),
        .vsync(cam2_vsync), .href(cam2_href), .din(cam2_data),
        .cap_req_tog(cap_req_tog), .cap_done_tog(c2_cap_done_async),
        .cap_err_flag(c2_cap_err_async), .vsync_tog(c2_vs_tog), .frame_cnt(c2_raw_fcnt),
        .rd_clk(clk), .rd_addr(rep_raddr), .rd_dout(rep_ry)
    );

    wire [63:0] mono_time, pair_tL, pair_tR;
    wire        pair_valid;
    wire [31:0] pair_id, c1_fcnt, c2_fcnt, pair_fcnt, stale_drops;
    wire signed [31:0] pair_dt_cyc;
    wire signed [15:0] pair_dline;

    pair_timestamp_v6 #(.LINE_CYCLES(1800), .MAX_SKEW_CYC(450000)) u_pts (
        .clk(clk), .rst_n(rst_n),
        .cam1_vs_tog_async(c1_vs_tog), .cam2_vs_tog_async(c2_vs_tog),
        .mono_time(mono_time), .pair_valid(pair_valid), .pair_id(pair_id),
        .pair_t_left(pair_tL), .pair_t_right(pair_tR),
        .pair_dt_cyc(pair_dt_cyc), .pair_dline(pair_dline),
        .stat_cam1_frames(c1_fcnt), .stat_cam2_frames(c2_fcnt),
        .stat_paired_frames(pair_fcnt), .stat_stale_drops(stale_drops)
    );

    // 3. Synchronized dual-eye atomic freeze-commit FSM + repeated D32 Q6 hardware depth replay!
    reg [2:0] c1_dn_s, c2_dn_s;
    reg [1:0] c1_er_s, c2_er_s;
    reg       cap_in_flight, c1_got, c2_got, frozen_valid, frozen_err;
    reg [31:0] frozen_pair_id;
    reg [15:0] replay_cnt;
    reg       key_d1, key_d2;
    reg       rep_start_r;

    wire c1_dn_pulse = c1_dn_s[2] ^ c1_dn_s[1];
    wire c2_dn_pulse = c2_dn_s[2] ^ c2_dn_s[1];
    wire key_fall    = key_d2 && !key_d1;

    wire rep_busy, rep_done, rep_ov, rep_osof, rep_oeol;
    wire [7:0]  rep_ol, rep_or, rep_oconf;
    wire [15:0] rep_odisp, rep_crc;
    wire [3:0]  rep_rjerr;

    always @(posedge clk) begin
        if (rst) begin
            c1_dn_s <= 3'd0; c2_dn_s <= 3'd0;
            c1_er_s <= 2'd0; c2_er_s <= 2'd0;
            cap_req_tog <= 1'b0; cap_in_flight <= 1'b0;
            c1_got <= 1'b0; c2_got <= 1'b0;
            frozen_valid <= 1'b0; frozen_err <= 1'b0;
            frozen_pair_id <= 32'd0; replay_cnt <= 16'd0;
            key_d1 <= 1'b1; key_d2 <= 1'b1;
            rep_start_r <= 1'b0;
        end else begin
            c1_dn_s <= {c1_dn_s[1:0], c1_cap_done_async};
            c2_dn_s <= {c2_dn_s[1:0], c2_cap_done_async};
            c1_er_s <= {c1_er_s[0],   c1_cap_err_async};
            c2_er_s <= {c2_er_s[0],   c2_cap_err_async};
            key_d1  <= key;
            key_d2  <= key_d1;
            rep_start_r <= 1'b0;

            if (!cap_in_flight && !rep_busy) begin
                // Capture a fresh stereo pair when unfrozen (after pair_valid) or re-freeze on key+uart_rx
                if (!frozen_valid && pair_valid) begin
                    cap_req_tog   <= ~cap_req_tog;
                    cap_in_flight <= 1'b1;
                    c1_got        <= 1'b0;
                    c2_got        <= 1'b0;
                end else if (frozen_valid && key_fall) begin
                    // Repeatedly replay the atomically frozen BRAM pair on key press!
                    rep_start_r <= 1'b1;
                    replay_cnt  <= replay_cnt + 16'd1;
                end
            end else if (cap_in_flight) begin
                if (c1_dn_pulse) c1_got <= 1'b1;
                if (c2_dn_pulse) c2_got <= 1'b1;
                if ((c1_got || c1_dn_pulse) && (c2_got || c2_dn_pulse)) begin
                    cap_in_flight <= 1'b0;
                    if (!c1_er_s[1] && !c2_er_s[1]) begin
                        frozen_valid   <= 1'b1;
                        frozen_err     <= 1'b0;
                        frozen_pair_id <= pair_id;
                        rep_start_r    <= 1'b1; // Auto-run first hardware depth replay immediately upon commit!
                        replay_cnt     <= replay_cnt + 16'd1;
                    end else begin
                        frozen_valid <= 1'b0;
                        frozen_err   <= 1'b1;
                    end
                end
            end
        end
    end

    uart_depth_replay_v6 #(.IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .FRAC(6)) u_rep (
        .clk(clk), .rst_n(rst_n),
        .replay_start(rep_start_r), .replay_busy(rep_busy), .replay_done(rep_done),
        .fb_raddr(rep_raddr), .fb_left_y(rep_ly), .fb_right_y(rep_ry),
        .out_valid(rep_ov), .out_sof(rep_osof), .out_eol(rep_oeol),
        .out_left_y(rep_ol), .out_right_y(rep_or), .out_disp_q6(rep_odisp),
        .out_conf(rep_oconf), .out_frame_crc(rep_crc), .out_rjoin_err(rep_rjerr)
    );

    // 4. Compact 24-byte diagnostic telemetry packet over UART (Magic 0xAA 0x55 0xD6 0x01 + CRC16)
    reg [23:0] hb_cnt;
    reg [7:0]  tx_byte_r;
    reg        tx_go;
    reg [4:0]  tx_idx;
    reg        tx_active;
    reg [15:0] tx_crc;

    // 8N2 UART serializer @ UART_DIV
    reg        uart_tx_r;
    reg        u_busy;
    reg [10:0] u_shift;
    reg [3:0]  u_bit;
    reg [15:0] u_div;
    assign uart_tx = uart_tx_r;

    always @(posedge clk) begin
        if (rst) begin
            uart_tx_r <= 1'b1; u_busy <= 1'b0; u_shift <= 11'h7FF; u_bit <= 4'd0; u_div <= 16'd0;
        end else if (!u_busy) begin
            uart_tx_r <= 1'b1;
            if (tx_go) begin
                u_shift <= {2'b11, tx_byte_r, 1'b0}; // 1 start + 8 data + 2 stop
                u_busy  <= 1'b1;
                u_bit   <= 4'd11;
                u_div   <= UART_DIV[15:0] - 16'd1;
            end
        end else begin
            uart_tx_r <= u_shift[0];
            if (u_div == 16'd0) begin
                u_shift <= {1'b1, u_shift[10:1]};
                u_div   <= UART_DIV[15:0] - 16'd1;
                if (u_bit == 4'd1) u_busy <= 1'b0;
                else               u_bit  <= u_bit - 4'd1;
            end else begin
                u_div <= u_div - 16'd1;
            end
        end
    end

    function [15:0] crc16_step;
        input [15:0] cin;
        input [7:0]  din;
        reg [15:0] c;
        integer b;
        begin
            c = cin ^ {din, 8'd0};
            for (b = 0; b < 8; b = b + 1)
                c = c[15] ? ((c << 1) ^ 16'h1021) : (c << 1);
            crc16_step = c;
        end
    endfunction

    // Latch diagnostic snapshot on pair_valid or replay_done
    reg [7:0] snap_flags;
    reg [15:0] snap_pid, snap_dline, snap_c1, snap_c2, snap_drops, snap_repcrc;
    reg [31:0] snap_dt;

    wire [7:0] cur_flags = {rep_busy, (rep_rjerr != 4'd0), init_done, flip_hw_ok,
                            ae_locked, (init_err_flags != 4'd0), cam2_ok, cam1_ok};

    reg [7:0] pkt_b;
    always @(*) begin
        case (tx_idx)
            5'd0:  pkt_b = 8'hAA;
            5'd1:  pkt_b = 8'h55;
            5'd2:  pkt_b = 8'hD6;
            5'd3:  pkt_b = 8'h01;
            5'd4:  pkt_b = snap_flags;
            5'd5:  pkt_b = {4'd0, init_err_flags};
            5'd6:  pkt_b = snap_pid[7:0];
            5'd7:  pkt_b = snap_pid[15:8];
            5'd8:  pkt_b = snap_dt[7:0];
            5'd9:  pkt_b = snap_dt[15:8];
            5'd10: pkt_b = snap_dt[23:16];
            5'd11: pkt_b = snap_dt[31:24];
            5'd12: pkt_b = snap_dline[7:0];
            5'd13: pkt_b = snap_dline[15:8];
            5'd14: pkt_b = snap_c1[7:0];
            5'd15: pkt_b = snap_c1[15:8];
            5'd16: pkt_b = snap_c2[7:0];
            5'd17: pkt_b = snap_c2[15:8];
            5'd18: pkt_b = snap_drops[7:0];
            5'd19: pkt_b = snap_drops[15:8];
            5'd20: pkt_b = snap_repcrc[7:0];
            5'd21: pkt_b = snap_repcrc[15:8];
            5'd22: pkt_b = tx_crc[7:0];
            default: pkt_b = tx_crc[15:8];
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            hb_cnt <= 24'd0; tx_active <= 1'b0; tx_go <= 1'b0; tx_idx <= 5'd0;
            tx_byte_r <= 8'd0; tx_crc <= 16'hFFFF;
            snap_flags <= 8'd0; snap_pid <= 16'd0; snap_dline <= 16'd0;
            snap_c1 <= 16'd0; snap_c2 <= 16'd0; snap_drops <= 16'd0;
            snap_repcrc <= 16'hFFFF; snap_dt <= 32'd0;
        end else begin
            hb_cnt <= hb_cnt + 24'd1;
            tx_go  <= 1'b0;
            if (!tx_active && (pair_valid || rep_done || hb_cnt == 24'hFFFFFF)) begin
                tx_active   <= 1'b1;
                tx_idx      <= 5'd0;
                tx_crc      <= 16'hFFFF;
                snap_flags  <= cur_flags;
                snap_pid    <= pair_id[15:0];
                snap_dt     <= pair_dt_cyc;
                snap_dline  <= pair_dline;
                snap_c1     <= c1_fcnt[15:0];
                snap_c2     <= c2_fcnt[15:0];
                snap_drops  <= stale_drops[15:0];
                snap_repcrc <= rep_crc;
            end else if (tx_active && !u_busy && !tx_go) begin
                tx_byte_r <= pkt_b;
                tx_go     <= 1'b1;
                if (tx_idx < 5'd22)
                    tx_crc <= crc16_step(tx_crc, pkt_b);
                if (tx_idx == 5'd23)
                    tx_active <= 1'b0;
                else
                    tx_idx <= tx_idx + 5'd1;
            end
        end
    end

    assign led = {hb_cnt[23], rep_busy, flip_hw_ok, ae_locked,
                  (init_err_flags != 4'd0), (pair_dline == 16'sd0 && pair_fcnt > 32'd0), cam2_ok, cam1_ok};
endmodule
