// =============================================================================
// hdmi_hud_quad.v — 成员 A: 赛博朋克级 HDMI 四分屏硬件 HUD 与点阵 OSD 引擎 (零除法器版)
//
// 硅片级优化亮点:
//   - 全模块 ZERO 除法器 / 取模器: 字符网格采用 2^N 位切分 + 720P 自动 2x 高清缩放;
//     十进制 OSD 数字采用纯移位加 Double-Dabble BCD 寄存器化转换 (150MHz+ 零瓶颈).
//   - Q0 (左上): 左校正图 + TOP-4 战术级四角支架 [ ] 瞄准框 + 主目标中心缺口十字准星
//   - Q1 (右上): 右校正图 + 5 扇区实时雷达监测分区虚线与顶部红/黄/绿状态灯带
//   - Q2 (左下): 256 级 Google Turbo 伪彩色深度图 + 零额外 ROM 复用右侧实时深度色标尺
//   - Q3 (右下): 深海蓝数字仪表盘 OSD (内置 5x7 硬件字库显示 OMNI-PG200/FPS/SYNC/5P-BIDIR/ALERT/Z0 + 5扇区灯块)
// =============================================================================
module hdmi_hud_quad #(
    parameter OUT_W = 1280,
    parameter OUT_H = 720,
    parameter SRC_W = 640,
    parameter SRC_H = 480,
    parameter DMAX  = 64
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_de,
    input  wire [11:0] in_x,
    input  wire [11:0] in_y,

    // 四分屏像素源 (由外部按 qx/qy 读出)
    input  wire [7:0]  in_left_gray,
    input  wire [7:0]  in_right_gray,
    input  wire [15:0] in_disp_q4,

    // 实时硬件遥测状态 (来自 stereo_sync_align / obstacle_5sector / ccl_3d_locator)
    input  wire [15:0] in_fps_x10,
    input  wire [15:0] in_sync_err_lines,
    input  wire        in_sync_locked,
    input  wire [9:0]  in_sector_alert,
    input  wire [1:0]  in_global_alert,
    input  wire [3:0]  in_obj_valid,
    input  wire [47:0] in_obj_x0,
    input  wire [47:0] in_obj_y0,
    input  wire [47:0] in_obj_x1,
    input  wire [47:0] in_obj_y1,
    input  wire signed [31:0] in_obj0_z_mm,

    output reg         out_de,
    output reg  [23:0] out_rgb888
);
    localparam HALF_W    = OUT_W >> 1;
    localparam HALF_H    = OUT_H >> 1;
    localparam SEC_W1    = HALF_W / 5;
    localparam SEC_W2    = (2 * HALF_W) / 5;
    localparam SEC_W3    = (3 * HALF_W) / 5;
    localparam SEC_W4    = (4 * HALF_W) / 5;
    localparam OSD_SCALE = (HALF_H >= 240) ? 1 : 0; // 720P 下自动 2x 高清字库缩放
    localparam BRK_LEN   = (HALF_W >= 320) ? 14 : 8;

    // -------------------------------------------------------------------------
    // 1. Q2 右侧深度色标尺前置复用进 u_turbo (零额外 ROM, 零除法器!)
    // -------------------------------------------------------------------------
    wire        in_is_right = (in_x >= HALF_W[11:0]);
    wire        in_is_bot   = (in_y >= HALF_H[11:0]);
    wire [11:0] in_qx       = in_is_right ? (in_x - HALF_W[11:0]) : in_x;
    wire [11:0] in_qy       = in_is_bot   ? (in_y - HALF_H[11:0]) : in_y;
    wire        in_q2_cb    = in_is_bot && !in_is_right &&
                              (in_qx >= HALF_W[11:0] - 12'd14) && (in_qx <= HALF_W[11:0] - 12'd5) &&
                              (in_qy >= 12'd8) && (in_qy < HALF_H[11:0] - 12'd8);
    wire [11:0] cb_inv_y    = (HALF_H[11:0] - 12'd9) - in_qy;
    wire [15:0] cb_ramp_raw = (HALF_H >= 240) ?
                              ({4'd0, cb_inv_y} + ({3'd0, cb_inv_y, 1'b0})) :         // 3*y -> 0..1029 (720P)
                              (({1'd0, cb_inv_y, 3'b0}) + ({3'd0, cb_inv_y, 1'b0}));  // 10*y -> 0..1030 (320x240)
    wire [15:0] cb_disp_q4  = (cb_ramp_raw > 16'd1023) ? 16'd1023 : cb_ramp_raw;
    wire [15:0] turbo_in_q4 = in_q2_cb ? cb_disp_q4 : in_disp_q4;

    // 256 色 Turbo ROM (1 拍延迟; 按 DMAX 自动缩放避免 D128 在 d>=64 饱和!)
    localparam TURBO_SHIFT = (DMAX > 64) ? 3 : 2;
    wire [23:0] turbo_rgb;
    wire [15:0] turbo_565_unused;
    turbo_cmap_lut #(.DISP_SHIFT(TURBO_SHIFT)) u_turbo (
        .clk(clk), .rst_n(rst_n),
        .in_disp_q4(turbo_in_q4),
        .out_rgb888(turbo_rgb), .out_rgb565(turbo_565_unused)
    );

    // -------------------------------------------------------------------------
    // 2. 纯移位加 Double-Dabble 16-bit -> 5-digit BCD 转换 (零除法器!)
    // -------------------------------------------------------------------------
    function [19:0] bin16_to_bcd;
        input [15:0] bin;
        integer bi;
        reg [19:0] bcd;
        begin
            bcd = 20'd0;
            for (bi = 15; bi >= 0; bi = bi - 1) begin
                if (bcd[3:0]   >= 4'd5) bcd[3:0]   = bcd[3:0]   + 4'd3;
                if (bcd[7:4]   >= 4'd5) bcd[7:4]   = bcd[7:4]   + 4'd3;
                if (bcd[11:8]  >= 4'd5) bcd[11:8]  = bcd[11:8]  + 4'd3;
                if (bcd[15:12] >= 4'd5) bcd[15:12] = bcd[15:12] + 4'd3;
                if (bcd[19:16] >= 4'd5) bcd[19:16] = bcd[19:16] + 4'd3;
                bcd = {bcd[18:0], bin[bi]};
            end
            bin16_to_bcd = bcd;
        end
    endfunction

    reg        s1_de;
    reg [11:0] s1_x, s1_y;
    reg [7:0]  s1_lgray, s1_rgray;
    reg [19:0] fps_bcd, sync_bcd, z_bcd;
    wire [15:0] z_abs_in = (in_obj0_z_mm < 0) ? 16'd0 : in_obj0_z_mm[15:0];

    always @(posedge clk) begin
        if (!rst_n) begin
            s1_de <= 1'b0; s1_x <= 12'd0; s1_y <= 12'd0;
            s1_lgray <= 8'd0; s1_rgray <= 8'd0;
            fps_bcd <= 20'd0; sync_bcd <= 20'd0; z_bcd <= 20'd0;
        end else begin
            s1_de    <= in_de;
            s1_x     <= in_x;
            s1_y     <= in_y;
            s1_lgray <= in_left_gray;
            s1_rgray <= in_right_gray;
            fps_bcd  <= bin16_to_bcd(in_fps_x10);
            sync_bcd <= bin16_to_bcd(in_sync_err_lines);
            z_bcd    <= bin16_to_bcd(z_abs_in);
        end
    end

    wire        is_right = (s1_x >= HALF_W[11:0]);
    wire        is_bot   = (s1_y >= HALF_H[11:0]);
    wire [11:0] qx       = is_right ? (s1_x - HALF_W[11:0]) : s1_x;
    wire [11:0] qy       = is_bot   ? (s1_y - HALF_H[11:0]) : s1_y;

    wire on_divider = (s1_x == HALF_W[11:0]) || (s1_x == HALF_W[11:0] - 12'd1) ||
                      (s1_y == HALF_H[11:0]) || (s1_y == HALF_H[11:0] - 12'd1);

    // ---- Q0: TOP-4 战术级四角支架 [ ] 目标框 + 主目标缺口十字准星 ----
    reg on_bbox0, on_bbox_other, on_crosshair;
    integer oi;
    reg [11:0] bx0, by0, bx1, by1, cx0, cy0;
    reg        h_edge, v_edge, near_x_corner, near_y_corner;
    always @(*) begin
        on_bbox0      = 1'b0;
        on_bbox_other = 1'b0;
        on_crosshair  = 1'b0;
        for (oi = 0; oi < 4; oi = oi + 1) begin
            if (in_obj_valid[oi]) begin
                // 按源图分辨率自动缩放至四分屏象限坐标 (零除法器: 720p->1/2, VGA->720p象限 Y*3/4!)
                if (SRC_W > HALF_W) begin
                    bx0 = in_obj_x0[oi*12 +: 12] >> 1;
                    bx1 = in_obj_x1[oi*12 +: 12] >> 1;
                end else begin
                    bx0 = in_obj_x0[oi*12 +: 12];
                    bx1 = in_obj_x1[oi*12 +: 12];
                end
                if (SRC_H > HALF_H) begin
                    if (SRC_H == OUT_H) begin
                        by0 = in_obj_y0[oi*12 +: 12] >> 1;
                        by1 = in_obj_y1[oi*12 +: 12] >> 1;
                    end else begin
                        by0 = (in_obj_y0[oi*12 +: 12] + (in_obj_y0[oi*12 +: 12] << 1)) >> 2;
                        by1 = (in_obj_y1[oi*12 +: 12] + (in_obj_y1[oi*12 +: 12] << 1)) >> 2;
                    end
                end else begin
                    by0 = in_obj_y0[oi*12 +: 12];
                    by1 = in_obj_y1[oi*12 +: 12];
                end
                h_edge = (qy == by0 || qy == by0 + 12'd1 || qy == by1 || qy == by1 - 12'd1);
                v_edge = (qx == bx0 || qx == bx0 + 12'd1 || qx == bx1 || qx == bx1 - 12'd1);
                near_x_corner = (qx >= bx0 && qx <= bx0 + BRK_LEN[11:0]) ||
                                (qx <= bx1 && qx + BRK_LEN[11:0] >= bx1);
                near_y_corner = (qy >= by0 && qy <= by0 + BRK_LEN[11:0]) ||
                                (qy <= by1 && qy + BRK_LEN[11:0] >= by1);
                if ((h_edge && near_x_corner) || (v_edge && near_y_corner)) begin
                    if (oi == 0) on_bbox0      = 1'b1;
                    else         on_bbox_other = 1'b1;
                end
                if (oi == 0) begin
                    cx0 = (bx0 + bx1) >> 1;
                    cy0 = (by0 + by1) >> 1;
                    if (((qx == cx0) && (qy + 12'd6 >= cy0) && (qy <= cy0 + 12'd6) && (qy != cy0)) ||
                        ((qy == cy0) && (qx + 12'd6 >= cx0) && (qx <= cx0 + 12'd6) && (qx != cx0)))
                        on_crosshair = 1'b1;
                end
            end
        end
    end

    // ---- Q1: 5 扇区雷达状态指示 ----
    wire [2:0] q1_sec = (qx < SEC_W1[11:0]) ? 3'd0 :
                        (qx < SEC_W2[11:0]) ? 3'd1 :
                        (qx < SEC_W3[11:0]) ? 3'd2 :
                        (qx < SEC_W4[11:0]) ? 3'd3 : 3'd4;
    wire [1:0] q1_al  = (q1_sec == 3'd0) ? in_sector_alert[1:0] :
                        (q1_sec == 3'd1) ? in_sector_alert[3:2] :
                        (q1_sec == 3'd2) ? in_sector_alert[5:4] :
                        (q1_sec == 3'd3) ? in_sector_alert[7:6] : in_sector_alert[9:8];
    wire q1_sec_line  = (qx == SEC_W1[11:0]) || (qx == SEC_W2[11:0]) ||
                        (qx == SEC_W3[11:0]) || (qx == SEC_W4[11:0]);
    wire [23:0] al_color_q1 = (q1_al == 2'd2) ? 24'hFF2838 :
                              (q1_al == 2'd1) ? 24'hFFD020 : 24'h18E860;

    // Q2 右侧深度色标尺细边框
    wire q2_cb_border = ((qx == HALF_W[11:0] - 12'd15 || qx == HALF_W[11:0] - 12'd4) &&
                         (qy >= 12'd7 && qy <= HALF_H[11:0] - 12'd8)) ||
                        ((qy == 12'd7 || qy == HALF_H[11:0] - 12'd8) &&
                         (qx >= HALF_W[11:0] - 12'd15 && qx <= HALF_W[11:0] - 12'd4));

    // ---- Q3: 纯位切分 8x16 (720P 下 16x32) 5x7 硬件 ASCII 字库 (零除法器!) ----
    wire [11:0] qx_osd = (qx - 12'd8) >> OSD_SCALE;
    wire [11:0] qy_osd = (qy - 12'd8) >> OSD_SCALE;
    wire [6:0]  ch_col = (qx >= 12'd8) ? qx_osd[9:3] : 7'd127;
    wire [2:0]  ch_px  = (qx >= 12'd8) ? qx_osd[2:0] : 3'd7;
    wire [5:0]  ch_row = (qy >= 12'd8) ? qy_osd[9:4] : 6'd63;
    wire [3:0]  ch_py  = (qy >= 12'd8) ? qy_osd[3:0] : 4'd15;

    wire [3:0] fps_d1  = fps_bcd[11:8];
    wire [3:0] fps_d0  = fps_bcd[7:4];
    wire [3:0] sync_d0 = sync_bcd[3:0];
    wire [3:0] z_d3    = z_bcd[15:12];
    wire [3:0] z_d2    = z_bcd[11:8];
    wire [3:0] z_d1    = z_bcd[7:4];
    wire [3:0] z_d0    = z_bcd[3:0];

    // 5x7 位图字符查表函数 (覆盖 0-9, A-Z, :, -, 空格)
    function [4:0] font5x7_row;
        input [7:0] ch;
        input [2:0] r;
        begin
            font5x7_row = 5'b00000;
            case (ch)
                "0": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10011;3:font5x7_row=5'b10101;4:font5x7_row=5'b11001;5:font5x7_row=5'b10001;default:font5x7_row=5'b01110; endcase
                "1": case (r) 0:font5x7_row=5'b00100;1:font5x7_row=5'b01100;2:font5x7_row=5'b00100;3:font5x7_row=5'b00100;4:font5x7_row=5'b00100;5:font5x7_row=5'b00100;default:font5x7_row=5'b01110; endcase
                "2": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b00001;3:font5x7_row=5'b00110;4:font5x7_row=5'b01000;5:font5x7_row=5'b10000;default:font5x7_row=5'b11111; endcase
                "3": case (r) 0:font5x7_row=5'b11110;1:font5x7_row=5'b00001;2:font5x7_row=5'b00001;3:font5x7_row=5'b01110;4:font5x7_row=5'b00001;5:font5x7_row=5'b00001;default:font5x7_row=5'b11110; endcase
                "4": case (r) 0:font5x7_row=5'b00010;1:font5x7_row=5'b00110;2:font5x7_row=5'b01010;3:font5x7_row=5'b10010;4:font5x7_row=5'b11111;5:font5x7_row=5'b00010;default:font5x7_row=5'b00010; endcase
                "5": case (r) 0:font5x7_row=5'b11111;1:font5x7_row=5'b10000;2:font5x7_row=5'b11110;3:font5x7_row=5'b00001;4:font5x7_row=5'b00001;5:font5x7_row=5'b10001;default:font5x7_row=5'b01110; endcase
                "6": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10000;2:font5x7_row=5'b11110;3:font5x7_row=5'b10001;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b01110; endcase
                "7": case (r) 0:font5x7_row=5'b11111;1:font5x7_row=5'b00001;2:font5x7_row=5'b00010;3:font5x7_row=5'b00100;4:font5x7_row=5'b01000;5:font5x7_row=5'b01000;default:font5x7_row=5'b01000; endcase
                "8": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b01110;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b01110; endcase
                "9": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b01111;4:font5x7_row=5'b00001;5:font5x7_row=5'b00001;default:font5x7_row=5'b01110; endcase
                "A": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b11111;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b10001; endcase
                "B": case (r) 0:font5x7_row=5'b11110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b11110;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b11110; endcase
                "C": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10000;3:font5x7_row=5'b10000;4:font5x7_row=5'b10000;5:font5x7_row=5'b10001;default:font5x7_row=5'b01110; endcase
                "D": case (r) 0:font5x7_row=5'b11110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b10001;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b11110; endcase
                "E": case (r) 0:font5x7_row=5'b11111;1:font5x7_row=5'b10000;2:font5x7_row=5'b10000;3:font5x7_row=5'b11110;4:font5x7_row=5'b10000;5:font5x7_row=5'b10000;default:font5x7_row=5'b11111; endcase
                "F": case (r) 0:font5x7_row=5'b11111;1:font5x7_row=5'b10000;2:font5x7_row=5'b10000;3:font5x7_row=5'b11110;4:font5x7_row=5'b10000;5:font5x7_row=5'b10000;default:font5x7_row=5'b10000; endcase
                "G": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10000;3:font5x7_row=5'b10111;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b01110; endcase
                "H": case (r) 0:font5x7_row=5'b10001;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b11111;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b10001; endcase
                "I": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b00100;2:font5x7_row=5'b00100;3:font5x7_row=5'b00100;4:font5x7_row=5'b00100;5:font5x7_row=5'b00100;default:font5x7_row=5'b01110; endcase
                "K": case (r) 0:font5x7_row=5'b10001;1:font5x7_row=5'b10010;2:font5x7_row=5'b10100;3:font5x7_row=5'b11000;4:font5x7_row=5'b10100;5:font5x7_row=5'b10010;default:font5x7_row=5'b10001; endcase
                "L": case (r) 0:font5x7_row=5'b10000;1:font5x7_row=5'b10000;2:font5x7_row=5'b10000;3:font5x7_row=5'b10000;4:font5x7_row=5'b10000;5:font5x7_row=5'b10000;default:font5x7_row=5'b11111; endcase
                "M": case (r) 0:font5x7_row=5'b10001;1:font5x7_row=5'b11011;2:font5x7_row=5'b10101;3:font5x7_row=5'b10001;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b10001; endcase
                "N": case (r) 0:font5x7_row=5'b10001;1:font5x7_row=5'b11001;2:font5x7_row=5'b10101;3:font5x7_row=5'b10011;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b10001; endcase
                "O": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b10001;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b01110; endcase
                "P": case (r) 0:font5x7_row=5'b11110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b11110;4:font5x7_row=5'b10000;5:font5x7_row=5'b10000;default:font5x7_row=5'b10000; endcase
                "Q": case (r) 0:font5x7_row=5'b01110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b10001;4:font5x7_row=5'b10101;5:font5x7_row=5'b10010;default:font5x7_row=5'b01101; endcase
                "R": case (r) 0:font5x7_row=5'b11110;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b11110;4:font5x7_row=5'b10100;5:font5x7_row=5'b10010;default:font5x7_row=5'b10001; endcase
                "S": case (r) 0:font5x7_row=5'b01111;1:font5x7_row=5'b10000;2:font5x7_row=5'b10000;3:font5x7_row=5'b01110;4:font5x7_row=5'b00001;5:font5x7_row=5'b00001;default:font5x7_row=5'b11110; endcase
                "T": case (r) 0:font5x7_row=5'b11111;1:font5x7_row=5'b00100;2:font5x7_row=5'b00100;3:font5x7_row=5'b00100;4:font5x7_row=5'b00100;5:font5x7_row=5'b00100;default:font5x7_row=5'b00100; endcase
                "U": case (r) 0:font5x7_row=5'b10001;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b10001;4:font5x7_row=5'b10001;5:font5x7_row=5'b10001;default:font5x7_row=5'b01110; endcase
                "W": case (r) 0:font5x7_row=5'b10001;1:font5x7_row=5'b10001;2:font5x7_row=5'b10001;3:font5x7_row=5'b10101;4:font5x7_row=5'b10101;5:font5x7_row=5'b11011;default:font5x7_row=5'b10001; endcase
                "X": case (r) 0:font5x7_row=5'b10001;1:font5x7_row=5'b10001;2:font5x7_row=5'b01010;3:font5x7_row=5'b00100;4:font5x7_row=5'b01010;5:font5x7_row=5'b10001;default:font5x7_row=5'b10001; endcase
                "Y": case (r) 0:font5x7_row=5'b10001;1:font5x7_row=5'b10001;2:font5x7_row=5'b01010;3:font5x7_row=5'b00100;4:font5x7_row=5'b00100;5:font5x7_row=5'b00100;default:font5x7_row=5'b00100; endcase
                "Z": case (r) 0:font5x7_row=5'b11111;1:font5x7_row=5'b00001;2:font5x7_row=5'b00010;3:font5x7_row=5'b00100;4:font5x7_row=5'b01000;5:font5x7_row=5'b10000;default:font5x7_row=5'b11111; endcase
                ":": case (r) 1,5:font5x7_row=5'b00100; default:font5x7_row=5'b00000; endcase
                "-": case (r) 3:font5x7_row=5'b11111; default:font5x7_row=5'b00000; endcase
                default: font5x7_row = 5'b00000;
            endcase
        end
    endfunction

    // 仪表盘字符内容映射
    reg [7:0]  osd_ch;
    reg [23:0] osd_fg;
    always @(*) begin
        osd_ch = " ";
        osd_fg = 24'hE0F0FF;
        case (ch_row)
            6'd0: begin
                osd_fg = 24'h00E5FF;
                case (ch_col)
                    0:osd_ch="O"; 1:osd_ch="M"; 2:osd_ch="N"; 3:osd_ch="I"; 4:osd_ch="-";
                    5:osd_ch="P"; 6:osd_ch="G"; 7:osd_ch="2"; 8:osd_ch="0"; 9:osd_ch="0";
                    11:osd_ch="3"; 12:osd_ch="D"; default: osd_ch=" ";
                endcase
            end
            6'd1: begin
                osd_fg = in_sync_locked ? 24'h40FF80 : 24'hFF4040;
                case (ch_col)
                    0:osd_ch="F"; 1:osd_ch="P"; 2:osd_ch="S"; 3:osd_ch=":";
                    4:osd_ch=8'h30+{4'd0,fps_d1}; 5:osd_ch=8'h30+{4'd0,fps_d0};
                    7:osd_ch="S"; 8:osd_ch="Y"; 9:osd_ch="N"; 10:osd_ch="C"; 11:osd_ch=":";
                    12:osd_ch=8'h30+{4'd0,sync_d0}; 13:osd_ch="L";
                    default: osd_ch=" ";
                endcase
            end
            6'd2: begin
                osd_fg = 24'hFFFFFF;
                case (ch_col)
                    0:osd_ch="5"; 1:osd_ch="P"; 2:osd_ch="-"; 3:osd_ch="B"; 4:osd_ch="I";
                    5:osd_ch="D"; 6:osd_ch="I"; 7:osd_ch="R"; 9:osd_ch="1"; 10:osd_ch="2";
                    11:osd_ch="8"; 12:osd_ch="D"; default: osd_ch=" ";
                endcase
            end
            6'd3: begin
                osd_fg = (in_global_alert == 2'd2) ? 24'hFF3040 :
                         (in_global_alert == 2'd1) ? 24'hFFD020 : 24'h20F070;
                case (ch_col)
                    0:osd_ch="A"; 1:osd_ch="L"; 2:osd_ch="E"; 3:osd_ch="R"; 4:osd_ch="T"; 5:osd_ch=":";
                    7: osd_ch = (in_global_alert==2)? "D" : (in_global_alert==1)? "W" : "S";
                    8: osd_ch = (in_global_alert==2)? "A" : (in_global_alert==1)? "A" : "A";
                    9: osd_ch = (in_global_alert==2)? "N" : (in_global_alert==1)? "R" : "F";
                    10:osd_ch = (in_global_alert==2)? "G" : (in_global_alert==1)? "N" : "E";
                    11:osd_ch = (in_global_alert==2)? "E" : " ";
                    12:osd_ch = (in_global_alert==2)? "R" : " ";
                    default: osd_ch=" ";
                endcase
            end
            6'd4: begin
                osd_fg = 24'hFFE060;
                case (ch_col)
                    0:osd_ch="Z"; 1:osd_ch="0"; 2:osd_ch=":";
                    4:osd_ch=8'h30+{4'd0,z_d3}; 5:osd_ch=8'h30+{4'd0,z_d2};
                    6:osd_ch=8'h30+{4'd0,z_d1}; 7:osd_ch=8'h30+{4'd0,z_d0};
                    9:osd_ch="M"; 10:osd_ch="M"; default: osd_ch=" ";
                endcase
            end
            default: osd_ch = " ";
        endcase
    end

    wire [4:0] glyph_bits = (ch_py < 4'd7) ? font5x7_row(osd_ch, ch_py[2:0]) : 5'b00000;
    wire       osd_pix_on = (ch_px < 3'd5) && (ch_py < 4'd7) && glyph_bits[3'd4 - ch_px];

    // Q3 底部 5 扇区迷你雷达方块 (qy 在 HALF_H-28 .. HALF_H-10)
    wire in_q3_radar = (qy >= HALF_H[11:0] - 12'd28) && (qy <= HALF_H[11:0] - 12'd10) &&
                       (qx >= 12'd8) && (qx < HALF_W[11:0] - 12'd8);

    reg [23:0] final_rgb;
    always @(*) begin
        if (on_divider) begin
            final_rgb = 24'h00D8FF; // 赛博青色四分屏十字边框
        end else if (!is_bot && !is_right) begin
            // Q0: 左图 + 战术四角支架 3D 目标框
            if (on_crosshair)       final_rgb = 24'hFF3060;
            else if (on_bbox0)      final_rgb = 24'h00FF88;
            else if (on_bbox_other) final_rgb = 24'h00D8FF;
            else                    final_rgb = {s1_lgray, s1_lgray, s1_lgray};
        end else if (!is_bot && is_right) begin
            // Q1: 右图 + 5 扇区雷达状态顶栏与分区虚线
            if (qy < 12'd10)
                final_rgb = al_color_q1;
            else if (q1_sec_line && qy[1])
                final_rgb = 24'h00A8CC;
            else
                final_rgb = {s1_rgray, s1_rgray, s1_rgray};
        end else if (is_bot && !is_right) begin
            // Q2: 256 色 Google Turbo 深度图 + 右侧实时深度色标尺
            if (q2_cb_border)
                final_rgb = 24'h183048;
            else
                final_rgb = turbo_rgb;
        end else begin
            // Q3: 硬件点阵遥测仪表盘 + 5 扇区雷达灯块
            if (osd_pix_on)
                final_rgb = osd_fg;
            else if (in_q3_radar && !q1_sec_line)
                final_rgb = al_color_q1;
            else
                final_rgb = 24'h0B1220;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            out_de     <= 1'b0;
            out_rgb888 <= 24'h000000;
        end else begin
            out_de     <= s1_de;
            out_rgb888 <= s1_de ? final_rgb : 24'h000000;
        end
    end
endmodule
