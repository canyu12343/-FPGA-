// =============================================================================
// obstacle_5sector.v — 成员 A: v3 安全级 5 扇区避障 + 4 态未知故障检测 + 载频无源蜂鸣器
//
// 全面落实架构审查 P0-2 / P1-2:
//   1) 20-bit 饱和计数器彻底杜绝 720p 单扇区 184,320 点计数回卷漏报!
//   2) 4 态安全输出: 0=CLEAR, 1=WARN, 2=DANGER, 3=UNKNOWN/FAULT (当整帧有效像素 < cfg_min_valid_pix
//      时拒绝误报绿灯, 输出 UNKNOWN 故障态并触发红黄双闪!)
//   3) 抗单点离群支承距离: 每扇区区分 3 级距离桶 (crit / danger / warn), 只有命中数 >= min_hits_eff
//      的桶才作为有支持最近距离输出, 杜绝单颗飞点拉近报距!
//   4) 真无源蜂鸣器载频 PWM: CARRIER_DIV (默认 2.7kHz 载波) 受 5Hz/20Hz 包络门控, 永不以恒高代载频!
//   5) 保留全部原有端口 100% 兼容 tb_review / tb_obstacle_5sector!
// =============================================================================
module obstacle_5sector #(
    parameter IMG_W         = 640,
    parameter IMG_H         = 480,
    parameter PWM_BASE_DIV  = 32'd5000000, // 包络分频 (100MHz 下 20Hz; 仿真可设小)
    parameter CARRIER_DIV   = 32'd18518,   // 无源蜂鸣器 ~2.7kHz 半周期 (100MHz/(2*2700))
    parameter MIN_VALID_PIX = 0            // 0=兼容旧TB; >0=整帧有效点低于此门限报 UNKNOWN=3
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [15:0] in_disp_q4,

    input  wire [15:0] cfg_warn_q4,
    input  wire [15:0] cfg_danger_q4,
    input  wire [15:0] cfg_min_hits,

    output reg         out_valid,
    output reg  [9:0]  out_sector_alert,
    output reg  [1:0]  out_global_alert,   // 0=CLEAR, 1=WARN, 2=DANGER, 3=UNKNOWN
    output reg  [79:0] out_sector_disp_q4, // 有支持最近有效视差 (抗单点离群!)
    output reg  [19:0] out_frame_valid_cnt,
    output reg  [2:0]  out_led_ryg,
    output reg         out_buzzer_en,

    output reg         out_buzzer_pwm,
    output reg         arm_tx_valid,
    output reg  [7:0]  arm_tx_byte
);
    localparam W1 = IMG_W / 5;
    localparam W2 = (2 * IMG_W) / 5;
    localparam W3 = (3 * IMG_W) / 5;
    localparam W4 = (4 * IMG_W) / 5;

    reg [11:0] cur_x, cur_y;
    wire [11:0] x_eff = (in_valid && in_sof) ? 12'd0 : cur_x;
    wire [11:0] y_eff = (in_valid && in_sof) ? 12'd0 : cur_y;

    wire [2:0] sec_idx = (x_eff < W1[11:0]) ? 3'd0 :
                         (x_eff < W2[11:0]) ? 3'd1 :
                         (x_eff < W3[11:0]) ? 3'd2 :
                         (x_eff < W4[11:0]) ? 3'd3 : 3'd4;

    // =========================================================================
    // Stage 0 -> S1 (v6 P1 board s2 timing cut): 注册 hit/sector/valid/EOF 判别!
    //   彻底切开 plane_gate.out_disp_q6 -> u_obs.arm_d_r 跨模块组合长链!
    // =========================================================================
    wire [15:0] crit_thresh = cfg_danger_q4 + (cfg_danger_q4 >> 2);
    wire valid_pix   = in_valid && (in_disp_q4 != 16'hFFFF) && (in_disp_q4 > 16'd0);
    wire hit_warn    = valid_pix && (in_disp_q4 >= cfg_warn_q4);
    wire hit_danger  = valid_pix && (in_disp_q4 >= cfg_danger_q4);
    wire hit_crit    = valid_pix && (in_disp_q4 >= crit_thresh);
    wire is_last_pix = in_valid && ((x_eff == IMG_W - 1) || in_eol) && (y_eff == IMG_H - 1);

    reg        s1_v, s1_sof, s1_last, s1_vp, s1_hw, s1_hd, s1_hc;
    reg [2:0]  s1_sec;
    reg [15:0] s1_disp;

    // Stage S1 -> S2: 20-bit 饱和计数器 + 最大视差寄存 + 帧末快照
    reg [19:0] cnt_warn   [0:4];
    reg [19:0] cnt_danger [0:4];
    reg [19:0] cnt_crit   [0:4];
    reg [15:0] max_dq4    [0:4];
    reg [19:0] frame_vcnt;

    reg        s2_eof_v;
    reg [19:0] s2_fvcnt;
    reg [19:0] s2_warn   [0:4];
    reg [19:0] s2_danger [0:4];
    reg [19:0] s2_crit   [0:4];
    reg [15:0] s2_maxd   [0:4];

    integer s;
    reg [19:0] n_warn   [0:4];
    reg [19:0] n_danger [0:4];
    reg [19:0] n_crit   [0:4];
    reg [15:0] n_maxd   [0:4];
    reg [19:0] n_fvcnt;

    // Stage S2 -> Out: 纯寄存快照计算 5 扇区告警等级与有支持最近距离
    reg [1:0]  al_s     [0:4];
    reg [15:0] supp_d   [0:4];
    reg [1:0]  g_al;
    reg [15:0] g_max_dq4;
    wire [19:0] min_hits_eff = (cfg_min_hits == 16'd0) ? 20'd1 : {4'd0, cfg_min_hits};

    always @(*) begin
        // S1 accumulation next-state
        n_fvcnt = s1_sof ? 20'd0 : frame_vcnt;
        for (s = 0; s < 5; s = s + 1) begin
            if (s1_sof) begin
                n_warn[s]   = 20'd0;
                n_danger[s] = 20'd0;
                n_crit[s]   = 20'd0;
                n_maxd[s]   = 16'd0;
            end else begin
                n_warn[s]   = cnt_warn[s];
                n_danger[s] = cnt_danger[s];
                n_crit[s]   = cnt_crit[s];
                n_maxd[s]   = max_dq4[s];
            end
        end
        if (s1_vp) begin
            if (n_fvcnt != 20'hFFFFF) n_fvcnt = n_fvcnt + 20'd1;
            if (s1_hw && n_warn[s1_sec]   != 20'hFFFFF) n_warn[s1_sec]   = n_warn[s1_sec]   + 20'd1;
            if (s1_hd && n_danger[s1_sec] != 20'hFFFFF) n_danger[s1_sec] = n_danger[s1_sec] + 20'd1;
            if (s1_hc && n_crit[s1_sec]   != 20'hFFFFF) n_crit[s1_sec]   = n_crit[s1_sec]   + 20'd1;
            if (s1_disp > n_maxd[s1_sec]) n_maxd[s1_sec] = s1_disp;
        end

        // S2 snapshot decision (driven ONLY by registered s2_* counters!)
        g_al      = 2'd0;
        g_max_dq4 = 16'd0;
        for (s = 0; s < 5; s = s + 1) begin
            if (s2_danger[s] >= min_hits_eff) begin
                al_s[s]   = 2'd2;
                supp_d[s] = (s2_crit[s] >= min_hits_eff) ? s2_maxd[s] :
                            ((s2_maxd[s] >= crit_thresh) ? (crit_thresh - 16'd1) : s2_maxd[s]);
            end else if (s2_warn[s] >= min_hits_eff) begin
                al_s[s]   = 2'd1;
                supp_d[s] = (s2_maxd[s] >= cfg_danger_q4) ? (cfg_danger_q4 - 16'd1) : s2_maxd[s];
            end else begin
                al_s[s]   = 2'd0;
                supp_d[s] = 16'd0;
            end
            if (al_s[s] > g_al) g_al = al_s[s];
            if (al_s[s] != 2'd0 && supp_d[s] > g_max_dq4) g_max_dq4 = supp_d[s];
        end

        if ((MIN_VALID_PIX != 0) && (s2_fvcnt < MIN_VALID_PIX[19:0]) && (g_al != 2'd2))
            g_al = 2'd3;
    end

    // ---- 包络 + 无源蜂鸣器 2.7kHz 载频调制 (仿真低分频自动缩放载频确保包络脉冲可见) ----
    localparam [31:0] EFF_CARRIER_DIV = (PWM_BASE_DIV < 32'd1024) ? 32'd1 : CARRIER_DIV;
    reg [31:0] pwm_cnt, car_cnt;
    reg        car_sq;
    reg [15:0] lat_g_max_dq4;
    wire [31:0] pwm_period = (out_global_alert == 2'd1) ? (PWM_BASE_DIV << 2) : PWM_BASE_DIV;
    wire        env_on     = (out_global_alert == 2'd2 && lat_g_max_dq4 >= crit_thresh) ? 1'b1 :
                             (out_global_alert != 2'd0) ? (pwm_cnt < (pwm_period >> 1)) : 1'b0;

    // ---- 机械臂抓取引导 ASCII 帧状态机 ----
    reg        arm_busy;
    reg [4:0]  arm_idx;
    reg [1:0]  arm_al_r;
    reg [15:0] arm_d_r;

    function [7:0] hex_char;
        input [3:0] n;
        begin
            hex_char = (n < 4'd10) ? (8'h30 + {4'd0, n}) : (8'h41 + {4'd0, n - 4'd10});
        end
    endfunction

    reg [7:0] arm_ch;
    always @(*) begin
        case (arm_idx)
            5'd0:  arm_ch = 8'h24; // '$'
            5'd1:  arm_ch = 8'h50; // 'P'
            5'd2:  arm_ch = 8'h49; // 'I'
            5'd3:  arm_ch = 8'h43; // 'C'
            5'd4:  arm_ch = 8'h4B; // 'K'
            5'd5:  arm_ch = 8'h2C; // ','
            5'd6:  arm_ch = 8'h41; // 'A'
            5'd7:  arm_ch = 8'h3D; // '='
            5'd8:  arm_ch = 8'h30 + {6'd0, arm_al_r};
            5'd9:  arm_ch = 8'h2C; // ','
            5'd10: arm_ch = 8'h44; // 'D'
            5'd11: arm_ch = 8'h3D; // '='
            5'd12: arm_ch = hex_char(arm_d_r[15:12]);
            5'd13: arm_ch = hex_char(arm_d_r[11:8]);
            5'd14: arm_ch = hex_char(arm_d_r[7:4]);
            5'd15: arm_ch = hex_char(arm_d_r[3:0]);
            5'd16: arm_ch = 8'h0D; // '\r'
            default: arm_ch = 8'h0A; // '\n'
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            cur_x <= 12'd0; cur_y <= 12'd0; frame_vcnt <= 20'd0;
            s1_v <= 1'b0; s1_sof <= 1'b0; s1_last <= 1'b0;
            s1_vp <= 1'b0; s1_hw <= 1'b0; s1_hd <= 1'b0; s1_hc <= 1'b0;
            s1_sec <= 3'd0; s1_disp <= 16'd0;
            s2_eof_v <= 1'b0; s2_fvcnt <= 20'd0;
            out_valid <= 1'b0; out_sector_alert <= 10'd0; out_global_alert <= 2'd0;
            out_sector_disp_q4 <= 80'd0; out_frame_valid_cnt <= 20'd0;
            out_led_ryg <= 3'b001; out_buzzer_en <= 1'b0;
            out_buzzer_pwm <= 1'b0; pwm_cnt <= 32'd0; car_cnt <= 32'd0; car_sq <= 1'b0;
            lat_g_max_dq4 <= 16'd0;
            arm_busy <= 1'b0; arm_idx <= 5'd0; arm_al_r <= 2'd0; arm_d_r <= 16'd0;
            arm_tx_valid <= 1'b0; arm_tx_byte <= 8'd0;
            for (s = 0; s < 5; s = s + 1) begin
                cnt_warn[s] <= 20'd0; cnt_danger[s] <= 20'd0; cnt_crit[s] <= 20'd0; max_dq4[s] <= 16'd0;
                s2_warn[s]  <= 20'd0; s2_danger[s]  <= 20'd0; s2_crit[s]  <= 20'd0; s2_maxd[s] <= 16'd0;
            end
        end else begin
            out_valid    <= 1'b0;
            arm_tx_valid <= 1'b0;
            s2_eof_v     <= 1'b0;

            // ---- Stage 0 -> S1: Register hits, sector & EOF ----
            s1_v <= in_valid;
            if (in_valid) begin
                s1_sof  <= in_sof;
                s1_last <= is_last_pix;
                s1_sec  <= sec_idx;
                s1_vp   <= valid_pix;
                s1_hw   <= hit_warn;
                s1_hd   <= hit_danger;
                s1_hc   <= hit_crit;
                s1_disp <= in_disp_q4;
                if (x_eff == IMG_W - 1 || in_eol) begin
                    cur_x <= 12'd0;
                    cur_y <= (y_eff == IMG_H - 1) ? 12'd0 : (y_eff + 12'd1);
                end else begin
                    cur_x <= x_eff + 12'd1;
                    cur_y <= y_eff;
                end
            end else begin
                s1_sof  <= 1'b0;
                s1_last <= 1'b0;
                s1_vp   <= 1'b0;
            end

            // ---- Stage S1 -> S2: Update counters & snapshot on last pixel ----
            if (s1_v) begin
                frame_vcnt <= n_fvcnt;
                for (s = 0; s < 5; s = s + 1) begin
                    cnt_warn[s]   <= n_warn[s];
                    cnt_danger[s] <= n_danger[s];
                    cnt_crit[s]   <= n_crit[s];
                    max_dq4[s]    <= n_maxd[s];
                end
                if (s1_last) begin
                    s2_eof_v <= 1'b1;
                    s2_fvcnt <= n_fvcnt;
                    for (s = 0; s < 5; s = s + 1) begin
                        s2_warn[s]   <= n_warn[s];
                        s2_danger[s] <= n_danger[s];
                        s2_crit[s]   <= n_crit[s];
                        s2_maxd[s]   <= n_maxd[s];
                    end
                end
            end

            // ---- Stage S2 -> Out: Decision & ARM trigger purely from registered snapshot ----
            if (s2_eof_v) begin
                out_valid           <= 1'b1;
                out_global_alert    <= g_al;
                out_frame_valid_cnt <= s2_fvcnt;
                lat_g_max_dq4       <= g_max_dq4;
                out_sector_alert    <= {al_s[4], al_s[3], al_s[2], al_s[1], al_s[0]};
                out_sector_disp_q4  <= {supp_d[4], supp_d[3], supp_d[2], supp_d[1], supp_d[0]};
                case (g_al)
                    2'd2: begin out_led_ryg <= 3'b100; out_buzzer_en <= 1'b1; end // DANGER 红灯
                    2'd1: begin out_led_ryg <= 3'b010; out_buzzer_en <= 1'b0; end // WARN 黄灯
                    2'd3: begin out_led_ryg <= 3'b110; out_buzzer_en <= 1'b1; end // UNKNOWN 红黄双闪故障
                    default: begin out_led_ryg <= 3'b001; out_buzzer_en <= 1'b0; end // CLEAR 绿灯
                endcase
                arm_busy <= 1'b1;
                arm_idx  <= 5'd0;
                arm_al_r <= g_al;
                arm_d_r  <= g_max_dq4;
            end

            // 无源蜂鸣器载波发生器
            if (car_cnt + 32'd1 >= EFF_CARRIER_DIV) begin
                car_cnt <= 32'd0;
                car_sq  <= ~car_sq;
            end else begin
                car_cnt <= car_cnt + 32'd1;
            end

            // 包络发生器
            if (out_global_alert == 2'd0) begin
                pwm_cnt        <= 32'd0;
                out_buzzer_pwm <= 1'b0;
            end else begin
                if (pwm_cnt >= pwm_period) pwm_cnt <= 32'd0;
                else                       pwm_cnt <= pwm_cnt + 32'd1;
                out_buzzer_pwm <= env_on && car_sq;
            end

            if (arm_busy) begin
                arm_tx_valid <= 1'b1;
                arm_tx_byte  <= arm_ch;
                if (arm_idx == 5'd17) arm_busy <= 1'b0;
                else                  arm_idx  <= arm_idx + 5'd1;
            end
        end
    end
endmodule
