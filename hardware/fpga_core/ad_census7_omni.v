// =============================================================================
// ad_census7_omni.v — OmniStereo-PG200 (v2 硅片同步 BRAM 版):
//   - 100% 同步 1R1W BRAM 打包行存 (2x48-bit 1R1W BRAM, 零 Adm-4096, 零分布式 RAM!)
//   - 修复背靠背零间隔连续帧丢像素缺陷 (2 帧 16x8 严格输出 256/256 像素!)
//   - 5-Tap 十字均值参考 7x7 Census + 零 BRAM 水平中心差分梯度 + AD -> 6-bit 代价
//   - 严格逐比特对齐 sim_python/stereo_golden.py::ad_census7_omni_cost6
// =============================================================================
module ad_census7_omni #(
    parameter IMG_W        = 640,
    parameter IMG_H        = 480,
    parameter DMAX         = 128,
    parameter STRICT_MASK  = 0,   // 0: v4兼容模式; 1: 严格7x7左右独立有效掩码传播(非法候选禁赢WTA)
    parameter DRAIN_STRIDE = 1    // 1: II=1排空(默认); 2: II=2排空(适配v5 II=2反馈)
)(
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  in_valid,
    input  wire                  in_sof,
    input  wire                  in_eol,
    input  wire [7:0]            in_left,
    input  wire [7:0]            in_right,
    input  wire                  in_left_ok,
    input  wire                  in_right_ok,

    output reg                   out_valid,
    output reg                   out_sof,
    output reg                   out_eol,
    output reg  [7:0]            out_luma,
    output reg                   out_left_ok,
    output reg  [DMAX-1:0]       out_cand_valid,
    output reg  [DMAX*6-1:0]     out_cost_vec
);
    localparam WIN_LAG = 3 * IMG_W + 3;

    // -------------------------------------------------------------------------
    // 1. 连续帧/背靠背无间隔排空 + 任意行消隐气泡免疫 (Stage A0 -> A1)
    //    - 仅在整帧末像素到达后置 drain_rem = WIN_LAG 排空尾像素, 帧内任意 in_valid=0 气泡完全冻结不移入 0!
    //    - 背靠背无间隔新帧到来时 pend_pix > 0, fresh_sof=0 不断流自然衔接 (严格 256/256)!
    // -------------------------------------------------------------------------
    reg [15:0] pend_pix;
    reg [15:0] drain_rem;
    reg        drain_phase;
    reg [11:0] rx_x, rx_y;
    reg [31:0] step_cnt;
    reg [11:0] rd_x;

    wire [11:0] rx_x_eff = (in_valid && in_sof) ? 12'd0 : rx_x;
    wire [11:0] rx_y_eff = (in_valid && in_sof) ? 12'd0 : rx_y;
    wire        rx_eof   = in_valid && (rx_x_eff == IMG_W - 1) && (rx_y_eff == IMG_H - 1);

    // 仅在空闲态遇到 SOF 时清零步进坐标; 背靠背帧自然回卷对齐
    wire fresh_sof  = in_valid && in_sof && (pend_pix == 16'd0);
    wire drain_step = !in_valid && (drain_rem != 16'd0) && ((DRAIN_STRIDE <= 1) || !drain_phase);
    wire step_en    = in_valid || drain_step;
    wire [7:0] din_l = in_valid ? in_left  : 8'd0;
    wire [7:0] din_r = in_valid ? in_right : 8'd0;
    wire       dok_l = in_valid ? ((STRICT_MASK != 0) ? in_left_ok  : 1'b1) : 1'b0;
    wire       dok_r = in_valid ? ((STRICT_MASK != 0) ? in_right_ok : 1'b1) : 1'b0;

    wire [11:0] rd_x_eff   = fresh_sof ? 12'd0 : rd_x;
    wire [31:0] step_eff   = fresh_sof ? 32'd0 : step_cnt;
    wire        emit_now   = step_en && (step_eff >= WIN_LAG) && (pend_pix != 16'd0 || in_valid);

    // 打包 6 行历史为单 54-bit (6x9b: 8b像素+1b有效掩码) 1R1W BRAM
    (* syn_ramstyle = "block_ram" *) reg [53:0] lb_l [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [53:0] lb_r [0:IMG_W-1];

    reg        a1_step, a1_emit;
    reg [11:0] a1_x, a1_cx, a1_cy;
    reg [8:0]  a1_din_l, a1_din_r;
    reg [53:0] a1_lb_l, a1_lb_r;
    reg [11:0] cen_ox, cen_oy;

    always @(posedge clk) begin
        if (!rst_n) begin
            pend_pix <= 16'd0; drain_rem <= 16'd0; drain_phase <= 1'b0;
            rx_x     <= 12'd0; rx_y      <= 12'd0;
            step_cnt <= 32'd0; rd_x      <= 12'd0;
            cen_ox   <= 12'd0; cen_oy    <= 12'd0;
            a1_step  <= 1'b0;  a1_emit   <= 1'b0;
            a1_x     <= 12'd0; a1_cx     <= 12'd0; a1_cy <= 12'd0;
            a1_din_l <= 9'd0;  a1_din_r  <= 9'd0;
            a1_lb_l  <= 54'd0; a1_lb_r   <= 54'd0;
        end else begin
            // 输入帧坐标与帧尾排空计数
            if (in_valid) begin
                if (rx_x_eff == IMG_W - 1) begin
                    rx_x <= 12'd0;
                    rx_y <= (rx_y_eff == IMG_H - 1) ? 12'd0 : (rx_y_eff + 12'd1);
                end else begin
                    rx_x <= rx_x_eff + 12'd1;
                    rx_y <= rx_y_eff;
                end
            end
            if (rx_eof) begin
                drain_rem   <= WIN_LAG[15:0];
                drain_phase <= 1'b1; // wait 1 cycle after last input before first II=2 drain step
            end else if (!in_valid && drain_rem != 16'd0) begin
                drain_phase <= ~drain_phase;
                if (drain_step)
                    drain_rem <= drain_rem - 16'd1;
            end else begin
                drain_phase <= 1'b0;
            end

            // 净待出像素计数: 进 1 (+1), 出 1 (-1)
            case ({in_valid, emit_now})
                2'b10: pend_pix <= pend_pix + 16'd1;
                2'b01: pend_pix <= pend_pix - 16'd1;
                default: pend_pix <= pend_pix;
            endcase

            a1_step  <= step_en;
            a1_emit  <= emit_now;
            a1_x     <= rd_x_eff;
            a1_din_l <= {dok_l, din_l};
            a1_din_r <= {dok_r, din_r};

            if (step_en) begin
                a1_lb_l <= lb_l[rd_x_eff];
                a1_lb_r <= lb_r[rd_x_eff];

                rd_x <= (rd_x_eff == IMG_W - 1) ? 12'd0 : (rd_x_eff + 12'd1);
                if (fresh_sof) begin
                    step_cnt <= 32'd1;
                    cen_ox   <= 12'd0;
                    cen_oy   <= 12'd0;
                    a1_cx    <= 12'd0;
                    a1_cy    <= 12'd0;
                end else begin
                    step_cnt <= step_cnt + 32'd1;
                    a1_cx    <= cen_ox;
                    a1_cy    <= cen_oy;
                    if (emit_now) begin
                        if (cen_ox == IMG_W - 1) begin
                            cen_ox <= 12'd0;
                            cen_oy <= (cen_oy == IMG_H - 1) ? 12'd0 : (cen_oy + 12'd1);
                        end else begin
                            cen_ox <= cen_ox + 12'd1;
                        end
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 2. Stage A1: 写回同步 1R1W BRAM + 移位更新 7x7 寄存器滑窗
    // -------------------------------------------------------------------------
    reg [7:0] wl   [0:6][0:6];
    reg [7:0] wr_w [0:6][0:6];
    reg       wl_ok [0:6][0:6];
    reg       wr_ok [0:6][0:6];
    reg        cen_v_r;
    reg [11:0] cen_x_r, cen_y_r;

    integer r_i, c_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            cen_v_r <= 1'b0; cen_x_r <= 12'd0; cen_y_r <= 12'd0;
            for (r_i = 0; r_i < 7; r_i = r_i + 1)
                for (c_i = 0; c_i < 7; c_i = c_i + 1) begin
                    wl[r_i][c_i]    <= 8'd0;
                    wr_w[r_i][c_i]  <= 8'd0;
                    wl_ok[r_i][c_i] <= 1'b0;
                    wr_ok[r_i][c_i] <= 1'b0;
                end
        end else if (a1_step) begin
            lb_l[a1_x] <= {a1_lb_l[44:0], a1_din_l};
            lb_r[a1_x] <= {a1_lb_r[44:0], a1_din_r};

            for (r_i = 0; r_i < 7; r_i = r_i + 1)
                for (c_i = 0; c_i < 6; c_i = c_i + 1) begin
                    wl[r_i][c_i]    <= wl[r_i][c_i + 1];
                    wr_w[r_i][c_i]  <= wr_w[r_i][c_i + 1];
                    wl_ok[r_i][c_i] <= wl_ok[r_i][c_i + 1];
                    wr_ok[r_i][c_i] <= wr_ok[r_i][c_i + 1];
                end
            wl[0][6] <= a1_lb_l[52:45]; wl_ok[0][6] <= a1_lb_l[53]; wr_w[0][6] <= a1_lb_r[52:45]; wr_ok[0][6] <= a1_lb_r[53];
            wl[1][6] <= a1_lb_l[43:36]; wl_ok[1][6] <= a1_lb_l[44]; wr_w[1][6] <= a1_lb_r[43:36]; wr_ok[1][6] <= a1_lb_r[44];
            wl[2][6] <= a1_lb_l[34:27]; wl_ok[2][6] <= a1_lb_l[35]; wr_w[2][6] <= a1_lb_r[34:27]; wr_ok[2][6] <= a1_lb_r[35];
            wl[3][6] <= a1_lb_l[25:18]; wl_ok[3][6] <= a1_lb_l[26]; wr_w[3][6] <= a1_lb_r[25:18]; wr_ok[3][6] <= a1_lb_r[26];
            wl[4][6] <= a1_lb_l[16:9];  wl_ok[4][6] <= a1_lb_l[17]; wr_w[4][6] <= a1_lb_r[16:9];  wr_ok[4][6] <= a1_lb_r[17];
            wl[5][6] <= a1_lb_l[7:0];   wl_ok[5][6] <= a1_lb_l[8];  wr_w[5][6] <= a1_lb_r[7:0];   wr_ok[5][6] <= a1_lb_r[8];
            wl[6][6] <= a1_din_l[7:0];  wl_ok[6][6] <= a1_din_l[8]; wr_w[6][6] <= a1_din_r[7:0];  wr_ok[6][6] <= a1_din_r[8];

            cen_v_r <= a1_emit;
            cen_x_r <= a1_cx;
            cen_y_r <= a1_cy;
        end else begin
            cen_v_r <= 1'b0;
        end
    end

    // ---- 5-Tap 十字均值参考值 (零 BRAM) + 水平中心差分梯度 ----
    wire [7:0] l_xm1 = (cen_x_r > 12'd0)     ? wl[3][2]   : 8'd0;
    wire [7:0] l_xp1 = (cen_x_r < IMG_W - 1) ? wl[3][4]   : 8'd0;
    wire [7:0] l_ym1 = (cen_y_r > 12'd0)     ? wl[2][3]   : 8'd0;
    wire [7:0] l_yp1 = (cen_y_r < IMG_H - 1) ? wl[4][3]   : 8'd0;

    wire [7:0] r_xm1 = (cen_x_r > 12'd0)     ? wr_w[3][2] : 8'd0;
    wire [7:0] r_xp1 = (cen_x_r < IMG_W - 1) ? wr_w[3][4] : 8'd0;
    wire [7:0] r_ym1 = (cen_y_r > 12'd0)     ? wr_w[2][3] : 8'd0;
    wire [7:0] r_yp1 = (cen_y_r < IMG_H - 1) ? wr_w[4][3] : 8'd0;

    wire [10:0] ref_l_sum = {1'b0, wl[3][3], 2'b00}   + {3'd0, l_ym1} + {3'd0, l_yp1} + {3'd0, l_xm1} + {3'd0, l_xp1} + 11'd4;
    wire [10:0] ref_r_sum = {1'b0, wr_w[3][3], 2'b00} + {3'd0, r_ym1} + {3'd0, r_yp1} + {3'd0, r_xm1} + {3'd0, r_xp1} + 11'd4;
    wire [7:0]  ref_l = ref_l_sum[10:3];
    wire [7:0]  ref_r = ref_r_sum[10:3];

    wire signed [8:0] grad_l_diff = $signed({1'b0, l_xp1}) - $signed({1'b0, l_xm1});
    wire signed [8:0] grad_r_diff = $signed({1'b0, r_xp1}) - $signed({1'b0, r_xm1});
    wire signed [7:0] grad_l_w    = grad_l_diff >>> 1;
    wire signed [7:0] grad_r_w    = grad_r_diff >>> 1;

    reg [47:0] cl_w, cr_w;
    reg        win_l_ok_w, win_r_ok_w;
    integer dr, dc, bidx;
    reg [7:0] pl, pr;
    reg       inb;
    always @(*) begin
        bidx = 0;
        win_l_ok_w = (STRICT_MASK != 0) ? wl_ok[3][3] : 1'b1;
        win_r_ok_w = (STRICT_MASK != 0) ? wr_ok[3][3] : 1'b1;
        for (dr = 0; dr < 7; dr = dr + 1) begin
            for (dc = 0; dc < 7; dc = dc + 1) begin
                inb = ((cen_y_r + dr) >= 3) && ((cen_y_r + dr) < (IMG_H + 3)) &&
                      ((cen_x_r + dc) >= 3) && ((cen_x_r + dc) < (IMG_W + 3));
                if (STRICT_MASK != 0 && inb) begin
                    if (!wl_ok[dr][dc]) win_l_ok_w = 1'b0;
                    if (!wr_ok[dr][dc]) win_r_ok_w = 1'b0;
                end
                if (!(dr == 3 && dc == 3)) begin
                    pl = inb ? wl[dr][dc]   : 8'd0;
                    pr = inb ? wr_w[dr][dc] : 8'd0;
                    cl_w[bidx] = (pl < ref_l);
                    cr_w[bidx] = (pr < ref_r);
                    bidx = bidx + 1;
                end
            end
        end
    end

    // ---- Stage P1: 寄存 Census/亮度/梯度/独立有效掩码，移位右目历史并做 6-bit 分组 Popcount ----
    reg [47:0]       cr_shift  [0:DMAX-1];
    reg [7:0]        luma_r_sh [0:DMAX-1];
    reg signed [7:0] grad_r_sh [0:DMAX-1];
    reg [DMAX-1:0]   rok_sh;

    reg              p1_v, p1_sof, p1_eol, p1_l_ok;
    reg [11:0]       p1_x;
    reg [7:0]        p1_luma;
    reg [DMAX-1:0]   p1_r_ok;
    reg [DMAX*4-1:0] p1_ad_vec;
    reg [DMAX*4-1:0] p1_gd_vec;
    reg [DMAX*24-1:0] p1_pc_grp;

    function [2:0] pop6;
        input [5:0] v;
        begin
            pop6 = {2'b00, v[0]} + {2'b00, v[1]} + {2'b00, v[2]} +
                   {2'b00, v[3]} + {2'b00, v[4]} + {2'b00, v[5]};
        end
    endfunction

    integer d, g;
    reg [47:0]       xr_v;
    reg [7:0]        lr_v, ad_abs;
    reg signed [7:0] gr_v;
    reg signed [8:0] gd_diff;
    reg [8:0]        gd_abs;
    reg [6:0]        gd_term;
    reg [47:0]       x_bits;

    always @(posedge clk) begin
        if (!rst_n) begin
            p1_v <= 1'b0; p1_sof <= 1'b0; p1_eol <= 1'b0; p1_l_ok <= 1'b0; p1_x <= 12'd0; p1_luma <= 8'd0;
            p1_r_ok <= {DMAX{1'b0}};
            rok_sh  <= {DMAX{1'b0}};
            p1_ad_vec <= {DMAX*4{1'b0}};
            p1_gd_vec <= {DMAX*4{1'b0}};
            p1_pc_grp <= {DMAX*24{1'b0}};
            for (d = 0; d < DMAX; d = d + 1) begin
                cr_shift[d]  <= 48'd0;
                luma_r_sh[d] <= 8'd0;
                grad_r_sh[d] <= 8'sd0;
            end
        end else if (cen_v_r) begin
            p1_v    <= 1'b1;
            p1_sof  <= (cen_x_r == 12'd0) && (cen_y_r == 12'd0);
            p1_eol  <= (cen_x_r == IMG_W - 1);
            p1_l_ok <= win_l_ok_w;
            p1_x    <= cen_x_r;
            p1_luma <= wl[3][3];

            for (d = DMAX - 1; d > 0; d = d - 1) begin
                cr_shift[d]  <= cr_shift[d - 1];
                luma_r_sh[d] <= luma_r_sh[d - 1];
                grad_r_sh[d] <= grad_r_sh[d - 1];
                rok_sh[d]    <= rok_sh[d - 1];
            end
            cr_shift[0]  <= cr_w;
            luma_r_sh[0] <= wr_w[3][3];
            grad_r_sh[0] <= grad_r_w;
            rok_sh[0]    <= win_r_ok_w;

            for (d = 0; d < DMAX; d = d + 1) begin
                if (d == 0) begin
                    xr_v = cr_w;
                    lr_v = wr_w[3][3];
                    gr_v = grad_r_w;
                    p1_r_ok[0] <= win_r_ok_w;
                end else begin
                    xr_v = cr_shift[d - 1];
                    lr_v = luma_r_sh[d - 1];
                    gr_v = grad_r_sh[d - 1];
                    p1_r_ok[d] <= rok_sh[d - 1];
                end
                x_bits = cl_w ^ xr_v;
                for (g = 0; g < 8; g = g + 1)
                    p1_pc_grp[(d*8 + g)*3 +: 3] <= pop6(x_bits[g*6 +: 6]);

                ad_abs = (wl[3][3] >= lr_v) ? (wl[3][3] - lr_v) : (lr_v - wl[3][3]);
                p1_ad_vec[d*4 +: 4] <= ad_abs[7:4];

                gd_diff = $signed({grad_l_w[7], grad_l_w}) - $signed({gr_v[7], gr_v});
                gd_abs  = (gd_diff < 0) ? (-gd_diff) : gd_diff;
                gd_term = gd_abs[8:2];
                p1_gd_vec[d*4 +: 4] <= (gd_term > 7'd15) ? 4'd15 : gd_term[3:0];
            end
        end else begin
            p1_v <= 1'b0; p1_sof <= 1'b0; p1_eol <= 1'b0;
        end
    end

    // ---- Stage P2: 平衡归约树求 48-bit Hamming 并融合 6-bit 代价 ----
    reg [3:0] s01, s23, s45, s67;
    reg [4:0] s03, s47;
    reg [5:0] ham_tot, ham_clip, cost_sum;

    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid      <= 1'b0;
            out_sof        <= 1'b0;
            out_eol        <= 1'b0;
            out_luma       <= 8'd0;
            out_left_ok    <= 1'b0;
            out_cand_valid <= {DMAX{1'b0}};
            out_cost_vec   <= {DMAX*6{1'b0}};
        end else if (p1_v) begin
            out_valid   <= 1'b1;
            out_sof     <= p1_sof;
            out_eol     <= p1_eol;
            out_luma    <= p1_luma;
            out_left_ok <= (STRICT_MASK != 0) ? p1_l_ok : 1'b1;
            for (d = 0; d < DMAX; d = d + 1) begin
                if ((p1_x >= d[11:0]) && ((STRICT_MASK == 0) || (p1_l_ok && p1_r_ok[d]))) begin
                    s01 = {1'b0, p1_pc_grp[(d*8+0)*3 +: 3]} + {1'b0, p1_pc_grp[(d*8+1)*3 +: 3]};
                    s23 = {1'b0, p1_pc_grp[(d*8+2)*3 +: 3]} + {1'b0, p1_pc_grp[(d*8+3)*3 +: 3]};
                    s45 = {1'b0, p1_pc_grp[(d*8+4)*3 +: 3]} + {1'b0, p1_pc_grp[(d*8+5)*3 +: 3]};
                    s67 = {1'b0, p1_pc_grp[(d*8+6)*3 +: 3]} + {1'b0, p1_pc_grp[(d*8+7)*3 +: 3]};
                    s03 = {1'b0, s01} + {1'b0, s23};
                    s47 = {1'b0, s45} + {1'b0, s67};
                    ham_tot  = {1'b0, s03} + {1'b0, s47};
                    ham_clip = (ham_tot > 6'd32) ? 6'd32 : ham_tot;
                    cost_sum = ham_clip + {2'b00, p1_gd_vec[d*4 +: 4]} + {2'b00, p1_ad_vec[d*4 +: 4]};
                    out_cost_vec[d*6 +: 6] <= (cost_sum > 6'd62) ? 6'd62 : cost_sum;
                    out_cand_valid[d]      <= 1'b1;
                end else begin
                    out_cost_vec[d*6 +: 6] <= 6'd63;
                    out_cand_valid[d]      <= 1'b0;
                end
            end
        end else begin
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
        end
    end
endmodule
