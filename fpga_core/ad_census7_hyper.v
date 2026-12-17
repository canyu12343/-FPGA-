// =============================================================================
// ad_census7_hyper.v — HyperStereo-PG200: 6-bit 梯度融合 AD-Census (0 额外 BRAM 梯度提取)
//
// 极致硬件-算法协同设计:
//   1) 7x7 48-bit Census (1D 独立 6 行 BRAM, 零 2D 数组退化, 零行为级除法器)
//   2) 零 BRAM 水平 Sobel 梯度: 直接从 7x7 滑窗中央行 wl[3][4] - wl[3][2] 提取
//      gx = (I(x+1) - I(x-1)) >>> 1 (对加性过曝漂移完全不变, 零额外存储/延迟!)
//   3) 2 级平衡 48-bit Popcount 树流水线 -> 6-bit 融合代价 (0..62, 零溢出):
//        cost6 = min(32, hamming) + min(15, |gx_L - gx_R| >> 2) + min(15, |I_L - I_R| >> 4)
//   4) 严格逐比特对齐 sim_python/stereo_golden.py::ad_census7_grad_cost6
// =============================================================================
module ad_census7_hyper #(
    parameter IMG_W = 640,
    parameter IMG_H = 480,
    parameter DMAX  = 128
)(
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  in_valid,
    input  wire                  in_sof,
    input  wire                  in_eol,
    input  wire [7:0]            in_left,
    input  wire [7:0]            in_right,

    output reg                   out_valid,
    output reg                   out_sof,
    output reg                   out_eol,
    output reg  [7:0]            out_luma,
    output reg  [DMAX*6-1:0]     out_cost_vec
);
    localparam WIN_LAG = 3 * IMG_W + 3;

    reg [15:0] drain_rem;
    wire       step_en = in_valid || (drain_rem != 16'd0);
    wire [7:0] din_l   = in_valid ? in_left  : 8'd0;
    wire [7:0] din_r   = in_valid ? in_right : 8'd0;

    reg [11:0] wr_x, wr_y;
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_x <= 12'd0; wr_y <= 12'd0; drain_rem <= 16'd0;
        end else if (in_valid && in_sof) begin
            wr_x <= (IMG_W > 1) ? 12'd1 : 12'd0;
            wr_y <= 12'd0;
            drain_rem <= 16'd0;
        end else if (step_en) begin
            if (wr_x == IMG_W - 1) begin
                wr_x <= 12'd0;
                wr_y <= wr_y + 12'd1;
            end else begin
                wr_x <= wr_x + 12'd1;
            end
            if (in_valid && (wr_x == IMG_W - 1) && (wr_y == IMG_H - 1))
                drain_rem <= WIN_LAG[15:0] + 16'd2;
            else if (!in_valid && (drain_rem != 16'd0))
                drain_rem <= drain_rem - 16'd1;
        end
    end

    reg [31:0] step_cnt;
    reg [11:0] cen_ox, cen_oy;
    wire [11:0] wr_x_eff = (in_valid && in_sof) ? 12'd0 : wr_x;
    wire [31:0] step_cur = (in_valid && in_sof) ? 32'd0 : step_cnt;
    wire cen_active      = step_en && (step_cur >= WIN_LAG);
    wire [11:0] cen_cx   = (in_valid && in_sof) ? 12'd0 : cen_ox;
    wire [11:0] cen_cy   = (in_valid && in_sof) ? 12'd0 : cen_oy;

    always @(posedge clk) begin
        if (!rst_n) begin
            step_cnt <= 32'd0; cen_ox <= 12'd0; cen_oy <= 12'd0;
        end else if (in_valid && in_sof) begin
            step_cnt <= 32'd1; cen_ox <= 12'd0; cen_oy <= 12'd0;
        end else if (step_en) begin
            step_cnt <= step_cnt + 32'd1;
            if (step_cnt >= WIN_LAG) begin
                if (cen_ox == IMG_W - 1) begin
                    cen_ox <= 12'd0;
                    cen_oy <= cen_oy + 12'd1;
                end else begin
                    cen_ox <= cen_ox + 12'd1;
                end
            end
        end
    end

    // 6 路独立 1D BRAM 行缓存 (保证 PDS ADS 100% 推断真 36K BRAM)
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_l0 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_l1 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_l2 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_l3 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_l4 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_l5 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_r0 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_r1 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_r2 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_r3 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_r4 [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] lb_r5 [0:IMG_W-1];
    reg [7:0] wl   [0:6][0:6];
    reg [7:0] wr_w [0:6][0:6];

    integer r_i, c_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (r_i = 0; r_i < 7; r_i = r_i + 1)
                for (c_i = 0; c_i < 7; c_i = c_i + 1) begin
                    wl[r_i][c_i]   <= 8'd0;
                    wr_w[r_i][c_i] <= 8'd0;
                end
        end else if (step_en) begin
            for (r_i = 0; r_i < 7; r_i = r_i + 1)
                for (c_i = 0; c_i < 6; c_i = c_i + 1) begin
                    wl[r_i][c_i]   <= wl[r_i][c_i + 1];
                    wr_w[r_i][c_i] <= wr_w[r_i][c_i + 1];
                end
            wl[6][6] <= din_l; wr_w[6][6] <= din_r;
            wl[0][6] <= lb_l0[wr_x_eff]; wr_w[0][6] <= lb_r0[wr_x_eff];
            wl[1][6] <= lb_l1[wr_x_eff]; wr_w[1][6] <= lb_r1[wr_x_eff];
            wl[2][6] <= lb_l2[wr_x_eff]; wr_w[2][6] <= lb_r2[wr_x_eff];
            wl[3][6] <= lb_l3[wr_x_eff]; wr_w[3][6] <= lb_r3[wr_x_eff];
            wl[4][6] <= lb_l4[wr_x_eff]; wr_w[4][6] <= lb_r4[wr_x_eff];
            wl[5][6] <= lb_l5[wr_x_eff]; wr_w[5][6] <= lb_r5[wr_x_eff];

            lb_l0[wr_x_eff] <= lb_l1[wr_x_eff]; lb_r0[wr_x_eff] <= lb_r1[wr_x_eff];
            lb_l1[wr_x_eff] <= lb_l2[wr_x_eff]; lb_r1[wr_x_eff] <= lb_r2[wr_x_eff];
            lb_l2[wr_x_eff] <= lb_l3[wr_x_eff]; lb_r2[wr_x_eff] <= lb_r3[wr_x_eff];
            lb_l3[wr_x_eff] <= lb_l4[wr_x_eff]; lb_r3[wr_x_eff] <= lb_r4[wr_x_eff];
            lb_l4[wr_x_eff] <= lb_l5[wr_x_eff]; lb_r4[wr_x_eff] <= lb_r5[wr_x_eff];
            lb_l5[wr_x_eff] <= din_l;           lb_r5[wr_x_eff] <= din_r;
        end
    end

    reg        cen_v_r;
    reg [11:0] cen_x_r, cen_y_r;
    always @(posedge clk) begin
        if (!rst_n) begin
            cen_v_r <= 1'b0; cen_x_r <= 12'd0; cen_y_r <= 12'd0;
        end else if (step_en) begin
            cen_v_r <= cen_active && (cen_cy < IMG_H);
            cen_x_r <= cen_cx;
            cen_y_r <= cen_cy;
        end else begin
            cen_v_r <= 1'b0;
        end
    end

    // 7x7 48-bit Census + 零 BRAM 水平梯度提取 (直接复用中央行 wl[3][4]/wl[3][2])
    reg [47:0] cen_code_l, cen_code_r;
    integer c_dy, c_dx, c_bidx, c_ny, c_nx;
    reg [7:0] c_tap_l, c_tap_r;
    always @(*) begin
        cen_code_l = 48'd0;
        cen_code_r = 48'd0;
        c_bidx     = 0;
        for (c_dy = -3; c_dy <= 3; c_dy = c_dy + 1) begin
            for (c_dx = -3; c_dx <= 3; c_dx = c_dx + 1) begin
                if (!(c_dy == 0 && c_dx == 0)) begin
                    c_ny = $signed({1'b0, cen_y_r}) + c_dy;
                    c_nx = $signed({1'b0, cen_x_r}) + c_dx;
                    if (c_ny >= 0 && c_ny < IMG_H && c_nx >= 0 && c_nx < IMG_W) begin
                        c_tap_l = wl[c_dy + 3][c_dx + 3];
                        c_tap_r = wr_w[c_dy + 3][c_dx + 3];
                    end else begin
                        c_tap_l = 8'd0;
                        c_tap_r = 8'd0;
                    end
                    cen_code_l[c_bidx] = (c_tap_l < wl[3][3]);
                    cen_code_r[c_bidx] = (c_tap_r < wr_w[3][3]);
                    c_bidx = c_bidx + 1;
                end
            end
        end
    end

    wire [7:0] l_xm1 = (cen_x_r > 12'd0)       ? wl[3][2]   : 8'd0;
    wire [7:0] l_xp1 = (cen_x_r < IMG_W - 1)   ? wl[3][4]   : 8'd0;
    wire [7:0] r_xm1 = (cen_x_r > 12'd0)       ? wr_w[3][2] : 8'd0;
    wire [7:0] r_xp1 = (cen_x_r < IMG_W - 1)   ? wr_w[3][4] : 8'd0;
    wire signed [8:0] gx_diff_l = $signed({1'b0, l_xp1}) - $signed({1'b0, l_xm1});
    wire signed [8:0] gx_diff_r = $signed({1'b0, r_xp1}) - $signed({1'b0, r_xm1});
    wire signed [7:0] grad_l_w  = gx_diff_l[8:1]; // 算术右移 1 位, 精确匹配 Python >> 1
    wire signed [7:0] grad_r_w  = gx_diff_r[8:1];

    // 右目 48-bit Census + 亮度 + 梯度移位链
    reg [47:0]       cr_shift  [0:DMAX-1];
    reg [7:0]        luma_r_sh [0:DMAX-1];
    reg signed [7:0] grad_r_sh [0:DMAX-1];
    integer s_d;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (s_d = 0; s_d < DMAX; s_d = s_d + 1) begin
                cr_shift[s_d]  <= 48'd0;
                luma_r_sh[s_d] <= 8'd0;
                grad_r_sh[s_d] <= 8'sd0;
            end
        end else if (cen_v_r) begin
            cr_shift[0]  <= cen_code_r;
            luma_r_sh[0] <= wr_w[3][3];
            grad_r_sh[0] <= grad_r_w;
            for (s_d = 1; s_d < DMAX; s_d = s_d + 1) begin
                cr_shift[s_d]  <= cr_shift[s_d - 1];
                luma_r_sh[s_d] <= luma_r_sh[s_d - 1];
                grad_r_sh[s_d] <= grad_r_sh[s_d - 1];
            end
        end
    end

    // ---- Stage 1: XOR + 4 组 12-bit 局部 Popcount + Grad4 + AD4 ----
    reg               p1_v, p1_sof, p1_eol;
    reg [7:0]         p1_luma;
    reg [DMAX-1:0]    p1_oob;
    reg [DMAX*16-1:0] p1_pop4x4;
    reg [DMAX*5-1:0]  p1_gad_sum; // grad_c(0..15) + ad_c(0..15) = 0..30 (5-bit)

    integer d1, g1, b1;
    reg [47:0]       x1_v;
    reg [7:0]        r1_pix, ad1_raw;
    reg signed [7:0] r1_grd;
    reg signed [8:0] gd1_s;
    reg [8:0]        gd1_abs;
    reg [3:0]        g_sum, gd_c, ad_c;

    always @(posedge clk) begin
        if (!rst_n) begin
            p1_v <= 1'b0; p1_sof <= 1'b0; p1_eol <= 1'b0; p1_luma <= 8'd0;
            p1_oob <= {DMAX{1'b0}}; p1_pop4x4 <= {DMAX*16{1'b0}}; p1_gad_sum <= {DMAX*5{1'b0}};
        end else begin
            p1_v    <= cen_v_r;
            p1_sof  <= cen_v_r && (cen_x_r == 12'd0) && (cen_y_r == 12'd0);
            p1_eol  <= cen_v_r && (cen_x_r == IMG_W - 1);
            p1_luma <= wl[3][3];
            if (cen_v_r) begin
                for (d1 = 0; d1 < DMAX; d1 = d1 + 1) begin
                    if (cen_x_r < d1) begin
                        p1_oob[d1] <= 1'b1;
                        p1_pop4x4[d1*16 +: 16] <= 16'd0;
                        p1_gad_sum[d1*5 +: 5]  <= 5'd0;
                    end else begin
                        p1_oob[d1] <= 1'b0;
                        if (d1 == 0) begin
                            x1_v   = cen_code_l ^ cen_code_r;
                            r1_pix = wr_w[3][3];
                            r1_grd = grad_r_w;
                        end else begin
                            x1_v   = cen_code_l ^ cr_shift[d1 - 1];
                            r1_pix = luma_r_sh[d1 - 1];
                            r1_grd = grad_r_sh[d1 - 1];
                        end
                        for (g1 = 0; g1 < 4; g1 = g1 + 1) begin
                            g_sum = 4'd0;
                            for (b1 = 0; b1 < 12; b1 = b1 + 1)
                                g_sum = g_sum + {3'd0, x1_v[g1*12 + b1]};
                            p1_pop4x4[d1*16 + g1*4 +: 4] <= g_sum;
                        end
                        gd1_s   = $signed({grad_l_w[7], grad_l_w}) - $signed({r1_grd[7], r1_grd});
                        gd1_abs = (gd1_s < 0) ? (-gd1_s) : gd1_s;
                        gd_c    = (gd1_abs[8:2] >= 7'd15) ? 4'd15 : gd1_abs[5:2];
                        ad1_raw = (wl[3][3] >= r1_pix) ? (wl[3][3] - r1_pix) : (r1_pix - wl[3][3]);
                        ad_c    = ad1_raw[7:4]; // 0..15
                        p1_gad_sum[d1*5 +: 5] <= {1'b0, gd_c} + {1'b0, ad_c};
                    end
                end
            end
        end
    end

    // ---- Stage 2: 4->1 平衡加法树 + 6-bit 融合输出 (0..62, 越界置 63) ----
    integer d2;
    reg [5:0] pop48_v;
    reg [5:0] cen_cap;
    reg [6:0] fused_v;

    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_luma  <= 8'd0; out_cost_vec <= {DMAX*6{1'b0}};
        end else begin
            out_valid <= p1_v;
            out_sof   <= p1_sof;
            out_eol   <= p1_eol;
            out_luma  <= p1_luma;
            if (p1_v) begin
                for (d2 = 0; d2 < DMAX; d2 = d2 + 1) begin
                    if (p1_oob[d2]) begin
                        out_cost_vec[d2*6 +: 6] <= 6'd63;
                    end else begin
                        pop48_v = ({2'b00, p1_pop4x4[d2*16 +: 4]} + {2'b00, p1_pop4x4[d2*16+4 +: 4]})
                                + ({2'b00, p1_pop4x4[d2*16+8 +: 4]} + {2'b00, p1_pop4x4[d2*16+12 +: 4]});
                        cen_cap = (pop48_v > 6'd32) ? 6'd32 : pop48_v;
                        fused_v = {1'b0, cen_cap} + {2'b00, p1_gad_sum[d2*5 +: 5]};
                        out_cost_vec[d2*6 +: 6] <= (fused_v > 7'd63) ? 6'd63 : fused_v[5:0];
                    end
                end
            end
        end
    end
endmodule
