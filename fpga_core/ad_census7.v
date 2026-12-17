// =============================================================================
// ad_census7.v — 成员 B: Phase 2B 7x7 AD-Census 融合代价计算模块 (Verilog-2001)
//
// 严格对齐 sim_python/stereo_golden.py::ad_census7_cost:
//   - 7x7 零填充 Census (48-bit, bit_idx=0 为 (-3,-3), bit = (nbr < center))
//   - 绝对亮度差 cost_ad = |L - R| >> 2
//   - 融合代价 (6-bit 0..63): cost = min(63, popcount48(CL^CR) + (cost_ad >> 1))
//   - 当 x < d 时代价强制为 6'd63
// =============================================================================
module ad_census7 #(
    parameter IMG_W = 640,
    parameter IMG_H = 480,
    parameter DMAX  = 128
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [7:0]  in_left,
    input  wire [7:0]  in_right,

    output reg                   out_valid,
    output reg                   out_sof,
    output reg                   out_eol,
    output reg  [7:0]            out_left_luma,
    output reg  [DMAX*6-1:0]     out_cost_vec
);
    localparam WIN_LAG = 3 * IMG_W + 3;

    reg [11:0] wr_x, wr_y;
    reg [15:0] drain_rem;
    wire step_en = in_valid || (drain_rem != 16'd0);
    wire [7:0] din_l = in_valid ? in_left  : 8'd0;
    wire [7:0] din_r = in_valid ? in_right : 8'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_x <= 12'd0; wr_y <= 12'd0; drain_rem <= 16'd0;
        end else if (in_valid && in_sof) begin
            wr_x <= 12'd1; wr_y <= 12'd0; drain_rem <= 16'd0;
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
    always @(posedge clk) begin
        if (!rst_n) step_cnt <= 32'd0;
        else if (in_valid && in_sof) step_cnt <= 32'd1;
        else if (step_en) step_cnt <= step_cnt + 32'd1;
    end

    wire [11:0] wr_x_eff = (in_valid && in_sof) ? 12'd0 : wr_x;
    wire [31:0] step_cur = (in_valid && in_sof) ? 32'd0 : step_cnt;
    wire cen_active      = step_en && (step_cur >= WIN_LAG);
    wire [31:0] cen_lin  = cen_active ? (step_cur - WIN_LAG) : 32'd0;
    wire [11:0] cen_cx   = cen_lin % IMG_W;
    wire [11:0] cen_cy   = cen_lin / IMG_W;

    // 6 行行缓存 + 7x7 滑窗 (左右各 1 组)
    reg [7:0] lb_l [0:5][0:IMG_W-1];
    reg [7:0] lb_r [0:5][0:IMG_W-1];
    reg [7:0] wl [0:6][0:6];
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

            wl[6][6]   <= din_l;
            wr_w[6][6] <= din_r;
            for (r_i = 0; r_i < 6; r_i = r_i + 1) begin
                wl[r_i][6]   <= lb_l[r_i][wr_x_eff];
                wr_w[r_i][6] <= lb_r[r_i][wr_x_eff];
            end

            for (r_i = 0; r_i < 5; r_i = r_i + 1) begin
                lb_l[r_i][wr_x_eff] <= lb_l[r_i + 1][wr_x_eff];
                lb_r[r_i][wr_x_eff] <= lb_r[r_i + 1][wr_x_eff];
            end
            lb_l[5][wr_x_eff] <= din_l;
            lb_r[5][wr_x_eff] <= din_r;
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

    // 7x7 48-bit Census 编码
    reg [47:0] cen_code_l, cen_code_r;
    integer dy, dx, bidx, ny, nx;
    reg [7:0] tap_l, tap_r;
    always @(*) begin
        cen_code_l = 48'd0;
        cen_code_r = 48'd0;
        bidx = 0;
        for (dy = -3; dy <= 3; dy = dy + 1) begin
            for (dx = -3; dx <= 3; dx = dx + 1) begin
                if (!(dy == 0 && dx == 0)) begin
                    ny = $signed({1'b0, cen_y_r}) + dy;
                    nx = $signed({1'b0, cen_x_r}) + dx;
                    if (ny >= 0 && ny < IMG_H && nx >= 0 && nx < IMG_W) begin
                        tap_l = wl[dy + 3][dx + 3];
                        tap_r = wr_w[dy + 3][dx + 3];
                    end else begin
                        tap_l = 8'd0;
                        tap_r = 8'd0;
                    end
                    cen_code_l[bidx] = (tap_l < wl[3][3]);
                    cen_code_r[bidx] = (tap_r < wr_w[3][3]);
                    bidx = bidx + 1;
                end
            end
        end
    end

    // 右目 48-bit Census 与原始像素亮度 DMAX 级移位缓存
    reg [47:0] cr_shift  [0:DMAX-1];
    reg [7:0]  luma_r_sh [0:DMAX-1];
    integer d_i, k_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (d_i = 0; d_i < DMAX; d_i = d_i + 1) begin
                cr_shift[d_i]  <= 48'd0;
                luma_r_sh[d_i] <= 8'd0;
            end
        end else if (cen_v_r) begin
            cr_shift[0]  <= cen_code_r;
            luma_r_sh[0] <= wr_w[3][3];
            for (d_i = 1; d_i < DMAX; d_i = d_i + 1) begin
                cr_shift[d_i]  <= cr_shift[d_i - 1];
                luma_r_sh[d_i] <= luma_r_sh[d_i - 1];
            end
        end
    end

    // AD-Census 融合代价输出打拍
    reg [47:0] xor_v;
    reg [5:0]  pop_v;
    reg [7:0]  r_pix_d, ad_raw;
    reg [6:0]  sum_v;
    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid     <= 1'b0;
            out_sof       <= 1'b0;
            out_eol       <= 1'b0;
            out_left_luma <= 8'd0;
            out_cost_vec  <= {DMAX*6{1'b0}};
        end else begin
            out_valid     <= cen_v_r;
            out_sof       <= cen_v_r && (cen_x_r == 12'd0) && (cen_y_r == 12'd0);
            out_eol       <= cen_v_r && (cen_x_r == IMG_W - 1);
            out_left_luma <= wl[3][3];
            if (cen_v_r) begin
                for (d_i = 0; d_i < DMAX; d_i = d_i + 1) begin
                    if (cen_x_r < d_i) begin
                        out_cost_vec[d_i*6 +: 6] <= 6'd63;
                    end else begin
                        if (d_i == 0) begin
                            xor_v   = cen_code_l ^ cen_code_r;
                            r_pix_d = wr_w[3][3];
                        end else begin
                            xor_v   = cen_code_l ^ cr_shift[d_i - 1];
                            r_pix_d = luma_r_sh[d_i - 1];
                        end
                        pop_v = 6'd0;
                        for (k_i = 0; k_i < 48; k_i = k_i + 1)
                            pop_v = pop_v + {5'd0, xor_v[k_i]};
                        ad_raw = (wl[3][3] >= r_pix_d) ? (wl[3][3] - r_pix_d) : (r_pix_d - wl[3][3]);
                        sum_v  = {1'b0, pop_v} + {2'b00, ad_raw[7:3]}; // pop_v + ((ad >> 2) >> 1)
                        out_cost_vec[d_i*6 +: 6] <= (sum_v > 7'd63) ? 6'd63 : sum_v[5:0];
                    end
                end
            end else begin
                out_cost_vec <= {DMAX*6{1'b0}};
            end
        end
    end
endmodule
