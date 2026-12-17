// =============================================================================
// census5_box_64.v — 成员 B: Phase 2A 保底通车核心 (5x5 Census + Box 聚合 + WTA)
//
// 严格对齐 sim_python/stereo_golden.py::phase2a_census5_box_fixed:
//   - 5x5 零填充 Census (24-bit, bit_idx=0 为 (-2,-2), bit=(nbr < center))
//   - DMAX 级并行 Hamming 代价 (x < d 时 cost = 24)
//   - 5x5 零填充盒式聚合 + WTA 最小代价 (平局选最小视差)
//   - 输出 8-bit 整数视差与 16-bit U7.4 视差 (d << 4)
//   - 单时钟域、同步低有效复位、自动帧尾排空 (无需行间停顿也可 0 误差边界对齐)
// =============================================================================
module census5_box_64 #(
    parameter IMG_W = 640,
    parameter IMG_H = 480,
    parameter DMAX  = 64
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [7:0]  in_left,
    input  wire [7:0]  in_right,

    output reg         out_valid,
    output reg         out_sof,
    output reg         out_eol,
    output reg  [7:0]  out_disp_int,
    output reg  [15:0] out_disp_q4
);
    localparam WIN_LAG   = 2 * IMG_W + 2;
    localparam TOTAL_LAG = 2 * WIN_LAG; // Census 2W+2 + Box 2W+2

    // -------------------------------------------------------------------------
    // 1) 主像素步进控制 (支持帧尾自动排空 4W+4 拍, 保证边界 0 误差输出)
    // -------------------------------------------------------------------------
    reg [11:0] wr_x, wr_y;
    reg        seen_sof;
    reg [15:0] drain_rem;

    wire step_en = in_valid || (drain_rem != 16'd0);
    wire [7:0] din_l = in_valid ? in_left  : 8'd0;
    wire [7:0] din_r = in_valid ? in_right : 8'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_x <= 12'd0; wr_y <= 12'd0; seen_sof <= 1'b0; drain_rem <= 16'd0;
        end else begin
            if (in_valid && in_sof) begin
                wr_x <= 12'd1; wr_y <= 12'd0; seen_sof <= 1'b1; drain_rem <= 16'd0;
            end else if (step_en) begin
                if (wr_x == IMG_W - 1) begin
                    wr_x <= 12'd0;
                    wr_y <= wr_y + 12'd1;
                end else begin
                    wr_x <= wr_x + 12'd1;
                end
                if (in_valid && (wr_x == IMG_W - 1) && (wr_y == IMG_H - 1)) begin
                    drain_rem <= TOTAL_LAG[15:0] + 16'd4;
                end else if (!in_valid && drain_rem != 16'd0) begin
                    drain_rem <= drain_rem - 16'd1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 2) 左右目 5x5 行缓存 + 坐标门控零填充 Census 变换
    // -------------------------------------------------------------------------
    reg [7:0] lb_l0 [0:IMG_W-1];
    reg [7:0] lb_l1 [0:IMG_W-1];
    reg [7:0] lb_l2 [0:IMG_W-1];
    reg [7:0] lb_l3 [0:IMG_W-1];
    reg [7:0] lb_r0 [0:IMG_W-1];
    reg [7:0] lb_r1 [0:IMG_W-1];
    reg [7:0] lb_r2 [0:IMG_W-1];
    reg [7:0] lb_r3 [0:IMG_W-1];

    reg [7:0] wl [0:4][0:4];
    reg [7:0] wr_w [0:4][0:4];

    // 坐标延迟链: cx/cy = 中心位于 w[2][2] 处的像素坐标
    reg [11:0] wr_x_eff, wr_y_eff;
    integer r_i, c_i;
    always @(*) begin
        wr_x_eff = (in_valid && in_sof) ? 12'd0 : wr_x;
        wr_y_eff = (in_valid && in_sof) ? 12'd0 : wr_y;
    end

    // 维护 2W+2 拍坐标移位或直接由步进计数值换算中心坐标
    reg [31:0] step_cnt;
    always @(posedge clk) begin
        if (!rst_n) begin
            step_cnt <= 32'd0;
        end else if (in_valid && in_sof) begin
            step_cnt <= 32'd1;
        end else if (step_en) begin
            step_cnt <= step_cnt + 32'd1;
        end
    end

    wire [31:0] step_cur = (in_valid && in_sof) ? 32'd0 : step_cnt;
    wire cen_active = step_en && (step_cur >= WIN_LAG);
    wire [31:0] cen_lin = cen_active ? (step_cur - WIN_LAG) : 32'd0;
    wire [11:0] cen_cx  = cen_lin % IMG_W;
    wire [11:0] cen_cy  = cen_lin / IMG_W;
    wire cen_in_frame = cen_active && (cen_cy < IMG_H);

    // 移位寄存器更新 (在 step_en 时推进)
    always @(posedge clk) begin
        if (!rst_n) begin
            for (r_i = 0; r_i < 5; r_i = r_i + 1)
                for (c_i = 0; c_i < 5; c_i = c_i + 1) begin
                    wl[r_i][c_i]   <= 8'd0;
                    wr_w[r_i][c_i] <= 8'd0;
                end
        end else if (step_en) begin
            for (r_i = 0; r_i < 5; r_i = r_i + 1) begin
                for (c_i = 0; c_i < 4; c_i = c_i + 1) begin
                    wl[r_i][c_i]   <= wl[r_i][c_i + 1];
                    wr_w[r_i][c_i] <= wr_w[r_i][c_i + 1];
                end
            end
            wl[4][4]   <= din_l;
            wl[3][4]   <= lb_l3[wr_x_eff];
            wl[2][4]   <= lb_l2[wr_x_eff];
            wl[1][4]   <= lb_l1[wr_x_eff];
            wl[0][4]   <= lb_l0[wr_x_eff];

            wr_w[4][4] <= din_r;
            wr_w[3][4] <= lb_r3[wr_x_eff];
            wr_w[2][4] <= lb_r2[wr_x_eff];
            wr_w[1][4] <= lb_r1[wr_x_eff];
            wr_w[0][4] <= lb_r0[wr_x_eff];

            lb_l0[wr_x_eff] <= lb_l1[wr_x_eff];
            lb_l1[wr_x_eff] <= lb_l2[wr_x_eff];
            lb_l2[wr_x_eff] <= lb_l3[wr_x_eff];
            lb_l3[wr_x_eff] <= din_l;

            lb_r0[wr_x_eff] <= lb_r1[wr_x_eff];
            lb_r1[wr_x_eff] <= lb_r2[wr_x_eff];
            lb_r2[wr_x_eff] <= lb_r3[wr_x_eff];
            lb_r3[wr_x_eff] <= din_r;
        end
    end

    // 当前时刻 w[*][4] 刚被新拍覆盖，要读取与 step_cur-WIN_LAG 对齐的 5x5:
    // 使用组合读取上拍寄存好的 wl/wr_w 阵列的等价方法: 对 cen_cy/cen_cx 再打 1 拍即可与 wl[2][2] 严格对齐!
    reg        cen_v_r;
    reg [11:0] cen_x_r, cen_y_r;
    always @(posedge clk) begin
        if (!rst_n) begin
            cen_v_r <= 1'b0; cen_x_r <= 12'd0; cen_y_r <= 12'd0;
        end else if (step_en) begin
            cen_v_r <= cen_in_frame;
            cen_x_r <= cen_cx;
            cen_y_r <= cen_cy;
        end else begin
            cen_v_r <= 1'b0;
        end
    end

    // 计算 24-bit Census (坐标门控零填充)
    reg [23:0] cen_code_l, cen_code_r;
    integer dy, dx, bidx;
    integer ny, nx;
    reg [7:0] tap_l, tap_r;
    always @(*) begin
        cen_code_l = 24'd0;
        cen_code_r = 24'd0;
        bidx = 0;
        for (dy = -2; dy <= 2; dy = dy + 1) begin
            for (dx = -2; dx <= 2; dx = dx + 1) begin
                if (!(dy == 0 && dx == 0)) begin
                    ny = $signed({1'b0, cen_y_r}) + dy;
                    nx = $signed({1'b0, cen_x_r}) + dx;
                    if (ny >= 0 && ny < IMG_H && nx >= 0 && nx < IMG_W) begin
                        tap_l = wl[dy + 2][dx + 2];
                        tap_r = wr_w[dy + 2][dx + 2];
                    end else begin
                        tap_l = 8'd0;
                        tap_r = 8'd0;
                    end
                    cen_code_l[bidx] = (tap_l < wl[2][2]);
                    cen_code_r[bidx] = (tap_r < wr_w[2][2]);
                    bidx = bidx + 1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 3) Hamming 匹配代价 (DMAX 级右目 Census 行移位缓存)
    // -------------------------------------------------------------------------
    reg [23:0] cr_shift [0:DMAX-1];
    integer d_i, k_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (d_i = 0; d_i < DMAX; d_i = d_i + 1)
                cr_shift[d_i] <= 24'd0;
        end else if (cen_v_r) begin
            cr_shift[0] <= cen_code_r;
            for (d_i = 1; d_i < DMAX; d_i = d_i + 1)
                cr_shift[d_i] <= cr_shift[d_i - 1];
        end
    end

    // 寄存一级 Cost Vector [DMAX*5-1:0] 与对应坐标
    reg [DMAX*5-1:0] cost_vec_r;
    reg              cost_v_r;
    reg [11:0]       cost_x_r, cost_y_r;
    reg [23:0]       xor_tmp;
    reg [4:0]        pop_tmp;
    integer          cd_i, ck_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            cost_vec_r <= {DMAX*5{1'b0}};
            cost_v_r   <= 1'b0;
            cost_x_r   <= 12'd0;
            cost_y_r   <= 12'd0;
        end else begin
            cost_v_r <= cen_v_r;
            cost_x_r <= cen_x_r;
            cost_y_r <= cen_y_r;
            if (cen_v_r) begin
                for (cd_i = 0; cd_i < DMAX; cd_i = cd_i + 1) begin
                    if (cen_x_r < cd_i) begin
                        cost_vec_r[cd_i*5 +: 5] <= 5'd24;
                    end else begin
                        if (cd_i == 0)
                            xor_tmp = cen_code_l ^ cen_code_r;
                        else
                            xor_tmp = cen_code_l ^ cr_shift[cd_i - 1];
                        pop_tmp = 5'd0;
                        for (ck_i = 0; ck_i < 24; ck_i = ck_i + 1)
                            pop_tmp = pop_tmp + {4'd0, xor_tmp[ck_i]};
                        cost_vec_r[cd_i*5 +: 5] <= pop_tmp;
                    end
                end
            end else begin
                cost_vec_r <= {DMAX*5{1'b0}};
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4) 5x5 零填充盒式代价聚合 + WTA
    // -------------------------------------------------------------------------
    reg [15:0] box_drain;
    wire box_step = cost_v_r || (box_drain != 16'd0);
    reg [31:0] box_step_cnt;
    reg [11:0] bx_wr;

    always @(posedge clk) begin
        if (!rst_n) begin
            box_drain <= 16'd0; box_step_cnt <= 32'd0; bx_wr <= 12'd0;
        end else begin
            if (cost_v_r && (cost_x_r == 12'd0) && (cost_y_r == 12'd0)) begin
                box_step_cnt <= 32'd1;
                bx_wr        <= (IMG_W > 1) ? 12'd1 : 12'd0;
                box_drain    <= 16'd0;
            end else if (box_step) begin
                box_step_cnt <= box_step_cnt + 32'd1;
                bx_wr        <= (bx_wr == IMG_W - 1) ? 12'd0 : (bx_wr + 12'd1);
                if (cost_v_r && (cost_x_r == IMG_W - 1) && (cost_y_r == IMG_H - 1))
                    box_drain <= WIN_LAG[15:0];
                else if (!cost_v_r && (box_drain != 16'd0))
                    box_drain <= box_drain - 16'd1;
            end
        end
    end

    wire [31:0] bstep_cur = (cost_v_r && cost_x_r == 12'd0 && cost_y_r == 12'd0) ? 32'd0 : box_step_cnt;
    wire [11:0] bx_wr_eff = (cost_v_r && cost_x_r == 12'd0 && cost_y_r == 12'd0) ? 12'd0 : bx_wr;
    wire box_emit_pre = box_step && (bstep_cur >= WIN_LAG);
    wire [31:0] box_lin = box_emit_pre ? (bstep_cur - WIN_LAG) : 32'd0;
    wire [11:0] box_cx_pre = box_lin % IMG_W;
    wire [11:0] box_cy_pre = box_lin / IMG_W;

    reg [DMAX*5-1:0] cb_lb0 [0:IMG_W-1];
    reg [DMAX*5-1:0] cb_lb1 [0:IMG_W-1];
    reg [DMAX*5-1:0] cb_lb2 [0:IMG_W-1];
    reg [DMAX*5-1:0] cb_lb3 [0:IMG_W-1];
    reg [DMAX*5-1:0] cw [0:4][0:4];

    reg        box_v_r;
    reg [11:0] box_x_r, box_y_r;
    wire [DMAX*5-1:0] cost_in_mux = cost_v_r ? cost_vec_r : {DMAX*5{1'b0}};

    always @(posedge clk) begin
        if (!rst_n) begin
            box_v_r <= 1'b0; box_x_r <= 12'd0; box_y_r <= 12'd0;
            for (r_i = 0; r_i < 5; r_i = r_i + 1)
                for (c_i = 0; c_i < 5; c_i = c_i + 1)
                    cw[r_i][c_i] <= {DMAX*5{1'b0}};
        end else if (box_step) begin
            box_v_r <= box_emit_pre && (box_cy_pre < IMG_H);
            box_x_r <= box_cx_pre;
            box_y_r <= box_cy_pre;

            for (r_i = 0; r_i < 5; r_i = r_i + 1)
                for (c_i = 0; c_i < 4; c_i = c_i + 1)
                    cw[r_i][c_i] <= cw[r_i][c_i + 1];

            cw[4][4] <= cost_in_mux;
            cw[3][4] <= cb_lb3[bx_wr_eff];
            cw[2][4] <= cb_lb2[bx_wr_eff];
            cw[1][4] <= cb_lb1[bx_wr_eff];
            cw[0][4] <= cb_lb0[bx_wr_eff];

            cb_lb0[bx_wr_eff] <= cb_lb1[bx_wr_eff];
            cb_lb1[bx_wr_eff] <= cb_lb2[bx_wr_eff];
            cb_lb2[bx_wr_eff] <= cb_lb3[bx_wr_eff];
            cb_lb3[bx_wr_eff] <= cost_in_mux;
        end else begin
            box_v_r <= 1'b0;
        end
    end

    // 5x5 求和 + WTA (使用独立循环下标防止多 always @(*) 零时刻互锁振荡)
    reg [9:0] best_sum;
    reg [7:0] best_d;
    reg [9:0] sum_d;
    reg [DMAX*5-1:0] tmp_vec;
    integer bd_i, b_dy, b_dx, b_ny, b_nx;
    always @(*) begin
        best_sum = 10'd1023;
        best_d   = 8'd0;
        for (bd_i = 0; bd_i < DMAX; bd_i = bd_i + 1) begin
            sum_d = 10'd0;
            for (b_dy = -2; b_dy <= 2; b_dy = b_dy + 1) begin
                for (b_dx = -2; b_dx <= 2; b_dx = b_dx + 1) begin
                    b_ny = $signed({1'b0, box_y_r}) + b_dy;
                    b_nx = $signed({1'b0, box_x_r}) + b_dx;
                    if (b_ny >= 0 && b_ny < IMG_H && b_nx >= 0 && b_nx < IMG_W) begin
                        tmp_vec = cw[b_dy + 2][b_dx + 2];
                        sum_d   = sum_d + {5'd0, tmp_vec[bd_i*5 +: 5]};
                    end
                end
            end
            if (sum_d < best_sum) begin
                best_sum = sum_d;
                best_d   = bd_i[7:0];
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid    <= 1'b0;
            out_sof      <= 1'b0;
            out_eol      <= 1'b0;
            out_disp_int <= 8'd0;
            out_disp_q4  <= 16'd0;
        end else begin
            out_valid    <= box_v_r;
            out_sof      <= box_v_r && (box_x_r == 12'd0) && (box_y_r == 12'd0);
            out_eol      <= box_v_r && (box_x_r == IMG_W - 1);
            out_disp_int <= best_d;
            out_disp_q4  <= {4'd0, best_d, 4'd0};
        end
    end
endmodule
