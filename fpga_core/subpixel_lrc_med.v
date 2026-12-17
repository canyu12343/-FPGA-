// =============================================================================
// subpixel_lrc_med.v — 成员 B: Phase 2B 后处理全链路
//   1) WTA + 1/16 抛物线亚像素 (无硬件除法器, 纯移位比较实现 U7.4 四舍五入)
//   2) 零额外代价流式反向 LRC 左右一致性检查 (16'hFFFF 无效标记)
//   3) 5x5 零填充抗噪中值滤波 (利用 16'hFFFF 为 uint16 最大值实现 5 级流水奇偶排序网络)
//   4) 实时无效像素统计计数器 out_invalid_cnt
// =============================================================================
module subpixel_lrc_med #(
    parameter IMG_W      = 640,
    parameter IMG_H      = 480,
    parameter DMAX       = 128,
    parameter LRC_THRESH = 1
)(
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   in_valid,
    input  wire                   in_sof,
    input  wire                   in_eol,
    input  wire [DMAX*10-1:0]     in_s_vec,

    output reg                    out_valid,
    output reg                    out_sof,
    output reg                    out_eol,
    output reg  [15:0]            out_raw_q4,
    output reg  [15:0]            out_disp_q4,
    output reg  [19:0]            out_invalid_cnt
);
    localparam [15:0] INVALID_Q4 = 16'hFFFF;

    // -------------------------------------------------------------------------
    // Stage 1: WTA + 1/16 抛物线亚像素 (组合计算 + 1 拍打拍输出)
    // -------------------------------------------------------------------------
    reg [11:0] in_x, in_y;
    wire [11:0] cur_x = (in_valid && in_sof) ? 12'd0 : in_x;
    wire [11:0] cur_y = (in_valid && in_sof) ? 12'd0 : in_y;

    always @(posedge clk) begin
        if (!rst_n) begin
            in_x <= 12'd0; in_y <= 12'd0;
        end else if (in_valid) begin
            if (cur_x == IMG_W - 1) begin
                in_x <= 12'd0;
                in_y <= (cur_y == IMG_H - 1) ? 12'd0 : (cur_y + 12'd1);
            end else begin
                in_x <= cur_x + 12'd1;
                in_y <= cur_y;
            end
        end
    end

    integer d_i;
    reg [9:0]  wta_min_c;
    reg [7:0]  wta_best_d;
    reg [9:0]  s_cur;
    always @(*) begin
        wta_min_c  = 10'd1023;
        wta_best_d = 8'd0;
        for (d_i = 0; d_i < DMAX; d_i = d_i + 1) begin
            s_cur = in_s_vec[d_i*10 +: 10];
            if (s_cur < wta_min_c) begin
                wta_min_c  = s_cur;
                wta_best_d = d_i[7:0];
            end
        end
    end

    // 抛物线无除法 subpixel: mag = (16*|num| + (den>>1)) / den, 范围 [0..8]
    reg [9:0]  cm_w, c0_w, cp_w;
    reg signed [11:0] num_s;
    reg [11:0] abs_num_w, den_w;
    reg [15:0] lhs_w;
    reg [3:0]  mag_w;
    reg signed [15:0] disp_q4_calc;

    always @(*) begin
        cm_w = (wta_best_d > 0)          ? in_s_vec[(wta_best_d - 1)*10 +: 10] : 10'd0;
        c0_w = in_s_vec[wta_best_d*10 +: 10];
        cp_w = (wta_best_d < DMAX - 1)   ? in_s_vec[(wta_best_d + 1)*10 +: 10] : 10'd0;
        if (wta_best_d > 0 && wta_best_d < DMAX - 1) begin
            num_s     = $signed({2'b00, cm_w}) - $signed({2'b00, cp_w});
            abs_num_w = (num_s < 0) ? (-num_s) : num_s;
            den_w     = ({2'b00, cm_w} + {2'b00, cp_w} - ({1'b0, c0_w, 1'b0})) << 1;
            if (den_w == 12'd0) begin
                mag_w = 4'd0;
            end else begin
                lhs_w = ({abs_num_w, 4'd0}) + {5'd0, den_w[11:1]};
                if      (lhs_w >= ({1'b0, den_w, 3'b000}))                          mag_w = 4'd8;
                else if (lhs_w >= ({2'b00, den_w, 2'b00} + {3'b0, den_w, 1'b0} + {4'b0, den_w})) mag_w = 4'd7;
                else if (lhs_w >= ({2'b00, den_w, 2'b00} + {3'b0, den_w, 1'b0}))   mag_w = 4'd6;
                else if (lhs_w >= ({2'b00, den_w, 2'b00} + {4'b0, den_w}))         mag_w = 4'd5;
                else if (lhs_w >= ({2'b00, den_w, 2'b00}))                         mag_w = 4'd4;
                else if (lhs_w >= ({3'b0, den_w, 1'b0} + {4'b0, den_w}))           mag_w = 4'd3;
                else if (lhs_w >= ({3'b0, den_w, 1'b0}))                           mag_w = 4'd2;
                else if (lhs_w >= {4'b0, den_w})                                   mag_w = 4'd1;
                else                                                               mag_w = 4'd0;
            end
            if (num_s >= 0)
                disp_q4_calc = $signed({4'd0, wta_best_d, 4'd0}) + $signed({12'd0, mag_w});
            else
                disp_q4_calc = $signed({4'd0, wta_best_d, 4'd0}) - $signed({12'd0, mag_w});
            if (disp_q4_calc < 0)
                disp_q4_calc = 16'sd0;
            else if (disp_q4_calc > ((DMAX << 4) - 1))
                disp_q4_calc = ((DMAX << 4) - 1);
        end else begin
            disp_q4_calc = $signed({4'd0, wta_best_d, 4'd0});
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2: 反向对角线 LRC 追踪器 + 双行乒乓 LRC 判决缓存
    // -------------------------------------------------------------------------
    // 维护 DMAX 级斜线移位链: 在第 k 级跟踪当前像素对应 xr = cur_x - k 的右目最优视差
    reg [9:0]  diag_cost [0:DMAX-1];
    reg [7:0]  diag_d    [0:DMAX-1];
    reg [11:0] diag_xr   [0:DMAX-1];
    reg [11:0] diag_yr   [0:DMAX-1];
    reg        diag_v    [0:DMAX-1];

    // 左目行缓冲与右目行缓冲 (双组乒乓 row_buf_sel 防止背靠背行读写踩踏)
    reg        wr_bank, rd_bank;
    reg [7:0]  l_disp_buf [0:1][0:IMG_W-1];
    reg [15:0] l_q4_buf   [0:1][0:IMG_W-1];
    reg [7:0]  r_disp_buf [0:1][0:IMG_W-1];
    reg        r_row_bank [0:DMAX-1];

    // 最后一行结束时需排空 DMAX-1 拍斜线链 + IMG_W 拍读出缓存
    reg [15:0] lrc_drain;
    wire diag_step = in_valid || (lrc_drain != 16'd0);

    integer k_i;
    reg [9:0] cand_c;
    reg       same_row_w;

    // 随输入推进左图行写入并同步完成反向 LRC 斜线比较
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_bank   <= 1'b0;
            lrc_drain <= 16'd0;
            for (k_i = 0; k_i < DMAX; k_i = k_i + 1) begin
                diag_cost[k_i]  <= 10'd1023;
                diag_d[k_i]     <= 8'd0;
                diag_xr[k_i]    <= 12'd0;
                diag_yr[k_i]    <= 12'd0;
                diag_v[k_i]     <= 1'b0;
                r_row_bank[k_i] <= 1'b0;
            end
        end else begin
            if (in_valid) begin
                l_disp_buf[wr_bank][cur_x] <= wta_best_d;
                l_q4_buf[wr_bank][cur_x]   <= disp_q4_calc[15:0];
                if (cur_x == IMG_W - 1) begin
                    wr_bank <= ~wr_bank;
                    if (cur_y == IMG_H - 1)
                        lrc_drain <= DMAX[15:0] + IMG_W[15:0] + 16'd8;
                end else if (in_sof) begin
                    lrc_drain <= 16'd0;
                end
            end else if (lrc_drain != 16'd0) begin
                lrc_drain <= lrc_drain - 16'd1;
            end

            if (diag_step) begin
                // slot 0 对应当前新起点的 xr = cur_x (仅当 in_valid 且同在输入时刻)
                diag_v[0]     <= in_valid;
                diag_xr[0]    <= cur_x;
                diag_yr[0]    <= cur_y;
                r_row_bank[0] <= wr_bank;
                diag_cost[0]  <= in_valid ? in_s_vec[9:0] : 10'd1023;
                diag_d[0]     <= 8'd0;

                for (k_i = 1; k_i < DMAX; k_i = k_i + 1) begin
                    diag_v[k_i]     <= diag_v[k_i - 1];
                    diag_xr[k_i]    <= diag_xr[k_i - 1];
                    diag_yr[k_i]    <= diag_yr[k_i - 1];
                    r_row_bank[k_i] <= r_row_bank[k_i - 1];
                    same_row_w = in_valid && diag_v[k_i - 1] && (cur_y == diag_yr[k_i - 1]) && (cur_x >= diag_xr[k_i - 1]);
                    cand_c     = in_s_vec[k_i*10 +: 10];
                    if (same_row_w && (cand_c < diag_cost[k_i - 1])) begin
                        diag_cost[k_i] <= cand_c;
                        diag_d[k_i]    <= k_i[7:0];
                    end else begin
                        diag_cost[k_i] <= diag_cost[k_i - 1];
                        diag_d[k_i]    <= diag_d[k_i - 1];
                    end
                end

                // 斜线链末级输出并写入对应的右目视差行缓存
                if (diag_v[DMAX - 1]) begin
                    r_disp_buf[r_row_bank[DMAX - 1]][diag_xr[DMAX - 1]] <= diag_d[DMAX - 1];
                end
            end
        end
    end

    // 当一行全部完成反向对角扫描 (diag_v[DMAX-1] && diag_xr[DMAX-1] == IMG_W - 1) 时触发该行 LRC 输出扫描
    reg        row_ready_pend [0:1];
    reg [11:0] row_ready_y    [0:1];
    reg        lrc_rd_act;
    reg        lrc_rd_bank;
    reg [11:0] lrc_rd_x, lrc_rd_y;

    // 读出状态机: 用队列标志支持背靠背连续行
    reg [1:0]  done_fifo_cnt;
    reg        done_bank_q [0:3];
    reg [11:0] done_y_q    [0:3];
    reg [1:0]  dq_wp, dq_rp;
    wire row_done_pulse = diag_step && diag_v[DMAX - 1] && (diag_xr[DMAX - 1] == IMG_W - 1);

    always @(posedge clk) begin
        if (!rst_n) begin
            done_fifo_cnt <= 2'd0; dq_wp <= 2'd0; dq_rp <= 2'd0;
            lrc_rd_act <= 1'b0; lrc_rd_bank <= 1'b0; lrc_rd_x <= 12'd0; lrc_rd_y <= 12'd0;
        end else begin
            if (row_done_pulse) begin
                done_bank_q[dq_wp] <= r_row_bank[DMAX - 1];
                done_y_q[dq_wp]    <= diag_yr[DMAX - 1];
                dq_wp              <= dq_wp + 2'd1;
            end

            if (!lrc_rd_act) begin
                if (done_fifo_cnt != 2'd0 || row_done_pulse) begin
                    lrc_rd_act  <= 1'b1;
                    lrc_rd_x    <= 12'd0;
                    if (done_fifo_cnt != 2'd0) begin
                        lrc_rd_bank <= done_bank_q[dq_rp];
                        lrc_rd_y    <= done_y_q[dq_rp];
                        dq_rp       <= dq_rp + 2'd1;
                    end else begin
                        lrc_rd_bank <= r_row_bank[DMAX - 1];
                        lrc_rd_y    <= diag_yr[DMAX - 1];
                        dq_rp       <= dq_rp + 2'd1;
                    end
                end
            end else begin
                if (lrc_rd_x == IMG_W - 1) begin
                    if ((done_fifo_cnt + (row_done_pulse ? 2'd1 : 2'd0)) > 2'd0) begin
                        lrc_rd_x <= 12'd0;
                        if (done_fifo_cnt != 2'd0) begin
                            lrc_rd_bank <= done_bank_q[dq_rp];
                            lrc_rd_y    <= done_y_q[dq_rp];
                            dq_rp       <= dq_rp + 2'd1;
                        end else begin
                            lrc_rd_bank <= r_row_bank[DMAX - 1];
                            lrc_rd_y    <= diag_yr[DMAX - 1];
                            dq_rp       <= dq_rp + 2'd1;
                        end
                    end else begin
                        lrc_rd_act <= 1'b0;
                        lrc_rd_x   <= 12'd0;
                    end
                end else begin
                    lrc_rd_x <= lrc_rd_x + 12'd1;
                end
            end

            case ({row_done_pulse, (!lrc_rd_act && (done_fifo_cnt != 2'd0 || row_done_pulse)) ||
                                   (lrc_rd_act && lrc_rd_x == IMG_W - 1 && (done_fifo_cnt != 2'd0 || row_done_pulse))})
                2'b10: done_fifo_cnt <= done_fifo_cnt + 2'd1;
                2'b01: done_fifo_cnt <= done_fifo_cnt - 2'd1;
                default: ;
            endcase
        end
    end

    // 读取缓存完成 LRC 一致性判决并输出 raw_q4 流
    reg        raw_v_r;
    reg [11:0] raw_x_r, raw_y_r;
    reg [15:0] raw_q4_r;

    wire [7:0]  dl_cur = l_disp_buf[lrc_rd_bank][lrc_rd_x];
    wire [15:0] dq4_cur = l_q4_buf[lrc_rd_bank][lrc_rd_x];
    wire [11:0] xr_lrc = (lrc_rd_x >= {4'd0, dl_cur}) ? (lrc_rd_x - {4'd0, dl_cur}) : 12'd0;
    wire [7:0]  dr_cur = r_disp_buf[lrc_rd_bank][xr_lrc];
    wire [7:0]  lrc_diff = (dl_cur >= dr_cur) ? (dl_cur - dr_cur) : (dr_cur - dl_cur);
    wire        lrc_ok = (lrc_rd_x >= {4'd0, dl_cur}) && (dl_cur > 8'd0) && (lrc_diff <= LRC_THRESH[7:0]);

    always @(posedge clk) begin
        if (!rst_n) begin
            raw_v_r <= 1'b0; raw_x_r <= 12'd0; raw_y_r <= 12'd0; raw_q4_r <= INVALID_Q4;
        end else begin
            raw_v_r  <= lrc_rd_act;
            raw_x_r  <= lrc_rd_x;
            raw_y_r  <= lrc_rd_y;
            raw_q4_r <= lrc_ok ? dq4_cur : INVALID_Q4;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3: 5x5 抗噪中值滤波 (4 行缓存 + 5 级流水 25 元素奇偶排序网络)
    // -------------------------------------------------------------------------
    localparam MED_LAG = 2 * IMG_W + 2;
    reg [15:0] med_drain;
    wire med_step = raw_v_r || (med_drain != 16'd0);
    reg [31:0] med_cnt;
    reg [11:0] med_wr_x;

    always @(posedge clk) begin
        if (!rst_n) begin
            med_drain <= 16'd0; med_cnt <= 32'd0; med_wr_x <= 12'd0;
        end else if (raw_v_r && (raw_x_r == 12'd0) && (raw_y_r == 12'd0)) begin
            med_cnt   <= 32'd1;
            med_wr_x  <= (IMG_W > 1) ? 12'd1 : 12'd0;
            med_drain <= 16'd0;
        end else if (med_step) begin
            med_cnt  <= med_cnt + 32'd1;
            med_wr_x <= (med_wr_x == IMG_W - 1) ? 12'd0 : (med_wr_x + 12'd1);
            if (raw_v_r && (raw_x_r == IMG_W - 1) && (raw_y_r == IMG_H - 1))
                med_drain <= MED_LAG[15:0];
            else if (!raw_v_r && (med_drain != 16'd0))
                med_drain <= med_drain - 16'd1;
        end
    end

    wire [31:0] mstep_cur = (raw_v_r && raw_x_r == 12'd0 && raw_y_r == 12'd0) ? 32'd0 : med_cnt;
    wire [11:0] mwr_x_eff = (raw_v_r && raw_x_r == 12'd0 && raw_y_r == 12'd0) ? 12'd0 : med_wr_x;
    wire med_emit_pre = med_step && (mstep_cur >= MED_LAG);
    wire [31:0] med_lin = med_emit_pre ? (mstep_cur - MED_LAG) : 32'd0;
    wire [11:0] med_cx_pre = med_lin % IMG_W;
    wire [11:0] med_cy_pre = med_lin / IMG_W;

    reg [15:0] mlb0 [0:IMG_W-1];
    reg [15:0] mlb1 [0:IMG_W-1];
    reg [15:0] mlb2 [0:IMG_W-1];
    reg [15:0] mlb3 [0:IMG_W-1];
    reg [15:0] mw [0:4][0:4];
    reg [15:0] raw_delayed;

    reg        mw_v_r;
    reg [11:0] mw_x_r, mw_y_r;
    integer r_i, c_i;
    wire [15:0] med_in_mux = raw_v_r ? raw_q4_r : INVALID_Q4;

    always @(posedge clk) begin
        if (!rst_n) begin
            mw_v_r <= 1'b0; mw_x_r <= 12'd0; mw_y_r <= 12'd0; raw_delayed <= INVALID_Q4;
            for (r_i = 0; r_i < 5; r_i = r_i + 1)
                for (c_i = 0; c_i < 5; c_i = c_i + 1)
                    mw[r_i][c_i] <= INVALID_Q4;
        end else if (med_step) begin
            mw_v_r      <= med_emit_pre && (med_cy_pre < IMG_H);
            mw_x_r      <= med_cx_pre;
            mw_y_r      <= med_cy_pre;
            for (r_i = 0; r_i < 5; r_i = r_i + 1)
                for (c_i = 0; c_i < 4; c_i = c_i + 1)
                    mw[r_i][c_i] <= mw[r_i][c_i + 1];
            mw[4][4] <= med_in_mux;
            mw[3][4] <= mlb3[mwr_x_eff];
            mw[2][4] <= mlb2[mwr_x_eff];
            mw[1][4] <= mlb1[mwr_x_eff];
            mw[0][4] <= mlb0[mwr_x_eff];

            mlb0[mwr_x_eff] <= mlb1[mwr_x_eff];
            mlb1[mwr_x_eff] <= mlb2[mwr_x_eff];
            mlb2[mwr_x_eff] <= mlb3[mwr_x_eff];
            mlb3[mwr_x_eff] <= med_in_mux;
            raw_delayed     <= mw[2][2]; // mw[2][2] 滞后 1 拍与 mw_x_r/mw_y_r 对齐后的 raw 相同，实际直接用门控中心即可
        end else begin
            mw_v_r <= 1'b0;
        end
    end

    // 提取门控后的 25 元素窗口，并执行 5 级流水奇偶排序网络 (5 级 * 每级 5 轮 = 25 轮 -> 严格全序)
    reg [15:0] st_arr [0:5][0:24];
    reg [4:0]  st_vcnt [0:5];
    reg        st_v    [0:5];
    reg [11:0] st_x    [0:5];
    reg [11:0] st_y    [0:5];
    reg [15:0] st_raw  [0:5];

    integer dy, dx, ny, nx, idx25, ph, p_i;
    reg [15:0] tmp_arr [0:24];
    reg [15:0] sw_tmp;
    reg [4:0]  vc_init;

    always @(*) begin
        idx25   = 0;
        vc_init = 5'd0;
        for (dy = -2; dy <= 2; dy = dy + 1) begin
            for (dx = -2; dx <= 2; dx = dx + 1) begin
                ny = $signed({1'b0, mw_y_r}) + dy;
                nx = $signed({1'b0, mw_x_r}) + dx;
                if (ny >= 0 && ny < IMG_H && nx >= 0 && nx < IMG_W)
                    tmp_arr[idx25] = mw[dy + 2][dx + 2];
                else
                    tmp_arr[idx25] = INVALID_Q4;
                if (tmp_arr[idx25] != INVALID_Q4)
                    vc_init = vc_init + 5'd1;
                idx25 = idx25 + 1;
            end
        end
    end

    // 5 级流水排序函数辅助 (每级运行 5 轮奇偶交换)
    integer st_idx;
    reg [15:0] work [0:24];
    always @(posedge clk) begin
        if (!rst_n) begin
            for (st_idx = 0; st_idx < 6; st_idx = st_idx + 1) begin
                st_v[st_idx]    <= 1'b0;
                st_vcnt[st_idx] <= 5'd0;
                st_x[st_idx]    <= 12'd0;
                st_y[st_idx]    <= 12'd0;
                st_raw[st_idx]  <= INVALID_Q4;
                for (idx25 = 0; idx25 < 25; idx25 = idx25 + 1)
                    st_arr[st_idx][idx25] <= INVALID_Q4;
            end
        end else begin
            // Stage 0 锁存 25 个门控窗口元素
            st_v[0]    <= mw_v_r;
            st_vcnt[0] <= vc_init;
            st_x[0]    <= mw_x_r;
            st_y[0]    <= mw_y_r;
            st_raw[0]  <= mw[2][2];
            for (idx25 = 0; idx25 < 25; idx25 = idx25 + 1)
                st_arr[0][idx25] <= tmp_arr[idx25];

            // Stage 1..5: 每级完成 5 轮 Odd-Even Compare-Swap, 总共 25 轮确保 25 元素完全有序
            for (st_idx = 1; st_idx <= 5; st_idx = st_idx + 1) begin
                st_v[st_idx]    <= st_v[st_idx - 1];
                st_vcnt[st_idx] <= st_vcnt[st_idx - 1];
                st_x[st_idx]    <= st_x[st_idx - 1];
                st_y[st_idx]    <= st_y[st_idx - 1];
                st_raw[st_idx]  <= st_raw[st_idx - 1];
                for (idx25 = 0; idx25 < 25; idx25 = idx25 + 1)
                    work[idx25] = st_arr[st_idx - 1][idx25];
                for (ph = 0; ph < 5; ph = ph + 1) begin
                    if (((st_idx - 1) * 5 + ph) & 1) begin
                        for (p_i = 1; p_i < 24; p_i = p_i + 2) begin
                            if (work[p_i] > work[p_i + 1]) begin
                                sw_tmp       = work[p_i];
                                work[p_i]    = work[p_i + 1];
                                work[p_i + 1] = sw_tmp;
                            end
                        end
                    end else begin
                        for (p_i = 0; p_i < 24; p_i = p_i + 2) begin
                            if (work[p_i] > work[p_i + 1]) begin
                                sw_tmp       = work[p_i];
                                work[p_i]    = work[p_i + 1];
                                work[p_i + 1] = sw_tmp;
                            end
                        end
                    end
                end
                for (idx25 = 0; idx25 < 25; idx25 = idx25 + 1)
                    st_arr[st_idx][idx25] <= work[idx25];
            end
        end
    end

    // 输出阶段 + 帧内无效点实时计数
    wire [15:0] final_med = (st_vcnt[5] >= 5'd5) ? st_arr[5][st_vcnt[5] >> 1] : INVALID_Q4;
    wire        final_sof = st_v[5] && (st_x[5] == 12'd0) && (st_y[5] == 12'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid       <= 1'b0;
            out_sof         <= 1'b0;
            out_eol         <= 1'b0;
            out_raw_q4      <= INVALID_Q4;
            out_disp_q4     <= INVALID_Q4;
            out_invalid_cnt <= 20'd0;
        end else begin
            out_valid   <= st_v[5];
            out_sof     <= final_sof;
            out_eol     <= st_v[5] && (st_x[5] == IMG_W - 1);
            out_raw_q4  <= st_raw[5];
            out_disp_q4 <= final_med;
            if (st_v[5]) begin
                if (final_sof)
                    out_invalid_cnt <= (final_med == INVALID_Q4) ? 20'd1 : 20'd0;
                else if (final_med == INVALID_Q4)
                    out_invalid_cnt <= out_invalid_cnt + 20'd1;
            end
        end
    end
endmodule
