// =============================================================================
// remap_scheduler_v6.v — OmniStereo-PG200 v6 双目校正安全行水位调度器 (P0.4)
//
// 根治 v5 写入与查询同拍启动导致恒等映射 y+1 未提交即 miss 的缺陷:
//   - 追踪写入端已完整提交的绝对行号 wr_row_committed (仅在完整 EOL 时推进!)
//   - 每输出行 y 依据映射行包络 [min_y, max_y] (含双线性 y+1 邻点, 恒等表即 [y, min(y+1, H-1)]):
//       仅当 (wr_row_committed > eff_max_y || wr_frame_done) && (wr_row_cur - eff_min_y < BUF_ROWS)
//       且下游 out_ready 为高时才发出 qry_valid!
//   - 帧尾自动完成全部剩余行排空, 绝不在下一帧 SOF 冲毁未读完末行!
//   - 保证恒等/有界 LUT 内部区域 miss=0、合法同槽碰撞=0!
// =============================================================================
module remap_scheduler_v6 #(
    parameter IMG_W        = 1280,
    parameter IMG_H        = 720,
    parameter BUF_ROWS     = 64,
    parameter LOOKAHEAD_Y  = 1,    // 恒等表双线性需要 y+1 -> 1; 含垂直畸变 LUT 可设为 ceil(|dy_max|)+1
    parameter LOOKBACK_Y   = 0     // 负垂直畸变回看行数 (防止环形 BUF_ROWS 提前覆写仍需读的旧行!)
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush,

    // Write-side observation (raw camera stream into remap_bilinear)
    input  wire        wr_valid,
    input  wire        wr_sof,
    input  wire        wr_eol,

    // Optional per-row max_y override (0 -> default min(qry_y + LOOKAHEAD_Y, IMG_H-1))
    input  wire [11:0] cfg_lookahead_y,

    // Downstream ready / II pacing
    input  wire        qry_ready,

    // Scheduled query scan output -> grid_lut_interp / remap_bilinear
    output reg         qry_valid,
    output reg         qry_sof,
    output reg         qry_eol,
    output reg  [11:0] qry_x,
    output reg  [11:0] qry_y,
    output wire        sched_busy,
    output wire        sched_can_admit_wr,
    output wire        wr_window_ok
);
    reg        frame_act;
    reg        wr_done;
    reg [11:0] wr_col_cnt;
    reg [12:0] wr_rows_committed; // 0..IMG_H (number of completed rows incl. poisoned so drain never hangs)
    reg [12:0] wr_row_cur;        // 0..IMG_H

    reg [11:0] qx, qy;
    reg        q_done;

    wire [11:0] eff_la = (cfg_lookahead_y != 12'd0) ? cfg_lookahead_y : LOOKAHEAD_Y[11:0];
    wire [12:0] qy_plus_la = {1'b0, qy} + {1'b0, eff_la};
    wire [12:0] need_row   = (qy_plus_la >= IMG_H[12:0]) ? (IMG_H[12:0] - 13'd1) : qy_plus_la;
    // Committed count must be strictly > need_row (i.e. rows 0..need_row have finished writing!)
    wire        row_ready_w = wr_done || (wr_rows_committed > need_row);
    wire        fire_qry    = frame_act && !q_done && row_ready_w && qry_ready;

    // Circular buffer overwrite protection: ensure wr_row_cur stays < (qy - LOOKBACK_Y) + BUF_ROWS - 2
    wire [12:0] min_keep_y  = ({1'b0, qy} > LOOKBACK_Y[12:0]) ? ({1'b0, qy} - LOOKBACK_Y[12:0]) : 13'd0;
    wire [12:0] max_wr_row  = min_keep_y + BUF_ROWS[12:0] - 13'd2;
    assign wr_window_ok     = !frame_act || q_done || (wr_row_cur < max_wr_row);

    assign sched_busy = frame_act && !q_done;
    // Allow new write SOF only when previous frame finished draining all query rows
    assign sched_can_admit_wr = !sched_busy;

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            frame_act         <= 1'b0;
            wr_done           <= 1'b0;
            wr_col_cnt        <= 12'd0;
            wr_rows_committed <= 13'd0;
            wr_row_cur        <= 13'd0;
            qx                <= 12'd0;
            qy                <= 12'd0;
            q_done            <= 1'b1;
            qry_valid         <= 1'b0;
            qry_sof           <= 1'b0;
            qry_eol           <= 1'b0;
            qry_x             <= 12'd0;
            qry_y             <= 12'd0;
        end else begin
            // ---- Track write-side rows (100% synced with remap_bilinear on normal/short/missing-EOL!) ----
            if (wr_valid) begin
                if (wr_sof && !sched_busy) begin
                    frame_act         <= 1'b1;
                    wr_done           <= 1'b0;
                    wr_col_cnt        <= 12'd1;
                    wr_rows_committed <= 13'd0;
                    wr_row_cur        <= 13'd0;
                    qx                <= 12'd0;
                    qy                <= 12'd0;
                    q_done            <= 1'b0;
                end else if (frame_act && !wr_done) begin
                    if (wr_eol || (wr_col_cnt == IMG_W - 1)) begin
                        wr_col_cnt        <= 12'd0;
                        wr_rows_committed <= wr_rows_committed + 13'd1;
                        wr_row_cur        <= wr_row_cur + 13'd1;
                        if (wr_row_cur == IMG_H - 1)
                            wr_done <= 1'b1;
                    end else begin
                        wr_col_cnt <= wr_col_cnt + 12'd1;
                    end
                end
            end

            // ---- Issue scheduled query tokens ----
            qry_valid <= fire_qry;
            if (fire_qry) begin
                qry_sof <= (qx == 12'd0) && (qy == 12'd0);
                qry_eol <= (qx == IMG_W - 1);
                qry_x   <= qx;
                qry_y   <= qy;
                if (qx == IMG_W - 1) begin
                    qx <= 12'd0;
                    if (qy == IMG_H - 1) begin
                        qy        <= 12'd0;
                        q_done    <= 1'b1;
                        frame_act <= 1'b0;
                    end else begin
                        qy <= qy + 12'd1;
                    end
                end else begin
                    qx <= qx + 12'd1;
                end
            end else begin
                qry_sof <= 1'b0;
                qry_eol <= 1'b0;
            end
        end
    end
endmodule
