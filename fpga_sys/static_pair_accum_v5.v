// =============================================================================
// static_pair_accum_v5.v — OmniStereo-PG200 v5 运动感知双目匹配前八帧融合引擎 (P2.1)
//
// 规格:
//   - 双眼各自 8 帧 Y8 累加器 (u11), 输出四舍五入 (sum + 4) >> 3
//   - DDR3 每像素每眼 16-bit 读写接口 (720p 双目累加一页 = 3.6864 MB)
//   - 16x16 块 SAD 运动检测 + 曝光跳变 + frame_id 不连续 + calib_id/cfg_epoch 变化检测:
//       任一触发立即清空累加历史 (accum_cnt <= 0), 切回动态单帧直通 (零拖影!)
//   - 严格区分动态单帧模式 (out_is_fused=0) 与非重叠 8 帧融合完成帧 (out_is_fused=1, 30Hz 下 3.75 组/s!)
// =============================================================================
module static_pair_accum_v5 #(
    parameter IMG_W = 1280,
    parameter IMG_H = 720
)(
    input  wire        clk,
    input  wire        rst_n,

    // Mode & thresholds
    input  wire        cfg_static_en,       // 0=dynamic single-frame; 1=8-frame static pre-match fusion
    input  wire [15:0] cfg_blk_sad_thresh,  // 16x16 block SAD motion threshold (empty-scene calibrated)
    input  wire [15:0] cfg_exp_delta_max,   // max allowed exposure delta between consecutive frames

    // Frame metadata
    input  wire [31:0] in_frame_id,
    input  wire [15:0] in_cfg_epoch,
    input  wire [31:0] in_calib_id,
    input  wire [19:0] in_exposure,

    // Input raw/rectified dual Y8 stream
    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [7:0]  in_left_y,
    input  wire [7:0]  in_right_y,

    // DDR3 16-bit/eye read-modify-write accumulation buffer interface
    input  wire [15:0] ddr_rd_acc_l,        // {prev_y[7:0]} or {5'd0, acc_sum[10:0]}
    input  wire [15:0] ddr_rd_acc_r,
    input  wire [7:0]  ddr_rd_ref_l,        // frame-0 reference Y8 for 16x16 block SAD motion check
    input  wire [7:0]  ddr_rd_ref_r,
    output reg         ddr_wr_en,
    output reg  [19:0] ddr_wr_addr,
    output reg  [15:0] ddr_wr_acc_l,
    output reg  [15:0] ddr_wr_acc_r,

    // Output dual Y8 stream (either dynamic single frame or 8-frame fused average!)
    output reg         out_valid,
    output reg         out_sof,
    output reg         out_eol,
    output reg  [7:0]  out_left_y,
    output reg  [7:0]  out_right_y,
    output reg         out_is_fused,        // 1 ONLY when non-overlapping 8-frame burst completed cleanly!
    output reg  [2:0]  out_accum_cnt,       // 0..7 frames accumulated
    output reg         out_motion_abort,    // sticky-per-frame motion/param abort indicator
    output reg  [3:0]  out_abort_reason     // [3]=motion, [2]=exp_jump, [1]=fid_jump, [0]=cfg/calib_chg
);
    localparam integer BLK_COLS = (IMG_W + 15) / 16;

    reg [2:0]  acc_cnt;
    reg [31:0] last_fid, last_calib;
    reg [15:0] last_epoch;
    reg [19:0] last_exp;
    reg        have_prev;
    reg        frame_aborted;
    reg [3:0]  abort_reas_r;

    reg [11:0] cur_x, cur_y;
    reg [19:0] pix_addr;

    // 16x16 block SAD accumulation across 16 rows (sync BRAM row of block SADs)
    (* syn_ramstyle = "block_ram" *) reg [15:0] blk_sad_ram [0:BLK_COLS-1];
    reg [15:0] cur_blk_sad;
    wire [7:0] blk_col = cur_x[11:4];

    wire [7:0] abs_dl = (in_left_y  >= ddr_rd_ref_l) ? (in_left_y  - ddr_rd_ref_l) : (ddr_rd_ref_l - in_left_y);
    wire [7:0] abs_dr = (in_right_y >= ddr_rd_ref_r) ? (in_right_y - ddr_rd_ref_r) : (ddr_rd_ref_r - in_right_y);
    wire [8:0] pix_sad = {1'b0, abs_dl} + {1'b0, abs_dr};

    wire [19:0] exp_diff = (in_exposure >= last_exp) ? (in_exposure - last_exp) : (last_exp - in_exposure);
    wire        sof_cfg_chg = have_prev && ((in_calib_id != last_calib) || (in_cfg_epoch != last_epoch));
    wire        sof_fid_jmp = have_prev && (in_frame_id != (last_fid + 32'd1));
    wire        sof_exp_jmp = have_prev && (exp_diff > {4'd0, cfg_exp_delta_max});
    wire        sof_reset_burst = !cfg_static_en || !have_prev || sof_cfg_chg || sof_fid_jmp || sof_exp_jmp || frame_aborted;

    wire [2:0]  eff_cnt   = in_sof ? (sof_reset_burst ? 3'd0 : acc_cnt) : acc_cnt;
    wire [10:0] base_l    = (eff_cnt == 3'd0) ? 11'd0 : ddr_rd_acc_l[10:0];
    wire [10:0] base_r    = (eff_cnt == 3'd0) ? 11'd0 : ddr_rd_acc_r[10:0];
    wire [10:0] new_sum_l = base_l + {3'd0, in_left_y};
    wire [10:0] new_sum_r = base_r + {3'd0, in_right_y};
    wire [11:0] rnd_l     = {1'b0, new_sum_l} + 12'd4;
    wire [11:0] rnd_r     = {1'b0, new_sum_r} + 12'd4;

    wire        is_8th_frame = cfg_static_en && (eff_cnt == 3'd7) && !frame_aborted;

    always @(posedge clk) begin
        if (!rst_n) begin
            acc_cnt <= 3'd0; have_prev <= 1'b0;
            last_fid <= 32'd0; last_calib <= 32'd0; last_epoch <= 16'd0; last_exp <= 20'd0;
            frame_aborted <= 1'b0; abort_reas_r <= 4'd0;
            cur_x <= 12'd0; cur_y <= 12'd0; pix_addr <= 20'd0;
            cur_blk_sad <= 16'd0;
            ddr_wr_en <= 1'b0; ddr_wr_addr <= 20'd0; ddr_wr_acc_l <= 16'd0; ddr_wr_acc_r <= 16'd0;
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_left_y <= 8'd0; out_right_y <= 8'd0;
            out_is_fused <= 1'b0; out_accum_cnt <= 3'd0;
            out_motion_abort <= 1'b0; out_abort_reason <= 4'd0;
        end else begin
            ddr_wr_en <= 1'b0;
            out_valid <= in_valid;

            if (in_valid) begin
                out_sof <= in_sof;
                out_eol <= in_eol;

                if (in_sof) begin
                    cur_x    <= 12'd1;
                    cur_y    <= 12'd0;
                    pix_addr <= 20'd1;
                    have_prev  <= 1'b1;
                    last_fid   <= in_frame_id;
                    last_calib <= in_calib_id;
                    last_epoch <= in_cfg_epoch;
                    last_exp   <= in_exposure;
                    if (sof_reset_burst) begin
                        acc_cnt       <= 3'd0;
                        frame_aborted <= 1'b0;
                        abort_reas_r  <= {1'b0, sof_exp_jmp, sof_fid_jmp, sof_cfg_chg};
                    end else begin
                        frame_aborted <= 1'b0;
                        abort_reas_r  <= 4'd0;
                    end
                    cur_blk_sad <= (eff_cnt == 3'd0) ? 16'd0 : {7'd0, pix_sad};
                end else begin
                    pix_addr <= pix_addr + 20'd1;
                    if (in_eol || cur_x == IMG_W - 1) begin
                        cur_x <= 12'd0;
                        cur_y <= (cur_y == IMG_H - 1) ? 12'd0 : (cur_y + 12'd1);
                    end else begin
                        cur_x <= cur_x + 12'd1;
                    end

                    // 16x16 block SAD check when accumulating frames 1..7
                    if (eff_cnt != 3'd0 && cfg_static_en) begin
                        if (cur_x[3:0] == 4'd0)
                            cur_blk_sad <= (cur_y[3:0] == 4'd0) ? {7'd0, pix_sad} : (blk_sad_ram[blk_col] + {7'd0, pix_sad});
                        else
                            cur_blk_sad <= cur_blk_sad + {7'd0, pix_sad};

                        if (cur_x[3:0] == 4'd15) begin
                            blk_sad_ram[blk_col] <= cur_blk_sad + {7'd0, pix_sad};
                            if (cur_y[3:0] == 4'd15 && ((cur_blk_sad + {7'd0, pix_sad}) > cfg_blk_sad_thresh)) begin
                                frame_aborted   <= 1'b1;
                                abort_reas_r[3] <= 1'b1;
                            end
                        end
                    end
                end

                // DDR write-back of accumulated 11-bit sums (zeroed on 8th frame completion)
                ddr_wr_en    <= cfg_static_en;
                ddr_wr_addr  <= in_sof ? 20'd0 : pix_addr;
                ddr_wr_acc_l <= {5'd0, new_sum_l};
                ddr_wr_acc_r <= {5'd0, new_sum_r};

                // Output mux: dynamic single-frame vs clean 8-frame rounded average
                if (is_8th_frame) begin
                    out_left_y   <= rnd_l[10:3];
                    out_right_y  <= rnd_r[10:3];
                    out_is_fused <= 1'b1;
                end else begin
                    out_left_y   <= in_left_y;
                    out_right_y  <= in_right_y;
                    out_is_fused <= 1'b0;
                end
                out_accum_cnt    <= eff_cnt;
                out_motion_abort <= frame_aborted;
                out_abort_reason <= abort_reas_r;

                // End-of-frame counter update (non-overlapping 0..7 -> 0!)
                if ((cur_x == IMG_W - 1) && (cur_y == IMG_H - 1)) begin
                    if (!cfg_static_en || frame_aborted)
                        acc_cnt <= 3'd0;
                    else if (eff_cnt == 3'd7)
                        acc_cnt <= 3'd0;
                    else
                        acc_cnt <= eff_cnt + 3'd1;
                end
            end
        end
    end
endmodule
