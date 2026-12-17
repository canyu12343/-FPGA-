// =============================================================================
// static_pair_accum_v6.v — OmniStereo-PG200 v6 无回卷 u17 SAD + EOF 整帧原子提交引擎 (P0.4)
//
// 根治 v5 static_pair_accum_v5.v 三大缺陷:
//   1) 16x16 双目块 SAD 最大 256*(255+255)=130,560, 扩至 u17 (17-bit) 彻底杜绝 65536 回卷!
//      残块 (图宽/高非 16 整数倍) 按块内实际像素数归一缩放门限比较!
//   2) 组合 abort_next = frame_aborted | cur_blk_motion_hit | sof_fault, 末像素/末块触发
//      当拍即可拦截!
//   3) 全帧原子提交: 原始帧与累加页分离写入 DDR (真实 rd_req/rd_valid/wr_req/wr_ack/timeout 握手),
//      仅在 EOF + 最后 DDR 写确认 + 全部块投票完成后, 发出唯一整帧描述符
//      (commit_valid, commit_use_fused, commit_fid, commit_abort_reason),
//      严禁同一帧出现前半融合后半原图的撕裂混杂!
// =============================================================================
module static_pair_accum_v6 #(
    parameter IMG_W        = 1280,
    parameter IMG_H        = 720,
    parameter DDR_TIMEOUT  = 4096
)(
    input  wire        clk,
    input  wire        rst_n,

    // Mode & thresholds (latched atomically at SOF!)
    input  wire        cfg_static_en,
    input  wire [16:0] cfg_blk_sad_thresh, // u17! Supports up to 131071
    input  wire [15:0] cfg_exp_delta_max,

    // Frame metadata
    input  wire [31:0] in_frame_id,
    input  wire [15:0] in_cfg_epoch,
    input  wire [31:0] in_calib_id,
    input  wire [19:0] in_exposure,

    // Input dual Y8 stream
    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [7:0]  in_left_y,
    input  wire [7:0]  in_right_y,

    // Real handshaked DDR3 interface (accum page + raw page + frame-0 reference)
    // Combinational request on in_valid -> 1-cycle sync DDR read arrives aligned with s1_v!
    output wire        ddr_rd_req,
    output wire [19:0] ddr_rd_addr,
    input  wire        ddr_rd_valid,
    input  wire [15:0] ddr_rd_acc_l,
    input  wire [15:0] ddr_rd_acc_r,
    input  wire [7:0]  ddr_rd_ref_l,
    input  wire [7:0]  ddr_rd_ref_r,

    output reg         ddr_wr_req,
    output reg  [19:0] ddr_wr_addr,
    output reg  [15:0] ddr_wr_acc_l,
    output reg  [15:0] ddr_wr_acc_r,
    output reg  [7:0]  ddr_wr_raw_l,
    output reg  [7:0]  ddr_wr_raw_r,
    output reg         ddr_wr_save_ref,
    input  wire        ddr_wr_ack,

    // Whole-frame atomic commit descriptor (fires ONCE per frame AFTER EOF + all DDR acks!)
    output reg         commit_valid,
    output reg         commit_use_fused,    // 1 ONLY when non-overlapping 8-frame burst clean & acked!
    output reg  [31:0] commit_frame_id,
    output reg  [15:0] commit_cfg_epoch,
    output reg  [31:0] commit_calib_id,
    output reg  [2:0]  commit_accum_cnt,
    output reg         commit_aborted,
    output reg  [4:0]  commit_abort_reason  // [4]=ddr_to, [3]=motion, [2]=exp_jump, [1]=fid_jump, [0]=cfg/calib_chg
);
    localparam integer BLK_COLS = (IMG_W + 15) / 16;

    // SOF-latched per-frame config
    reg        lat_static_en;
    reg [16:0] lat_sad_thresh;
    reg [31:0] lat_fid, lat_calib;
    reg [15:0] lat_epoch;
    reg [19:0] lat_exp;

    // Inter-frame history
    reg [2:0]  acc_cnt;
    reg        have_prev;
    reg [31:0] prev_fid, prev_calib;
    reg [15:0] prev_epoch;
    reg [19:0] prev_exp;
    reg        prev_frame_aborted;

    // In-frame tracking
    reg        frame_act;
    reg        eof_seen;
    reg        frame_aborted;
    reg [4:0]  abort_reas;
    reg [11:0] cur_x, cur_y;
    reg [19:0] pix_addr;
    reg [15:0] wr_inflight;
    reg [15:0] ddr_to_cnt;

    // u17 block SAD BRAM (100% sync 1R1W!) + block pixel count BRAM for partial edge blocks
    (* syn_ramstyle = "block_ram" *) reg [16:0] blk_sad_ram [0:BLK_COLS-1];
    (* syn_ramstyle = "block_ram" *) reg [8:0]  blk_cnt_ram [0:BLK_COLS-1];

    // Stage 0 -> Stage 1 (sync BRAM read of previous row's block SAD)
    reg        s1_v, s1_sof, s1_eol, s1_eof;
    reg [11:0] s1_x, s1_y;
    reg [19:0] s1_addr;
    reg [7:0]  s1_l, s1_r;
    reg [2:0]  s1_eff_cnt;
    reg        s1_static_en;
    reg [16:0] s1_ram_sad;
    reg [8:0]  s1_ram_cnt;

    wire [19:0] exp_diff = (in_exposure >= prev_exp) ? (in_exposure - prev_exp) : (prev_exp - in_exposure);
    wire        sof_cfg_chg = have_prev && ((in_calib_id != prev_calib) || (in_cfg_epoch != prev_epoch));
    wire        sof_fid_jmp = have_prev && (in_frame_id != (prev_fid + 32'd1));
    wire        sof_exp_jmp = have_prev && (exp_diff > {4'd0, cfg_exp_delta_max});
    wire        sof_reset   = !cfg_static_en || !have_prev || sof_cfg_chg || sof_fid_jmp || sof_exp_jmp || prev_frame_aborted;
    wire [2:0]  sof_cnt_w   = sof_reset ? 3'd0 : acc_cnt;

    wire [11:0] x_eff = (in_valid && in_sof) ? 12'd0 : cur_x;
    wire [11:0] y_eff = (in_valid && in_sof) ? 12'd0 : cur_y;
    wire [7:0]  blk_col_s0 = x_eff[11:4];

    // 1-cycle synchronous DDR read alignment: issue on in_valid so ddr_rd_valid aligns with s1_v
    assign ddr_rd_req  = in_valid && (in_sof ? (cfg_static_en && (sof_cnt_w != 3'd0))
                                             : (lat_static_en && (s1_eff_cnt != 3'd0)));
    assign ddr_rd_addr = in_sof ? 20'd0 : pix_addr;

    // Stage 1 combinational SAD (u17, ZERO overflow!)
    reg [16:0] cur_blk_sad;
    reg [8:0]  cur_blk_cnt;
    wire [7:0] abs_dl = (s1_l >= ddr_rd_ref_l) ? (s1_l - ddr_rd_ref_l) : (ddr_rd_ref_l - s1_l);
    wire [7:0] abs_dr = (s1_r >= ddr_rd_ref_r) ? (s1_r - ddr_rd_ref_r) : (ddr_rd_ref_r - s1_r);
    wire [8:0] pix_sad = {1'b0, abs_dl} + {1'b0, abs_dr};

    wire       blk_start_x = (s1_x[3:0] == 4'd0);
    wire       blk_start_y = (s1_y[3:0] == 4'd0);
    wire       blk_end_x   = (s1_x[3:0] == 4'd15) || s1_eol || (s1_x == IMG_W - 1);
    wire       blk_end_y   = (s1_y[3:0] == 4'd15) || (s1_y == IMG_H - 1);

    wire [16:0] sad_base = blk_start_x ? (blk_start_y ? 17'd0 : s1_ram_sad) : cur_blk_sad;
    wire [8:0]  cnt_base = blk_start_x ? (blk_start_y ? 9'd0  : s1_ram_cnt) : cur_blk_cnt;
    wire [16:0] sad_next = sad_base + {8'd0, pix_sad};
    wire [8:0]  cnt_next = cnt_base + 9'd1;

    // Normalize threshold for partial edge blocks: sad_next * 256 > thresh * cnt_next
    wire [25:0] lhs_norm = {sad_next, 8'd0};
    wire [25:0] rhs_norm = lat_sad_thresh * cnt_next;
    wire        blk_motion_hit = s1_v && s1_static_en && (s1_eff_cnt != 3'd0) &&
                                 blk_end_x && blk_end_y && (lhs_norm > rhs_norm);

    wire [10:0] base_l = (s1_eff_cnt == 3'd0) ? 11'd0 : ddr_rd_acc_l[10:0];
    wire [10:0] base_r = (s1_eff_cnt == 3'd0) ? 11'd0 : ddr_rd_acc_r[10:0];
    wire [10:0] sum_l  = base_l + {3'd0, s1_l};
    wire [10:0] sum_r  = base_r + {3'd0, s1_r};
    wire        ddr_rd_miss = s1_v && s1_static_en && (s1_eff_cnt != 3'd0) && !ddr_rd_valid;

    wire        abort_next = frame_aborted || blk_motion_hit || ddr_rd_miss;

    always @(posedge clk) begin
        if (s1_v && s1_static_en && (s1_eff_cnt != 3'd0) && blk_end_x) begin
            blk_sad_ram[s1_x[11:4]] <= sad_next;
            blk_cnt_ram[s1_x[11:4]] <= cnt_next;
        end
        if (in_valid) begin
            s1_ram_sad <= blk_sad_ram[blk_col_s0];
            s1_ram_cnt <= blk_cnt_ram[blk_col_s0];
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            lat_static_en <= 1'b0; lat_sad_thresh <= 17'd2048;
            lat_fid <= 32'd0; lat_calib <= 32'd0; lat_epoch <= 16'd0; lat_exp <= 20'd0;
            acc_cnt <= 3'd0; have_prev <= 1'b0;
            prev_fid <= 32'd0; prev_calib <= 32'd0; prev_epoch <= 16'd0; prev_exp <= 20'd0;
            prev_frame_aborted <= 1'b0;
            frame_act <= 1'b0; eof_seen <= 1'b0; frame_aborted <= 1'b0; abort_reas <= 5'd0;
            cur_x <= 12'd0; cur_y <= 12'd0; pix_addr <= 20'd0;
            wr_inflight <= 16'd0; ddr_to_cnt <= 16'd0;
            cur_blk_sad <= 17'd0; cur_blk_cnt <= 9'd0;
            s1_v <= 1'b0; s1_sof <= 1'b0; s1_eol <= 1'b0; s1_eof <= 1'b0;
            s1_x <= 12'd0; s1_y <= 12'd0; s1_addr <= 20'd0;
            s1_l <= 8'd0; s1_r <= 8'd0; s1_eff_cnt <= 3'd0; s1_static_en <= 1'b0;
            ddr_wr_req <= 1'b0; ddr_wr_addr <= 20'd0;
            ddr_wr_acc_l <= 16'd0; ddr_wr_acc_r <= 16'd0;
            ddr_wr_raw_l <= 8'd0;  ddr_wr_raw_r <= 8'd0; ddr_wr_save_ref <= 1'b0;
            commit_valid <= 1'b0; commit_use_fused <= 1'b0;
            commit_frame_id <= 32'd0; commit_cfg_epoch <= 16'd0; commit_calib_id <= 32'd0;
            commit_accum_cnt <= 3'd0; commit_aborted <= 1'b0; commit_abort_reason <= 5'd0;
        end else begin
            commit_valid <= 1'b0;
            ddr_wr_req   <= 1'b0;

            // ---- Stage 0: Input capture & DDR read request ----
            s1_v <= in_valid;
            if (in_valid) begin
                s1_sof  <= in_sof;
                s1_eol  <= in_eol;
                s1_x    <= x_eff;
                s1_y    <= y_eff;
                s1_eof  <= (x_eff == IMG_W - 1) && (y_eff == IMG_H - 1);
                s1_l    <= in_left_y;
                s1_r    <= in_right_y;

                if (in_sof) begin
                    frame_act      <= 1'b1;
                    eof_seen       <= 1'b0;
                    lat_static_en  <= cfg_static_en;
                    lat_sad_thresh <= cfg_blk_sad_thresh;
                    lat_fid        <= in_frame_id;
                    lat_calib      <= in_calib_id;
                    lat_epoch      <= in_cfg_epoch;
                    lat_exp        <= in_exposure;
                    s1_addr        <= 20'd0;
                    s1_eff_cnt     <= sof_cnt_w;
                    s1_static_en   <= cfg_static_en;
                    frame_aborted  <= 1'b0;
                    abort_reas     <= {2'b00, sof_exp_jmp, sof_fid_jmp, sof_cfg_chg};
                    pix_addr       <= 20'd1;
                    cur_x          <= 12'd1;
                    cur_y          <= 12'd0;
                end else begin
                    s1_addr      <= pix_addr;
                    s1_eff_cnt   <= s1_eff_cnt;
                    s1_static_en <= lat_static_en;
                    pix_addr     <= pix_addr + 20'd1;
                    if (in_eol || x_eff == IMG_W - 1) begin
                        cur_x <= 12'd0;
                        cur_y <= (y_eff == IMG_H - 1) ? 12'd0 : (y_eff + 12'd1);
                    end else begin
                        cur_x <= x_eff + 12'd1;
                        cur_y <= y_eff;
                    end
                end
            end

            // ---- Stage 1: Block SAD vote & DDR writeback ----
            if (s1_v) begin
                if (s1_static_en && (s1_eff_cnt != 3'd0)) begin
                    cur_blk_sad <= sad_next;
                    cur_blk_cnt <= cnt_next;
                end
                if (blk_motion_hit) begin
                    frame_aborted <= 1'b1;
                    abort_reas[3] <= 1'b1;
                end
                if (ddr_rd_miss) begin
                    frame_aborted <= 1'b1;
                    abort_reas[4] <= 1'b1;
                end

                // Always write raw page + accum page to DDR (commit descriptor chooses page at EOF!)
                ddr_wr_req      <= 1'b1;
                ddr_wr_addr     <= s1_addr;
                ddr_wr_raw_l    <= s1_l;
                ddr_wr_raw_r    <= s1_r;
                ddr_wr_acc_l    <= {5'd0, sum_l};
                ddr_wr_acc_r    <= {5'd0, sum_r};
                ddr_wr_save_ref <= s1_static_en && (s1_eff_cnt == 3'd0);

                if (s1_eof)
                    eof_seen <= 1'b1;
            end

            // Track in-flight DDR write ACKs
            case ({s1_v, ddr_wr_ack})
                2'b10: wr_inflight <= wr_inflight + 16'd1;
                2'b01: wr_inflight <= (wr_inflight != 16'd0) ? (wr_inflight - 16'd1) : 16'd0;
                default: wr_inflight <= wr_inflight;
            endcase

            if (eof_seen && wr_inflight != 16'd0)
                ddr_to_cnt <= ddr_to_cnt + 16'd1;
            else
                ddr_to_cnt <= 16'd0;

            // ---- Whole-Frame Atomic Commit (ONLY after EOF + all DDR ACKs or DDR timeout!) ----
            if (frame_act && eof_seen && ((wr_inflight == 16'd0 && !s1_v) || (ddr_to_cnt >= DDR_TIMEOUT))) begin
                frame_act          <= 1'b0;
                eof_seen           <= 1'b0;
                have_prev          <= 1'b1;
                prev_fid           <= lat_fid;
                prev_calib         <= lat_calib;
                prev_epoch         <= lat_epoch;
                prev_exp           <= lat_exp;
                commit_valid       <= 1'b1;
                commit_frame_id    <= lat_fid;
                commit_cfg_epoch   <= lat_epoch;
                commit_calib_id    <= lat_calib;
                commit_accum_cnt   <= s1_eff_cnt;

                if (ddr_to_cnt >= DDR_TIMEOUT) begin
                    commit_use_fused    <= 1'b0;
                    commit_aborted      <= 1'b1;
                    commit_abort_reason <= abort_reas | 5'b10000;
                    prev_frame_aborted  <= 1'b1;
                    acc_cnt             <= 3'd0;
                    wr_inflight         <= 16'd0;
                end else begin
                    commit_use_fused    <= lat_static_en && (s1_eff_cnt == 3'd7) && !abort_next;
                    commit_aborted      <= abort_next;
                    commit_abort_reason <= abort_reas | (blk_motion_hit ? 5'b01000 : 5'b00000);
                    prev_frame_aborted  <= abort_next;
                    if (!lat_static_en || abort_next || (s1_eff_cnt == 3'd7))
                        acc_cnt <= 3'd0;
                    else
                        acc_cnt <= s1_eff_cnt + 3'd1;
                end
            end
        end
    end
endmodule
