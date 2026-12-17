// =============================================================================
// frame_store_v6.v — OmniStereo-PG200 v6 三缓冲同帧号 DDR3 帧槽管理器 (Stage-B)
//
// 职责:
//   - 管理 3 个物理帧槽 (slot 0/1/2): Write Slot / Ready Slot / Read Slot 原子轮换,
//     彻底根除读写撕裂与新旧左右眼错配!
//   - 每个帧槽绑定完整不可变元数据: (pair_id, cfg_epoch, calib_id, t_left, t_right, dt_cyc, flags)
//   - 仅当双目均完成完整 EOF 写入且无错误标志时, 才原子提交为最新 Ready Slot 供立体匹配核读取!
// =============================================================================
module frame_store_v6 #(
    parameter [27:0] SLOT0_BASE = 28'h0000000,
    parameter [27:0] SLOT1_BASE = 28'h0400000,
    parameter [27:0] SLOT2_BASE = 28'h0800000
)(
    input  wire        clk,
    input  wire        rst_n,

    // Write side commit (from paired dual-camera DDR burst writer)
    input  wire        wr_pair_commit,
    input  wire        wr_pair_err,
    input  wire [31:0] wr_pair_id,
    input  wire [15:0] wr_cfg_epoch,
    input  wire [31:0] wr_calib_id,
    input  wire [63:0] wr_timestamp,
    output wire [1:0]  wr_slot_idx,
    output wire [27:0] wr_slot_base,

    // Read side acquire / release (from stereo_vision_top DDR burst reader)
    input  wire        rd_acquire,
    input  wire        rd_release,
    output wire        rd_has_ready,
    output reg  [1:0]  rd_slot_idx,
    output wire [27:0] rd_slot_base,
    output reg  [31:0] rd_pair_id,
    output reg  [15:0] rd_cfg_epoch,
    output reg  [31:0] rd_calib_id,
    output reg  [63:0] rd_timestamp,

    output reg  [31:0] stat_commits,
    output reg  [31:0] stat_overwrites,
    output reg  [31:0] stat_err_drops
);
    reg [1:0] wr_s, rdy_s, rd_s;
    reg       rdy_valid, rd_busy;

    reg [31:0] meta_pid   [0:2];
    reg [15:0] meta_ep    [0:2];
    reg [31:0] meta_cal   [0:2];
    reg [63:0] meta_ts    [0:2];

    function [27:0] slot_to_base;
        input [1:0] s;
        begin
            case (s)
                2'd0: slot_to_base = SLOT0_BASE;
                2'd1: slot_to_base = SLOT1_BASE;
                default: slot_to_base = SLOT2_BASE;
            endcase
        end
    endfunction

    // Pick next write slot distinct from both rdy_s (if valid) and rd_s (if busy)
    function [1:0] pick_free_slot;
        input [1:0] cur_rdy;
        input [1:0] cur_rd;
        begin
            if (2'd0 != cur_rdy && 2'd0 != cur_rd)      pick_free_slot = 2'd0;
            else if (2'd1 != cur_rdy && 2'd1 != cur_rd) pick_free_slot = 2'd1;
            else                                        pick_free_slot = 2'd2;
        end
    endfunction

    assign wr_slot_idx  = wr_s;
    assign wr_slot_base = slot_to_base(wr_s);
    assign rd_has_ready = rdy_valid && !rd_busy;
    assign rd_slot_base = slot_to_base(rd_slot_idx);

    integer k;
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_s <= 2'd0; rdy_s <= 2'd1; rd_s <= 2'd2;
            rdy_valid <= 1'b0; rd_busy <= 1'b0;
            rd_slot_idx <= 2'd2;
            rd_pair_id <= 32'd0; rd_cfg_epoch <= 16'd0; rd_calib_id <= 32'd0; rd_timestamp <= 64'd0;
            stat_commits <= 32'd0; stat_overwrites <= 32'd0; stat_err_drops <= 32'd0;
            for (k = 0; k < 3; k = k + 1) begin
                meta_pid[k] <= 32'd0; meta_ep[k] <= 16'd0; meta_cal[k] <= 32'd0; meta_ts[k] <= 64'd0;
            end
        end else begin
            if (rd_release && rd_busy)
                rd_busy <= 1'b0;

            if (rd_acquire && rdy_valid && !rd_busy) begin
                rd_busy      <= 1'b1;
                rd_s         <= rdy_s;
                rd_slot_idx  <= rdy_s;
                rd_pair_id   <= meta_pid[rdy_s];
                rd_cfg_epoch <= meta_ep[rdy_s];
                rd_calib_id  <= meta_cal[rdy_s];
                rd_timestamp <= meta_ts[rdy_s];
                rdy_valid    <= 1'b0;
            end

            if (wr_pair_commit) begin
                if (wr_pair_err) begin
                    stat_err_drops <= stat_err_drops + 32'd1;
                end else begin
                    meta_pid[wr_s] <= wr_pair_id;
                    meta_ep[wr_s]  <= wr_cfg_epoch;
                    meta_cal[wr_s] <= wr_calib_id;
                    meta_ts[wr_s]  <= wr_timestamp;
                    if (rdy_valid && !(rd_acquire && !rd_busy))
                        stat_overwrites <= stat_overwrites + 32'd1;
                    rdy_s        <= wr_s;
                    rdy_valid    <= 1'b1;
                    stat_commits <= stat_commits + 32'd1;
                    wr_s         <= pick_free_slot(wr_s, (rd_acquire && rdy_valid && !rd_busy) ? rdy_s : rd_s);
                end
            end
        end
    end
endmodule
