// =============================================================================
// pair_timestamp_v6.v — OmniStereo-PG200 v6 公共时钟双目 VSYNC/HREF 时间戳与 1 对 1 配对器
//
// 职责 (P2 COM9 阶段 A & 真实板级阶段 B 共用):
//   - 双目 PCLK 域各自在 VSYNC 上升沿翻转 toggle, 在本模块公共时钟域 (27MHz 或 100MHz)
//     经过 3 级同步器捕获边沿并打上精确 64-bit 单调时间戳 tL / tR 与行计数!
//   - 1 对 1 最近邻配对: 当双目均有未配对帧且 |tL - tR| <= MAX_SKEW_CYC 时输出 pair_valid,
//     提供有符号 dt = tL - tR、估算行差 dline 与 pair_id; 超窗旧帧自动丢弃并累加 stale_drop!
// =============================================================================
module pair_timestamp_v6 #(
    parameter integer LINE_CYCLES  = 1800,     // 1 行对应的公共时钟周期数 (27MHz@VGA30 ≈ 1800; 100MHz@720p30 ≈ 4444)
    parameter integer MAX_SKEW_CYC = 450000    // 最大允许配对偏斜 (默认 ~16.7ms @ 27MHz, 半帧窗口)
)(
    input  wire        clk,
    input  wire        rst_n,

    // Async toggle inputs from cam1/cam2 PCLK domains (toggle once per VSYNC rising edge)
    input  wire        cam1_vs_tog_async,
    input  wire        cam2_vs_tog_async,

    output reg  [63:0] mono_time,
    output reg         pair_valid,
    output reg  [31:0] pair_id,
    output reg  [63:0] pair_t_left,
    output reg  [63:0] pair_t_right,
    output reg  signed [31:0] pair_dt_cyc,
    output reg  signed [15:0] pair_dline,
    output reg  [31:0] stat_cam1_frames,
    output reg  [31:0] stat_cam2_frames,
    output reg  [31:0] stat_paired_frames,
    output reg  [31:0] stat_stale_drops
);
    // 3-stage CDC synchronizers for VSYNC toggles
    reg [2:0] s1_sync, s2_sync;
    wire ev1 = s1_sync[2] ^ s1_sync[1];
    wire ev2 = s2_sync[2] ^ s2_sync[1];

    reg        have1, have2;
    reg [63:0] t1_lat, t2_lat;

    wire signed [63:0] diff_64 = $signed(t1_lat) - $signed(t2_lat);
    wire [63:0] abs_diff = (t1_lat >= t2_lat) ? (t1_lat - t2_lat) : (t2_lat - t1_lat);

    // Lightweight shift-approx or integer divide for dline (exact for small |dline| <= 255)
    function signed [15:0] cyc_to_lines;
        input signed [31:0] dt;
        reg [31:0] adt;
        reg [15:0] q;
        reg [31:0] rem;
        integer k;
        begin
            adt = (dt < 0) ? (-dt) : dt;
            rem = adt;
            q   = 16'd0;
            for (k = 7; k >= 0; k = k - 1) begin
                if (rem >= (LINE_CYCLES << k)) begin
                    rem = rem - (LINE_CYCLES << k);
                    q   = q | (16'd1 << k);
                end
            end
            cyc_to_lines = (dt < 0) ? -$signed(q) : $signed(q);
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            s1_sync <= 3'd0; s2_sync <= 3'd0;
            mono_time <= 64'd0;
            have1 <= 1'b0; have2 <= 1'b0;
            t1_lat <= 64'd0; t2_lat <= 64'd0;
            pair_valid <= 1'b0; pair_id <= 32'd0;
            pair_t_left <= 64'd0; pair_t_right <= 64'd0;
            pair_dt_cyc <= 32'sd0; pair_dline <= 16'sd0;
            stat_cam1_frames <= 32'd0; stat_cam2_frames <= 32'd0;
            stat_paired_frames <= 32'd0; stat_stale_drops <= 32'd0;
        end else begin
            mono_time  <= mono_time + 64'd1;
            s1_sync    <= {s1_sync[1:0], cam1_vs_tog_async};
            s2_sync    <= {s2_sync[1:0], cam2_vs_tog_async};
            pair_valid <= 1'b0;

            if (ev1) begin
                stat_cam1_frames <= stat_cam1_frames + 32'd1;
                if (have1) stat_stale_drops <= stat_stale_drops + 32'd1;
                have1  <= 1'b1;
                t1_lat <= mono_time;
            end
            if (ev2) begin
                stat_cam2_frames <= stat_cam2_frames + 32'd1;
                if (have2) stat_stale_drops <= stat_stale_drops + 32'd1;
                have2  <= 1'b1;
                t2_lat <= mono_time;
            end

            // 1-to-1 nearest match when both pending
            if (have1 && have2) begin
                if (abs_diff <= {32'd0, MAX_SKEW_CYC[31:0]}) begin
                    pair_valid         <= 1'b1;
                    pair_id            <= pair_id + 32'd1;
                    pair_t_left        <= t1_lat;
                    pair_t_right       <= t2_lat;
                    pair_dt_cyc        <= diff_64[31:0];
                    pair_dline         <= cyc_to_lines(diff_64[31:0]);
                    stat_paired_frames <= stat_paired_frames + 32'd1;
                    have1              <= 1'b0;
                    have2              <= 1'b0;
                end else if (t1_lat < t2_lat) begin
                    // Left is stale -> drop left, keep right for next left
                    have1            <= 1'b0;
                    stat_stale_drops <= stat_stale_drops + 32'd1;
                end else begin
                    have2            <= 1'b0;
                    stat_stale_drops <= stat_stale_drops + 32'd1;
                end
            end
        end
    end
endmodule
