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
    parameter integer MEASURE_HREF = 0,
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
    input wire href_left_async,
    input wire href_right_async,
    output reg [31:0] line_left, line_right,
    output wire line_valid,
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

    // HREF periods exclude the first interval after each VSYNC and blanking.
    reg [2:0] hs1, hs2;
    reg [31:0] href_t1, href_t2;
    reg seen1,seen2;
    wire [31:0] dl = mono_time[31:0]-href_t1;
    wire [31:0] dr = mono_time[31:0]-href_t2;
    assign line_valid = (MEASURE_HREF == 0) || ((line_left!=0) && (line_right!=0));
    always @(posedge clk) begin
        if (!rst_n) begin
            hs1<=0; hs2<=0; seen1<=0; seen2<=0;
            href_t1<=0; href_t2<=0; line_left<=0; line_right<=0;
        end else if (MEASURE_HREF != 0) begin
            hs1 <= {hs1[1:0],href_left_async};
            hs2 <= {hs2[1:0],href_right_async};
            if (ev1) seen1<=0;
            else if (hs1[1] && !hs1[2]) begin
                href_t1<=mono_time[31:0]; seen1<=1;
                if (seen1 && dl>=16 && dl<65536) line_left<=dl;
            end
            if (ev2) seen2<=0;
            else if (hs2[1] && !hs2[2]) begin
                href_t2<=mono_time[31:0]; seen2<=1;
                if (seen2 && dr>=16 && dr<65536) line_right<=dr;
            end
        end
    end

    // One queued timestamp per eye in addition to the active descriptor.
    // Keep a same-cycle arrival when consuming or discarding an older event.
    reg [63:0] active_l,active_r;
    reg signed [31:0] delta;
    reg [31:0] remainder, divisor;
    reg [14:0] quotient, bit_mask;
    reg [1:0] state;
    localparam MATCH=0, DIFFERENCE=1, ROUND=2, DIVIDE=3;
    localparam SHIFT=(MEASURE_HREF || MAX_SKEW_CYC/LINE_CYCLES>=255) ? 14 : 7;
    wire [31:0] period = MEASURE_HREF ? line_left : LINE_CYCLES;
    wire [14:0] q_next = (remainder>=divisor) ? quotient | bit_mask : quotient;
    wire take = (state==MATCH) && have1 && have2 && line_valid;
    wire match = abs_diff <= MAX_SKEW_CYC;
    wire pop1 = take && (match || t1_lat<t2_lat);
    wire pop2 = take && (match || t2_lat<t1_lat);
    wire drop1 = (have1 && ev1 && !pop1) || (pop1 && !match);
    wire drop2 = (have2 && ev2 && !pop2) || (pop2 && !match);
    always @(posedge clk) begin
        if (!rst_n) begin
            s1_sync<=0; s2_sync<=0; mono_time<=0;
            have1<=0; have2<=0; t1_lat<=0; t2_lat<=0;
            pair_valid<=0; pair_id<=0; pair_t_left<=0; pair_t_right<=0;
            pair_dt_cyc<=0; pair_dline<=0; stat_cam1_frames<=0; stat_cam2_frames<=0;
            stat_paired_frames<=0; stat_stale_drops<=0;
            active_l<=0; active_r<=0; delta<=0; remainder<=0;
            divisor<=0; quotient<=0; bit_mask<=0; state<=MATCH;
        end else begin
            mono_time<=mono_time+1'b1;
            s1_sync<={s1_sync[1:0],cam1_vs_tog_async};
            s2_sync<={s2_sync[1:0],cam2_vs_tog_async};
            pair_valid<=0;
            stat_stale_drops<=stat_stale_drops+drop1+drop2;
            if (pop1) have1<=0;
            if (pop2) have2<=0;
            if (ev1) begin
                have1<=1; t1_lat<=mono_time; stat_cam1_frames<=stat_cam1_frames+1'b1;
            end
            if (ev2) begin
                have2<=1; t2_lat<=mono_time; stat_cam2_frames<=stat_cam2_frames+1'b1;
            end
            case(state)
                MATCH: if (take && match) begin
                    active_l<=t1_lat; active_r<=t2_lat;
                    delta<=diff_64[31:0]; divisor<=period;
                    state<=DIFFERENCE;
                end
                DIFFERENCE: begin
                    remainder<=delta[31] ? -delta : delta;
                    state<=ROUND;
                end
                ROUND: begin
                    remainder<=remainder+(divisor>>1);
                    divisor<=divisor<<SHIFT; bit_mask<=15'd1<<SHIFT;
                    quotient<=0; state<=DIVIDE;
                end
                DIVIDE: begin
                    if (remainder>=divisor) remainder<=remainder-divisor;
                    divisor<=divisor>>1; bit_mask<=bit_mask>>1; quotient<=q_next;
                    if (bit_mask[0]) begin
                        pair_dline<=delta[31] ? -$signed({1'b0,q_next}) : $signed({1'b0,q_next});
                        pair_dt_cyc<=delta; pair_t_left<=active_l; pair_t_right<=active_r;
                        pair_valid<=1; pair_id<=pair_id+1'b1;
                        stat_paired_frames<=stat_paired_frames+1'b1;
                        state<=MATCH;
                    end
                end
            endcase
        end
    end
endmodule
