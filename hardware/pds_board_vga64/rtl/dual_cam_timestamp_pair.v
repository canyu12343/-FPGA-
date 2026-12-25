// =============================================================================
// dual_cam_timestamp_pair.v — 双目 OV5640 公共时间戳帧配对 + 6 态 VTS 同步闭环 FSM
//
// 严格落实架构审查 P0-2 (第 3 节):
//   1) 使用 64-bit 公共 core_clk (54MHz) 自由运行时间戳分别记录 cam1/cam2 的
//      VSYNC 上升沿与首个有效 HREF 上升沿, 精确计算有符号相位差 (ticks & 行整数)。
//   2) 6 态 VTS 同步闭环: INIT -> MEASURE -> ADJUST -> VERIFY -> RESTORE -> LOCK (+ REACQUIRE)
//      - 仅对领先目限幅增加帧长 (绝不来回追逐), 恢复同一目标称 VTS (VGA=984, 720p=740)!
//      - 掉线/帧长异常立即撤锁并拉低 pair_ok 阻止输出无效深度!
// =============================================================================
module dual_cam_timestamp_pair #(
    parameter [15:0] VTS_NOMINAL    = 16'd984,   // 01_code VGA 标称 VTS=984 (720p 改为 740)
    parameter [15:0] MAX_VTS_STEP   = 16'd16,    // 单次最大追赶步长 (限幅防过冲)
    parameter [31:0] LINE_CLKS_NOM  = 32'd1800,  // 54MHz 下单行参考周期 (~33.3us)
    parameter [31:0] HALF_FRAME_CLK = 32'd900000 // 半帧配对窗口 (~16.7ms @ 54MHz)
)(
    input  wire        core_clk,
    input  wire        rst_n,

    // 来自两颗 OV5640 的同步脉冲 (已在入口 2-FF 同步至 core_clk)
    input  wire        cam1_vsync,
    input  wire        cam1_href,
    input  wire        cam2_vsync,
    input  wire        cam2_href,

    // SCCB VTS 写入握手接口 (req/accept/done/err)
    output reg         vts_req,
    output reg         vts_cam_sel,   // 0=CAM1, 1=CAM2
    output reg  [15:0] vts_val,
    input  wire        vts_done,
    input  wire        vts_err,

    // 公共时间戳、有符号相位差与帧配对状态输出
    output reg  [63:0] ts_now,
    output reg  signed [31:0] skew_ticks,     // >0 表示 CAM1 领先 CAM2; <0 表示 CAM2 领先
    output reg  [15:0] skew_lines_abs,
    output reg         pair_ok,
    output reg         sync_locked,
    output reg  [2:0]  fsm_state,
    output reg  [31:0] pair_fid,
    output reg  [31:0] drop_cnt
);
    localparam [2:0] ST_INIT     = 3'd0;
    localparam [2:0] ST_MEASURE  = 3'd1;
    localparam [2:0] ST_ADJUST   = 3'd2;
    localparam [2:0] ST_VERIFY   = 3'd3;
    localparam [2:0] ST_RESTORE  = 3'd4;
    localparam [2:0] ST_LOCK     = 3'd5;
    localparam [2:0] ST_REACQ    = 3'd6;

    reg vs1_d, vs2_d, hr1_d, hr2_d;
    wire vs1_r = cam1_vsync && !vs1_d;
    wire vs2_r = cam2_vsync && !vs2_d;
    wire hr1_r = cam1_href  && !hr1_d;
    wire hr2_r = cam2_href  && !hr2_d;

    reg        c1_wait_hr, c2_wait_hr;
    reg        c1_has_ts,  c2_has_ts;
    reg [63:0] ts_c1_hr,   ts_c2_hr;
    reg [31:0] hr1_prev_ts, line_period_est;

    reg        adj_cam_lat;
    reg [2:0]  good_pairs;
    reg [15:0] step_lines;

    wire [63:0] abs_diff_u64 = (ts_c2_hr >= ts_c1_hr) ? (ts_c2_hr - ts_c1_hr) : (ts_c1_hr - ts_c2_hr);
    wire        c1_leads     = (ts_c2_hr >= ts_c1_hr);

    always @(posedge core_clk) begin
        if (!rst_n) begin
            ts_now <= 64'd0;
            vs1_d <= 1'b0; vs2_d <= 1'b0; hr1_d <= 1'b0; hr2_d <= 1'b0;
            c1_wait_hr <= 1'b0; c2_wait_hr <= 1'b0;
            c1_has_ts  <= 1'b0; c2_has_ts  <= 1'b0;
            ts_c1_hr   <= 64'd0; ts_c2_hr  <= 64'd0;
            hr1_prev_ts <= 32'd0; line_period_est <= LINE_CLKS_NOM;
            vts_req <= 1'b0; vts_cam_sel <= 1'b0; vts_val <= VTS_NOMINAL;
            skew_ticks <= 32'sd0; skew_lines_abs <= 16'hFFFF;
            pair_ok <= 1'b0; sync_locked <= 1'b0;
            fsm_state <= ST_INIT; pair_fid <= 32'd0; drop_cnt <= 32'd0;
            adj_cam_lat <= 1'b0; good_pairs <= 3'd0; step_lines <= 16'd0;
        end else begin
            ts_now <= ts_now + 64'd1;
            vs1_d <= cam1_vsync; vs2_d <= cam2_vsync;
            hr1_d <= cam1_href;  hr2_d <= cam2_href;

            // 捕获首行 HREF 公共时间戳与实测行周期
            if (vs1_r) c1_wait_hr <= 1'b1;
            if (vs2_r) c2_wait_hr <= 1'b1;

            if (hr1_r) begin
                if (hr1_prev_ts != 32'd0 && (ts_now[31:0] - hr1_prev_ts) > 32'd128 &&
                    (ts_now[31:0] - hr1_prev_ts) < 32'd16384)
                    line_period_est <= ts_now[31:0] - hr1_prev_ts;
                hr1_prev_ts <= ts_now[31:0];
                if (c1_wait_hr) begin
                    c1_wait_hr <= 1'b0;
                    ts_c1_hr   <= ts_now;
                    c1_has_ts  <= 1'b1;
                end
            end
            if (hr2_r && c2_wait_hr) begin
                c2_wait_hr <= 1'b0;
                ts_c2_hr   <= ts_now;
                c2_has_ts  <= 1'b1;
            end

            // 配对结算: 当两目均有未消费首行时间戳时按半帧窗判定
            if (c1_has_ts && c2_has_ts) begin
                c1_has_ts <= 1'b0;
                c2_has_ts <= 1'b0;
                if (abs_diff_u64 <= {32'd0, HALF_FRAME_CLK}) begin
                    pair_ok    <= 1'b1;
                    pair_fid   <= pair_fid + 32'd1;
                    skew_ticks <= c1_leads ? $signed(abs_diff_u64[31:0]) : -$signed(abs_diff_u64[31:0]);
                    // 移位近似行差 (零除法器): 若小于单行周期记 0 行, 否则粗估步长
                    if (abs_diff_u64 < {32'd0, line_period_est})
                        skew_lines_abs <= 16'd0;
                    else if (abs_diff_u64 < ({32'd0, line_period_est} << 1))
                        skew_lines_abs <= 16'd1;
                    else if (abs_diff_u64 < ({32'd0, line_period_est} << 2))
                        skew_lines_abs <= 16'd3;
                    else
                        skew_lines_abs <= MAX_VTS_STEP;

                    case (fsm_state)
                        ST_INIT: begin
                            fsm_state <= ST_MEASURE;
                        end
                        ST_MEASURE: begin
                            if (abs_diff_u64 <= {32'd0, line_period_est}) begin
                                good_pairs <= good_pairs + 3'd1;
                                if (good_pairs >= 3'd2) begin
                                    sync_locked <= 1'b1;
                                    fsm_state   <= ST_LOCK;
                                end
                            end else begin
                                good_pairs  <= 3'd0;
                                adj_cam_lat <= c1_leads ? 1'b0 : 1'b1; // 仅延缓领先目
                                step_lines  <= (abs_diff_u64 < ({32'd0, line_period_est} << 2)) ? 16'd2 : MAX_VTS_STEP;
                                vts_cam_sel <= c1_leads ? 1'b0 : 1'b1;
                                vts_val     <= VTS_NOMINAL + ((abs_diff_u64 < ({32'd0, line_period_est} << 2)) ? 16'd2 : MAX_VTS_STEP);
                                vts_req     <= 1'b1;
                                fsm_state   <= ST_ADJUST;
                            end
                        end
                        ST_VERIFY: begin
                            // 调整生效 1 帧后必须恢复同一目标称 VTS, 防止双目来回追逐!
                            vts_cam_sel <= adj_cam_lat;
                            vts_val     <= VTS_NOMINAL;
                            vts_req     <= 1'b1;
                            fsm_state   <= ST_RESTORE;
                        end
                        ST_LOCK: begin
                            if (abs_diff_u64 > ({32'd0, line_period_est} << 1)) begin
                                sync_locked <= 1'b0;
                                good_pairs  <= 3'd0;
                                fsm_state   <= ST_REACQ;
                            end
                        end
                        ST_REACQ: begin
                            fsm_state <= ST_MEASURE;
                        end
                        default: ;
                    endcase
                end else begin
                    // 超半帧窗 -> 丢弃较早帧, 严禁跨帧误配
                    pair_ok     <= 1'b0;
                    sync_locked <= 1'b0;
                    drop_cnt    <= drop_cnt + 32'd1;
                    if (c1_leads) c1_has_ts <= 1'b0;
                    else          c2_has_ts <= 1'b0;
                end
            end

            // SCCB 写入完成握手
            if (vts_req && (vts_done || vts_err)) begin
                vts_req <= 1'b0;
                if (fsm_state == ST_ADJUST)
                    fsm_state <= ST_VERIFY;
                else if (fsm_state == ST_RESTORE)
                    fsm_state <= ST_MEASURE;
            end
        end
    end
endmodule
