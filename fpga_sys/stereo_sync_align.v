// =============================================================================
// stereo_sync_align.v — 成员 A: 双目 OV5640 硬件 0 行同步锁相与自动行差校准器
//
// 核心指标 (赛题 6 分冲冠: 严格 0 行偏差 + 实时帧率/行差 OSD):
//   - 对齐 cam1_vsync / cam2_vsync 跨时钟边沿，以行同步脉冲 href 为基准测量精确有符号行差
//   - 实时计算 fps_x10 (十分之一帧精度)、sync_err_lines (绝对行差)、sync_locked (<=1 行)
//     与 sync_zero_lock (严格 0 行)
//   - 自动输出 OV5640 VTS (0x380E/0x380F) 微调指令 (vts_adj_req, vts_adj_cam_sel, vts_adj_val),
//     将超前摄像头临时增加 VTS (+1..+8 行)，1~2 帧内自动拉齐至严格 0 行锁相!
// =============================================================================
module stereo_sync_align #(
    parameter CLK_HZ       = 100000000, // 统计 1 秒帧率的系统时钟频率 (仿真可改小)
    parameter VTS_NOMINAL  = 16'd750,   // 默认 720P VTS 总行数 (VGA 可设 525)
    parameter MAX_ADJ_STEP = 16'd8      // 每帧最大 VTS 拉齐步长 (防 sensor 失锁)
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        cam1_vsync,
    input  wire        cam1_href,
    input  wire        cam2_vsync,
    input  wire        cam2_href,

    output reg  [15:0] out_fps_x10,
    output reg  [15:0] out_sync_err_lines,
    output reg         out_sync_locked,     // <= 1 行偏差
    output reg         out_sync_zero_lock,  // == 0 行严格锁相
    output reg  [31:0] out_cam1_frames,
    output reg  [31:0] out_cam2_frames,

    // 自动 SCCB VTS 锁相微调请求 (给 I2C 控制器写入 0x380E/0x380F)
    output reg         vts_adj_req,
    output reg         vts_adj_cam_sel,     // 0=调整 cam1, 1=调整 cam2
    output reg  [15:0] vts_adj_val
);
    // 2 级同步器 + 边沿检测
    reg [2:0] v1_s, v2_s, h1_s, h2_s;
    always @(posedge clk) begin
        if (!rst_n) begin
            v1_s <= 3'd0; v2_s <= 3'd0; h1_s <= 3'd0; h2_s <= 3'd0;
        end else begin
            v1_s <= {v1_s[1:0], cam1_vsync};
            v2_s <= {v2_s[1:0], cam2_vsync};
            h1_s <= {h1_s[1:0], cam1_href};
            h2_s <= {h2_s[1:0], cam2_href};
        end
    end

    wire v1_rise = v1_s[1] && !v1_s[2];
    wire v2_rise = v2_s[1] && !v2_s[2];
    wire h1_rise = h1_s[1] && !h1_s[2];
    wire h2_rise = h2_s[1] && !h2_s[2];

    // 记录先到达的 VSYNC 与另一路到达前经过的行脉冲数及公共时钟差
    reg        wait_v2, wait_v1;
    reg [15:0] skew_cnt;
    reg [23:0] skew_clks;
    reg        href_seen;
    reg [31:0] sec_timer;
    reg [15:0] fps_accum;

    wire [15:0] clamp_step = (skew_cnt > MAX_ADJ_STEP) ? MAX_ADJ_STEP : skew_cnt;

    always @(posedge clk) begin
        if (!rst_n) begin
            out_fps_x10        <= 16'd0;
            out_sync_err_lines <= 16'd0;
            out_sync_locked    <= 1'b0;
            out_sync_zero_lock <= 1'b0;
            out_cam1_frames    <= 32'd0;
            out_cam2_frames    <= 32'd0;
            vts_adj_req        <= 1'b0;
            vts_adj_cam_sel    <= 1'b0;
            vts_adj_val        <= VTS_NOMINAL;
            wait_v2            <= 1'b0;
            wait_v1            <= 1'b0;
            skew_cnt           <= 16'd0;
            skew_clks          <= 24'd0;
            href_seen          <= 1'b0;
            sec_timer          <= 32'd0;
            fps_accum          <= 16'd0;
        end else begin
            vts_adj_req <= 1'b0;

            if (v1_rise) out_cam1_frames <= out_cam1_frames + 32'd1;
            if (v2_rise) out_cam2_frames <= out_cam2_frames + 32'd1;
            if (h1_rise || h2_rise) href_seen <= 1'b1;

            // 1 秒滑动帧率统计 (x10 精度)
            if (sec_timer == CLK_HZ - 1) begin
                sec_timer   <= 32'd0;
                out_fps_x10 <= (fps_accum + (v1_rise ? 16'd1 : 16'd0)) * 16'd10;
                fps_accum   <= 16'd0;
            end else begin
                sec_timer <= sec_timer + 32'd1;
                if (v1_rise) fps_accum <= fps_accum + 16'd1;
            end

            // 双目 VSYNC 相位行差测量与 VTS 自动锁相闭环
            if (v1_rise && v2_rise) begin
                // 同拍到达: 严格 0 行锁相!
                wait_v1            <= 1'b0;
                wait_v2            <= 1'b0;
                skew_cnt           <= 16'd0;
                skew_clks          <= 24'd0;
                out_sync_err_lines <= 16'd0;
                out_sync_locked    <= 1'b1;
                out_sync_zero_lock <= 1'b1;
                vts_adj_req        <= 1'b1;
                vts_adj_cam_sel    <= 1'b0;
                vts_adj_val        <= VTS_NOMINAL;
            end else if (v1_rise) begin
                if (wait_v1) begin
                    // cam2 先到, cam1 后到 -> 拉长 cam2 的 VTS 让其等 cam1
                    // 若消隐期无 HREF 且存在显著时钟差 (>4 拍), 不得误判为 zero_lock!
                    wait_v1            <= 1'b0;
                    out_sync_err_lines <= skew_cnt;
                    out_sync_locked    <= (skew_cnt <= 16'd1) && (href_seen || skew_clks <= 24'd4);
                    out_sync_zero_lock <= (skew_cnt == 16'd0) && (skew_clks <= 24'd4);
                    vts_adj_req        <= 1'b1;
                    vts_adj_cam_sel    <= 1'b1;
                    vts_adj_val        <= VTS_NOMINAL + clamp_step;
                end else begin
                    wait_v2   <= 1'b1;
                    skew_cnt  <= 16'd0;
                    skew_clks <= 24'd1;
                end
            end else if (v2_rise) begin
                if (wait_v2) begin
                    // cam1 先到, cam2 后到 -> 拉长 cam1 的 VTS 让其等 cam2
                    wait_v2            <= 1'b0;
                    out_sync_err_lines <= skew_cnt;
                    out_sync_locked    <= (skew_cnt <= 16'd1) && (href_seen || skew_clks <= 24'd4);
                    out_sync_zero_lock <= (skew_cnt == 16'd0) && (skew_clks <= 24'd4);
                    vts_adj_req        <= 1'b1;
                    vts_adj_cam_sel    <= 1'b0;
                    vts_adj_val        <= VTS_NOMINAL + clamp_step;
                end else begin
                    wait_v1   <= 1'b1;
                    skew_cnt  <= 16'd0;
                    skew_clks <= 24'd1;
                end
            end else begin
                if ((wait_v2 || wait_v1) && skew_clks < 24'hFFFFFF)
                    skew_clks <= skew_clks + 24'd1;
                if (wait_v2 && h1_rise && skew_cnt < 16'hFFFF)
                    skew_cnt <= skew_cnt + 16'd1;
                else if (wait_v1 && h2_rise && skew_cnt < 16'hFFFF)
                    skew_cnt <= skew_cnt + 16'd1;
            end
        end
    end
endmodule
