`timescale 1ns/1ps
// =============================================================================
// tb_stereo_sync_align.v — 双目 0 行同步监控与 VTS 自动锁相 Self-Checking TB
// =============================================================================
module tb_stereo_sync_align;
    reg clk, rst_n;
    reg cam1_vsync, cam1_href, cam2_vsync, cam2_href;

    wire [15:0] out_fps_x10, out_sync_err_lines, vts_adj_val;
    wire        out_sync_locked, out_sync_zero_lock, vts_adj_req, vts_adj_cam_sel;
    wire [31:0] out_cam1_frames, out_cam2_frames;

    stereo_sync_align #(
        .CLK_HZ(1000),
        .VTS_NOMINAL(16'd750),
        .MAX_ADJ_STEP(16'd8)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(cam1_vsync), .cam1_href(cam1_href),
        .cam2_vsync(cam2_vsync), .cam2_href(cam2_href),
        .out_fps_x10(out_fps_x10), .out_sync_err_lines(out_sync_err_lines),
        .out_sync_locked(out_sync_locked), .out_sync_zero_lock(out_sync_zero_lock),
        .out_cam1_frames(out_cam1_frames), .out_cam2_frames(out_cam2_frames),
        .vts_adj_req(vts_adj_req), .vts_adj_cam_sel(vts_adj_cam_sel), .vts_adj_val(vts_adj_val)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg        seen_adj;
    reg        lat_cam_sel;
    reg [15:0] lat_vts_val;
    always @(posedge clk) begin
        if (vts_adj_req) begin
            seen_adj    <= 1'b1;
            lat_cam_sel <= vts_adj_cam_sel;
            lat_vts_val <= vts_adj_val;
        end
    end

    integer k;
    initial begin
        rst_n = 1'b0; cam1_vsync = 1'b0; cam1_href = 1'b0; cam2_vsync = 1'b0; cam2_href = 1'b0;
        seen_adj = 1'b0; lat_cam_sel = 1'b0; lat_vts_val = 16'd0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        // 场景 1: cam1 比 cam2 超前 5 行 -> 应检出 err=5, locked=0, 请求将 cam1(sel=0) VTS 增至 755
        @(posedge clk); cam1_vsync <= 1'b1;
        repeat (3) @(posedge clk); cam1_vsync <= 1'b0;
        for (k = 0; k < 5; k = k + 1) begin
            repeat (4) @(posedge clk); cam1_href <= 1'b1;
            repeat (4) @(posedge clk); cam1_href <= 1'b0;
        end
        repeat (4) @(posedge clk); cam2_vsync <= 1'b1;
        repeat (3) @(posedge clk); cam2_vsync <= 1'b0;
        repeat (6) @(posedge clk);

        if (!seen_adj || out_sync_err_lines !== 16'd5 || out_sync_locked !== 1'b0 ||
            lat_cam_sel !== 1'b0 || lat_vts_val !== 16'd755) begin
            $display("FAIL tb_stereo_sync_align (S1): err=%0d locked=%0d adj=%0d sel=%0d vts=%0d",
                     out_sync_err_lines, out_sync_locked, seen_adj, lat_cam_sel, lat_vts_val);
            $finish;
        end

        // 场景 2: 调整后两路同拍到达 -> 应检出 err=0, locked=1, zero_lock=1, VTS 恢复 750
        seen_adj = 1'b0;
        repeat (10) @(posedge clk);
        @(posedge clk); cam1_vsync <= 1'b1; cam2_vsync <= 1'b1;
        repeat (3) @(posedge clk); cam1_vsync <= 1'b0; cam2_vsync <= 1'b0;
        repeat (6) @(posedge clk);

        if (!seen_adj || out_sync_err_lines !== 16'd0 || !out_sync_locked || !out_sync_zero_lock ||
            lat_vts_val !== 16'd750) begin
            $display("FAIL tb_stereo_sync_align (S2): err=%0d locked=%0d zero=%0d vts=%0d",
                     out_sync_err_lines, out_sync_locked, out_sync_zero_lock, lat_vts_val);
            $finish;
        end
        $display("PASS tb_stereo_sync_align: 5-line skew -> VTS=755 -> 0-line lock (VTS=750) verified!");
        $finish;
    end
endmodule
