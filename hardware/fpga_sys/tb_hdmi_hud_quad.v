`timescale 1ns/1ps
// =============================================================================
// tb_hdmi_hud_quad.v — 赛博朋克四分屏 HDMI HUD 仿真测试 (直接导出真实渲染 PPM 图!)
// =============================================================================
module tb_hdmi_hud_quad;
    localparam OUT_W  = 320;
    localparam OUT_H  = 240;
    localparam HALF_W = OUT_W / 2;
    localparam HALF_H = OUT_H / 2;

    reg clk, rst_n;
    reg in_de;
    reg [11:0] in_x, in_y;
    reg [7:0]  in_left_gray, in_right_gray;
    reg [15:0] in_disp_q4;
    wire       out_de;
    wire [23:0] out_rgb888;

    hdmi_hud_quad #(.OUT_W(OUT_W), .OUT_H(OUT_H)) dut (
        .clk(clk), .rst_n(rst_n),
        .in_de(in_de), .in_x(in_x), .in_y(in_y),
        .in_left_gray(in_left_gray), .in_right_gray(in_right_gray), .in_disp_q4(in_disp_q4),
        .in_fps_x10(16'd300),
        .in_sync_err_lines(16'd0),
        .in_sync_locked(1'b1),
        .in_sector_alert({2'd0, 2'd2, 2'd1, 2'd0, 2'd0}), // S3=DANGER, S2=WARN
        .in_global_alert(2'd2),
        .in_obj_valid(4'b0011),
        .in_obj_x0({12'd0, 12'd0, 12'd105, 12'd30}),
        .in_obj_y0({12'd0, 12'd0, 12'd22,  12'd35}),
        .in_obj_x1({12'd0, 12'd0, 12'd142, 12'd88}),
        .in_obj_y1({12'd0, 12'd0, 12'd68,  12'd96}),
        .in_obj0_z_mm(32'sd825),
        .out_de(out_de), .out_rgb888(out_rgb888)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer fd, x, y, qx, qy, pix_cnt, nz_cnt;
    always @(posedge clk) begin
        if (rst_n && out_de) begin
            $fwrite(fd, "%0d %0d %0d\n", out_rgb888[23:16], out_rgb888[15:8], out_rgb888[7:0]);
            pix_cnt <= pix_cnt + 1;
            if (out_rgb888 != 24'h000000) nz_cnt <= nz_cnt + 1;
        end
    end

    initial begin
        fd = $fopen("verification/sim_python/vectors/sim_hdmi_hud.ppm", "w");
        $fwrite(fd, "P3\n%0d %0d\n255\n", OUT_W, OUT_H);

        rst_n = 1'b0; in_de = 1'b0; in_x = 12'd0; in_y = 12'd0;
        in_left_gray = 8'd0; in_right_gray = 8'd0; in_disp_q4 = 16'd0;
        pix_cnt = 0; nz_cnt = 0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        for (y = 0; y < OUT_H; y = y + 1) begin
            for (x = 0; x < OUT_W; x = x + 1) begin
                qx = (x >= HALF_W) ? (x - HALF_W) : x;
                qy = (y >= HALF_H) ? (y - HALF_H) : y;
                @(posedge clk);
                in_de <= 1'b1;
                in_x  <= x[11:0];
                in_y  <= y[11:0];
                // 合成清晰双目标场景用于视觉验收
                if (qx >= 30 && qx <= 88 && qy >= 35 && qy <= 96) begin
                    in_left_gray  <= 8'd200;
                    in_right_gray <= 8'd195;
                    in_disp_q4    <= 16'd640; // 近目标 (暖红色)
                end else if (qx >= 105 && qx <= 142 && qy >= 22 && qy <= 68) begin
                    in_left_gray  <= 8'd165;
                    in_right_gray <= 8'd160;
                    in_disp_q4    <= 16'd420; // 中景目标 (黄绿色)
                end else if (qx < 12) begin
                    in_left_gray  <= 8'd70;
                    in_right_gray <= 8'd70;
                    in_disp_q4    <= 16'hFFFF; // 左盲区无效点 (深炭黑)
                end else begin
                    in_left_gray  <= 8'd65 + ((qx[3] ^ qy[3]) ? 8'd25 : 8'd0);
                    in_right_gray <= 8'd65 + ((qx[3] ^ qy[3]) ? 8'd25 : 8'd0);
                    in_disp_q4    <= 16'd120 + {8'd0, qy[7:0]}; // 背景渐变斜面
                end
            end
        end
        @(posedge clk);
        in_de <= 1'b0;
        repeat (10) @(posedge clk);
        $fclose(fd);

        if (pix_cnt !== OUT_W * OUT_H || nz_cnt < OUT_W * OUT_H / 2) begin
            $display("FAIL tb_hdmi_hud_quad: pix_cnt=%0d/%0d nz=%0d", pix_cnt, OUT_W * OUT_H, nz_cnt);
            $finish;
        end
        $display("PASS tb_hdmi_hud_quad: rendered %0dx%0d cyberpunk 4-split HUD (%0d pixels) -> sim_hdmi_hud.ppm!",
                 OUT_W, OUT_H, pix_cnt);
        $finish;
    end
endmodule
