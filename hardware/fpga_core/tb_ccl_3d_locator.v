`timescale 1ns/1ps
// =============================================================================
// tb_ccl_3d_locator.v — 冲冠版 TOP-4 多目标 + 无行为除法器 + IIR 平滑 Self-Checking TB
// =============================================================================
module tb_ccl_3d_locator;
    localparam W = 64;
    localparam H = 32;
    reg clk, rst_n;
    reg in_valid, in_sof, in_eol, cfg_iir_en;
    reg [15:0] in_disp_q4;

    wire out_valid, out_found;
    wire [11:0] out_x0, out_y0, out_x1, out_y1;
    wire [19:0] out_area;
    wire signed [31:0] out_x_mm, out_y_mm, out_z_mm;
    wire [3:0]   out_obj_valid;
    wire [47:0]  out_obj_x0, out_obj_y0, out_obj_x1, out_obj_y1;
    wire [127:0] out_obj_x_mm, out_obj_y_mm, out_obj_z_mm;

    ccl_3d_locator #(
        .IMG_W(W), .IMG_H(H),
        .FX_INT(320), .FY_INT(320), .CX_INT(32), .CY_INT(16),
        .FB_MM_Q4(307200)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .in_sof(in_sof), .in_eol(in_eol), .in_disp_q4(in_disp_q4),
        .cfg_d_min_q4(16'd200), .cfg_d_max_q4(16'd800), .cfg_min_area(16'd20),
        .cfg_iir_en(cfg_iir_en),
        .cfg_plane_en(1'b0), .cfg_plane_a_q16(24'sd0), .cfg_plane_b_q16(24'sd0),
        .cfg_plane_c_q16(32'sd0), .cfg_plane_margin_q4(16'd0),
        .out_valid(out_valid), .out_found(out_found),
        .out_x0(out_x0), .out_y0(out_y0), .out_x1(out_x1), .out_y1(out_y1),
        .out_area(out_area), .out_x_mm(out_x_mm), .out_y_mm(out_y_mm), .out_z_mm(out_z_mm),
        .out_obj_valid(out_obj_valid),
        .out_obj_x0(out_obj_x0), .out_obj_y0(out_obj_y0),
        .out_obj_x1(out_obj_x1), .out_obj_y1(out_obj_y1),
        .out_obj_area(),
        .out_obj_x_mm(out_obj_x_mm), .out_obj_y_mm(out_obj_y_mm), .out_obj_z_mm(out_obj_z_mm),
        .out_lbl_overflow()
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer x, y, lat_cnt, got_out;
    reg in_u_shape, in_box2, in_small_noise;
    always @(posedge clk) begin
        if (out_valid) got_out <= 1;
    end

    task send_frame;
        input [15:0] d_u;
        input [15:0] d_b2;
        begin
            got_out = 0;
            for (y = 0; y < H; y = y + 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    in_u_shape = ((y >= 8 && y <= 15) && ((x >= 20 && x <= 25) || (x >= 39 && x <= 44))) ||
                                 ((y >= 16 && y <= 22) && (x >= 20 && x <= 44));
                    in_box2 = (y >= 4 && y <= 11 && x >= 50 && x <= 57); // 8*8=64 px 第二目标
                    in_small_noise = (y >= 26 && y <= 28 && x >= 4 && x <= 6); // 9 px 噪点应过滤
                    @(posedge clk);
                    in_valid <= 1'b1;
                    in_sof   <= (x == 0 && y == 0);
                    in_eol   <= (x == W - 1);
                    if (in_u_shape)      in_disp_q4 <= d_u;
                    else if (in_box2)    in_disp_q4 <= d_b2;
                    else if (in_small_noise) in_disp_q4 <= 16'd500;
                    else                 in_disp_q4 <= 16'd64;
                end
            end
            @(posedge clk);
            in_valid <= 1'b0; in_sof <= 1'b0; in_eol <= 1'b0;
            lat_cnt = 0;
            while (!got_out && lat_cnt < 1200) begin
                @(posedge clk);
                lat_cnt = lat_cnt + 1;
            end
        end
    endtask

    reg signed [31:0] obj1_z;
    initial begin
        rst_n = 1'b0; cfg_iir_en = 1'b1;
        in_valid = 1'b0; in_sof = 1'b0; in_eol = 1'b0; in_disp_q4 = 16'hFFFF;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        // 帧 1: U 形目标 Z=307200/384=800mm (area=271), 第二目标 Z=307200/512=600mm (area=64)
        send_frame(16'd384, 16'd512);
        obj1_z = $signed(out_obj_z_mm[63:32]);
        if (!got_out || out_obj_valid !== 4'b0011 ||
            out_x0 !== 12'd20 || out_y0 !== 12'd8 || out_x1 !== 12'd44 || out_y1 !== 12'd22 ||
            out_area !== 20'd271 || out_z_mm !== 32'sd800 || obj1_z !== 32'sd600) begin
            $display("FAIL tb_ccl_3d_locator (F1): valid=%b area=%0d Z0=%0d Z1=%0d lat=%0d",
                     out_obj_valid, out_area, out_z_mm, obj1_z, lat_cnt);
            $finish;
        end

        // 帧 2: 测试硬件 IIR 抗抖动 (若目标突然跳变到 Z=307200/256=1200mm, 0.75*800 + 0.25*1200 = 900mm!)
        send_frame(16'd256, 16'd512);
        if (!got_out || out_z_mm !== 32'sd900) begin
            $display("FAIL tb_ccl_3d_locator (F2 IIR): got Z0=%0d exp=900", out_z_mm);
            $finish;
        end

        $display("PASS tb_ccl_3d_locator: TOP-4 (2 objs) + 32-cyc divider + IIR (800->900mm) verified! lat=%0d cyc", lat_cnt);
        $finish;
    end
endmodule
