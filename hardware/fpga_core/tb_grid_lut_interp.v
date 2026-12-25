`timescale 1ns/1ps
// =============================================================================
// tb_grid_lut_interp.v — 端到端极线校正联调 Testbench:
//   在线热更新加载 16x16 网格 LUT -> grid_lut_interp -> remap_bilinear
//   同时 0 误差对拍坐标 (remap_px/py_q4.hex) 与最终双线性输出图像 (remap_gold.hex)
// =============================================================================
module tb_grid_lut_interp;
    localparam W  = 64;
    localparam H  = 32;
    localparam GW = (W + 15) / 16 + 1; // 5
    localparam GH = (H + 15) / 16 + 1; // 3
    localparam N  = W * H;

    reg clk, rst_n;
    reg lut_wr_en;
    reg [7:0] lut_wr_gx, lut_wr_gy;
    reg signed [15:0] lut_wr_sx_q4, lut_wr_sy_q4;

    reg img_wr_v, img_wr_sof, img_wr_eol;
    reg [7:0] img_wr_data;

    reg scan_v, scan_sof, scan_eol;
    wire coord_v, coord_sof, coord_eol;
    wire signed [15:0] coord_px_q4, coord_py_q4;

    wire out_v, out_sof, out_eol;
    wire [7:0] out_data;

    reg [31:0] mem_nodes [0:GW*GH-1];
    reg [7:0]  mem_in    [0:N-1];
    reg [15:0] mem_px    [0:N-1];
    reg [15:0] mem_py    [0:N-1];
    reg [7:0]  mem_gold  [0:N-1];

    grid_lut_interp #(.IMG_W(W), .IMG_H(H)) u_lut (
        .clk(clk), .rst_n(rst_n),
        .lut_wr_en(lut_wr_en), .lut_wr_gx(lut_wr_gx), .lut_wr_gy(lut_wr_gy),
        .lut_wr_sx_q4(lut_wr_sx_q4), .lut_wr_sy_q4(lut_wr_sy_q4),
        .in_valid(scan_v), .in_sof(scan_sof), .in_eol(scan_eol),
        .out_valid(coord_v), .out_sof(coord_sof), .out_eol(coord_eol),
        .out_px_q4(coord_px_q4), .out_py_q4(coord_py_q4)
    );

    remap_bilinear #(.IMG_W(W), .IMG_H(H), .BUF_ROWS(H)) u_remap (
        .clk(clk), .rst_n(rst_n),
        .in_valid(img_wr_v), .in_sof(img_wr_sof), .in_eol(img_wr_eol), .in_data(img_wr_data),
        .qry_valid(coord_v), .qry_sof(coord_sof), .qry_eol(coord_eol),
        .qry_px_q4(coord_px_q4), .qry_py_q4(coord_py_q4),
        .out_valid(out_v), .out_sof(out_sof), .out_eol(out_eol), .out_data(out_data),
        .out_rect_valid(), .out_miss_cnt()
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer i, gy, gx, coord_cnt, coord_errs, pix_cnt, pix_errs;
    initial begin
        $readmemh("verification/sim_python/vectors/grid_lut_nodes.hex", mem_nodes);
        $readmemh("verification/sim_python/vectors/remap_in.hex", mem_in);
        $readmemh("verification/sim_python/vectors/remap_px_q4.hex", mem_px);
        $readmemh("verification/sim_python/vectors/remap_py_q4.hex", mem_py);
        $readmemh("verification/sim_python/vectors/remap_gold.hex", mem_gold);

        rst_n = 1'b0;
        lut_wr_en = 1'b0; lut_wr_gx = 8'd0; lut_wr_gy = 8'd0;
        lut_wr_sx_q4 = 16'sd0; lut_wr_sy_q4 = 16'sd0;
        img_wr_v = 1'b0; img_wr_sof = 1'b0; img_wr_eol = 1'b0; img_wr_data = 8'd0;
        scan_v = 1'b0; scan_sof = 1'b0; scan_eol = 1'b0;
        coord_cnt = 0; coord_errs = 0; pix_cnt = 0; pix_errs = 0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        // 1. 模拟在线热更新写入 15 个压缩网格节点
        for (gy = 0; gy < GH; gy = gy + 1) begin
            for (gx = 0; gx < GW; gx = gx + 1) begin
                @(posedge clk);
                lut_wr_en    <= 1'b1;
                lut_wr_gx    <= gx[7:0];
                lut_wr_gy    <= gy[7:0];
                lut_wr_sx_q4 <= $signed(mem_nodes[gy * GW + gx][15:0]);
                lut_wr_sy_q4 <= $signed(mem_nodes[gy * GW + gx][31:16]);
            end
        end
        @(posedge clk);
        lut_wr_en <= 1'b0;

        // 2. 写入原始帧
        for (i = 0; i < N; i = i + 1) begin
            @(posedge clk);
            img_wr_v    <= 1'b1;
            img_wr_sof  <= (i == 0);
            img_wr_eol  <= ((i % W) == (W - 1));
            img_wr_data <= mem_in[i];
        end
        @(posedge clk);
        img_wr_v <= 1'b0; img_wr_sof <= 1'b0; img_wr_eol <= 1'b0;

        // 3. 启动全流式网格插值 -> 双线性校正串联测试
        for (i = 0; i < N; i = i + 1) begin
            @(posedge clk);
            scan_v   <= 1'b1;
            scan_sof <= (i == 0);
            scan_eol <= ((i % W) == (W - 1));
        end
        @(posedge clk);
        scan_v <= 1'b0; scan_sof <= 1'b0; scan_eol <= 1'b0;

        repeat (20) @(posedge clk);
        if (coord_cnt !== N || coord_errs !== 0 || pix_cnt !== N || pix_errs !== 0) begin
            $display("FAIL tb_grid_lut_interp: coord=%0d/%0d(err=%0d) pix=%0d/%0d(err=%0d)",
                     coord_cnt, N, coord_errs, pix_cnt, N, pix_errs);
            $finish;
        end
        $display("PASS tb_grid_lut_interp: LUT->Remap %0d/%0d coords & pixels matched 0 error!", pix_cnt, N);
        $finish;
    end

    always @(posedge clk) begin
        if (rst_n && coord_v) begin
            if (coord_px_q4 !== $signed(mem_px[coord_cnt]) || coord_py_q4 !== $signed(mem_py[coord_cnt])) begin
                if (coord_errs < 8)
                    $display("COORD MISMATCH idx=%0d got=(%0d,%0d) exp=(%0d,%0d)",
                             coord_cnt, coord_px_q4, coord_py_q4, $signed(mem_px[coord_cnt]), $signed(mem_py[coord_cnt]));
                coord_errs = coord_errs + 1;
            end
            coord_cnt = coord_cnt + 1;
        end
        if (rst_n && out_v) begin
            if (out_data !== mem_gold[pix_cnt]) begin
                if (pix_errs < 8)
                    $display("PIX MISMATCH idx=%0d got=%02x exp=%02x", pix_cnt, out_data, mem_gold[pix_cnt]);
                pix_errs = pix_errs + 1;
            end
            pix_cnt = pix_cnt + 1;
        end
    end
endmodule
