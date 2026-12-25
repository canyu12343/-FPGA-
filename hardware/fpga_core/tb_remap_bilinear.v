`timescale 1ns/1ps
// =============================================================================
// tb_remap_bilinear.v — Self-Checking Testbench (0-error check vs calib_and_lut.py)
// =============================================================================
module tb_remap_bilinear;
    localparam W = 64;
    localparam H = 32;
    localparam N = W * H;

    reg clk, rst_n;
    reg in_valid, in_sof, in_eol;
    reg [7:0] in_data;
    reg qry_valid, qry_sof, qry_eol;
    reg signed [15:0] qry_px_q4, qry_py_q4;
    wire out_valid, out_sof, out_eol;
    wire [7:0] out_data;

    reg [7:0]  mem_in   [0:N-1];
    reg [15:0] mem_px   [0:N-1];
    reg [15:0] mem_py   [0:N-1];
    reg [7:0]  mem_gold [0:N-1];

    remap_bilinear #(
        .IMG_W(W),
        .IMG_H(H),
        .BUF_ROWS(H)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .in_sof(in_sof), .in_eol(in_eol), .in_data(in_data),
        .qry_valid(qry_valid), .qry_sof(qry_sof), .qry_eol(qry_eol),
        .qry_px_q4(qry_px_q4), .qry_py_q4(qry_py_q4),
        .out_valid(out_valid), .out_sof(out_sof), .out_eol(out_eol), .out_data(out_data),
        .out_rect_valid(), .out_miss_cnt()
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer i, rx_cnt, errs;
    initial begin
        $readmemh("verification/sim_python/vectors/remap_in.hex", mem_in);
        $readmemh("verification/sim_python/vectors/remap_px_q4.hex", mem_px);
        $readmemh("verification/sim_python/vectors/remap_py_q4.hex", mem_py);
        $readmemh("verification/sim_python/vectors/remap_gold.hex", mem_gold);

        rst_n = 1'b0;
        in_valid = 1'b0; in_sof = 1'b0; in_eol = 1'b0; in_data = 8'd0;
        qry_valid = 1'b0; qry_sof = 1'b0; qry_eol = 1'b0;
        qry_px_q4 = 16'sd0; qry_py_q4 = 16'sd0;
        rx_cnt = 0; errs = 0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        // Pass 1: 写入整帧 64x32
        for (i = 0; i < N; i = i + 1) begin
            @(posedge clk);
            in_valid <= 1'b1;
            in_sof   <= (i == 0);
            in_eol   <= ((i % W) == (W - 1));
            in_data  <= mem_in[i];
        end
        @(posedge clk);
        in_valid <= 1'b0; in_sof <= 1'b0; in_eol <= 1'b0;

        repeat (2) @(posedge clk);

        // Pass 2: 连续流式查询 N 个坐标
        for (i = 0; i < N; i = i + 1) begin
            @(posedge clk);
            qry_valid <= 1'b1;
            qry_sof   <= (i == 0);
            qry_eol   <= ((i % W) == (W - 1));
            qry_px_q4 <= $signed(mem_px[i]);
            qry_py_q4 <= $signed(mem_py[i]);
        end
        @(posedge clk);
        qry_valid <= 1'b0; qry_sof <= 1'b0; qry_eol <= 1'b0;

        repeat (20) @(posedge clk);
        if (rx_cnt !== N) begin
            $display("FAIL tb_remap_bilinear: expected %0d pixels, got %0d", N, rx_cnt);
            $finish;
        end
        if (errs !== 0) begin
            $display("FAIL tb_remap_bilinear: errors=%0d", errs);
            $finish;
        end
        $display("PASS tb_remap_bilinear: %0d/%0d pixels matched 0 error!", rx_cnt, N);
        $finish;
    end

    always @(posedge clk) begin
        if (rst_n && out_valid) begin
            if (out_data !== mem_gold[rx_cnt]) begin
                if (errs < 10)
                    $display("MISMATCH idx=%0d got=%02x exp=%02x (px=%0d py=%0d)",
                             rx_cnt, out_data, mem_gold[rx_cnt], $signed(mem_px[rx_cnt]), $signed(mem_py[rx_cnt]));
                errs = errs + 1;
            end
            rx_cnt = rx_cnt + 1;
        end
    end
endmodule
