`timescale 1ns/1ps
// =============================================================================
// tb_census5_box_64.v — Phase 2A 0-error Self-Checking Testbench vs Python Golden
// =============================================================================
module tb_census5_box_64;
    localparam W    = 64;
    localparam H    = 24;
    localparam DMAX = 32;
    localparam N    = W * H;

    reg clk, rst_n;
    reg in_valid, in_sof, in_eol;
    reg [7:0] in_left, in_right;
    wire out_valid, out_sof, out_eol;
    wire [7:0]  out_disp_int;
    wire [15:0] out_disp_q4;

    reg [7:0] mem_l    [0:N-1];
    reg [7:0] mem_r    [0:N-1];
    reg [7:0] mem_gold [0:N-1];

    census5_box_64 #(
        .IMG_W(W),
        .IMG_H(H),
        .DMAX(DMAX)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .in_sof(in_sof), .in_eol(in_eol),
        .in_left(in_left), .in_right(in_right),
        .out_valid(out_valid), .out_sof(out_sof), .out_eol(out_eol),
        .out_disp_int(out_disp_int), .out_disp_q4(out_disp_q4)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer i, rx_cnt, errs;
    initial begin
        $readmemh("verification/sim_python/vectors/stereo_left.hex", mem_l);
        $readmemh("verification/sim_python/vectors/stereo_right.hex", mem_r);
        $readmemh("verification/sim_python/vectors/p2a_gold_disp.hex", mem_gold);

        rst_n = 1'b0;
        in_valid = 1'b0; in_sof = 1'b0; in_eol = 1'b0;
        in_left = 8'd0; in_right = 8'd0;
        rx_cnt = 0; errs = 0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        for (i = 0; i < N; i = i + 1) begin
            @(posedge clk);
            in_valid <= 1'b1;
            in_sof   <= (i == 0);
            in_eol   <= ((i % W) == (W - 1));
            in_left  <= mem_l[i];
            in_right <= mem_r[i];
        end
        @(posedge clk);
        in_valid <= 1'b0; in_sof <= 1'b0; in_eol <= 1'b0;

        repeat (6 * W + 20) @(posedge clk);
        if (rx_cnt !== N || errs !== 0) begin
            $display("FAIL tb_census5_box_64: rx_cnt=%0d/%0d errs=%0d", rx_cnt, N, errs);
            $finish;
        end
        $display("PASS tb_census5_box_64: %0d/%0d pixels matched 0 error!", rx_cnt, N);
        $finish;
    end

    always @(posedge clk) begin
        if (rst_n && out_valid) begin
            if (out_disp_int !== mem_gold[rx_cnt]) begin
                if (errs < 12)
                    $display("MISMATCH idx=%0d got=%0d exp=%0d", rx_cnt, out_disp_int, mem_gold[rx_cnt]);
                errs = errs + 1;
            end
            rx_cnt = rx_cnt + 1;
        end
    end
endmodule
