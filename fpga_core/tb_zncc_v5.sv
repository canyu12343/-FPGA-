`timescale 1ns/1ps
module tb_zncc_v5;
    localparam W = 64;
    localparam H = 24;
    localparam N = W * H;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n = 1'b0;
    reg in_v = 1'b0, in_sof = 1'b0, in_eol = 1'b0;
    reg [7:0]  in_l = 8'd0, in_r = 8'd0;
    reg [15:0] in_q = 16'hFFFF;

    wire o_v, o_sof, o_eol, o_ref, o_tex, o_curv, o_brd;
    wire [15:0] o_q;

    zncc11_refine_v5 #(.IMG_W(W), .IMG_H(H), .DMAX(32)) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_v), .in_sof(in_sof), .in_eol(in_eol),
        .in_left(in_l), .in_right(in_r), .in_med_q6(in_q),
        .out_valid(o_v), .out_sof(o_sof), .out_eol(o_eol),
        .out_disp_q6(o_q), .out_refined(o_ref),
        .out_tex_ok(o_tex), .out_curv_ok(o_curv), .out_border(o_brd)
    );

    reg [7:0]  mem_l   [0:N-1];
    reg [7:0]  mem_r   [0:N-1];
    reg [15:0] mem_med [0:N-1];
    reg [15:0] mem_ref [0:N-1];

    integer rx_cnt = 0;
    integer err_cnt = 0;
    integer ref_cnt = 0;

    always @(posedge clk) begin
        if (rst_n && o_v) begin
            if (rx_cnt < N) begin
                if (o_q !== mem_ref[rx_cnt]) begin
                    if (err_cnt < 15)
                        $display("MISMATCH idx=%0d (x=%0d,y=%0d) got=%04x exp=%04x med=%04x ref=%b",
                                 rx_cnt, rx_cnt % W, rx_cnt / W, o_q, mem_ref[rx_cnt], mem_med[rx_cnt], o_ref);
                    err_cnt = err_cnt + 1;
                end
                if (o_ref) ref_cnt = ref_cnt + 1;
            end
            rx_cnt = rx_cnt + 1;
        end
    end

    integer i;
    initial begin
        $readmemh(".sim_out/v5_verify/zncc_vec/left.hex",    mem_l);
        $readmemh(".sim_out/v5_verify/zncc_vec/right.hex",   mem_r);
        $readmemh(".sim_out/v5_verify/zncc_vec/med.hex",     mem_med);
        $readmemh(".sim_out/v5_verify/zncc_vec/refined.hex", mem_ref);

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        for (i = 0; i < N; i = i + 1) begin
            // Inject occasional bubbles to verify bubble immunity!
            if ((i % 29) == 7) begin
                @(negedge clk);
                in_v = 1'b0; in_sof = 1'b0; in_eol = 1'b0;
                @(negedge clk);
            end
            @(negedge clk);
            in_v   = 1'b1;
            in_sof = (i == 0);
            in_eol = ((i % W) == (W - 1));
            in_l   = mem_l[i];
            in_r   = mem_r[i];
            in_q   = mem_med[i];
        end
        @(negedge clk);
        in_v = 1'b0; in_sof = 1'b0; in_eol = 1'b0;

        repeat (W * 8 + 100) @(posedge clk);

        if (rx_cnt !== N || err_cnt !== 0 || ref_cnt == 0) begin
            $display("FAIL tb_zncc_v5: rx=%0d/%0d err=%0d refined=%0d", rx_cnt, N, err_cnt, ref_cnt);
        end else begin
            $display("ALL_PASS tb_zncc_v5: %0d/%0d pixels BIT-EXACT 0-CODE-DIFF! (refined=%0d pixels)", rx_cnt, N, ref_cnt);
        end
        $finish;
    end
endmodule
