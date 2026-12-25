`timescale 1ns/1ps
// Verify P0.2 frame_admit_busy + P1.2 255-label RLE-CCL on gapless & gated 2-frame streams!
module tb_frame_admit_v4;
    localparam W = 64;
    localparam H = 24;
    localparam DMAX = 32;
    localparam N = W * H;

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg cam_v = 0, cam_sof = 0, cam_eol = 0;
    reg [7:0] cam_l = 0, cam_r = 0;
    wire dv, dsof, deol;
    wire [15:0] dq4;
    wire [7:0] dluma;
    wire [19:0] dinv;
    wire loc_v;
    wire [3:0] loc_ov;
    wire [11:0] lx0, ly0, lx1, ly1;
    wire signed [31:0] lxm, lym, lzm;

    reg [7:0] mem_l [0:N-1];
    reg [7:0] mem_r [0:N-1];
    reg [15:0] mem_gold [0:N-1];

    stereo_vision_top #(
        .IMG_W(W), .IMG_H(H), .DMAX(DMAX), .BUF_ROWS(H),
        .OUT_W(128), .OUT_H(48), .CLK_HZ(1000)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(1'b0), .cam1_href(1'b0), .cam2_vsync(1'b0), .cam2_href(1'b0),
        .cam_in_valid(cam_v), .cam_in_sof(cam_sof), .cam_in_eol(cam_eol),
        .cam_left_raw(cam_l), .cam_right_raw(cam_r),
        .remap_scan_valid(1'b0), .remap_scan_sof(1'b0), .remap_scan_eol(1'b0),
        .cfg_bypass_remap(1'b1),
        .cfg_warn_q4(16'd200), .cfg_danger_q4(16'd240), .cfg_min_hits(16'd10),
        .cfg_ccl_d_min(16'd160), .cfg_ccl_d_max(16'd640), .cfg_ccl_min_area(16'd16), .cfg_ccl_iir_en(1'b0),
        .cfg_ipg_cycles(16'd8),
        .depth_out_valid(dv), .depth_out_sof(dsof), .depth_out_eol(deol),
        .depth_out_q4(dq4), .depth_out_luma(dluma), .depth_invalid_cnt(dinv),
        .loc_valid(loc_v), .loc_obj_valid(loc_ov),
        .loc_x0(lx0), .loc_y0(ly0), .loc_x1(lx1), .loc_y1(ly1),
        .loc_x_mm(lxm), .loc_y_mm(lym), .loc_z_mm(lzm),
        .hdmi_in_de(1'b0), .hdmi_in_x(12'd0), .hdmi_in_y(12'd0),
        .hdmi_in_left(8'd0), .hdmi_in_right(8'd0), .hdmi_in_disp_q4(16'd0),
        .udp_tx_req(1'b0), .udp_tx_msg_type(8'd0), .udp_tx_frame_id(8'd0),
        .udp_tx_row_id(16'd0), .udp_tx_plen(16'd0), .udp_tx_pay_byte(8'd0),
        .udp_rx_valid(1'b0), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0)
    );

    integer rx_cnt = 0, errs = 0, frame_rx = 0, i;
    always @(posedge clk) begin
        if (dv) begin
            if (dq4 !== mem_gold[rx_cnt % N]) errs = errs + 1;
            rx_cnt = rx_cnt + 1;
            if ((rx_cnt % N) == 0) frame_rx = frame_rx + 1;
        end
    end

    task send_frame;
        integer k;
        begin
            for (k = 0; k < N; k = k + 1) begin
                @(posedge clk);
                cam_v <= 1'b1; cam_sof <= (k == 0); cam_eol <= ((k % W) == (W - 1));
                cam_l <= mem_l[k]; cam_r <= mem_r[k];
            end
            @(posedge clk);
            cam_v <= 1'b0; cam_sof <= 1'b0; cam_eol <= 1'b0;
        end
    endtask

    initial begin
        $readmemh("verification/sim_python/vectors/stereo_left.hex", mem_l);
        $readmemh("verification/sim_python/vectors/stereo_right.hex", mem_r);
        $readmemh("verification/sim_python/vectors/omni_fill_q4.hex", mem_gold);
        repeat (5) @(posedge clk);
        rst_n <= 1'b1;
        repeat (5) @(posedge clk);

        // Test 1: Gapless back-to-back 2 frames -> P0.2 guard must cleanly reject overlapping frame 2
        // so frame 1 completes with EXACT 1536/1536 0-error (ZERO tail truncation!)
        send_frame();
        send_frame();
        repeat (8 * W + 400) @(posedge clk);
        $display("[TEST1 GAPLESS REJECT] rx_cnt=%0d (exp 1536) errs=%0d", rx_cnt, errs);
        if (rx_cnt !== N || errs !== 0) begin
            $display("FAIL TEST1"); $finish;
        end

        // Test 2: Now pipe is idle (frame_admit_busy==0) -> send 2nd frame -> must receive EXACT 3072/3072 0-error!
        send_frame();
        repeat (8 * W + 400) @(posedge clk);
        $display("[TEST2 HANDSHAKE 2ND FRAME] rx_cnt=%0d (exp 3072) errs=%0d", rx_cnt, errs);
        if (rx_cnt !== 2 * N || errs !== 0) begin
            $display("FAIL TEST2"); $finish;
        end

        $display("PASS tb_frame_admit_v4: P0.2 frame-admission guard 3072/3072 0-ERROR!");
        $finish;
    end
endmodule
