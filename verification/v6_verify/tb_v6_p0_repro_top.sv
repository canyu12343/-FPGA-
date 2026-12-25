`timescale 1ns/1ps
// Repro 5: Production stereo_vision_top zr_delay_ram pixel misalignment proof (before rect_join_v6)
module tb_v6_p0_repro_top;
    localparam W = 32, H = 16;
    reg clk = 1'b0; always #5 clk = ~clk;
    reg rst_n = 1'b0;
    reg v = 0, sof = 0, eol = 0;
    reg [7:0] l = 0, r = 0;

    wire dv, dsof, deol;
    wire [15:0] dq;
    wire [7:0] dlum;
    stereo_vision_top #(
        .IMG_W(W), .IMG_H(H), .DMAX(16), .BUF_ROWS(8), .OUT_W(64), .OUT_H(32),
        .FRAC(6), .USE_SWAP_BUF(1), .USE_V5_FB(1), .FB_MODE_II2(1),
        .USE_ZNCC(1), .USE_PLANE_GATE(1), .ENABLE_V5_CTRL(1), .STRICT_MASK(1)
    ) u_top (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(1'b0), .cam1_href(1'b0), .cam2_vsync(1'b0), .cam2_href(1'b0),
        .cam_in_valid(v), .cam_in_sof(sof), .cam_in_eol(eol),
        .cam_left_raw(l), .cam_right_raw(r),
        .remap_scan_valid(v), .remap_scan_sof(sof), .remap_scan_eol(eol),
        .cfg_bypass_remap(1'b1),
        .cfg_warn_q4(16'd900), .cfg_danger_q4(16'd1500), .cfg_min_hits(16'd16),
        .cfg_ccl_d_min(16'd320), .cfg_ccl_d_max(16'd6144), .cfg_ccl_min_area(16'd4), .cfg_ccl_iir_en(1'b0),
        .cfg_ipg_cycles(16'd8),
        .in_frame_id(32'd1), .in_cfg_epoch(16'd1), .in_calib_id(32'd1), .in_timestamp(64'd1),
        .in_plane_en(1'b1), .in_plane_a_q16(24'sd0), .in_plane_b_q16(24'sd0),
        .in_plane_c_q16(32'sd512 <<< 16), .in_plane_margin_q4(16'd128), .in_out_ready(1'b1),
        .depth_out_valid(dv), .depth_out_sof(dsof), .depth_out_eol(deol),
        .depth_out_q4(dq), .depth_out_luma(dlum),
        .hdmi_in_de(1'b0), .hdmi_in_x(12'd0), .hdmi_in_y(12'd0),
        .hdmi_in_left(8'd0), .hdmi_in_right(8'd0), .hdmi_in_disp_q4(16'hFFFF),
        .udp_tx_req(1'b0), .udp_tx_msg_type(8'd0), .udp_tx_frame_id(8'd0),
        .udp_tx_row_id(16'd0), .udp_tx_plen(16'd0), .udp_tx_pay_byte(8'd0),
        .udp_rx_valid(1'b0), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0)
    );

    // Encode right pixel = (y*16 + x[3:0]) & 0xFF; compare ZNCC input in_right against true (x,y)!
    integer z_in_cnt = 0, z_rmis = 0;
    always @(posedge clk) begin
        if (rst_n && u_top.post_v) begin
            if (u_top.gen_zncc_v5.zr_rd !== (((z_in_cnt / W) * 16 + (z_in_cnt % 16)) & 8'hFF))
                z_rmis <= z_rmis + 1;
            z_in_cnt <= z_in_cnt + 1;
        end
    end

    integer i;
    initial begin
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);
        for (i = 0; i < W * H; i = i + 1) begin
            @(negedge clk);
            v = 1'b1; sof = (i == 0); eol = ((i % W) == (W - 1));
            l = (((i / W) * 16 + (i % 16)) & 8'hFF);
            r = (((i / W) * 16 + (i % 16)) & 8'hFF);
            @(negedge clk);
            v = 1'b0; sof = 1'b0; eol = 1'b0;
        end
        repeat (W * 20 + 400) @(posedge clk);
        $display("REPRO_5_TOP_ZR_MISALIGN: z_in_cnt=%0d/%0d right_mismatch=%0d (buggy if >0)", z_in_cnt, W*H, z_rmis);
        $finish;
    end
endmodule
