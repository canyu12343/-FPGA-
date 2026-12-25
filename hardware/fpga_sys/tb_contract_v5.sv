`timescale 1ns/1ps
module tb_contract_v5;
    localparam W = 12;
    localparam H = 6;
    localparam N = W * H;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n = 1'b0;
    reg cam_v = 1'b0, cam_sof = 1'b0, cam_eol = 1'b0;
    reg [7:0] cam_l = 8'd0, cam_r = 8'd0;
    reg [31:0] in_fid = 32'd0, in_cid = 32'hCAFE_0001;
    reg [15:0] in_ep = 16'd1;
    reg [63:0] in_ts = 64'd1000;
    reg in_pen = 1'b0;
    reg signed [23:0] in_pa = 24'sd0, in_pb = 24'sd0;
    reg signed [31:0] in_pc = 32'sd0;
    reg [15:0] in_pm = 16'd0;
    reg in_rdy = 1'b1;

    wire f_rdy, f_val;
    wire [31:0] o_fid, o_cid, s_adm, s_done, s_drop;
    wire [15:0] o_ep;
    wire [63:0] o_ts;
    wire [3:0]  s_dreas;
    wire d_v, d_sof, d_eol, loc_v, obs_v;
    wire [15:0] d_q4;
    wire [3:0]  loc_ov;
    wire signed [31:0] loc_z;

    stereo_vision_top #(
        .IMG_W(W), .IMG_H(H), .DMAX(8), .BUF_ROWS(8),
        .FX_INT(586), .FY_INT(586), .CX_INT(6), .CY_INT(3), .FB_MM_Q4(281280),
        .ENABLE_V5_CTRL(1), .WATCHDOG_CYCLES(400)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .cam1_vsync(1'b0), .cam1_href(1'b0), .cam2_vsync(1'b0), .cam2_href(1'b0),
        .cam_in_valid(cam_v), .cam_in_sof(cam_sof), .cam_in_eol(cam_eol),
        .cam_left_raw(cam_l), .cam_right_raw(cam_r),
        .remap_scan_valid(1'b0), .remap_scan_sof(1'b0), .remap_scan_eol(1'b0),
        .cfg_bypass_remap(1'b1),
        .cfg_warn_q4(16'd64), .cfg_danger_q4(16'd128), .cfg_min_hits(16'd2),
        .cfg_ccl_d_min(16'd16), .cfg_ccl_d_max(16'd256), .cfg_ccl_min_area(16'd4), .cfg_ccl_iir_en(1'b0),
        .cfg_ipg_cycles(16'd8),
        .in_frame_id(in_fid), .in_cfg_epoch(in_ep), .in_calib_id(in_cid), .in_timestamp(in_ts),
        .in_plane_en(in_pen), .in_plane_a_q16(in_pa), .in_plane_b_q16(in_pb),
        .in_plane_c_q16(in_pc), .in_plane_margin_q4(in_pm), .in_out_ready(in_rdy),
        .frame_ready(f_rdy), .frame_valid(f_val),
        .out_frame_id(o_fid), .out_cfg_epoch(o_ep), .out_calib_id(o_cid), .out_timestamp(o_ts),
        .stat_admit_cnt(s_adm), .stat_done_cnt(s_done), .stat_drop_cnt(s_drop), .stat_drop_reason(s_dreas),
        .depth_out_valid(d_v), .depth_out_sof(d_sof), .depth_out_eol(d_eol), .depth_out_q4(d_q4),
        .loc_valid(loc_v), .loc_obj_valid(loc_ov), .loc_z_mm(loc_z), .obs_valid(obs_v),
        .hdmi_in_de(1'b0), .hdmi_in_x(12'd0), .hdmi_in_y(12'd0),
        .hdmi_in_left(8'd0), .hdmi_in_right(8'd0), .hdmi_in_disp_q4(16'hFFFF),
        .udp_tx_req(1'b0), .udp_tx_msg_type(8'd0), .udp_tx_frame_id(8'd0),
        .udp_tx_row_id(16'd0), .udp_tx_plen(16'd0), .udp_tx_pay_byte(8'd0),
        .udp_rx_valid(1'b0), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0)
    );

    integer out_pix_tot = 0;
    integer out_sof_tot = 0;
    always @(posedge clk) begin
        if (rst_n && d_v) begin
            out_pix_tot = out_pix_tot + 1;
            if (d_sof) out_sof_tot = out_sof_tot + 1;
        end
    end

    integer err_cnt = 0;
    integer f, p, stall, seed;

    task send_frame(input [31:0] fid, input [15:0] ep, input integer rand_stalls, input integer trunc_len);
        integer i, lim, s;
        begin
            // Wait until frame_ready is high
            while (!f_rdy) @(posedge clk);
            lim = (trunc_len > 0) ? trunc_len : N;
            for (i = 0; i < lim; i = i + 1) begin
                if (rand_stalls && ((i % 7) == 3)) begin
                    @(negedge clk);
                    cam_v = 1'b0; cam_sof = 1'b0; cam_eol = 1'b0;
                    s = (fid + i) % 3;
                    repeat (s + 1) @(posedge clk);
                end
                @(negedge clk);
                in_fid  = fid;
                in_ep   = ep;
                in_ts   = 64'd10000 + fid * 64'd33333;
                // Mid-frame cfg update test: flip in_ep on pixel 10 -> MUST NOT tear latched out_cfg_epoch!
                if (i >= 10) in_ep = ep + 16'd99;
                cam_v   = 1'b1;
                cam_sof = (i == 0);
                cam_eol = ((i % W) == (W - 1));
                cam_l   = (i * 13 + fid) & 8'hFF;
                cam_r   = ((i >= 4) ? ((i - 4) * 13 + fid) : 0) & 8'hFF;
            end
            @(negedge clk);
            cam_v = 1'b0; cam_sof = 1'b0; cam_eol = 1'b0;
        end
    endtask

    initial begin
        seed = 42;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---- TEST 1: 1000 legal frames (mix of gapless & random stalls + mid-frame cfg change) -> 0 err, 0 drop! ----
        for (f = 1; f <= 1000; f = f + 1) begin
            send_frame(f[31:0], f[15:0], (f % 5 == 0) ? 1 : 0, 0);
            // Verify latched epoch matches SOF epoch (NOT mid-frame +99 mutation!)
            if (o_fid !== f[31:0] || o_ep !== f[15:0]) begin
                $display("FAIL T1 frame %0d: o_fid=%0d o_ep=%0d (exp %0d)", f, o_fid, o_ep, f);
                err_cnt = err_cnt + 1;
                f = 1001;
            end
        end
        // Wait for last frame to finish draining
        while (!f_rdy) @(posedge clk);
        repeat (4) @(posedge clk);

        if (s_adm !== 32'd1000 || s_done !== 32'd1000 || s_drop !== 32'd0 ||
            out_sof_tot !== 1000 || out_pix_tot !== (1000 * N)) begin
            $display("FAIL T1 (1000 frames): adm=%0d done=%0d drop=%0d sofs=%0d pix=%0d(exp %0d)",
                     s_adm, s_done, s_drop, out_sof_tot, out_pix_tot, 1000 * N);
            err_cnt = err_cnt + 1;
        end else begin
            $display("PASS T1 (1000 legal frames, stalls + mid-frame cfg): adm=%0d done=%0d drop=%0d pix=%0d",
                     s_adm, s_done, s_drop, out_pix_tot);
        end

        // ---- TEST 2: Back-to-back overlapping SOF while busy -> cleanly dropped & counted ----
        @(negedge clk);
        in_fid = 32'd2001; in_ep = 16'd77;
        cam_v = 1'b1; cam_sof = 1'b1; cam_eol = 1'b0; cam_l = 8'd10; cam_r = 8'd10;
        @(negedge clk); // pixel 1
        cam_sof = 1'b0;
        @(negedge clk); // inject illegal overlapping SOF while busy!
        cam_sof = 1'b1;
        @(negedge clk);
        cam_v = 1'b0; cam_sof = 1'b0;
        // Wait for watchdog recovery on the truncated frame!
        repeat (500) @(posedge clk);
        if (s_drop < 32'd2 || !s_dreas[0] || !s_dreas[3] || !f_rdy) begin
            $display("FAIL T2 (overlap drop + watchdog recovery): drop=%0d reas=%b f_rdy=%b", s_drop, s_dreas, f_rdy);
            err_cnt = err_cnt + 1;
        end else begin
            $display("PASS T2 (overlap drop + short-frame watchdog auto-recovery): drop=%0d reas=%b f_rdy=%b", s_drop, s_dreas, f_rdy);
        end

        if (err_cnt == 0)
            $display("ALL_PASS tb_contract_v5 (1000-frame zero-drop + fault recovery PASS)");
        else
            $display("FAIL tb_contract_v5 (err_cnt=%0d)", err_cnt);
        $finish;
    end
endmodule
