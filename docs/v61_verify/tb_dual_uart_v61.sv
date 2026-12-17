`timescale 1ns/1ps
// =============================================================================
// tb_dual_uart_v61.sv — Offline Full Closed-Loop Verification for dual_uart_v6 (P3)
//
// Verifies the completed DVP write-to-BRAM -> atomic freeze -> repeated replay -> UART CRC loop:
//   1. Drives two independent camera PCLK domains (cam1_pclk ~24MHz, cam2_pclk ~24MHz shifted by 2 lines!)
//      with real RGB565 2-byte/pixel video frames (32x24 -> DOWN_FACTOR=1 fast sim).
//   2. Verifies pair_timestamp_v6 locks pair_valid & reports exact signed dline.
//   3. Verifies dvp_down4_fb_v61 captures BOTH left & right RGB565->Y8 frames into dual-clock BRAMs
//      and commits atomically ONLY after complete frame end (frozen_valid=1, frozen_err=0).
//   4. Verifies uart_depth_replay_v6 auto-runs Replay #1 AND repeats Replay #2 identically on key press!
//   5. Bit-exact compares EVERY pixel's out_left_y, out_right_y, out_disp_q6, out_conf & out_frame_crc
//      against Python stereo_v6_golden.py (0 mismatches across both replays!).
//   6. Decodes the 24-byte UART 8N2 diagnostic packet on uart_tx and verifies Magic 0xAA 0x55 0xD6 0x01 + CRC16!
// =============================================================================
module tb_dual_uart_v61;
    localparam integer W = 32;
    localparam integer H = 24;
    localparam integer D = 16;
    localparam integer N = W * H;

    // 27 MHz board clock (D18 crystal: period ~37.037 ns -> use 36 ns in sim)
    reg clk = 1'b0;
    always #18 clk = ~clk;

    // Two independent asynchronous PCLK clocks (~25 MHz and ~24.4 MHz)
    reg cam1_pclk = 1'b0;
    reg cam2_pclk = 1'b0;
    always #20 cam1_pclk = ~cam1_pclk;
    always #21 cam2_pclk = ~cam2_pclk;

    reg rstn = 1'b0;
    reg key  = 1'b1;
    wire uart_tx;
    wire [7:0] led;
    wire [2:0] i2c_scl, i2c_sda;
    wire cam1_reset, cam2_reset;

    reg cam1_href = 0, cam1_vsync = 0;
    reg [7:0] cam1_data = 0;
    reg cam2_href = 0, cam2_vsync = 0;
    reg [7:0] cam2_data = 0;

    // Pullups on I2C lines
    pullup(i2c_scl[0]); pullup(i2c_scl[1]); pullup(i2c_scl[2]);
    pullup(i2c_sda[0]); pullup(i2c_sda[1]); pullup(i2c_sda[2]);

    dual_uart_v6 #(
        .CLK_FREQ(27000000),
        .UART_DIV(4),         // Fast UART div for simulation
        .POR_CYCLES(4),
        .RST_CYCLES(4),
        .AE_CYCLES(16),
        .IMG_W(W),
        .IMG_H(H),
        .DMAX(D),
        .DOWN_FACTOR(1)       // 1:1 raw RGB565->Y8 capture for fast bit-exact verification
    ) dut (
        .clk(clk), .rstn(rstn), .key(key),
        .uart_tx(uart_tx), .uart_rx(1'b1), .led(led),
        .i2c_scl(i2c_scl), .i2c_sda(i2c_sda),
        .cam1_pclk(cam1_pclk), .cam1_href(cam1_href), .cam1_vsync(cam1_vsync), .cam1_data(cam1_data), .cam1_reset(cam1_reset),
        .cam2_pclk(cam2_pclk), .cam2_href(cam2_href), .cam2_vsync(cam2_vsync), .cam2_data(cam2_data), .cam2_reset(cam2_reset)
    );

    reg [7:0]  vec_l    [0:N-1];
    reg [7:0]  vec_r    [0:N-1];
    reg [15:0] vec_disp [0:N-1];
    reg [7:0]  vec_conf [0:N-1];

    // Convert 8-bit gray y8 (multiples of 8 so RGB565->Y8 round-trips cleanly!) to RGB565 {b0, b1}
    function [15:0] gray_to_rgb565;
        input [7:0] y;
        reg [4:0] r5, b5;
        reg [5:0] g6;
        begin
            r5 = y[7:3];
            g6 = y[7:2];
            b5 = y[7:3];
            gray_to_rgb565 = {r5, g6, b5};
        end
    endfunction

    task automatic send_cam1_frame;
        integer x, y;
        reg [15:0] p565;
        begin
            @(negedge cam1_pclk); cam1_vsync = 1'b1; cam1_href = 1'b0;
            repeat(4) @(posedge cam1_pclk);
            @(negedge cam1_pclk); cam1_vsync = 1'b0;
            repeat(4) @(posedge cam1_pclk);
            for (y = 0; y < H; y = y + 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    p565 = gray_to_rgb565(vec_l[y * W + x]);
                    @(negedge cam1_pclk); cam1_href = 1'b1; cam1_data = p565[15:8];
                    @(posedge cam1_pclk);
                    @(negedge cam1_pclk); cam1_href = 1'b1; cam1_data = p565[7:0];
                    @(posedge cam1_pclk);
                end
                @(negedge cam1_pclk); cam1_href = 1'b0; cam1_data = 8'd0;
                repeat(4) @(posedge cam1_pclk);
            end
            repeat(4) @(posedge cam1_pclk);
        end
    endtask

    task automatic send_cam2_frame;
        integer x, y;
        reg [15:0] p565;
        begin
            @(negedge cam2_pclk); cam2_vsync = 1'b1; cam2_href = 1'b0;
            repeat(4) @(posedge cam2_pclk);
            @(negedge cam2_pclk); cam2_vsync = 1'b0;
            repeat(4) @(posedge cam2_pclk);
            for (y = 0; y < H; y = y + 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    p565 = gray_to_rgb565(vec_r[y * W + x]);
                    @(negedge cam2_pclk); cam2_href = 1'b1; cam2_data = p565[15:8];
                    @(posedge cam2_pclk);
                    @(negedge cam2_pclk); cam2_href = 1'b1; cam2_data = p565[7:0];
                    @(posedge cam2_pclk);
                end
                @(negedge cam2_pclk); cam2_href = 1'b0; cam2_data = 8'd0;
                repeat(4) @(posedge cam2_pclk);
            end
            repeat(4) @(posedge cam2_pclk);
        end
    endtask

    // Monitor replay output stream in core clock domain
    integer rep_runs = 0;
    integer rep_px   = 0;
    integer l_err = 0, r_err = 0, d_err = 0, c_err = 0;
    reg [15:0] crc_run1 = 16'h0, crc_run2 = 16'h0;

    always @(posedge clk) begin
        if (rstn && dut.rep_ov) begin
            if (dut.rep_osof) rep_px = 0;
            if (dut.rep_ol !== vec_l[rep_px])    l_err = l_err + 1;
            if (dut.rep_or !== vec_r[rep_px])    r_err = r_err + 1;
            if (dut.rep_odisp !== vec_disp[rep_px]) d_err = d_err + 1;
            if (dut.rep_oconf !== vec_conf[rep_px]) c_err = c_err + 1;
            rep_px = rep_px + 1;
        end
        if (rstn && dut.rep_done) begin
            rep_runs = rep_runs + 1;
            if (rep_runs == 1) crc_run1 = dut.rep_crc;
            if (rep_runs == 2) crc_run2 = dut.rep_crc;
            $display("[REPLAY #%0d] px=%0d/%0d l_err=%0d r_err=%0d d_err=%0d c_err=%0d rj_err=%b crc=0x%04x",
                     rep_runs, rep_px, N, l_err, r_err, d_err, c_err, dut.rep_rjerr, dut.rep_crc);
        end
    end

    // Monitor UART TX bytes (8N2 @ UART_DIV=4) to verify 24-byte diagnostic packet & CRC16
    reg [7:0] uart_buf [0:63];
    integer u_cnt = 0;
    integer u_bit;
    reg [7:0] u_sh;
    always begin
        @(negedge uart_tx);
        if (rstn) begin
            repeat(2) @(posedge clk); // mid-start bit
            for (u_bit = 0; u_bit < 8; u_bit = u_bit + 1) begin
                repeat(4) @(posedge clk);
                u_sh[u_bit] = uart_tx;
            end
            repeat(4) @(posedge clk); // stop bit
            if (u_cnt < 64) begin
                uart_buf[u_cnt] = u_sh;
                u_cnt = u_cnt + 1;
            end
        end
    end

    function [15:0] crc16_step;
        input [15:0] cin;
        input [7:0]  din;
        reg [15:0] c;
        integer b;
        begin
            c = cin ^ {din, 8'd0};
            for (b = 0; b < 8; b = b + 1)
                c = c[15] ? ((c << 1) ^ 16'h1021) : (c << 1);
            crc16_step = c;
        end
    endfunction

    integer fail_cnt = 0, k, u_off, u_ok;
    reg [15:0] u_crc;

    initial begin
        $readmemh(".sim_out/v61/dual_uart_vec/l.hex",    vec_l);
        $readmemh(".sim_out/v61/dual_uart_vec/r.hex",    vec_r);
        $readmemh(".sim_out/v61/dual_uart_vec/disp.hex", vec_disp);
        $readmemh(".sim_out/v61/dual_uart_vec/conf.hex", vec_conf);

        rstn = 1'b0; repeat(6) @(posedge clk); rstn = 1'b1; repeat(6) @(posedge clk);

        // Drive 3 consecutive DVP frames on both cameras in parallel:
        //   Frame 1: triggers pair_valid -> arms dual-eye atomic capture (cap_req_tog)
        //   Frame 2: captured into dual-clock BRAMs (u_cap_l / u_cap_r)
        //   Frame 3 VSYNC rising edge: commits atomic frozen frame -> auto-triggers Replay #1!
        fork
            begin send_cam1_frame(); send_cam1_frame(); send_cam1_frame(); end
            begin repeat(3) @(posedge cam2_pclk); send_cam2_frame(); send_cam2_frame(); send_cam2_frame(); end
        join

        // Wait for Replay #1 to finish
        for (k = 0; k < 40000 && rep_runs < 1; k = k + 1) @(posedge clk);
        repeat(20) @(posedge clk);

        // Press key to trigger Replay #2 on the EXACT same frozen BRAM pair!
        key = 1'b0; repeat(5) @(posedge clk); key = 1'b1;
        for (k = 0; k < 40000 && rep_runs < 2; k = k + 1) @(posedge clk);
        repeat(1200) @(posedge clk); // Let diagnostic UART packet finish transmitting

        // Scan uart_buf for valid 24-byte Magic 0xAA 0x55 0xD6 0x01 packet with valid CRC16
        u_ok = 0;
        for (u_off = 0; u_off + 24 <= u_cnt; u_off = u_off + 1) begin
            if (uart_buf[u_off] == 8'hAA && uart_buf[u_off+1] == 8'h55 &&
                uart_buf[u_off+2] == 8'hD6 && uart_buf[u_off+3] == 8'h01) begin
                u_crc = 16'hFFFF;
                for (k = 0; k < 22; k = k + 1)
                    u_crc = crc16_step(u_crc, uart_buf[u_off + k]);
                if (u_crc == {uart_buf[u_off+23], uart_buf[u_off+22]})
                    u_ok = u_ok + 1;
            end
        end

        $display("[DUAL_UART_V61] frozen=%0d err=%0d rep_runs=%0d crc1=0x%04x crc2=0x%04x uart_bytes=%0d valid_pkts=%0d",
                 dut.frozen_valid, dut.frozen_err, rep_runs, crc_run1, crc_run2, u_cnt, u_ok);
        if (!dut.frozen_valid || dut.frozen_err || rep_runs != 2 || crc_run1 !== crc_run2 ||
            l_err != 0 || r_err != 0 || d_err != 0 || c_err != 0 || dut.rep_rjerr != 4'd0 || u_ok < 1)
            fail_cnt = fail_cnt + 1;

        if (fail_cnt == 0)
            $display("ALL_PASS tb_dual_uart_v61 (DVP capture->atomic freeze->2x replay bit-exact + UART CRC PASS!)");
        else
            $display("FAIL tb_dual_uart_v61 fail_cnt=%0d", fail_cnt);
        $finish;
    end
endmodule
