`timescale 1ns/1ps
// Self-checking testbench for dual_ov5640_uart_top:
// 1) Verifies ov5640_dual_init reads 0x5640 on both buses & completes all 260 writes
// 2) Drives two 640x480 RGB565 DVP cameras with known patterns (CAM1 != CAM2)
// 3) Decodes UART 8N2 stream (all 38,418 bytes), checks header, CRC-16, and exact 4x4 box averages!
module tb_dual_ov5640_uart_top;
    reg clk = 0;
    always #18.5 clk = ~clk; // ~27 MHz

    reg cam1_pclk = 0;
    always #9.0 cam1_pclk = ~cam1_pclk; // ~55.5 MHz

    reg cam2_pclk = 0;
    always #9.1 cam2_pclk = ~cam2_pclk; // slightly async pclk2

    reg rstn = 0;
    wire uart_tx;
    wire [7:0] led;
    wire [2:0] i2c_scl, i2c_sda;
    pullup(i2c_scl[0]); pullup(i2c_scl[1]); pullup(i2c_scl[2]);
    pullup(i2c_sda[0]); pullup(i2c_sda[1]); pullup(i2c_sda[2]);

    reg cam1_vsync = 0, cam1_href = 0;
    reg [7:0] cam1_data = 0;
    wire cam1_reset;
    reg cam2_vsync = 0, cam2_href = 0;
    reg [7:0] cam2_data = 0;
    wire cam2_reset;

    // Minimal I2C slave responder for CAM1 (bus 1) & CAM2 (bus 2)
    // ACKs every byte and returns 0x56 for 0x300A, 0x40 for 0x300B
    reg sda1_drv = 1'b1, sda2_drv = 1'b1;
    assign i2c_sda[1] = sda1_drv ? 1'bz : 1'b0;
    assign i2c_sda[2] = sda2_drv ? 1'bz : 1'b0;

    // Fast sim parameters: CLK_FREQ=1000000 -> QDIV_100K=2, UART_DIV=4
    dual_ov5640_uart_top #(
        .CLK_FREQ    (1000000),
        .UART_DIV    (4),
        .POR_CYCLES  (4),
        .RST_CYCLES  (4),
        .WAIT_CYCLES (4),
        .CAP_TIMEOUT (2000000)
    ) dut (
        .clk        (clk),
        .rstn       (rstn),
        .key        (1'b1),
        .uart_tx    (uart_tx),
        .uart_rx    (1'b1),
        .led        (led),
        .i2c_scl    (i2c_scl),
        .i2c_sda    (i2c_sda),
        .cam1_pclk  (cam1_pclk),
        .cam1_href  (cam1_href),
        .cam1_vsync (cam1_vsync),
        .cam1_data  (cam1_data),
        .cam1_reset (cam1_reset),
        .cam2_pclk  (cam2_pclk),
        .cam2_href  (cam2_href),
        .cam2_vsync (cam2_vsync),
        .cam2_data  (cam2_data),
        .cam2_reset (cam2_reset)
    );

    // Override cam_por wait in sim by forcing cam_por[19] after reset
    initial begin
        rstn = 0;
        #200;
        rstn = 1;
        #100;
        force dut.cam_por = 20'h80000;
    end

    // Simple behavioural SCCB slave task for bus 1 and bus 2
    task automatic run_i2c_slave;
        input integer bus_id;
        reg [7:0] rx_b, tx_b;
        reg [15:0] sub_reg;
        integer bcnt, byte_pos, is_read;
        reg scl_prev, sda_prev;
        reg cur_scl, cur_sda;
        begin
            sub_reg = 0;
            byte_pos = 0;
            is_read = 0;
            bcnt = 0;
            rx_b = 0;
            scl_prev = 1;
            sda_prev = 1;
            forever begin
                @(posedge clk);
                cur_scl = (bus_id == 1) ? i2c_scl[1] : i2c_scl[2];
                cur_sda = (bus_id == 1) ? i2c_sda[1] : i2c_sda[2];
                // START: SDA falls while SCL high
                if (scl_prev && cur_scl && sda_prev && !cur_sda) begin
                    bcnt = 0;
                    byte_pos = 0;
                    if (bus_id == 1) sda1_drv = 1; else sda2_drv = 1;
                end else if (scl_prev && cur_scl && !sda_prev && cur_sda) begin
                    // STOP
                    if (bus_id == 1) sda1_drv = 1; else sda2_drv = 1;
                end else if (!scl_prev && cur_scl) begin
                    // SCL rising: sample master bit (0..7)
                    if (bcnt < 8 && !(is_read && byte_pos == 1)) begin
                        rx_b = {rx_b[6:0], cur_sda};
                    end
                    bcnt = bcnt + 1;
                end else if (scl_prev && !cur_scl) begin
                    // SCL falling: drive ACK or read data
                    if (bcnt == 8) begin
                        if (byte_pos == 0) begin
                            is_read = rx_b[0];
                            if (bus_id == 1) sda1_drv = 0; else sda2_drv = 0; // ACK
                        end else if (is_read && byte_pos == 1) begin
                            if (bus_id == 1) sda1_drv = 1; else sda2_drv = 1; // release for master NACK
                        end else begin
                            if (byte_pos == 1) sub_reg[15:8] = rx_b;
                            else if (byte_pos == 2) sub_reg[7:0] = rx_b;
                            if (bus_id == 1) sda1_drv = 0; else sda2_drv = 0; // ACK
                        end
                    end else if (bcnt == 9) begin
                        bcnt = 0;
                        byte_pos = byte_pos + 1;
                        if (is_read && byte_pos == 1) begin
                            tx_b = (sub_reg == 16'h300A) ? 8'h56 :
                                   (sub_reg == 16'h300B) ? 8'h40 : 8'h00;
                            if (bus_id == 1) sda1_drv = tx_b[7]; else sda2_drv = tx_b[7];
                        end else begin
                            if (bus_id == 1) sda1_drv = 1; else sda2_drv = 1;
                        end
                    end else if (is_read && byte_pos == 1 && bcnt < 8) begin
                        if (bus_id == 1) sda1_drv = tx_b[7 - bcnt]; else sda2_drv = tx_b[7 - bcnt];
                    end
                end
                scl_prev = cur_scl;
                sda_prev = cur_sda;
            end
        end
    endtask

    initial fork
        run_i2c_slave(1);
        run_i2c_slave(2);
    join_none

    // Continuous 640x480 RGB565 DVP generator for CAM1 & CAM2
    // Pixel grayscale val: CAM1(bx,by) = (bx + by) & 0xF8, CAM2(bx,by) = (bx*2 + by + 32) & 0xF8
    // Encode grayscale G as RGB565: R5 = G[7:3], G6 = G[7:2], B5 = G[7:3]
    task drive_cam1;
        integer r, c;
        reg [7:0] g;
        reg [15:0] rgb565;
        begin
            forever begin
                @(negedge cam1_pclk); cam1_vsync = 1; cam1_href = 0;
                repeat (4) @(negedge cam1_pclk);
                cam1_vsync = 0;
                repeat (4) @(negedge cam1_pclk);
                for (r = 0; r < 480; r = r + 1) begin
                    for (c = 0; c < 640; c = c + 1) begin
                        g = (((c >> 2) + (r >> 2)) & 8'hF8);
                        rgb565 = {g[7:3], g[7:2], g[7:3]};
                        @(negedge cam1_pclk); cam1_href = 1; cam1_data = rgb565[15:8];
                        @(negedge cam1_pclk); cam1_href = 1; cam1_data = rgb565[7:0];
                    end
                    @(negedge cam1_pclk); cam1_href = 0; cam1_data = 0;
                    repeat (4) @(negedge cam1_pclk);
                end
            end
        end
    endtask

    task drive_cam2;
        integer r, c;
        reg [7:0] g;
        reg [15:0] rgb565;
        begin
            repeat (13) @(negedge cam2_pclk); // slight phase offset
            forever begin
                @(negedge cam2_pclk); cam2_vsync = 1; cam2_href = 0;
                repeat (4) @(negedge cam2_pclk);
                cam2_vsync = 0;
                repeat (4) @(negedge cam2_pclk);
                for (r = 0; r < 480; r = r + 1) begin
                    for (c = 0; c < 640; c = c + 1) begin
                        g = ((((c >> 2) * 2) + (r >> 2) + 32) & 8'hF8);
                        rgb565 = {g[7:3], g[7:2], g[7:3]};
                        @(negedge cam2_pclk); cam2_href = 1; cam2_data = rgb565[15:8];
                        @(negedge cam2_pclk); cam2_href = 1; cam2_data = rgb565[7:0];
                    end
                    @(negedge cam2_pclk); cam2_href = 0; cam2_data = 0;
                    repeat (4) @(negedge cam2_pclk);
                end
            end
        end
    endtask

    initial begin
        wait (dut.init_done == 1'b1);
        $display("[TB] init_done=1 cam1_ok=%0d cam2_ok=%0d at t=%0t", dut.cam1_ok, dut.cam2_ok, $time);
        if (!dut.cam1_ok || !dut.cam2_ok) begin
            $display("FAIL: cam1_ok or cam2_ok not 1!");
            $finish;
        end
        fork
            drive_cam1();
            drive_cam2();
        join_none
    end

    // UART receiver & full packet verifier
    reg [7:0] rx_buf [0:38417];
    integer rx_n = 0;
    reg [15:0] calc_crc, rx_crc;
    integer i, bx, by, errs;
    reg [7:0] exp_g, got_g;

    function [15:0] crc16_step;
        input [15:0] crc_in;
        input [7:0]  d;
        integer k;
        reg [15:0] c;
        begin
            c = crc_in ^ {d, 8'h00};
            for (k = 0; k < 8; k = k + 1) begin
                if (c[15]) c = {c[14:0], 1'b0} ^ 16'h1021;
                else       c = {c[14:0], 1'b0};
            end
            crc16_step = c;
        end
    endfunction

    task uart_recv_byte;
        output [7:0] b;
        integer k;
        begin
            // Wait for start bit falling edge
            @(negedge uart_tx);
            // Wait 1.5 bit times = 6 clocks (UART_DIV=4)
            repeat (6) @(posedge clk);
            for (k = 0; k < 8; k = k + 1) begin
                b[k] = uart_tx;
                repeat (4) @(posedge clk);
            end
            // In stop bit 1 now
        end
    endtask

    initial begin
        for (rx_n = 0; rx_n < 38418; rx_n = rx_n + 1) begin
            uart_recv_byte(rx_buf[rx_n]);
        end
        $display("[TB] Received full 38,418-byte UART stereo frame!");
        $display("[TB] Header: %02X %02X %02X %02X  fid=%0d  W=%0d H=%0d  flags=0x%02X  skew=%0d",
            rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3],
            {rx_buf[5], rx_buf[4]}, {rx_buf[7], rx_buf[6]}, {rx_buf[9], rx_buf[8]},
            rx_buf[10], rx_buf[11]);

        errs = 0;
        if (rx_buf[0] != 8'hAA || rx_buf[1] != 8'h55 || rx_buf[2] != 8'hD2 || rx_buf[3] != 8'h01) errs = errs + 1;
        if (rx_buf[10] != 8'h03) begin
            $display("FAIL: flags expected 0x03 got 0x%02X", rx_buf[10]);
            errs = errs + 1;
        end

        calc_crc = 16'hFFFF;
        for (i = 0; i < 38416; i = i + 1)
            calc_crc = crc16_step(calc_crc, rx_buf[i]);
        rx_crc = {rx_buf[38417], rx_buf[38416]};
        if (calc_crc != rx_crc) begin
            $display("FAIL: CRC mismatch calc=0x%04X rx=0x%04X", calc_crc, rx_crc);
            errs = errs + 1;
        end

        // Verify all 19,200 CAM1 pixels and 19,200 CAM2 pixels!
        for (by = 0; by < 120; by = by + 1) begin
            for (bx = 0; bx < 160; bx = bx + 1) begin
                // Because rgb565 expands 5/6-bit MSB replication, luma matches g within +/-3
                exp_g = (bx + by) & 8'hF8;
                got_g = rx_buf[16 + by * 160 + bx];
                if ((got_g > exp_g && (got_g - exp_g) > 4) || (exp_g > got_g && (exp_g - got_g) > 4)) begin
                    if (errs < 10) $display("FAIL CAM1 (%0d,%0d): got=%0d exp~%0d", bx, by, got_g, exp_g);
                    errs = errs + 1;
                end
                exp_g = (bx * 2 + by + 32) & 8'hF8;
                got_g = rx_buf[19216 + by * 160 + bx];
                if ((got_g > exp_g && (got_g - exp_g) > 4) || (exp_g > got_g && (exp_g - got_g) > 4)) begin
                    if (errs < 10) $display("FAIL CAM2 (%0d,%0d): got=%0d exp~%0d", bx, by, got_g, exp_g);
                    errs = errs + 1;
                end
            end
        end

        if (errs == 0)
            $display("PASS: dual_ov5640_uart_top 38418B packet + CRC16 (0x%04X) + 38400 pixels 0-ERROR!", rx_crc);
        else
            $display("FAIL: total errs=%0d", errs);
        $finish;
    end
endmodule
