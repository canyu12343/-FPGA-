`timescale 1ns/1ps
// =============================================================================
// tb_obstacle_5sector.v — 冲冠版 5 扇区避障 + 变频倒车雷达 PWM + 机械臂引导帧 TB
// =============================================================================
module tb_obstacle_5sector;
    localparam W = 50;
    localparam H = 20;

    reg clk, rst_n;
    reg in_valid, in_sof, in_eol;
    reg [15:0] in_disp_q4;
    wire out_valid, out_buzzer_en, out_buzzer_pwm, arm_tx_valid;
    wire [9:0]  out_sector_alert;
    wire [1:0]  out_global_alert;
    wire [79:0] out_sector_disp_q4;
    wire [2:0]  out_led_ryg;
    wire [7:0]  arm_tx_byte;

    obstacle_5sector #(.IMG_W(W), .IMG_H(H), .PWM_BASE_DIV(32'd8)) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .in_sof(in_sof), .in_eol(in_eol), .in_disp_q4(in_disp_q4),
        .cfg_warn_q4(16'd320),
        .cfg_danger_q4(16'd640),
        .cfg_min_hits(16'd15),
        .out_valid(out_valid),
        .out_sector_alert(out_sector_alert),
        .out_global_alert(out_global_alert),
        .out_sector_disp_q4(out_sector_disp_q4), .out_frame_valid_cnt(),
        .out_led_ryg(out_led_ryg),
        .out_buzzer_en(out_buzzer_en),
        .out_buzzer_pwm(out_buzzer_pwm),
        .arm_tx_valid(arm_tx_valid),
        .arm_tx_byte(arm_tx_byte)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer x, y, arm_cnt, pwm_toggles;
    reg prev_pwm;
    reg [7:0] arm_buf [0:31];

    always @(posedge clk) begin
        if (rst_n) begin
            if (arm_tx_valid) begin
                arm_buf[arm_cnt] <= arm_tx_byte;
                arm_cnt <= arm_cnt + 1;
            end
            if (out_buzzer_pwm !== prev_pwm)
                pwm_toggles <= pwm_toggles + 1;
            prev_pwm <= out_buzzer_pwm;
        end
    end

    initial begin
        rst_n = 1'b0; in_valid = 1'b0; in_sof = 1'b0; in_eol = 1'b0; in_disp_q4 = 16'd160;
        arm_cnt = 0; pwm_toggles = 0; prev_pwm = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        for (y = 0; y < H; y = y + 1) begin
            for (x = 0; x < W; x = x + 1) begin
                @(posedge clk);
                in_valid <= 1'b1;
                in_sof   <= (x == 0 && y == 0);
                in_eol   <= (x == W - 1);
                if (x == 2 && y < 3)
                    in_disp_q4 <= 16'd800; // 孤立噪点
                else if (x >= 12 && x <= 15 && y >= 5 && y <= 9)
                    in_disp_q4 <= 16'd400; // Sector 1 WARN
                else if (x >= 32 && x <= 36 && y >= 4 && y <= 8)
                    in_disp_q4 <= 16'd720; // Sector 3 DANGER (720 < 800 crit -> 变频脉冲)
                else
                    in_disp_q4 <= 16'd128;
            end
        end
        @(posedge clk);
        in_valid <= 1'b0; in_sof <= 1'b0; in_eol <= 1'b0;
        @(posedge clk);

        if (!out_valid || out_global_alert !== 2'd2 || out_led_ryg !== 3'b100 || !out_buzzer_en ||
            out_sector_alert !== {2'd0, 2'd2, 2'd0, 2'd1, 2'd0}) begin
            $display("FAIL tb_obstacle_5sector: valid=%0d g_al=%0d sec=%b", out_valid, out_global_alert, out_sector_alert);
            $finish;
        end

        repeat (30) @(posedge clk);
        // 核对机械臂 ASCII 帧 "$PICK,A=2,D=02D0\r\n" (18 bytes, 720 = 0x02D0) 与 PWM 脉冲翻转
        if (arm_cnt !== 18 || arm_buf[0] !== 8'h24 || arm_buf[8] !== 8'h32 ||
            arm_buf[12] !== 8'h30 || arm_buf[13] !== 8'h32 || arm_buf[14] !== 8'h44 || arm_buf[15] !== 8'h30 ||
            pwm_toggles < 4) begin
            $display("FAIL tb_obstacle_5sector (ARM/PWM): arm_cnt=%0d pwm_toggles=%0d ch8=%c ch12..15=%c%c%c%c",
                     arm_cnt, pwm_toggles, arm_buf[8], arm_buf[12], arm_buf[13], arm_buf[14], arm_buf[15]);
            $finish;
        end
        $display("PASS tb_obstacle_5sector: sec=%b DANGER + PWM(%0d toggles) + ARM('$PICK,A=2,D=02D0') verified!",
                 out_sector_alert, pwm_toggles);
        $finish;
    end
endmodule
