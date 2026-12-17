`timescale 1ns/1ps
// Self-checking TB for ov5640_dual_init_sync.v (P0.4 Hardware 180-deg flip + Group-0 Master-Slave AE/AGC Lock)
module tb_ov5640_dual_init_sync;
    reg clk = 0;
    always #18.5 clk = ~clk;
    reg rst = 1;

    wire [2:0] scl, sda;
    pullup(scl[0]); pullup(scl[1]); pullup(scl[2]);
    pullup(sda[0]); pullup(sda[1]); pullup(sda[2]);
    reg sda1_drv = 1'b1, sda2_drv = 1'b1;
    assign sda[1] = sda1_drv ? 1'bz : 1'b0;
    assign sda[2] = sda2_drv ? 1'bz : 1'b0;

    wire cam1_ok, cam2_ok, ae_locked, init_done;
    ov5640_dual_init_sync #(
        .CLK_FREQ(1000000), .POR_CYCLES(4), .RST_CYCLES(4), .AE_CYCLES(8)
    ) dut (
        .clk(clk), .rst(rst), .i2c_scl(scl), .i2c_sda(sda),
        .cam1_ok(cam1_ok), .cam2_ok(cam2_ok), .ae_locked(ae_locked), .init_done(init_done)
    );

    reg [7:0] c1_3820 = 0, c1_3821 = 0, c1_3503 = 0, c1_3501 = 0, c1_350b = 0, c1_3212 = 0;
    reg [7:0] c2_3820 = 0, c2_3821 = 0, c2_3503 = 0, c2_3501 = 0, c2_350b = 0, c2_3212 = 0;
    integer c1_grp = 0, c2_grp = 0;

    task automatic run_slave(input integer bus_id);
        reg [7:0] rx_b, tx_b;
        reg [15:0] sub_reg;
        integer bcnt, byte_pos, is_read;
        reg scl_prev, sda_prev, cur_scl, cur_sda;
        begin
            sub_reg = 0; byte_pos = 0; is_read = 0; bcnt = 0; rx_b = 0;
            scl_prev = 1; sda_prev = 1;
            forever begin
                @(posedge clk);
                cur_scl = (bus_id == 1) ? scl[1] : scl[2];
                cur_sda = (bus_id == 1) ? sda[1] : sda[2];
                if (scl_prev && cur_scl && sda_prev && !cur_sda) begin
                    bcnt = 0; byte_pos = 0;
                    if (bus_id == 1) sda1_drv = 1; else sda2_drv = 1;
                end else if (scl_prev && cur_scl && !sda_prev && cur_sda) begin
                    if (bus_id == 1) sda1_drv = 1; else sda2_drv = 1;
                end else if (!scl_prev && cur_scl) begin
                    if (bcnt < 8 && !(is_read && byte_pos == 1)) rx_b = {rx_b[6:0], cur_sda};
                    bcnt = bcnt + 1;
                end else if (scl_prev && !cur_scl) begin
                    if (bcnt == 8) begin
                        if (byte_pos == 0) begin
                            is_read = rx_b[0];
                            if (bus_id == 1) sda1_drv = 0; else sda2_drv = 0;
                        end else if (is_read && byte_pos == 1) begin
                            if (bus_id == 1) sda1_drv = 1; else sda2_drv = 1;
                        end else begin
                            if (byte_pos == 1) sub_reg[15:8] = rx_b;
                            else if (byte_pos == 2) sub_reg[7:0] = rx_b;
                            else if (byte_pos == 3) begin
                                if (bus_id == 1) begin
                                    if (sub_reg == 16'h3820) c1_3820 = rx_b;
                                    if (sub_reg == 16'h3821) c1_3821 = rx_b;
                                    if (sub_reg == 16'h3503) c1_3503 = rx_b;
                                    if (sub_reg == 16'h3501) c1_3501 = rx_b;
                                    if (sub_reg == 16'h350B) c1_350b = rx_b;
                                    if (sub_reg == 16'h3212) begin c1_3212 = rx_b; c1_grp = c1_grp + 1; end
                                end else begin
                                    if (sub_reg == 16'h3820) c2_3820 = rx_b;
                                    if (sub_reg == 16'h3821) c2_3821 = rx_b;
                                    if (sub_reg == 16'h3503) c2_3503 = rx_b;
                                    if (sub_reg == 16'h3501) c2_3501 = rx_b;
                                    if (sub_reg == 16'h350B) c2_350b = rx_b;
                                    if (sub_reg == 16'h3212) begin c2_3212 = rx_b; c2_grp = c2_grp + 1; end
                                end
                            end
                            if (bus_id == 1) sda1_drv = 0; else sda2_drv = 0;
                        end
                    end else if (bcnt == 9) begin
                        bcnt = 0; byte_pos = byte_pos + 1;
                        if (is_read && byte_pos == 1) begin
                            case (sub_reg)
                                16'h300A: tx_b = 8'h56;
                                16'h300B: tx_b = 8'h40;
                                16'h3500: tx_b = 8'h01;
                                16'h3501: tx_b = 8'h5A; // mock CAM1 converged exposure
                                16'h3502: tx_b = 8'h80;
                                16'h350A: tx_b = 8'h00;
                                16'h350B: tx_b = 8'h3C; // mock CAM1 converged gain
                                default:  tx_b = 8'h00;
                            endcase
                            if (bus_id == 1) sda1_drv = tx_b[7]; else sda2_drv = tx_b[7];
                        end else begin
                            if (bus_id == 1) sda1_drv = 1; else sda2_drv = 1;
                        end
                    end else if (is_read && byte_pos == 1 && bcnt < 8) begin
                        if (bus_id == 1) sda1_drv = tx_b[7 - bcnt]; else sda2_drv = tx_b[7 - bcnt];
                    end
                end
                scl_prev = cur_scl; sda_prev = cur_sda;
            end
        end
    endtask

    initial fork
        run_slave(1);
        run_slave(2);
    join_none

    initial begin
        #100; rst = 0;
        wait (init_done == 1'b1);
        #200;
        $display("[TB_SYNC] cam1_ok=%0d cam2_ok=%0d ae_locked=%0d", cam1_ok, cam2_ok, ae_locked);
        $display("[TB_SYNC] CAM1: 3820=%02x 3821=%02x 3503=%02x 3501=%02x 350B=%02x grp_writes=%0d last3212=%02x",
                 c1_3820, c1_3821, c1_3503, c1_3501, c1_350b, c1_grp, c1_3212);
        $display("[TB_SYNC] CAM2: 3820=%02x 3821=%02x 3503=%02x 3501=%02x 350B=%02x grp_writes=%0d last3212=%02x",
                 c2_3820, c2_3821, c2_3503, c2_3501, c2_350b, c2_grp, c2_3212);
        if (cam1_ok && cam2_ok && ae_locked &&
            c1_3820 == 8'h47 && c1_3821 == 8'h01 && c2_3820 == 8'h47 && c2_3821 == 8'h01 &&
            c1_3503 == 8'h03 && c2_3503 == 8'h03 &&
            c1_3501 == 8'h5A && c2_3501 == 8'h5A &&
            c1_350b == 8'h3C && c2_350b == 8'h3C &&
            c1_grp == 3 && c2_grp == 3 && c1_3212 == 8'hA0 && c2_3212 == 8'hA0)
            $display("PASS tb_ov5640_dual_init_sync: HW 180-deg flip + Group-0 Master-Slave AE/AGC Lock VERIFIED!");
        else
            $display("FAIL tb_ov5640_dual_init_sync!");
        $finish;
    end
endmodule
