`timescale 1ns/1ps
module tb_sync_v7;
    reg clk = 1'b0;
    always #18.5 clk = ~clk; // ~27 MHz

    integer err_cnt = 0;

    // -------------------------------------------------------------------------
    // Reusable OV5640 SCCB Slave Model with Fault Injection:
    //   fault_mode = 0: normal ACK + register file
    //   fault_mode = 1: NACK all transactions (disconnected eye)
    //   fault_mode = 2: Corrupt 0x3501 readback (returns +1 mismatch)
    // -------------------------------------------------------------------------
    reg rst = 1'b1;
    reg [1:0] fault1 = 2'd0;
    reg [1:0] fault2 = 2'd0;
    reg       stall_scl = 1'b0;

    wire [2:0] scl;
    wire [2:0] sda;
    reg sda1_drv = 1'b1;
    reg sda2_drv = 1'b1;

    pullup (scl[0]); pullup (scl[1]); pullup (scl[2]);
    pullup (sda[0]); pullup (sda[1]); pullup (sda[2]);

    assign sda[1] = (fault1 == 2'd1) ? 1'b1 : (sda1_drv ? 1'bz : 1'b0);
    assign sda[2] = (fault2 == 2'd1) ? 1'b1 : (sda2_drv ? 1'bz : 1'b0);
    assign scl[1] = stall_scl ? 1'b0 : 1'bz;

    wire cam1_ok, cam2_ok, ae_locked, init_done;
    wire [3:0] err_flags;

    reg [11:0] ticks=0;
    reg stop2=0, cmd=0;
    wire ready,ack,failed,flip;
    always @(posedge clk) begin
        ticks<=ticks+1;
        if (!rst && dut.phase==7 && dut.st==dut.S_SYNC_LOAD &&
            (dut.frames1<2 || dut.frames2<2)) $fatal(1,"early readback");
    end
    ov5640_dual_init_sync #(
        .FRAME_SYNC(1),
        .CLK_FREQ    (1000000),
        .POR_CYCLES  (4),
        .RST_CYCLES  (4),
        .AE_CYCLES   (8),
        .I2C_TIMEOUT (2500)
    ) dut (
        .clk(clk), .rst(rst), .vsync1(ticks==20),.vsync2(!stop2 && ticks==320),
        .vts_valid(cmd),.vts_eye(1'b1),.vts_value(16'd6000),
        .vts_ready(ready),.vts_done(ack),.vts_failed(failed),.flip_verified(flip),
        .i2c_scl(scl), .i2c_sda(sda),
        .cam1_ok(cam1_ok), .cam2_ok(cam2_ok),
        .ae_locked(ae_locked), .init_done(init_done),
        .err_flags(err_flags)
    );

    reg [7:0] reg1 [0:65535];
    reg [7:0] reg2 [0:65535];
    integer grp1_cnt = 0, grp2_cnt = 0;

    // Simple behavioral SCCB slave helper tasks (spawned per bus)
    task automatic run_slave(input integer bus_id);
        integer st, bit_cnt, rw;
        reg [7:0] sh, dev, rbyte;
        reg [15:0] sub;
        reg prev_sda, prev_scl;
        reg [1:0] fm;
        begin
            st = 0; bit_cnt = 0; rw = 0; sh = 0; dev = 0; sub = 0;
            prev_sda = 1'b1; prev_scl = 1'b1;
            forever begin
                @(posedge clk);
                fm = (bus_id == 1) ? fault1 : fault2;
                if (rst) begin
                    st = 0; bit_cnt = 0;
                    if (bus_id == 1) sda1_drv = 1'b1; else sda2_drv = 1'b1;
                end else if (fm == 2'd1) begin
                    if (bus_id == 1) sda1_drv = 1'b1; else sda2_drv = 1'b1;
                end else begin
                    // START detection: SDA falls while SCL high
                    if (scl[bus_id] === 1'b1 && prev_scl === 1'b1 && prev_sda === 1'b1 && sda[bus_id] === 1'b0) begin
                        st = 1; bit_cnt = 0;
                        if (bus_id == 1) sda1_drv = 1'b1; else sda2_drv = 1'b1;
                    end
                    // STOP detection: SDA rises while SCL high
                    else if (scl[bus_id] === 1'b1 && prev_scl === 1'b1 && prev_sda === 1'b0 && sda[bus_id] === 1'b1) begin
                        st = 0; bit_cnt = 0;
                        if (bus_id == 1) sda1_drv = 1'b1; else sda2_drv = 1'b1;
                    end
                    // SCL rising edge: sample bit
                    else if (prev_scl === 1'b0 && scl[bus_id] === 1'b1 && st != 0) begin
                        if (st == 1 || st == 2 || st == 3 || st == 4) begin
                            if (bit_cnt < 8) begin
                                sh = {sh[6:0], sda[bus_id]};
                                bit_cnt = bit_cnt + 1;
                            end else begin
                                bit_cnt = 0;
                                if (st == 1) begin
                                    dev = sh; rw = sh[0];
                                    st = rw ? 5 : 2;
                                end else if (st == 2) begin
                                    sub[15:8] = sh; st = 3;
                                end else if (st == 3) begin
                                    sub[7:0] = sh; st = 4;
                                end else if (st == 4) begin
                                    if (bus_id == 1) begin
                                        reg1[sub] = sh;
                                        if (sub == 16'h3212) grp1_cnt = grp1_cnt + 1;
                                    end else begin
                                        reg2[sub] = sh;
                                        if (sub == 16'h3212) grp2_cnt = grp2_cnt + 1;
                                    end
                                    sub = sub + 16'd1;
                                end
                            end
                        end else if (st == 5) begin
                            bit_cnt = bit_cnt + 1;
                            if (bit_cnt == 9) begin
                                bit_cnt = 0; st = 0;
                            end
                        end
                    end
                    // SCL falling edge: drive ACK or read bit
                    else if (prev_scl === 1'b1 && scl[bus_id] === 1'b0 && st != 0) begin
                        if (st == 1 || st == 2 || st == 3 || st == 4) begin
                            if (bit_cnt == 8) begin
                                if (bus_id == 1) sda1_drv = 1'b0; else sda2_drv = 1'b0; // ACK!
                            end else begin
                                if (bus_id == 1) sda1_drv = 1'b1; else sda2_drv = 1'b1;
                            end
                        end else if (st == 5) begin
                            if (bit_cnt < 8) begin
                                rbyte = (bus_id == 1) ? reg1[sub] : reg2[sub];
                                if (fm == 2'd2 && sub == 16'h3501) rbyte = rbyte ^ 8'h55;
                                if (bus_id == 1) sda1_drv = rbyte[7 - bit_cnt];
                                else             sda2_drv = rbyte[7 - bit_cnt];
                            end else begin
                                if (bus_id == 1) sda1_drv = 1'b1; else sda2_drv = 1'b1;
                            end
                        end
                    end
                end
                prev_sda = sda[bus_id];
                prev_scl = scl[bus_id];
            end
        end
    endtask

    task reset_regs;
        begin
            reg1[16'h300A] = 8'h56; reg1[16'h300B] = 8'h40;
            reg2[16'h300A] = 8'h56; reg2[16'h300B] = 8'h40;
            reg1[16'h3500] = 8'h01; reg1[16'h3501] = 8'h5A; reg1[16'h3502] = 8'h80;
            reg1[16'h350A] = 8'h00; reg1[16'h350B] = 8'h3C;
            reg2[16'h3500] = 8'h00; reg2[16'h3501] = 8'h11; reg2[16'h3502] = 8'h00;
            reg2[16'h350A] = 8'h00; reg2[16'h350B] = 8'h10;
            grp1_cnt = 0; grp2_cnt = 0;
        end
    endtask

    task run_case(input [1:0] f1, input [1:0] f2, input do_stall);
        integer w;
        begin
            fault1 = f1; fault2 = f2; stall_scl = 1'b0;
            reset_regs();
            rst = 1'b1;
            repeat (10) @(posedge clk);
            rst = 1'b0;
            if (do_stall) begin
                repeat (20) @(posedge clk);
                // Force i2c_master busy stall simulation via clock-stretch / external hold?
                // Wait: i2c_master does not clock-stretch, so force u_i2c busy to test timeout directly!
                force dut.u_i2c.busy = 1'b1;
            end
            for (w = 0; w < 600000; w = w + 1) begin
                @(posedge clk);
                if (init_done) w = 600000;
            end
            if (do_stall) release dut.u_i2c.busy;
        end
    endtask

    initial begin
        fork
            run_slave(1);
            run_slave(2);
        join_none

        // T1: Normal both ACK + Group-0 coordinated launch + readback verify
        run_case(2'd0, 2'd0, 1'b0);
        if (!init_done || !cam1_ok || !cam2_ok || !ae_locked || err_flags !== 4'b0000 ||
            reg1[16'h3820] !== 8'h47 || reg2[16'h3820] !== 8'h47 ||
            reg2[16'h3501] !== 8'h5A || reg2[16'h350B] !== 8'h3C ||
            grp1_cnt !== 3 || grp2_cnt !== 3) begin
            $display("FAIL T1 (normal): done=%b c1=%b c2=%b lock=%b err=%b r2_3501=%h g1=%0d g2=%0d",
                     init_done, cam1_ok, cam2_ok, ae_locked, err_flags, reg2[16'h3501], grp1_cnt, grp2_cnt);
            err_cnt = err_cnt + 1;
        end else $display("PASS T1 (normal dual-eye + coordinated Group-0 + readback): lock=%b err=%b", ae_locked, err_flags);

        if (!flip || !ready) $fatal(1,"no flip or ready");
        @(negedge clk); cmd=1; @(negedge clk); cmd=0;
        repeat(50000) begin
            @(negedge clk);
            if (ack) break;
        end
        if (!ack || failed || {reg2[16'h380E],reg2[16'h380F]}!==16'd6000 ||
            {reg1[16'h380E],reg1[16'h380F]}!==16'd984) $fatal(1,"VTS");
        @(negedge clk); if (ack) $fatal(1,"double ack");
        $display("PASS grouped VTS + VSYNC + readback");
        // T2: Right eye NACK -> cam2_ok=0, ae_locked=0!
        run_case(2'd0, 2'd1, 1'b0);
        if (!init_done || !cam1_ok || cam2_ok || ae_locked || !err_flags[1]) begin
            $display("FAIL T2 (right NACK): done=%b c1=%b c2=%b lock=%b err=%b", init_done, cam1_ok, cam2_ok, ae_locked, err_flags);
            err_cnt = err_cnt + 1;
        end else $display("PASS T2 (right NACK trapped): c1=%b c2=%b lock=%b err=%b", cam1_ok, cam2_ok, ae_locked, err_flags);

        // T3: Left eye NACK -> cam1_ok=0, ae_locked=0!
        run_case(2'd1, 2'd0, 1'b0);
        if (!init_done || cam1_ok || !cam2_ok || ae_locked || !err_flags[0]) begin
            $display("FAIL T3 (left NACK): done=%b c1=%b c2=%b lock=%b err=%b", init_done, cam1_ok, cam2_ok, ae_locked, err_flags);
            err_cnt = err_cnt + 1;
        end else $display("PASS T3 (left NACK trapped): c1=%b c2=%b lock=%b err=%b", cam1_ok, cam2_ok, ae_locked, err_flags);

        // T4: I2C transaction timeout -> err_flags[2]=1, ae_locked=0!
        run_case(2'd0, 2'd0, 1'b1);
        if (!init_done || ae_locked || !err_flags[2]) begin
            $display("FAIL T4 (I2C timeout): done=%b c1=%b c2=%b lock=%b err=%b", init_done, cam1_ok, cam2_ok, ae_locked, err_flags);
            err_cnt = err_cnt + 1;
        end else $display("PASS T4 (I2C timeout trapped): lock=%b err=%b", ae_locked, err_flags);

        // T5: Readback mismatch on CAM2 0x3501 -> err_flags[3]=1, ae_locked=0!
        run_case(2'd0, 2'd2, 1'b0);
        if (!init_done || ae_locked || !err_flags[3]) begin
            $display("FAIL T5 (readback mismatch): done=%b c1=%b c2=%b lock=%b err=%b", init_done, cam1_ok, cam2_ok, ae_locked, err_flags);
            err_cnt = err_cnt + 1;
        end else $display("PASS T5 (readback mismatch trapped): lock=%b err=%b", ae_locked, err_flags);

        if (!flip || dut.retry_count!==2 || dut.first_bad_bus!==2 ||
            dut.first_bad_addr!==16'h3501) $fatal(1,"retry/flip independence");
        stop2=1;
        run_case(0,0,0);
        if (!init_done || ae_locked || flip || !err_flags[2]) $fatal(1,"missing VSYNC");
        $display("PASS missing second VSYNC");
        if (err_cnt == 0)
            $display("ALL_PASS tb_sync_v7 ");
        else
            $display("FAIL tb_sync_v7 (err_cnt=%0d)", err_cnt);
        $finish;
    end
endmodule
