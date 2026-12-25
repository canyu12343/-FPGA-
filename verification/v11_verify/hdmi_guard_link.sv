// Offline fixture only. The runner inserts exact staged reset, MAC pad,
// control and UART connections. All input data is generated here.
`timescale 1ps/1ps

module GRS_INST;
    wire GRSNET=1'b1;
endmodule

module hdmi_guard_shared_reset;
    reg clk=0,rst=1;
    wire rstn_out;
    @POR@
    integer i;
    task automatic pulse;
        begin #3;clk=1;#3;clk=0;end
    endtask
    initial begin
        pulse();pulse();rst=0;
        for(i=1;i<=4194400;i=i+1)begin
            pulse();
            if(rstn_out!==(i>=1350000))$fatal(1,"G25 at %0d",i);
        end
        rst=1;pulse();
        if(rstn_out!==0)$fatal(1,"reset did not assert");
        $display("PASS G25 one rising edge after 1350000 ticks, no retrigger at carry");
        $finish;
    end
endmodule

module hdmi_guard_link;
    reg clk=0,rst=1,pix=0,tx=0;
    always #18518 clk=~clk;
    always #6734 pix=~pix;
    always #4000 tx=~tx;
    initial begin #12000000000; $fatal(1,"timeout");end

    wire prst=rst,trst=rst,rstn_out=!rst;
    reg [26:0] video=0;
    wire live=1;
    wire [31:0] published=32'd987,skipped=32'd22;
    tri1 hd_scl,hd_sda;
    wire hd_ok,hd_err,pix_clk,vs_out,de_out,hs_out;
    wire [7:0] r_out,g_out,b_out;
    wire query_ready,query_reply;
    wire [175:0] guard_frame;
    wire tx_en,tx_oe_guard,txc,txctl;
    wire [7:0] octet,tx_bus_guard;
    wire [3:0] txd;
    reg uart_rx=1;
    wire uart_tx;
    reg pair_ready=0,committed=0;
    wire stream_ok=1;
    wire [159:0] report={144'd0,16'h39a5};
    wire [175:0] status_cam={8'hc1,152'd0,16'h4da5};
    wire [175:0] region={8'hd1,152'd0,16'h4ea5};
    wire [31:0] commit_id=32'd123456,commit_start=32'd111;
    reg [63:0] mono_time=64'd120;
    always @(posedge clk)if(!rst)mono_time<=mono_time+1'b1;
    @MAIN@
    @ETH@
    @UART@
    // No physical bus. A power-on sequence with no slave must report
    // limited retries. A duplicate command is never a second reset.
    defparam hd.WARMUP=8,hd.COOLDOWN=5,hd.DEBOUNCE=17;
    defparam hd.control.setup.Q=5,hd.control.setup.STRETCH=22,
        hd.control.setup.RESET_LENGTH=7,hd.control.setup.SETTLE=24,hd.control.setup.POLL=125;

    reg [15:0] tag=0;
    reg start=0;
    wire busy,done;
    wire [7:0] rd;
    reg [55:0] datum;
    always @(posedge tx)datum<={rd,rd,rd,rd,rd,8'd11,8'd59};
    contest_mac_v9 #(.W(640),.H(480),.EPOCH(99),.CALIBRATED(1)) mac(
        tx,trst,start,512'd0,{32'd5,tag,16'd0,32'd0},
        busy,done,rd,datum,tx_en,octet);
    integer wanted=1,bytes=0,outgoing=0;
    reg [8:0] in_sample=0,registered=0,expected=0;
    always @(posedge tx)begin
        in_sample<=(tx_en && wanted) ? {1'b1,octet} : 0;
        // The output driver registers the byte, then the Pango SAME_EDGE
        // cell pipelines that registered byte through the next clock.
        registered<=in_sample;
        expected<=registered;
        if(tx_en)bytes=bytes+1;
        #900;
        if(!rst)begin
            if(txc!==1 || txctl!==expected[8] || txd!==expected[3:0])
                $fatal(1,"positive RGMII pin mismatch, tag=%d n=%d txc=%b txctl=%b expect=%b known=%b",tag,bytes,txc,txctl,expected[8],^txd);
            if(txctl)outgoing=outgoing+1;
        end
    end
    always @(negedge tx)begin
        #900;
        if(!rst && (txc!==0 || txctl!==expected[8] || txd!==expected[7:4]))
            $fatal(1,"negative RGMII pin mismatch, tag=%d n=%d txc=%b txctl=%b expect=%b known=%b",tag,bytes,txc,txctl,expected[8],^txd);
    end
    task automatic packet(input integer number,input integer enabled);
        begin
            @(negedge tx);bytes=0;outgoing=0;wanted=enabled;
            tag=number;start=1;
            @(negedge tx);start=0;
            @(posedge done);repeat(4)@(negedge tx);
            if(bytes!=1494 || outgoing!=1494*enabled)
                $fatal(1,"MAC length sent=%d expected=%d",bytes,1494*enabled);
        end
    endtask
    // 921600 8N2 host bit periods, independent of the 27 MHz clock.
    task automatic send(input [127:0] raw);
        integer i,j;
        begin
            for(i=0;i<16;i=i+1)begin
                uart_rx=0;#1085069;
                for(j=0;j<8;j=j+1)begin uart_rx=raw[i*8+j];#1085069;end
                uart_rx=1;#2170138;
            end
            repeat(16)@(posedge clk);
        end
    endtask
    integer serial_count=0;
    integer bitno;
    reg [7:0] serial_byte;
    initial begin
        @(negedge rst);
        forever begin
            @(negedge uart_tx);
            #542534;
            if(uart_tx!==0)$fatal(1,"UART start");
            for(bitno=0;bitno<8;bitno=bitno+1)begin
                #1085069;serial_byte[bitno]=uart_tx;
            end
            repeat(2)begin #1085069;if(uart_tx!==1)$fatal(1,"UART stop");end
            serial_count=serial_count+1;
            $display("RX %02x",serial_byte);
        end
    end
    task automatic expect_bytes(input integer n);
        begin
            wait(serial_count>=n);repeat(70)@(negedge clk);
            if(serial_count!=n)$fatal(1,"extra serial byte");
        end
    endtask
    task automatic blank;
        begin
            repeat(6)@(negedge pix);video=27'd1;
            repeat(24)@(negedge pix);video=0;
            repeat(40)@(negedge clk);
        end
    endtask
    initial begin
        repeat(8)@(negedge clk);rst=0;
        repeat(4000)@(posedge clk);
        if(!hd_err || hd_ok || serial_count!=0)$fatal(1,"startup");
        packet(0,1);
        // Standard A539, camera, region and original latency exchange.
        @(negedge clk);committed=1;pair_ready=1;
        @(negedge clk);committed=0;pair_ready=0;
        send(128'h@TIMING@);
        expect_bytes(92);
        if(hd.commands!==0)$fatal(1,"legacy query became a display command");
        send(128'h@QUIET@);
        expect_bytes(116);
        if(hd.commands!==1 || hd.applied!==0)$fatal(1,"premature phase change");
        packet(1598,1);packet(1599,1);
        blank();
        if(hd.applied!==1)$fatal(1,"phase one missing");
        packet(0,0);
        send(128'h@STATUS@);expect_bytes(140);
        send(128'h@NORMAL@);expect_bytes(164);
        packet(14,0);packet(1599,0);
        blank();
        if(hd.applied!==0)$fatal(1,"phase zero missing");
        packet(0,1);
        send(128'h@RETRY@);expect_bytes(188);
        send(128'h@RETRY@);expect_bytes(212);
        send(128'h@AFTER@);expect_bytes(236);
        if(hd.commands!==3 || !hd_err || hd_ok)$fatal(1,"duplicate retry");
        $display("PASS real OSC9 MAC to 4-bit RGMII pads, legacy UART, both display modes, duplicate retry");
        $finish;
    end
endmodule
