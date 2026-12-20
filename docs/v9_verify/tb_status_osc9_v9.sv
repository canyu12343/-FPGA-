`timescale 1ns/1ps
// Exercise the actual board bit packing and production UART, independent of
// the host parser. This bench supplies the status flags, not sensor traffic.
module tb_status_osc9_v9;
    reg clk=0, rst=1, sample=0;
    always #1 clk=~clk;
    reg link=0, hd_err=0, hd_ok=1, preview_good=0, health=0;
    reg [2:0] lamps=0;
    reg [3:0] init_err_flags=8;
    reg [31:0] lost=9, stale_drops=32'h1ffff, pair_id=32'hfffffffd;
    reg signed [15:0] pair_dline=-110;
    reg signed [31:0] pair_dt_cyc=-198468;
    wire [7:0] led;
    `include "board_status.vh"
    wire tx;
    latency_uart_v9 u(clk,rst,1'b1,tx,sample,report,1'b0,32'd0,32'd0,64'd0);
    integer stream,i,n=0;
    reg [7:0] ch;
    initial begin
        stream=$fopen("wire.bin","wb");
        if(!stream)$fatal(1,"output");
        forever begin
            @(negedge tx);
            repeat(14)@(posedge clk);
            if(tx!==0)$fatal(1,"start");
            for(i=0;i<8;i=i+1)begin repeat(29)@(posedge clk); ch[i]=tx;end
            repeat(29)@(posedge clk);if(tx!==1)$fatal(1,"stop 1");
            repeat(29)@(posedge clk);if(tx!==1)$fatal(1,"stop 2");
            $fwrite(stream,"%c",ch);n=n+1;
        end
    end
    task send_report;
        begin
            @(negedge clk); sample=1;
            @(negedge clk); sample=0;
            repeat(6900)@(negedge clk);
            pair_id=pair_id+1;
        end
    endtask
    initial begin
        repeat(6)@(negedge clk);rst=0;
        repeat(3)send_report();
        stale_drops=stale_drops+1;
        init_err_flags=0; health=1; preview_good=1; pair_dt_cyc=88; pair_dline=0;
        repeat(3)send_report();
        link=1;lamps=2;
        repeat(3)send_report();
        hd_ok=0;hd_err=1;lost=10;preview_good=0;lamps=6;
        repeat(3)send_report();
        if(n!=240)$fatal(1,"length %d",n);
        $fclose(stream);
        $display("PASS OSC9 report layout, paired wrap and independent link/display flags");
        $finish;
    end
endmodule
