`timescale 1ns/1ps
module tb_latency_uart_v9;
    reg clk=0,rst=1,rx=1,sample=0,commit=0;
    wire tx;
    reg [63:0] tick=64'h00000000fffff400;
    reg [31:0] fid=0,stamp=0;
    reg [159:0] report=160'h131211100f0e0d0c0b0a090807060504030239a5;
    reg [7:0] body[0:16*9-1];
    integer samples=0,replies=0,bytes=0;
    always #1 clk=~clk;
    always @(posedge clk) if(!rst)tick<=tick+1'b1;
    latency_uart_v9 u(clk,rst,rx,tx,sample,report,commit,fid,stamp,tick);

    reg [7:0] got;
    integer i,stream;
    initial begin
        stream=$fopen("reply.bin","wb");
        forever begin
            @(negedge tx);
            repeat(14)@(posedge clk);
            if(tx!==0)$fatal(1,"start");
            for(i=0;i<8;i=i+1)begin repeat(29)@(posedge clk);got[i]=tx;end
            repeat(29)@(posedge clk);if(tx!==1)$fatal(1,"stop 1");
            repeat(29)@(posedge clk);if(tx!==1)$fatal(1,"stop 2");
            $fwrite(stream,"%c",got);bytes=bytes+1;
        end
    end
    always @(posedge clk)begin
        if(sample)samples=samples+1;
        if(!rst && u.valid)begin replies=replies+1;$display("ACCEPT %0d %0d",u.payload[31:0],u.arrival);end
    end
    task clocks(input integer n);begin repeat(n)@(negedge clk);end endtask
    task emit(input [7:0] a,input integer period);integer j;begin
        rx=0;clocks(period);
        for(j=0;j<8;j=j+1)begin rx=a[j];clocks(period);end
        rx=1;clocks(2*period);
    end endtask
    task frame(input [31:0] id,input [31:0] t);begin
        fid=id;stamp=t;commit=1;clocks(1);commit=0;
    end endtask
    task offer(input integer n,input integer period);integer j;begin
        for(j=0;j<16;j=j+1)emit(body[n*16+j],period);
    end endtask
    task mark;begin sample=1;clocks(1);sample=0;end endtask
    initial begin
        $readmemh("rx.hex",body);
        clocks(12);rst=0;
        // Ignore a runt start, tolerate the legacy report overlapping an arrival.
        rx=0;clocks(4);rx=1;clocks(48);
        frame(32'hffffffff,32'hfff30001);
        mark();offer(0,29);offer(0,29); // left stamp wraps through zero and replay is denied
        if(replies!=1)$fatal(1,"wrap/replay");
        offer(1,29); // no matching commit
        frame(32'd7,32'h00000010);
        offer(2,29); // CRC
        offer(3,29); // timestamp mismatch
        if(replies!=1)$fatal(1,"unauthorized");
        // Empty RX after over 3 ms: a truncated prefix cannot be resumed.
        for(integer j=16;j<21;j=j+1)emit(body[j],29);
        clocks(82000);
        for(integer a=21;a<32;a=a+1)emit(body[a],29);
        if(replies!=1)$fatal(1,"timeout");
        emit(8'ha5,29);offer(1,30);mark(); // repeated signature, slower host
        if(replies!=2)$fatal(1,"slower host");
        frame(8,32'h00000022);
        frame(12,32'h00000033); // same slot evicts 8
        offer(4,29);
        if(replies!=2)$fatal(1,"old slot");
        offer(5,28); // faster host
        if(replies!=3)$fatal(1,"faster host");
        frame(13,32'hff000000);
        offer(6,29);
        if(replies!=3)$fatal(1,"older than 200ms");
        frame(14,32'h00000055);
        rx=0;clocks(335);rx=1;clocks(120);
        offer(7,29);
        if(replies!=4)$fatal(1,"framing recovery");
        clocks(12500);
        if(bytes!=samples*20+replies*24 || bytes!=136)$fatal(1,"lost response %0d",bytes);
        $fclose(stream);
        $display("PASS echo and concurrent 0x39, wrap, jitter, expiry, framing, CRC, replay and eviction");
        $finish;
    end
    initial #1100000 $fatal(1,"timeout");
endmodule
