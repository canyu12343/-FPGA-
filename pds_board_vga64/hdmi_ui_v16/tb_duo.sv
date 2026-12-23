// Exercise valid BCD values, partial windows and the saturated white frame.
`timescale 1ns/1ps
module tb_duo;
    reg clk=0,reset=1,start=0,live=0,tick=0;
    wire [7:0] fps;
    reg [24:0] total;
    wire [11:0] avg;
    duo_avg mean(clk,reset,start,total,avg);
    duo_fps rate(clk,reset,start,live,tick,fps);
    always #5 clk=~clk;
    integer i,n;
    initial begin
        repeat(4) @(negedge clk);
        reset=0;total=0;
        for(i=0;i<=255;i=i+1) begin
            total=i*76800+((i==255) ? 0 : 76799);
            start=1;@(negedge clk); start=0;
            repeat(256) @(negedge clk);
            if(avg!==(i/100*256+i/10%10*16+i%10)) $fatal(1,"mean %d got %h",i,avg);
        end
        for(i=0;i<=60;i=i+1) begin
            live=0;tick=0;start=1;@(negedge clk);
            if(fps!==8'hbb) $fatal(1,"stale");
            live=1;
            for(n=0;n<60;n=n+1) begin
                if(n<i) tick=~tick;
                @(negedge clk);
                if(n<59 && fps!==8'hbb) $fatal(1,"partial interval");
            end
            if(fps!==(i/10*16+i%10)) $fatal(1,"count %d got %h",i,fps);
        end
        $display("PASS 256 intensity codes and 61 distinct cadence counts");
        $finish;
    end
endmodule
