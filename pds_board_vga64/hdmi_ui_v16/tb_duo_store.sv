`timescale 1ns/1ps
module tb_duo_store;
    reg pclk=0,pix=0,we=0;
    reg [16:0] wr=0,rd=0;
    reg [15:0] data=0;
    wire [15:0] q;
    always #5 pclk=~pclk;
    always #7 pix=~pix;
    duo_store mem(pclk,we,wr,data,pix,rd,q);
    function automatic [15:0] pattern(input [16:0] address);
        pattern=(address[15:0]*16'h651b) ^ (address[16] ? 16'hd217 : 16'h61a4);
    endfunction
    task automatic fetch(input integer index);
        begin
            @(negedge pix);rd=index;
            @(posedge pix);#1;
            if(q!==pattern(index)) $fatal(1,"bad bank at %d actual=%h",index,q);
        end
    endtask
    integer i;
    initial begin
        for(i=0;i<76800;i=i+1)begin
            @(negedge pclk);we=1;wr=i;data=pattern(i);
        end
        @(negedge pclk);we=0;
        for(i=0;i<76800;i=i+1)fetch(i);
        for(i=0;i<11264;i=i+1)begin fetch(65536+i);fetch(i);end
        fetch(76799);fetch(0);fetch(65535);fetch(65536);fetch(65535);
        $display("PASS all 76800 addresses, 22528 alternating reads and boundary transitions");
        $finish;
    end
endmodule
