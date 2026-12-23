`timescale 1ns/1ps
module tb_live_eye;
    reg clk=0,pix=0,rst=1,v=0,h=0,blank=0;
    reg [7:0] din=0;
    reg [16:0] addr=0;
    wire [7:0] q;
    wire live,toggle,bad;
    live_eye_v15 #(.W(8),.H(6)) e(clk,rst,v,h,din,pix,rst,blank,addr,q,live,toggle,bad);
    always #5 clk=~clk;
    always #7 pix=~pix;
    always @(posedge clk) if(e.write && e.wr==e.rd) $fatal(1,"writer and display collide");
    task vs;
        begin
            @(negedge clk);v=1;repeat(2) @(negedge clk);v=0;
        end
    endtask
    task frame(input [7:0] value,input integer cols);
        integer i,j;
        begin
            for(j=0;j<6;j=j+1) begin
                for(i=0;i<cols;i=i+1) begin
                    @(negedge clk);h=1;din=(i%2||j%2) ? ~value : value;
                    @(negedge clk);
                end
                @(negedge clk);h=0;
            end
            vs();
        end
    endtask
    task swap;
        begin
            repeat(6) @(negedge pix);blank=1;@(negedge pix);blank=0;
            repeat(5) @(negedge clk);
        end
    endtask
    task verify(input [7:0] expected);
        integer n;
        begin
            for(n=0;n<12;n=n+1) begin
                @(negedge pix);addr=n;repeat(2) @(negedge pix);
                if(!live || q!==expected) $fatal(1,"data mismatch %d %h %h",n,q,expected);
            end
        end
    endtask
    initial begin
        #109 rst=0;repeat(8) @(negedge clk);vs();
        frame(255,8);
        if(live || bad) $fatal(1,"early or bad");
        swap();verify(255);
        frame(0,8);frame(255,8);verify(255);swap();verify(0);
        if(bad || toggle) $fatal(1,"busy publish");
        frame(255,7);swap();verify(0);
        if(!bad || toggle) $fatal(1,"short line accepted");
        frame(255,8);swap();verify(255);
        if(!toggle) $fatal(1,"recovery");
        repeat(10) swap();
        if(live) $fatal(1,"stale");
        $display("PASS bank ownership, short line, full, recovery and timeout");
        $finish;
    end
endmodule
