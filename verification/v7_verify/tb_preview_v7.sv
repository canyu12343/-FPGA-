`timescale 1ns/1ps
module tb_preview_v7;
 reg clk=0,pc=0,rn=0,v=0,s=0,e=0,err=0;
 always #5 clk=~clk;
 always #7 pc=~pc;
 wire de,hs,vs,stale;
 wire [23:0] rgb;
 wire [31:0] shown,skipped;
 hdmi_preview_v7 #(.W(64),.H(32),.HT(224),.VT(48),.STALE(2)) dut(
    clk,rn,v,s,e,err,32'h0320ab23,pc,rn,de,hs,vs,rgb,stale,shown,skipped);
 task automatic send(input integer poison);
   begin
    for(integer k=0;k<2048;k++)begin
     @(negedge clk);v=1;s=k==0;e=k%64==63;err=k==poison;
    end
    @(negedge clk);v=0;e=0;
   end
 endtask
 integer pixels=0,l=0,r=0;
 always @(negedge pc) if(rn && de && !stale)begin
   pixels=pixels+1;
   if(rgb==24'h232323)l=l+1;
   if(rgb==24'hababab)r=r+1;
 end
 initial begin
   repeat(8)@(negedge clk);rn=1;
   send(50);send(-1);send(-1);
   repeat(45000)@(negedge pc);
   if(shown!==1 || skipped!==2 || !stale || pixels!=4096 || l!=1024 || r!=1024)
     $fatal(1,"preview %d %d %d %d %d",shown,skipped,pixels,l,r);
   $display("PASS HDMI preview asynchronous display, poison, bank ownership, stale blanking");
   $finish;
 end
endmodule
