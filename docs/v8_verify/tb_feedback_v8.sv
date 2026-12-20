`timescale 1ns/1ps
module tb_feedback_v8;
 reg clk=0,rst=0,v=0,s=0;
 reg [575:0] costs;
 reg [83:0] p2;
 wire [671:0] old_q,new_q;
 wire old_v,new_v;
 always #5 clk=~clk;
 sgm_feedback_v6 #(.MODE_II2(0),.PARALLEL_CAP(0),.ONEHOT_MIN(0),.FAST96(0)) ref0(clk,rst,v,s,p2,costs,,old_v,old_q);
 sgm_feedback_v6 #(.MODE_II2(0),.PARALLEL_CAP(1)) new0(clk,rst,v,s,p2,costs,,new_v,new_q);
 integer n,i,c=0;
 initial begin
   repeat(4)@(negedge clk);rst=1;
   for(n=0;n<8192;n=n+1)begin
     v=n<1300 || $urandom%4!=0;
     s=c%127==0;
     if(v)c=c+1;
     for(i=0;i<96;i=i+1)costs[6*i+:6]=n<16 ? 63 : n<112 ? (i==n-16 ? 0 : 63) : $urandom;
     for(i=0;i<12;i=i+1)p2[7*i+:7]=12+($urandom%33);
     @(negedge clk);
     if(new_v!==v || old_v!==v || new_q!==old_q || ^new_q===1'bx)$fatal(1,"lane mismatch %d",n);
   end
   $display("PASS parallel feedback D96 transfers=%d",c);
   $finish;
 end
endmodule
