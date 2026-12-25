// Only transfer matching raster positions. Discard prefixes independently.
// The consumer's frame watchdog aborts a frame interrupted by loss of lock.
module pair_ingress_v7 #(parameter integer W=1280,H=720)(
 input wire clk,rst_n,enable,lv,rv,ls,rs,le,re,ready,
 output wire lp,rp,fire,sof,eol,output reg [31:0] completed
);
 reg active;
 reg [11:0] x,y;
 wire both=lv && rv;
 wire bad=both && ((active && (ls || rs)) || le!=re || (le!=(x==W-1)));
 assign sof=!active && both && ls && rs;
 assign eol=both && le && re;
 assign fire=enable && ready && both && !bad && (active || sof);
 wire discard=!enable || !active || bad;
 assign lp=fire || (lv && discard && (!enable || !ls || le));
 assign rp=fire || (rv && discard && (!enable || !rs || re));
 always @(posedge clk) begin
   if(!rst_n) begin x<=0; y<=0; active<=0; completed<=0; end
   else if(!enable || bad) begin x<=0; y<=0; active<=0; end
   else if(fire) begin
     active<=1;
     if(eol) begin
       x<=0;
       if(y==H-1) begin y<=0; active<=0; completed<=completed+1'b1; end
       else y<=y+1'b1;
     end else x<=x+1'b1;
   end
 end
endmodule
