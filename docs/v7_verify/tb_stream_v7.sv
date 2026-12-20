`timescale 1ns/1ps
module tb_stream_v7;
 reg clk=0,pc=0,rn=0,vs=0,hr=0,ready=0;
 reg [7:0] d;
 always #5 clk=~clk;
 always #7 pc=~pc;
 wire valid,sof,eol,ov;
 wire [7:0] y;
 integer i,n=0;
 dvp_async_v6 #(.FIFO_AW(5)) d0(.pclk(pc),.pclk_rst_n(rn),.cam_vsync(vs),
    .cam_href(hr),.cam_data(d),.fifo_ovf_pclk(ov),.sys_clk(clk),.sys_rst_n(rn),
    .out_ready(ready),.out_valid(valid),.out_sof(sof),.out_eol(eol),.out_y8(y));
 reg stalled=0;
 reg [9:0] held;
 always @(posedge clk) if(rn) begin
    ready<=($urandom%3)!=0;
    if (stalled && (!valid || {sof,eol,y}!==held)) $fatal(1,"not stable");
    stalled<=valid && !ready;
    held<={sof,eol,y};
    if(valid && ready) begin
      if(sof!==(n%32==0) || eol!==(n%8==7) || y!==((n%3==1)?255:0))
        $fatal(1,"bad pixel n=%d %b %b %d",n,sof,eol,y);
      n<=n+1;
    end
 end
 reg pv=0,cr=0,cd=0,cf=0;
 reg signed [15:0] dl=-110;
 wire cv,eye,lock,fail;
 wire [15:0] val,count;
 vts_servo_v7 #(.STALE_CYC(80)) servo(clk,rn,1'b1,pv,1'b1,dl,cv,eye,val,cr,cd,cf,lock,fail,count);
 task automatic pair(input integer dd);
   begin @(negedge clk);dl=dd;pv=1;@(negedge clk);pv=0;end
 endtask
 task automatic cmd(input bit e,input integer v);
   begin
    repeat(3) begin @(negedge clk);if (!cv || eye!==e || val!==v) $fatal(1,"cmd");end
    cr=1;@(negedge clk);cr=0;if(cv) $fatal(1,"repeat");
    repeat(3) @(negedge clk);cd=1;@(negedge clk);cd=0;
   end
 endtask
 reg lv=0,rv=0,ls=0,rs=0,le=0,re=0;
 wire lp,rp,fire,ps,pe;
 wire [31:0] total;
 pair_ingress_v7 #(.W(4),.H(2)) ing(clk,rn,1'b1,lv,rv,ls,rs,le,re,1'b1,lp,rp,fire,ps,pe,total);
 initial begin
   #80;@(negedge clk);rn=1;
   fork
    begin
     for(i=0;i<256;i=i+1) begin
       if(i%32==0) begin @(negedge pc);vs=1;@(negedge pc);vs=0;end
       @(negedge pc); hr=1;d=(i%3==1)?255:0;@(negedge pc);
       if(i%8==7)begin @(negedge pc);hr=0;end
     end
     repeat(60) @(posedge clk);
     if(n!=256 || ov || valid) $fatal(1,"fifo n=%d",n);
    end
    begin
     pair(-110);cmd(0,992);cmd(0,984);pair(0);pair(0);
     pair(3);cmd(1,987);cmd(1,984);pair(0);pair(0);
     repeat(4)pair(-1);
     if(!lock || count!=2) $fatal(1,"lock");
     repeat(81)@(negedge clk);if(lock) $fatal(1,"stale");
     pair(-3);cf=1;@(negedge clk);if(cv || !fail) $fatal(1,"fault");
    end
    begin
     @(negedge clk);lv=1;ls=1;rv=1;rs=0;
     #1;if(lp || !rp || fire)$fatal(1,"prefix");
     for(integer k=0;k<8;k=k+1)begin
       @(negedge clk);ls=k==0;rs=ls;le=k%4==3;re=le;
       #1;if(!fire || !lp || !rp)$fatal(1,"raster");
     end
     @(negedge clk);lv=0;rv=0;if(total!=1)$fatal(1,"count");
    end
   join
   $display("PASS stream_v7 DVP 256 px, servo, pair ingress");
   $finish;
 end
endmodule
