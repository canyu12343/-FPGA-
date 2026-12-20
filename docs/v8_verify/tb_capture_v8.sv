module tb_capture_v8;
 reg clk=0,p1=0,p2=0,tx=0,rst=1,arm=0,vs=0,href=0;
 always #3 clk=!clk;
 always #7 p1=!p1;
 always #4 tx=!tx;
 reg [7:0] data;
 wire done,good,started;
 reg bank;
 reg [18:0] rd=0;
 wire [7:0] pixel;
 vga_store_v8 #(.W(640),.H(32)) cap(p1,rst,vs,href,data,arm,done,good,started,tx,bank,rd,pixel);
 task pulse;
 begin
   @(negedge p1);vs=1;repeat(3)@(negedge p1);vs=0;
 end endtask
 integer x,y,i;
 task frame(input integer width,input integer val);
 begin
   for(y=0;y<32;y=y+1)begin
     href=1;
     for(x=0;x<width;x=x+1)begin
       data=((y^x^val)&1)?255:0;repeat(2)@(negedge p1);
     end
     href=0;repeat(4)@(negedge p1);
   end
 end endtask
 reg pv=0,lock=1,ack=0;
 reg [31:0] seq=0,drops=0;
 reg [1:0] starts=0,dones=0,oks=3;
 wire token,pub,b;
 wire [31:0] fid,loss;
 pair_slots_v8 slots(clk,rst,pv,lock,seq,drops,starts,dones,oks,ack,token,pub,b,fid,loss);
 task tick(input [1:0] t,input [1:0] fin);
 begin
   starts=t;dones=fin;
   repeat(6)@(negedge clk);seq=seq+1;pv=1;@(negedge clk);pv=0;repeat(6)@(negedge clk);
 end endtask
 initial begin
   repeat(8)@(negedge p1);rst=0;
   tick(0,0);if(token!==1)$fatal;
   tick(3,0);if(token!==0)$fatal;
   tick(0,3);if(pub!==1 || b!==1 || fid!=2 || token!=0)$fatal(1,"bank hazard");
   ack=1;repeat(7)@(negedge clk);if(token!==1)$fatal;
   oks=2;tick(3,0);if(pub!==1 || loss!=1)$fatal;
   oks=3;drops=1;tick(0,3);if(pub!==1)$fatal;
   lock=0;
   arm=1;repeat(8)@(negedge p1);pulse();
   arm=0;frame(640,0);pulse();
   if(done!==1 || !good || started!==0)$fatal(1,"first capture");
   arm=1;frame(640,1);pulse();
   if(done!==0 || !good || started!==1)$fatal(1,"second capture");
   for(i=0;i<40960;i=i+1)begin
     @(negedge tx);bank=i<20480;rd=i%20480;
     repeat(3)@(posedge tx);#1;
     if(pixel!==(((rd/640)^rd^(!bank))&1?255:0))$fatal(1,"pixel address %d %d",rd,pixel);
   end
   frame(639,1);pulse();
   if(good || done!==1)$fatal(1,"short frame accepted");
   $display("PASS capture 40960 pixels incl. bank/slice boundary, short line, stale and busy");
   $finish;
 end
endmodule
