module tb_mac_v8;
 reg clk=0,rst=1,start=0,test=0;
 wire busy,done,en,tap;
 wire [7:0] data;
 wire [18:0] rd;
 wire [15:0] pair;
 reg [7:0] l,r,s0,s1;
 integer f,cy=0,last=0,packets=0,n=0,p=0,k;
 reg prior=0;
 always #4 clk=!clk;
 udp_cam_v8 #(.SLOT(1400)) dut(clk,rst,start,test,32'h11223344,busy,done,rd,l,r,data,en,tap,pair);
 always @(posedge clk) begin
    s0<=rd[7:0];s1<=s0;l<=s1;r<=~s1;cy<=cy+1;
    if(tap)begin
      k=(p/160)*2560+4*(p%160);
      if(pair!=={~k[7:0],k[7:0]} || test) $fatal(1,"tap mismatch %d",p);
      p=p+1;
    end
    if(en)begin
      if(!prior && cy-last<13 && packets>0) $fatal(1,"IFG");
      last=cy;
      if(^data===1'bx)$fatal(1,"x");
      n=n+1;
      $fwrite(f,"%c",data);
    end
    if(prior && !en) begin
       if(n!=1350)$fatal(1,"frame size %d",n);
       packets=packets+1;n=0;
    end
    prior<=en;
 end
 initial begin
   f=$fopen("mac.bin","wb");
   repeat(5) @(negedge clk);
   rst=0;
   repeat(2)begin
     start=1;@(negedge clk);start=0;
     wait(done);@(negedge clk);test=1;
   end
   $fclose(f);
   if(packets!=960 || p!=19200)$fatal(1,"counts");
   $display("PASS MAC 960 packets and 19200 HDMI taps");
   $finish;
 end
 initial #12500000 $fatal(1,"timeout");
endmodule
