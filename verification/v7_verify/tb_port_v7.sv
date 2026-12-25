`timescale 1ns/1ps
module tb_port_v7;
 reg clk=0,rst=0,cal=0;
 always #5 clk=~clk;
 reg w=0,last=0,r=0;
 reg [27:0] addr;
 reg [127:0] data;
 wire wready,wdone,we,rready,rdone,re;
 wire [127:0] result;
 wire [27:0] aw,ar;
 wire awv,arv,fault;
 wire [31:0] be;
 wire [255:0] put;
 reg awr=0,wr=0,arr=0,rv=0,active=0;
 reg [255:0] get,mem[0:15];
 reg [27:0] saved;
 reg corrupt=0;
 ddr_port_v7 dut(clk,rst,cal,w,wready,addr,data,last,wdone,we,r,rready,addr,rdone,re,result,
   aw,awv,awr,put,be,wr,ar,arv,arr,get,rv,fault);
 always @(posedge clk) begin
   awr<=$urandom%2;wr<=$urandom%2;arr<=$urandom%2;
   if(awv && awr)begin active<=1;saved<=aw; if(aw[4:0]!=0)$fatal(1,"address");end
   if(active && wr) begin
     active<=0;
     for(integer i=0;i<32;i++) if(be[i]) mem[saved[8:5]][8*i+:8]<=put[8*i+:8];
   end
   rv<=arv && arr;
   if(arv && arr)get<=mem[ar[8:5]]^{256{corrupt}};
 end
 task automatic write(input integer j,input bit finalbeat);
 begin
   @(negedge clk);w=1;last=finalbeat;addr=j*16;data={4{32'hac810000+j}};
   while(!wready)@(negedge clk);
   @(negedge clk);w=0;
   if(finalbeat)begin
     while(!wdone)@(negedge clk);
     if(we!==corrupt)$fatal(1,"bad fence");
   end
 end endtask
 initial begin
  repeat(4)@(negedge clk);rst=1;
  repeat(3)@(negedge clk);if(wready || rready)$fatal(1,"early ready");
  cal=1;
  for(integer j=0;j<32;j++) write(j,j==31);
  for(integer j=31;j>=0;j--)begin
    @(negedge clk);r=1;addr=j*16;
    while(!rready)@(negedge clk);
    @(negedge clk);r=0;
    while(!rdone)@(negedge clk);
    if(re || result!=={4{32'hac810000+j}})$fatal(1,"readback %d",j);
  end
  corrupt=1;write(2,1);cal=0;
  repeat(3)@(negedge clk);if(!fault || wready || rready)$fatal(1,"cal loss");
  $display("PASS native DDR half beats and fence readback");
  $finish;
 end
 initial begin #100000; $fatal(1,"timeout");end
endmodule
