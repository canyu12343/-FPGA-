`timescale 1ns/1ps
module tb_egress_v7;
 reg clk=0,rst_n=0,v=0,s=0,e=0,poison=0;
 always #5 clk=~clk;
 reg [31:0] px,id;
 wire [27:0] aw,ar;
 wire awv,arv,fault;
 wire [31:0] be,dropped,committed,errs,missed,rej,sent;
 wire [255:0] put;
 reg awr=0,wr=0,arr=0,rv=0,active=0,grant=0;
 reg [255:0] get,mem[0:1535];
 reg [27:0] saved;
 wire reserve,tx,sop,eop;
 wire [15:0] bytes;
 wire [7:0] octet;
 stereo_egress_v7 #(.W(1280),.H(2)) dut(
    clk,rst_n,1'b1,v,s,e,poison,px,id,16'd27,8'h70,
    aw,awv,awr,put,be,wr,ar,arv,arr,get,rv,
    reserve,grant,bytes,tx,sop,eop,octet,dropped,committed,errs,missed,rej,sent,fault);
 always @(posedge clk) begin
   awr<=$urandom%4!=0;wr<=$urandom%4!=0;arr<=$urandom%2;grant<=$urandom%3==0;
   if(awv && awr)begin active<=1;saved<=aw;end
   if(active && wr) begin
     active<=0;
     for(integer i=0;i<32;i++) if(be[i]) mem[{saved[23:22],saved[13:5]}][8*i+:8]<=put[8*i+:8];
   end
   rv<=arv && arr;
   if(arv && arr)get<=mem[{ar[23:22],ar[13:5]}];
   if(tx)begin
     if(sop)$write("PKT ");
     $write("%02x",octet);
     if(eop)$display("");
   end
 end
 task automatic send(input integer f);
   integer k;
   begin
     for(k=0;k<2560;k=k+1)begin
       @(negedge clk);v=1;s=k==0;e=k%1280==1279;id=f;
       px={k[15:0]^16'h503d,~k[7:0],k[7:0]};
       poison=f==2 && k==145;
     end
     @(negedge clk);v=0;s=0;e=0;poison=0;
     repeat(1000)@(negedge clk);
   end
 endtask
 initial begin
    repeat(5)@(negedge clk);rst_n=1;
    send(1);send(2);send(4);send(5);
    repeat(150000)begin
     @(negedge clk);
     if(sent==2)begin
       if(fault || dropped!=2 || committed!=3 || errs || missed || rej)$fatal(1,"counts");
       $display("PASS DMA");$finish;
     end
    end
    $fatal(1,"egress timeout");
 end
endmodule
