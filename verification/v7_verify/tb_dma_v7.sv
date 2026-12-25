`timescale 1ns/1ps
module tb_dma_v7;
 localparam W=1280,H=2;
 reg clk=0,rst_n=0,valid=0,sof=0,eol=0,poison=0;
 always #5 clk=~clk;
 reg [31:0] px,id;
 wire wv,wl,rv,sv,ss,se,sr,res,tx,sop,eop;
 wire [127:0] wd;
 wire [27:0] wa,ra;
 wire [31:0] data,fid,dropped,committed,errs,missed,rej,completed;
 wire [15:0] ep,bytes;
 wire [7:0] flags,octet;
 reg hold_reader=0;
 reg wrdone=0,rddone=0,grant=0,rr=0,wr=1,err=0;
 reg [127:0] mem [0:3071],rd;
 frame_dma_v7 #(.W(W),.H(H)) dma(clk,rst_n,valid,sof,eol,px,id,16'd27,8'h70,poison,
   wv,wr,wa,wd,wl,wrdone,err,rv,rr,ra,rddone,1'b0,rd,sv,sr,ss,se,data,fid,ep,flags,dropped,committed,errs,missed);
 row_sender_v7 #(.W(W),.H(H)) row_tx(clk,rst_n,sv,ss,se,sr,data[7:0],data[15:8],data[31:16],fid,ep,flags,
   res,grant,bytes,tx,sop,eop,octet,rej,completed);
 always @(posedge clk) begin
   grant<=($urandom%4==0);rr<=!hold_reader && ($urandom%2==0);
   wrdone<=wv && wr && wl;
   if(wv && wr) mem[{wa[23:22],wa[13:4]}]<=wd;
   rddone<=rv && rr;
   if(rv && rr)rd<=mem[{ra[23:22],ra[13:4]}];
   if(tx)begin
     if(sop)$write("PKT ");
     $write("%02x",octet);
     if(eop)$display("");
   end
 end
 task automatic send(input integer f);
   integer k;
   begin
     for(k=0;k<W*H;k=k+1) begin
       @(negedge clk);valid=1;sof=k==0;eol=(k%W)==W-1;id=f;
       px={k[15:0]^16'h503d,~k[7:0],k[7:0]};
       poison=f==2 && k==145;
       wr=!(f==3 && k>=30 && k<60);
     end
     @(negedge clk);valid=0;sof=0;eol=0;
     repeat(8)@(negedge clk);
   end
 endtask
 initial begin
   repeat(4)@(negedge clk);rst_n=1;
   hold_reader=$test$plusargs("hold");
   send(1);send(2);send(3);send(4);send(5); hold_reader=0;
   repeat(80000)begin
    @(negedge clk);
    if(completed==($test$plusargs("hold") ? 2 : 3))begin
      if(dropped!=($test$plusargs("hold") ? 3 : 2) || committed!=3 || errs || missed || rej)$fatal(1,"counts %d %d",dropped,committed);
      $display("PASS DMA");$finish;
    end
   end
   $fatal(1,"timeout");
 end
endmodule
