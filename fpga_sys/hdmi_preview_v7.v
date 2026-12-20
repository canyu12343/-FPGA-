// Independent 74.25 MHz 720p60 RGB888 preview. Two 160x90 banks on chip.
// L/R, disparity, valid-overlay. Each bank is owned by exactly one clock
// until the toggle crosses. Both resets must be asserted together.
module hdmi_preview_v7 #(
 parameter integer W=1280,H=720,HT=1650,VT=750,STALE=12
)(
 input wire clk,rst_n,valid,sof,eol,poison,
 input wire [31:0] pixel,
 input wire pclk,prst_n,
 output reg de,hs,vs,output reg [23:0] rgb,output reg stale,
 output reg [31:0] shown,skipped
);
 localparam N=(W/8)*(H/8);
 (* syn_ramstyle="block_ram" *) reg [31:0] mem[0:2*N-1];
 reg req,ack;
 (* ASYNC_REG="TRUE" *) reg [1:0] a_sync,r_sync;
 reg [11:0] x,y;
 reg taking;
 reg [15:0] wa;
 wire begin_frame=valid && sof && !poison && !eol && req==a_sync[1];
 wire take=taking && valid && !poison && !sof && (eol==(x==W-1));
 always @(posedge clk) begin
   if(take && x[2:0]==4 && y[2:0]==4) mem[wa]<=pixel;
   if(!rst_n) begin
     x<=0;y<=0;wa<=0;req<=0;a_sync<=0;taking<=0;skipped<=0;
   end else begin
     a_sync<={a_sync[0],ack};
     if(valid && sof) begin
       taking<=begin_frame;x<=1;y<=0;wa<=req ? 0 : N;
       if(!begin_frame || taking) skipped<=skipped+1'b1;
     end else if(taking && (poison || (valid && !take))) begin
       taking<=0;skipped<=skipped+1'b1;
     end else if(take) begin
       if(x[2:0]==4 && y[2:0]==4) wa<=wa+1'b1;
       if(eol)begin
          x<=0;y<=y+1'b1;
          if(y==H-1)begin req<=~req;taking<=0;end
       end else x<=x+1'b1;
     end
   end
 end
 reg [11:0] px,py;
 reg [7:0] age;
 wire [11:0] u=px>=W/2 ? px-W/2 : px;
 wire [11:0] v=py>=H/2 ? py-H/2 : py;
 wire [15:0] ra=(ack ? N : 0)+(v>>2)*(W/8)+(u>>2);
 reg [31:0] sample;
 reg de0,hs0,vs0,black;
 reg [1:0] quadrant;
 wire good=(sample[31:16]!=16'hffff && sample[31:16]!=0);
 wire [7:0] d=|sample[31:29] ? 8'hff : sample[28:21];
 always @(posedge pclk) begin
   if(px<W && py<H)sample<=mem[ra];
   if(!prst_n) begin
     px<=0;py<=0;ack<=0;r_sync<=0;age<=0;stale<=1;shown<=0;
     de<=0;hs<=0;vs<=0;rgb<=0;de0<=0;hs0<=0;vs0<=0;black<=1;quadrant<=0;
   end else begin
     r_sync<={r_sync[0],req};
     if(px==HT-1)begin px<=0;py<=py==VT-1 ? 0 : py+1'b1;end
     else px<=px+1'b1;
     if(px==0 && py==H) begin
       if(r_sync[1]!=ack)begin
         ack<=r_sync[1];shown<=shown+1'b1;age<=0;stale<=0;
       end else if(age>=STALE-1) stale<=1;
       else age<=age+1'b1;
     end
     de0<=px<W && py<H; hs0<=px>=W+110 && px<W+150;
     vs0<=py>=H+5 && py<H+10;
     quadrant<={py>=H/2,px>=W/2};black<=stale;
     de<=de0;hs<=hs0;vs<=vs0;
     if(!de0 || black) rgb<=0;
     else case(quadrant)
       0: rgb<={3{sample[7:0]}};
       1: rgb<={3{sample[15:8]}};
       2: rgb<=good ? {d,8'd96,~d} : 24'b0;
       3: rgb<=good ? {sample[7:0],d,sample[7:0]} : 24'h401010;
     endcase
   end
 end
endmodule
