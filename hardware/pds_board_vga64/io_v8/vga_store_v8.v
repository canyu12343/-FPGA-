// Each accepted command covers the next complete VSYNC-to-VSYNC interval.
// Each toggle also selects the bank. Metadata is held through the next VSYNC.
module vga_store_v8 #(parameter W=640,H=480)(
 input pclk,reset,vs,href,input [7:0] din,input arm,
 output reg done,output reg good,output reg started,
 input tx,input bank,input [18:0] rd,output [7:0] dout);
 reg [2:0] reset_pipe,req;
 always @(posedge pclk or posedge reset)
   if(reset) reset_pipe<=7; else reset_pipe<={reset_pipe[1:0],1'b0};
 reg vs1,h1,half,active,bad;
 reg [10:0] x,y;
 reg [18:0] addr;
 reg [7:0] hi;
 wire [7:0] r={hi[7:3],hi[7:5]},g={hi[2:0],din[7:5],hi[2:1]},b={din[4:0],din[4:2]};
 wire [9:0] luma={2'b0,r}+{1'b0,g,1'b0}+{2'b0,b};
 reg [7:0] wd;
 reg wr,wb;
 reg [18:0] wa;
 // Depth slices avoid rounding 307200 samples to a 524288-word RAM.
 // The three synchronous read stages are matched by the MAC prefetch.
 wire [7:0] leaf[0:39];
 wire [5:0] sel={bank,rd[18:14]};
 reg [5:0] sel_q;
 reg [3:0] hi_sel;
 reg [7:0] mux[0:9];
 reg [7:0] sample;
 genvar k;
 generate for(k=0;k<40;k=k+1) begin: rows
    if(k%20<19) begin: used
      (* syn_ramstyle="block_ram" *) reg [7:0] mem[0:16383];
      reg [7:0] q;
      always @(posedge pclk)
        if(wr && wb==(k>=20) && wa[18:14]==k%20) mem[wa[13:0]]<=wd;
      always @(posedge tx) q<=mem[rd[13:0]];
      assign leaf[k]=q;
    end else assign leaf[k]=0;
 end endgenerate
 integer group_i;
 always @(posedge tx) begin
    sel_q<=sel;
    hi_sel<=sel_q[4:2]+(sel_q[5] ? 4'd5 : 4'd0);
    for(group_i=0;group_i<10;group_i=group_i+1)
       case(sel_q[1:0])
          0:mux[group_i]<=leaf[group_i*4];
          1:mux[group_i]<=leaf[group_i*4+1];
          2:mux[group_i]<=leaf[group_i*4+2];
          3:mux[group_i]<=leaf[group_i*4+3];
       endcase
    sample<=mux[hi_sel];
 end
 assign dout=sample;
 always @(posedge pclk) begin
   if(reset_pipe[2]) begin
     vs1<=0;h1<=0;req<=0;half<=0;active<=0;bad<=0;x<=0;y<=0;addr<=0;
     wr<=0;started<=0;done<=0;good<=0;
   end else begin
     req<={req[1:0],arm};vs1<=vs;h1<=href;wr<=0;
     if(vs && !vs1) begin
       if(active) begin
         done<=started;
         good<=!bad && !h1 && !href && !half && y==H && addr==W*H;
       end
       active<=req[2]!=started;
       started<=req[2];x<=0;y<=0;half<=0;bad<=href;addr<=0;
     end else if(active) begin
       if(href) begin
         half<=!half;
         if(!half) hi<=din;
         else if(x<W && y<H) begin
           x<=x+1'b1;wr<=1;wd<=luma[9:2];wb<=started;wa<=addr;addr<=addr+1'b1;
         end else bad<=1;
       end else if(h1) begin
         if(half || x!=W || y>=H) bad<=1;
         y<=y+1'b1;x<=0;half<=0;
       end
     end
   end
 end
endmodule

// Arm within 28 ms of a good pair only. A slot is never reused until the MAC
// releases it. Both eyes must start and finish on the designated pair edges.
module pair_slots_v8(input clk,rst,pv,locked,input [31:0] id,drops,
 input [1:0] started,done,good,input ack,
 output reg arm,publish,bank,output reg [31:0] fid,output reg [31:0] lost);
 reg [1:0] s1,s2,d1,d2,g1,g2;
 reg [2:0] a;
 reg armed,inflight,waiting,expected;
 reg [31:0] last_drop;
 reg [19:0] age;
 always @(posedge clk) begin
   if(rst) begin
     s1<=0;s2<=0;d1<=0;d2<=0;g1<=0;g2<=0;a<=0;arm<=0;publish<=0;bank<=0;fid<=0;
     armed<=0;inflight<=0;waiting<=0;expected<=0;last_drop<=0;age<=0;lost<=0;
   end else begin
     s1<=started;s2<=s1;d1<=done;d2<=d1;g1<=good;g2<=g1;a<={a[1:0],ack};
     if(!locked || drops!=last_drop) begin
       waiting<=0;armed<=0;inflight<=0;
     end
     if(pv) begin
       age<=0;last_drop<=drops;
       waiting<=locked;
       if(inflight) begin
         if(locked && drops==last_drop && d2=={2{expected}} && &g2 && a[2]==publish) begin
           publish<=~publish;bank<=expected;fid<=id-1'b1;
         end else lost<=lost+1'b1;
       end
       inflight<=armed && locked && drops==last_drop && s2=={2{arm}};
       expected<=arm;
       armed<=0;
     end else if(waiting && locked && drops==last_drop) begin
       age<=age+1'b1;
       if(age>=756000) begin waiting<=0;lost<=lost+1'b1;end
       else if((a[2]==publish || bank!=~arm) && s2=={2{arm}}) begin
          arm<=~arm;armed<=1;waiting<=0;
       end
     end
   end
 end
endmodule
