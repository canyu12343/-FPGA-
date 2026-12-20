// Native VGA store. Same RGB565 luma, 38 BRAM slices and three read stages
// as V8. A per-eye queue absorbs skew while a previous scan retires. Never
// overwrite an uncredited row. Failure poisons the entire capture.
module vga_store_v9 #(parameter W=640,H=480,FIFO_LOG=12)(
 input pclk,reset,vs,href,input [7:0] din,input arm,
 output reg done,output reg good,output reg started,
 input tx,input bank,input [18:0] rd,output [7:0] dout,
 input token,owner,output reg reply, output reg overflow
);
 reg [2:0] reset_pipe,req,token_pipe;
 reg [1:0] owner_pipe;
 always @(posedge pclk or posedge reset)
    if(reset) reset_pipe<=7;else reset_pipe<={reset_pipe[1:0],1'b0};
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

 (* syn_ramstyle="block_ram" *) reg [7:0] fifo[0:(1<<FIFO_LOG)-1];
 reg [FIFO_LOG:0] wp,rp;
 reg [8:0] grants,wy;
 reg [9:0] wx;
 wire full=wp[FIFO_LOG]!=rp[FIFO_LOG] && wp[FIFO_LOG-1:0]==rp[FIFO_LOG-1:0];
 wire boundary=vs && !vs1;
 // A short line poisons the full capture. Stop both writers immediately,
 // otherwise the discarded remainder alone would falsely trip overflow.
 wire push=active && !bad && !boundary && href && half && x<W && y<H;
 wire pop=active && !boundary && wp!=rp && wy<grants && !bad;
 always @(posedge pclk) begin
    if(push && !full) fifo[wp[FIFO_LOG-1:0]]<=luma[9:2];
    if(pop) wd<=fifo[rp[FIFO_LOG-1:0]];
 end
 always @(posedge pclk) begin
    if(reset_pipe[2]) begin
       vs1<=0;h1<=0;req<=0;half<=0;active<=0;bad<=0;x<=0;y<=0;addr<=0;
       wr<=0;wb<=0;wa<=0;started<=0;done<=0;good<=0;overflow<=0;
       wp<=0;rp<=0;grants<=0;wx<=0;wy<=0;
       token_pipe<=0;owner_pipe<=0;reply<=0;hi<=0;
    end else begin
       req<={req[1:0],arm};vs1<=vs;h1<=href;wr<=0;
       token_pipe<={token_pipe[1:0],token};
       owner_pipe<={owner_pipe[0],owner};
       reply<=token_pipe[2];
       if(boundary) begin
          if(active) begin
             done<=started;
             good<=!bad && !h1 && !href && !half && y==H &&
                   addr==W*H && wp==rp && wy==H && wx==0;
          end
          active<=req[2]!=started;
          started<=req[2];x<=0;y<=0;half<=0;bad<=href;addr<=0;
          wp<=0;rp<=0;grants<=0;wx<=0;wy<=0;
       end else if(active) begin
          if(token_pipe[2]!=reply && owner_pipe[1]==started && grants<H)
             grants<=grants+1'b1;
          if(pop) begin
             wb<=started;wr<=1;wa<=addr;addr<=addr+1'b1;rp<=rp+1'b1;
             if(wx==W-1) begin wx<=0;wy<=wy+1'b1;end
             else wx<=wx+1'b1;
          end
          if(push && full) begin bad<=1;overflow<=1;end
          else if(push) wp<=wp+1'b1;
          if(href) begin
             half<=!half;
             if(!half) hi<=din;
             else if(x<W && y<H) x<=x+1'b1;
             else bad<=1;
          end else if(h1) begin
             if(half || x!=W || y>=H) bad<=1;
             y<=y+1'b1;x<=0;half<=0;
          end
       end
    end
 end
endmodule
