// One row at a time from a committed frame reader. The reader can stall
// between words. Grant reserves a complete datagram in the downstream FIFO.
// 720p row order L[1280], R[1280], D[0:1279], D[1280:2559] little-endian.
module row_sender_v7 #(parameter integer W=1280,H=720)(
 input wire clk,rst_n,
 input wire valid,sof,eol, output wire ready,
 input wire [7:0] left_y,right_y,input wire [15:0] disp,
 input wire [31:0] fid,input wire [15:0] epoch,input wire [7:0] flags,
 output wire reserve,input wire grant,output wire [15:0] reserve_bytes,
 output wire tx_v,tx_sop,tx_eop,output wire [7:0] tx_byte,
 output reg [31:0] rejected,completed
);
 localparam LOAD=0,REQ=1,WAIT_END=2;
 reg [1:0] state,plane;
 reg [11:0] x,row;
 reg [31:0] frame;
 reg [15:0] ep;
 reg [7:0] attr;
 reg armed;
 wire first=(x==0 && row==0);
 wire bad=(sof!=first) || (eol!=(x==W-1)) ||
     (!first && (fid!=frame || epoch!=ep || flags!=attr));
 assign ready=(state==LOAD);
 wire accept=valid && ready;
 (* syn_ramstyle="block_ram" *) reg [31:0] mem[0:W-1];
 reg [31:0] word;
 wire [15:0] offset=plane==3 ? 16'd1280 : 16'd0;
 wire [15:0] length=plane<2 ? W : (plane==3 ? 2*W-1280 : (2*W>1280 ? 1280 : 2*W));
 wire [7:0] kind=plane==0 ? 1 : (plane==1 ? 2 : 3);
 wire pay;
 reg [15:0] pos;
 wire [15:0] ahead=pos+pay;
 wire [15:0] next_index=plane<2 ? ahead : ((offset+ahead)>>1);
 wire [7:0] octet=plane==0 ? word[7:0] : plane==1 ? word[15:8] :
                   (pos[0] ? word[31:24] : word[23:16]);
 always @(posedge clk) begin
   if(accept && (!bad || sof)) mem[sof ? 0 : x]<={disp,right_y,left_y};
   if(state!=LOAD && next_index<W) word<=mem[next_index];
 end
 assign reserve=state==REQ;
 assign reserve_bytes=length+16'd24;
 udp_v5_framer pkt(.clk(clk),.rst_n(rst_n),.tx_start(reserve && grant),
   .tx_type(kind),.tx_flags(attr | 8'h10),.tx_frame_id(frame),.tx_cfg_epoch(ep),
   .tx_row_id({4'd0,row}),.tx_offset(offset),.tx_len(length),
   .tx_width(W[15:0]),.tx_height(H[15:0]),.tx_frac(8'd6),
   .tx_pay_req(pay),.tx_pay_byte(octet),.udp_tx_valid(tx_v),.udp_tx_sop(tx_sop),
   .udp_tx_eop(tx_eop),.udp_tx_byte(tx_byte));
 always @(posedge clk) begin
   if(!rst_n) begin
     x<=0; row<=0; frame<=0; ep<=0; attr<=0; state<=LOAD;
     armed<=0; plane<=0; pos<=0; rejected<=0; completed<=0;
   end else case(state)
     LOAD: if(accept && (armed || sof)) begin
       if(sof && !eol && armed) begin
         // A read abort may leave part of the preceding frame buffered.
         x<=1; row<=0; frame<=fid; ep<=epoch; attr<=flags; rejected<=rejected+1'b1;
       end else if(bad) begin
         x<=0; row<=0; armed<=0; rejected<=rejected+1'b1;
       end else begin
         if(first) begin frame<=fid; ep<=epoch; attr<=flags; armed<=1; end
         if(eol) begin state<=REQ; x<=0; plane<=0; pos<=0; end
         else x<=x+1'b1;
       end
     end
     REQ: if(grant) state<=WAIT_END;
     WAIT_END: begin
       if(pay) pos<=pos+1'b1;
       if(tx_eop) begin
         pos<=0;
         if(plane==(W>640 ? 3 : 2)) begin
           state<=LOAD;
           if(row==H-1) begin row<=0; armed<=0; completed<=completed+1'b1; end
           else row<=row+1'b1;
         end else begin plane<=plane+1'b1; state<=REQ; end
       end
     end
   endcase
 end
endmodule
