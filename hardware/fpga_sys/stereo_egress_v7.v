// Connect stereo_board_v7 stream_* to these ports in the DDR core clock domain.
// Requires one dedicated native port, or an external transaction arbiter.
// The TX sink reserves a whole packet before grant (no within-packet stalls).
module stereo_egress_v7 #(parameter integer W=1280,H=720)(
 input wire clk,rst_n,cal_done,
 input wire stream_valid,stream_sof,stream_eol,stream_poison,
 input wire [31:0] stream_pixel,stream_fid,input wire [15:0] stream_epoch,
 input wire [7:0] stream_flags,
 output wire [27:0] axi_awaddr,output wire axi_awvalid,input wire axi_awready,
 output wire [255:0] axi_wdata,output wire [31:0] axi_wstrb,input wire axi_wready,
 output wire [27:0] axi_araddr,output wire axi_arvalid,input wire axi_arready,
 input wire [255:0] axi_rdata,input wire axi_rvalid,
 output wire reserve,input wire grant,output wire [15:0] reserve_bytes,
 output wire tx_v,tx_sop,tx_eop,output wire [7:0] tx_byte,
 output wire [31:0] dropped,committed,read_errors,missed_sof,rejected,sent,
 output wire fault
);
 wire wr_v,wr_ready,wr_last,wr_done,wr_error;
 wire rd_v,rd_ready,rd_done,rd_error;
 wire [27:0] wr_addr,rd_addr;
 wire [127:0] wr_data,rd_data;
 wire sv,sr,ss,se;
 wire [31:0] word,fid;
 wire [15:0] ep;
 wire [7:0] flags;
 frame_dma_v7 #(.W(W),.H(H)) dma(
   clk,rst_n,stream_valid && cal_done && !fault,stream_sof,stream_eol,
   stream_pixel,stream_fid,stream_epoch,stream_flags,stream_poison,
   wr_v,wr_ready,wr_addr,wr_data,wr_last,wr_done,wr_error,
   rd_v,rd_ready,rd_addr,rd_done,rd_error,rd_data,sv,sr,ss,se,word,fid,ep,flags,
   dropped,committed,read_errors,missed_sof);
 // Allow short refresh/read stalls without violating the input raster contract.
 (* syn_ramstyle="block_ram" *) reg [156:0] fifo[0:255];
 reg [8:0] wp,rp;
 reg [156:0] head;
 reg pending;
 wire native_ready;
 wire empty=wp==rp;
 assign wr_ready=!(wp[8]!=rp[8] && wp[7:0]==rp[7:0]);
 always @(posedge clk) begin
   if(wr_v && wr_ready) fifo[wp[7:0]]<={wr_last,wr_addr,wr_data};
   if(!pending || native_ready) head<=fifo[rp[7:0]];
   if(!rst_n) begin wp<=0;rp<=0;pending<=0; end
   else begin
     if(wr_v && wr_ready) wp<=wp+1'b1;
     if(!pending || native_ready) begin
        pending<=!empty;
        if(!empty) rp<=rp+1'b1;
     end
   end
 end
 ddr_port_v7 port(
   clk,rst_n,cal_done,pending,native_ready,head[155:128],head[127:0],head[156],wr_done,wr_error,
   rd_v,rd_ready,rd_addr,rd_done,rd_error,rd_data,
   axi_awaddr,axi_awvalid,axi_awready,axi_wdata,axi_wstrb,axi_wready,
   axi_araddr,axi_arvalid,axi_arready,axi_rdata,axi_rvalid,fault);
 row_sender_v7 #(.W(W),.H(H)) sender(
   clk,rst_n && !fault,sv,ss,se,sr,word[7:0],word[15:8],word[31:16],
   fid,ep,flags,reserve,grant,reserve_bytes,tx_v,tx_sop,tx_eop,tx_byte,rejected,sent);
endmodule
