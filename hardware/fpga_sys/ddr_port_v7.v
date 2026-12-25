// Shared-clock PG2L200H controller adapter for frame_dma_v7.
// Matches 01_code/vsrc/ddr3_core.v single-beat address then data handshakes.
// 28-bit byte addressing. No WVALID/BRESP on this native port. Serialize
// read and write. Fence the last write by reading back that same half-beat.
// The producer and consumer must run on core_clk or use separate CDC FIFOs.
module ddr_port_v7(
 input wire clk,rst_n,cal_done,
 input wire wr_v,output wire wr_ready,input wire [27:0] wr_addr,
 input wire [127:0] wr_data,input wire wr_last,output reg wr_done,wr_error,
 input wire rd_v,output wire rd_ready,input wire [27:0] rd_addr,
 output reg rd_done,rd_error,output reg [127:0] rd_data,
 output wire [27:0] axi_awaddr,output wire axi_awvalid,input wire axi_awready,
 output wire [255:0] axi_wdata,output wire [31:0] axi_wstrb,input wire axi_wready,
 output wire [27:0] axi_araddr,output wire axi_arvalid,input wire axi_arready,
 input wire [255:0] axi_rdata,input wire axi_rvalid,
 output reg fault
);
 localparam IDLE=0,AW=1,DATA=2,AR=3,READ=4;
 reg [2:0] state;
 reg [27:0] addr;
 reg [127:0] data;
 reg last,fence,started;
 reg [15:0] watchdog;
 wire [127:0] selected=addr[4] ? axi_rdata[255:128] : axi_rdata[127:0];
 assign wr_ready=state==IDLE && cal_done && !fault;
 assign rd_ready=wr_ready && !wr_v;
 assign axi_awaddr={addr[27:5],5'b0};
 assign axi_araddr=axi_awaddr;
 assign axi_awvalid=state==AW;
 assign axi_arvalid=state==AR;
 assign axi_wdata={data,data};
 assign axi_wstrb=addr[4] ? 32'hffff0000 : 32'h0000ffff;
 always @(posedge clk) begin
  if(!rst_n) begin
   state<=IDLE; fault<=0; watchdog<=0; started<=0; wr_done<=0; rd_done<=0;
   wr_error<=0; rd_error<=0; rd_data<=0; addr<=0; data<=0; last<=0; fence<=0;
  end else begin
   wr_done<=0; rd_done<=0; wr_error<=0; rd_error<=0;
   if(cal_done) started<=1;
   if(state==IDLE) watchdog<=0;
   else watchdog<=watchdog+1'b1;
   // Fail closed. A hung controller requires joint reset, never an invented ACK.
   if(fault || (started && !cal_done) || &watchdog) begin
      fault<=1; state<=IDLE;
   end else case(state)
    IDLE: begin
     fence<=0;
     if(wr_v && wr_ready) begin
       addr<=wr_addr; data<=wr_data; last<=wr_last; state<=AW;
     end else if(rd_v && rd_ready) begin
       addr<=rd_addr; state<=AR;
     end
    end
    AW: if(axi_awready) state<=DATA;
    DATA: if(axi_wready) begin
       if(last) begin fence<=1; state<=AR; end
       else state<=IDLE;
    end
    AR: if(axi_arready) state<=READ;
    READ: if(axi_rvalid) begin
       if(fence) begin wr_done<=1; wr_error<=selected!=data; end
       else begin rd_data<=selected; rd_done<=1; end
       state<=IDLE;
    end
   endcase
  end
 end
endmodule
