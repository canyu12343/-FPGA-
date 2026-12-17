//=============================================================================
// ddr3_axi_master.v -- single beat AXI master, DDR3 core clock domain
//-----------------------------------------------------------------------------
//  Runs on the controller's core_clk (125 MHz for this IP).  Commands arrive
//  from the register clock domain through a toggle handshake:
//
//    register side          core clock side
//    --------------         ---------------
//    latch addr/we/data     detect cmd_req change (2 FF sync)
//    cmd_req ^= 1           latch the (stable) payload, run the AXI beat
//    wait cmd_ack change    cmd_ack ^= 1 with cmd_rdata valid
//
//  The payload is held stable from the request until the acknowledge, so the
//  multi bit bus only needs a synchroniser on the toggle, never on the data.
//  Reset is asynchronous assert / synchronous release inside this domain.
//=============================================================================
module ddr3_axi_master (
    input  wire          clk,          // DDR3 core clock
    input  wire          rst,          // active high, from the core domain reset
    // command interface (toggle handshake)
    input  wire          cmd_req,
    input  wire          cmd_we,
    input  wire [27:0]   cmd_addr,
    input  wire [31:0]   cmd_wdata,
    output reg           cmd_ack,
    output reg  [31:0]   cmd_rdata,
    // AXI write address channel
    output reg  [27:0]   axi_awaddr,
    output reg           axi_awvalid,
    input  wire          axi_awready,
    output wire [255:0]  axi_wdata,
    output wire [31:0]   axi_wstrb,
    input  wire          axi_wready,
    // AXI read address channel
    output reg  [27:0]   axi_araddr,
    output reg           axi_arvalid,
    input  wire          axi_arready,
    // AXI read data channel
    input  wire [255:0]  axi_rdata,
    input  wire          axi_rvalid
);
    // ---- reset: async assert, sync release --------------------------
    reg [1:0] rst_sync;
    always @(posedge clk or posedge rst) begin
        if (rst) rst_sync <= 2'b11;
        else     rst_sync <= {rst_sync[0], 1'b0};
    end
    wire rst_c = rst_sync[1];

    // ---- request synchroniser ---------------------------------------
    reg [2:0] req_s;
    always @(posedge clk) begin
        if (rst_c) req_s <= 3'd0;
        else       req_s <= {req_s[1:0], cmd_req};
    end
    wire req_evt = req_s[2] ^ req_s[1];

    localparam [2:0] S_IDLE = 3'd0,
                     S_AW   = 3'd1,
                     S_W    = 3'd2,
                     S_AR   = 3'd3,
                     S_R    = 3'd4;

    reg [2:0]  st;
    reg        we_r;
    reg [4:0]  off;
    reg [31:0] wdata_r;

    assign axi_wstrb = 32'h0000_000F << {off[4:2], 2'b00};
    assign axi_wdata = {224'd0, wdata_r} << {off[4:2], 5'b0};

    always @(posedge clk) begin
        if (rst_c) begin
            st          <= S_IDLE;
            cmd_ack     <= 1'b0;
            cmd_rdata   <= 32'd0;
            axi_awaddr  <= 28'd0;
            axi_awvalid <= 1'b0;
            axi_araddr  <= 28'd0;
            axi_arvalid <= 1'b0;
            we_r        <= 1'b0;
            off         <= 5'd0;
            wdata_r     <= 32'd0;
        end else begin
            case (st)
              S_IDLE: begin
                  if (req_evt) begin
                      we_r      <= cmd_we;
                      off       <= cmd_addr[4:0];
                      wdata_r   <= cmd_wdata;
                      axi_awaddr<= {cmd_addr[27:5], 5'd0};
                      axi_araddr<= {cmd_addr[27:5], 5'd0};
                      if (cmd_we) begin
                          axi_awvalid <= 1'b1;
                          st <= S_AW;
                      end else begin
                          axi_arvalid <= 1'b1;
                          st <= S_AR;
                      end
                  end
              end
              S_AW: begin
                  if (axi_awready) begin
                      axi_awvalid <= 1'b0;
                      st <= S_W;
                  end
              end
              S_W: begin
                  if (axi_wready) begin
                      cmd_ack <= ~cmd_ack;
                      st      <= S_IDLE;
                  end
              end
              S_AR: begin
                  if (axi_arready) begin
                      axi_arvalid <= 1'b0;
                      st <= S_R;
                  end
              end
              S_R: begin
                  if (axi_rvalid) begin
                      cmd_rdata <= axi_rdata[{off[4:2], 5'b0} +: 32];
                      cmd_ack   <= ~cmd_ack;
                      st        <= S_IDLE;
                  end
              end
              default: st <= S_IDLE;
            endcase
        end
    end

endmodule
