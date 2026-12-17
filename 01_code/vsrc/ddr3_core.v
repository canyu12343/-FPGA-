//=============================================================================
// ddr3_core.v -- DDR3 engine, runs in the controller core clock domain
//-----------------------------------------------------------------------------
//  Three requestors share one AXI master:
//    * the CPU register path (32 bit accesses, toggle handshake from clk_sys)
//    * camera 1 frame beats (32 byte beats from an asynchronous FIFO)
//    * camera 2 frame beats
//
//  Priority: CPU, then the row fetch (short bursts), then the two frame
//  streams round robin so neither
//  camera can starve the other.  A beat costs about ten cycles, and a 640x480
//  frame is 9600 beats (~0.3 ms) inside a 33 ms frame period, so the CPU never
//  has to wait long and the cameras always keep up.
//
//  Frame memory layout (byte addresses):
//      camera 1 : 0x000000 + buf_sel * 1 MB + chunk * 32
//      camera 2 : 0x200000 + buf_sel * 1 MB + chunk * 32
//  buf_sel is the ping pong bit the grabber attaches to every beat, so the
//  matcher can always read the previous frame while the next one is written.
//=============================================================================
module ddr3_core (
    input  wire          clk,          // DDR3 core clock
    input  wire          rst,
    // ---- CPU command channel (toggle handshake) --------------------
    input  wire          cmd_req,
    input  wire          cmd_we,
    input  wire [27:0]   cmd_addr,
    input  wire [31:0]   cmd_wdata,
    output reg           cmd_ack,
    output reg  [31:0]   cmd_rdata,
    // ---- frame write streams (32 byte beats) -----------------------
    input  wire          frm1_valid,
    input  wire [271:0]  frm1_data,    // {buf_sel, chunk[14:0], data[255:0]}
    output reg           frm1_ready,
    input  wire          frm2_valid,
    input  wire [271:0]  frm2_data,
    output reg           frm2_ready,
    input  wire          frm3_valid,
    input  wire [271:0]  frm3_data,
    output reg           frm3_ready,
    output wire          f3_busy,
    output reg  [31:0]   frm_beats,
    // ---- row fetch read port ---------------------------------------
    input  wire          ln_req,
    input  wire [27:0]   ln_addr,
    output reg           ln_ack,           // request accepted
    output reg  [255:0]  ln_data,
    output reg           ln_valid,         // data beat valid
    // ---- AXI -------------------------------------------------------
    output reg  [27:0]   axi_awaddr,
    output reg           axi_awvalid,
    input  wire          axi_awready,
    output wire [255:0]  axi_wdata,
    output wire [31:0]   axi_wstrb,
    input  wire          axi_wready,
    output reg  [27:0]   axi_araddr,
    output reg           axi_arvalid,
    input  wire          axi_arready,
    input  wire [255:0]  axi_rdata,
    input  wire          axi_rvalid
);
    localparam [27:0] CAM2_BASE = 28'h20_0000;    // 2 MB
    localparam [27:0] DISP_BASE = 28'h40_0000;    // disparity map

    // ---- reset: async assert, sync release --------------------------
    reg [1:0] rst_sync;
    always @(posedge clk or posedge rst) begin
        if (rst) rst_sync <= 2'b11;
        else     rst_sync <= {rst_sync[0], 1'b0};
    end
    wire rst_c = rst_sync[1];

    // ---- CPU request synchroniser ----------------------------------
    reg [2:0] req_s;
    always @(posedge clk) begin
        if (rst_c) req_s <= 3'd0;
        else       req_s <= {req_s[1:0], cmd_req};
    end
    wire req_evt = req_s[2] ^ req_s[1];

    reg        cpu_pend, cpu_we_r;
    reg [27:0] cpu_addr_r;
    reg [31:0] cpu_wdata_r;
    reg [4:0]  cpu_off;

    // ---- frame stream round robin ----------------------------------
    reg rr;                                  // 0: cam1 preferred
    // registered valids: the FIFO empty flags are combinational and had a large
    // fanout through the arbitration into the 256 bit data mux.
    // Mask valid during the S_W->S_IDLE pop and the following FIFO-update cycle
    // so a queued beat is never written twice or popped without being written.
    reg f1v_r, f2v_r, f3v_r;
    reg [2:0]  st;
    reg [2:0]  wide_r;               // 0 CPU, 1 cam1, 2 cam2, 3 line read, 4 disparity
    localparam [2:0] S_IDLE = 3'd0,
                     S_AW   = 3'd1,
                     S_W    = 3'd2,
                     S_AR   = 3'd3,
                     S_R    = 3'd4;
    wire f1_pop = (st == S_W) && axi_wready && (wide_r == 3'd1);
    wire f2_pop = (st == S_W) && axi_wready && (wide_r == 3'd2);
    wire f3_pop = (st == S_W) && axi_wready && (wide_r == 3'd4);

    always @(posedge clk) begin
        if (rst_c) begin
            f1v_r <= 1'b0; f2v_r <= 1'b0; f3v_r <= 1'b0;
        end else begin
            f1v_r <= (f1_pop || frm1_ready) ? 1'b0 : frm1_valid;
            f2v_r <= (f2_pop || frm2_ready) ? 1'b0 : frm2_valid;
            f3v_r <= (f3_pop || frm3_ready) ? 1'b0 : frm3_valid;
        end
    end

    assign f3_busy = f3v_r || ((st != S_IDLE) && (wide_r == 3'd4)) || frm3_ready;

    wire f1_go = f1v_r && (!f2v_r || (rr == 1'b0));
    wire f2_go = f2v_r && !f1_go;
    reg        ln_pend;
    reg [27:0] ln_addr_r;
    wire do_cpu = cpu_pend;
    wire do_ln  = !cpu_pend && !ln_pend && ln_req;
    wire do_f1  = !cpu_pend && f1_go;
    wire do_f2  = !cpu_pend && f2_go;
    wire do_f3  = f3v_r;

    wire [27:0] f1_addr = {7'd0, frm1_data[271], frm1_data[270:256], 5'd0};
    wire [27:0] f2_addr = CAM2_BASE + {7'd0, frm2_data[271], frm2_data[270:256], 5'd0};
    wire [27:0] f3_addr = DISP_BASE + {7'd0, frm3_data[271:256], 5'd0};

    reg [4:0]  off_r;
    reg [31:0] wdata_r;
    reg [255:0] wdata_wide_r;

    assign axi_wstrb = (wide_r != 3'd0) ? 32'hFFFF_FFFF
                                        : (32'h0000_000F << {off_r[4:2], 2'b00});
    assign axi_wdata = (wide_r != 3'd0) ? wdata_wide_r
                                        : ({224'd0, wdata_r} << {off_r[4:2], 5'b0});

    always @(posedge clk) begin
        if (rst_c) begin
            st           <= S_IDLE;
            cmd_ack      <= 1'b0;
            cmd_rdata    <= 32'd0;
            frm1_ready   <= 1'b0;
            frm2_ready   <= 1'b0;
            frm3_ready   <= 1'b0;
            frm_beats    <= 32'd0;
            axi_awaddr   <= 28'd0;
            axi_awvalid  <= 1'b0;
            axi_araddr   <= 28'd0;
            axi_arvalid  <= 1'b0;
            cpu_pend     <= 1'b0;
            cpu_we_r     <= 1'b0;
            cpu_addr_r   <= 28'd0;
            cpu_wdata_r  <= 32'd0;
            cpu_off      <= 5'd0;
            rr           <= 1'b0;
            ln_pend      <= 1'b0;
            ln_addr_r    <= 28'd0;
            ln_ack       <= 1'b0;
            ln_data      <= 256'd0;
            ln_valid     <= 1'b0;
            wide_r       <= 3'd0;
            off_r        <= 5'd0;
            wdata_r      <= 32'd0;
            wdata_wide_r <= 256'd0;
        end else begin
            frm1_ready <= 1'b0;
            frm2_ready <= 1'b0;
            frm3_ready <= 1'b0;
            ln_ack     <= 1'b0;
            ln_valid   <= 1'b0;

            // latch a row fetch request
            if (do_ln) begin
                ln_pend   <= 1'b1;
                ln_addr_r <= ln_addr;
                ln_ack    <= 1'b1;
            end

            // latch a CPU command
            if (req_evt) begin
                cpu_pend    <= 1'b1;
                cpu_we_r    <= cmd_we;
                cpu_addr_r  <= cmd_addr;
                cpu_wdata_r <= cmd_wdata;
                cpu_off     <= cmd_addr[4:0];
            end

            case (st)
              S_IDLE: begin
                  if (do_cpu) begin
                      wide_r  <= 3'd0;
                      off_r   <= cpu_off;
                      wdata_r <= cpu_wdata_r;
                      axi_awaddr  <= {cpu_addr_r[27:5], 5'd0};
                      axi_araddr  <= {cpu_addr_r[27:5], 5'd0};
                      if (cpu_we_r) begin
                          axi_awvalid <= 1'b1;
                          st <= S_AW;
                      end else begin
                          axi_arvalid <= 1'b1;
                          st <= S_AR;
                      end
                  end else if (ln_pend) begin
                      wide_r      <= 3'd3;
                      axi_araddr  <= ln_addr_r;
                      axi_arvalid <= 1'b1;
                      st <= S_AR;
                  end else if (do_f3) begin
                      wide_r       <= 3'd4;
                      wdata_wide_r <= frm3_data[255:0];
                      axi_awaddr   <= f3_addr;
                      axi_awvalid  <= 1'b1;
                      st <= S_AW;
                  end else if (do_f1) begin
                      wide_r       <= 3'd1;
                      wdata_wide_r <= frm1_data[255:0];
                      axi_awaddr   <= f1_addr;
                      axi_awvalid  <= 1'b1;
                      st <= S_AW;
                  end else if (do_f2) begin
                      wide_r       <= 3'd2;
                      wdata_wide_r <= frm2_data[255:0];
                      axi_awaddr   <= f2_addr;
                      axi_awvalid  <= 1'b1;
                      st <= S_AW;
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
                      case (wide_r)
                        3'd1: begin frm1_ready <= 1'b1; frm_beats <= frm_beats + 32'd1; rr <= 1'b1; end
                        3'd2: begin frm2_ready <= 1'b1; frm_beats <= frm_beats + 32'd1; rr <= 1'b0; end
                        3'd4: begin frm3_ready <= 1'b1; end
                        default: begin
                            cmd_ack  <= ~cmd_ack;
                            cpu_pend <= 1'b0;
                        end
                      endcase
                      st <= S_IDLE;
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
                      if (wide_r == 3'd3) begin
                          ln_data  <= axi_rdata;
                          ln_valid <= 1'b1;
                          ln_pend  <= 1'b0;
                      end else begin
                          cmd_rdata <= axi_rdata[{off_r[4:2], 5'b0} +: 32];
                          cmd_ack   <= ~cmd_ack;
                          cpu_pend  <= 1'b0;
                      end
                      st <= S_IDLE;
                  end
              end
              default: st <= S_IDLE;
            endcase
        end
    end

endmodule
