//=============================================================================
// ddr3_ctrl.v -- CPU register interface for the DDR3 frame memory
//-----------------------------------------------------------------------------
//  Window base 0x1000_7000 (word offsets):
//    0x00 ID       RO  0x44445233 "DDR3"
//    0x04 CTRL     RW  [0] GO (self clearing) [1] RD (0 = write, 1 = read)
//    0x08 STATUS   RO  [0] BUSY [1] DONE (sticky, W1C)
//                      [2] ERROR (sticky, W1C) [3] INIT_DONE
//    0x0C ADDR     RW  [25:0] byte address inside the DDR3
//    0x10 WDATA    RW  [31:0] data to write
//    0x14 RDATA    RO  [31:0] data read
//    0x18 CNT      RO  [31:0] number of completed transactions
//
//  This block runs on the system clock.  The AXI master lives in the DDR3
//  controller's core clock domain, so a transaction travels through a toggle
//  handshake: the command payload stays stable from the request until the
//  acknowledge, only the two toggle bits cross the clock boundary.
//=============================================================================
module ddr3_ctrl (
    input  wire          clk,           // system clock
    input  wire          rst,           // system reset, active high
    // CPU register port
    input  wire          req_valid,
    input  wire          req_we,
    input  wire [2:0]    req_addr,
    input  wire [31:0]   req_wdata,
    output reg  [31:0]   rsp_rdata,
    // command channel to the DDR3 core clock domain
    output reg           cmd_req,       // toggle: new command
    output reg           cmd_we,
    output reg  [27:0]   cmd_addr,
    output reg  [31:0]   cmd_wdata,
    input  wire          cmd_ack,       // toggle: command finished
    input  wire [31:0]   cmd_rdata,
    // DDR3 calibration done
    input  wire          ddr_init_done
);
    localparam [31:0] ID_VALUE = 32'h44445233;   // "DDR3"

    localparam [2:0] A_ID = 3'd0, A_CTRL = 3'd1, A_STAT = 3'd2, A_ADDR = 3'd3,
                     A_WDAT = 3'd4, A_RDAT = 3'd5, A_CNT = 3'd6;

    reg [31:0] addr_r, wdata_r, rdata_r, cnt_r;
    reg        done_f, err_f;
    reg        busy;
    reg        rd_r;

    wire wr  = req_valid &&  req_we;
    wire rdv = req_valid && !req_we;
    wire go  = wr && (req_addr == A_CTRL) && req_wdata[0] && !busy;

    // ---- acknowledge synchroniser -----------------------------------
    reg [2:0] ack_s;
    always @(posedge clk) begin
        if (rst) ack_s <= 3'd0;
        else     ack_s <= {ack_s[1:0], cmd_ack};
    end
    wire ack_evt = ack_s[2] ^ ack_s[1];

    always @(posedge clk) begin
        if (rst)
            rsp_rdata <= 32'd0;
        else if (rdv) begin
            case (req_addr)
              A_ID:   rsp_rdata <= ID_VALUE;
              A_CTRL: rsp_rdata <= {30'd0, rd_r, 1'b0};
              A_STAT: rsp_rdata <= {28'd0, ddr_init_done, err_f, done_f, busy};
              A_ADDR: rsp_rdata <= addr_r;
              A_WDAT: rsp_rdata <= wdata_r;
              A_RDAT: rsp_rdata <= rdata_r;
              A_CNT:  rsp_rdata <= cnt_r;
              default: rsp_rdata <= 32'd0;
            endcase
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            addr_r    <= 32'd0;
            wdata_r   <= 32'd0;
            rdata_r   <= 32'd0;
            cnt_r     <= 32'd0;
            done_f    <= 1'b0;
            err_f     <= 1'b0;
            busy      <= 1'b0;
            rd_r      <= 1'b0;
            cmd_req   <= 1'b0;
            cmd_we    <= 1'b0;
            cmd_addr  <= 28'd0;
            cmd_wdata <= 32'd0;
        end else begin
            if (wr) begin
                case (req_addr)
                  A_ADDR: addr_r  <= req_wdata;
                  A_WDAT: wdata_r <= req_wdata;
                  A_STAT: begin
                      if (req_wdata[1]) done_f <= 1'b0;
                      if (req_wdata[2]) err_f  <= 1'b0;
                  end
                  default: ;
                endcase
            end

            if (go) begin
                busy      <= 1'b1;
                rd_r      <= req_wdata[1];
                cmd_we    <= ~req_wdata[1];
                cmd_addr  <= addr_r[27:0];
                cmd_wdata <= wdata_r;
                cmd_req   <= ~cmd_req;
                done_f    <= 1'b0;
            end

            if (ack_evt) begin
                busy    <= 1'b0;
                done_f  <= 1'b1;
                cnt_r   <= cnt_r + 32'd1;
                rdata_r <= cmd_rdata;
            end
        end
    end

endmodule
