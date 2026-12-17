//=============================================================================
// row_fetch.v -- copies one image row from DDR3 into a line buffer
//-----------------------------------------------------------------------------
//  Reads the row in 32 byte AXI beats (one request at a time, the DDR3 engine
//  arbitrates) and writes the bytes into line_buf7 at (row_sel, col).
//
//  A 640 byte row is 20 beats; at roughly 35 clocks per beat one row takes
//  about 700 clocks, so a full 480 line frame is ~2.7 ms inside a 33 ms frame
//  period.  Runs in the DDR3 core clock domain.
//=============================================================================
module row_fetch #(
    parameter integer W  = 1024,
    parameter integer AW = 10
)(
    input  wire          clk,
    input  wire          rst,
    // command
    input  wire          start,       // one clock pulse
    input  wire [27:0]   base,        // DDR3 byte address of the row
    input  wire [2:0]    row_sel,
    input  wire [AW-1:0] len,         // bytes to fetch
    // DDR3 read port
    output reg           rd_req,
    output reg  [27:0]   rd_addr,
    input  wire          rd_ack,
    input  wire [255:0]  rd_data,
    input  wire          rd_valid,
    // line buffer write port
    output reg           we,
    output reg  [2:0]    wrow,
    output reg  [AW-1:0] wcol,
    output reg  [7:0]    wdata,
    // status
    output reg           busy,
    output reg           done
);
    localparam [1:0] S_IDLE = 2'd0,
                     S_REQ  = 2'd1,
                     S_WAIT = 2'd2,
                     S_WR   = 2'd3;

    reg [1:0]    st;
    reg [27:0]   addr_r;
    reg [AW-1:0] col_r;
    reg [2:0]    row_r;
    reg [AW-1:0] len_r;
    reg [4:0]    byte_cnt;
    reg [255:0]  data_r;

    always @(posedge clk) begin
        if (rst) begin
            st       <= S_IDLE;
            rd_req   <= 1'b0;
            rd_addr  <= 28'd0;
            we       <= 1'b0;
            wrow     <= 3'd0;
            wcol     <= {AW{1'b0}};
            wdata    <= 8'd0;
            busy     <= 1'b0;
            done     <= 1'b0;
            addr_r   <= 28'd0;
            col_r    <= {AW{1'b0}};
            row_r    <= 3'd0;
            len_r    <= {AW{1'b0}};
            byte_cnt <= 5'd0;
            data_r   <= 256'd0;
        end else begin
            we   <= 1'b0;

            case (st)
              S_IDLE: begin
                  // done stays set until the next fetch starts, so the CPU can
                  // poll it without racing a one cycle pulse
                  if (start) begin
                      addr_r <= base;
                      col_r  <= {AW{1'b0}};
                      row_r  <= row_sel;
                      len_r  <= len;
                      busy   <= 1'b1;
                      rd_req <= 1'b1;
                      rd_addr<= base;
                      done   <= 1'b0;
                      st     <= S_REQ;
                  end
              end
              S_REQ: begin
                  if (rd_ack) begin
                      rd_req <= 1'b0;
                      st     <= S_WAIT;
                  end
              end
              S_WAIT: begin
                  if (rd_valid) begin
                      data_r   <= rd_data;
                      byte_cnt <= 5'd0;
                      st       <= S_WR;
                  end
              end
              S_WR: begin
                  // one byte per clock into the line buffer
                  we   <= 1'b1;
                  wrow <= row_r;
                  wcol <= col_r + {{(AW-5){1'b0}}, byte_cnt};
                  wdata<= data_r[8*byte_cnt +: 8];
                  byte_cnt <= byte_cnt + 5'd1;
                  if (byte_cnt == 5'd31) begin
                      if ((col_r + 12'd32) >= len_r) begin
                          busy <= 1'b0;
                          done <= 1'b1;
                          st   <= S_IDLE;
                      end else begin
                          col_r  <= col_r + 12'd32;
                          addr_r <= addr_r + 28'd32;
                          rd_addr<= addr_r + 28'd32;
                          rd_req <= 1'b1;
                          st     <= S_REQ;
                      end
                  end
              end
              default: st <= S_IDLE;
            endcase
        end
    end

endmodule
