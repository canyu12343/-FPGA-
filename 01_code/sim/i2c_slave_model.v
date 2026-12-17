//=============================================================================
// i2c_slave_model.v -- behavioural I2C slave used only by the Verilator
//                      testbench (never synthesised)
//-----------------------------------------------------------------------------
//  - 7 bit address, 0/1/2 byte sub-address, single data byte per transaction
//  - answers with ACK only when ADDR7 matches, NACK otherwise
//  - register file of 2^MEM_AW bytes; reset content = address ^ INIT
//    (MEM_AW = 8 for an EEPROM style device, 16 for an OV5640 style device)
//  - clocked by the SoC clock, synchronises scl/sda internally
//=============================================================================
module i2c_slave_model #(
    parameter [6:0] ADDR7   = 7'h3C,
    parameter integer SUBLEN = 2,
    parameter integer MEM_AW = 8,
    parameter [7:0] INIT    = 8'h00
)(
    input  wire clk,
    input  wire rst,
    inout  wire scl,
    inout  wire sda
);
    localparam integer MEM_N = (1 << MEM_AW);

    // ------------------------------------------------------------------
    // open drain pad: drive low when sda_oe, otherwise release
    // ------------------------------------------------------------------
    reg sda_oe;
    assign sda = sda_oe ? 1'b0 : 1'bz;

    // ------------------------------------------------------------------
    // synchronise and detect edges
    // ------------------------------------------------------------------
    reg [2:0] scl_s, sda_s;
    always @(posedge clk) begin
        scl_s <= {scl_s[1:0], scl};
        sda_s <= {sda_s[1:0], sda};
    end
    wire scl_h = scl_s[1];
    wire sda_h = sda_s[1];

    reg scl_q, sda_q;
    always @(posedge clk) begin
        scl_q <= scl_h;
        sda_q <= sda_h;
    end
    wire scl_rise =  scl_h & ~scl_q;
    wire scl_fall = ~scl_h &  scl_q;
    wire sda_rise =  sda_h & ~sda_q;
    wire sda_fall = ~sda_h &  sda_q;
    wire start_c  =  scl_h & sda_fall;
    wire stop_c   =  scl_h & sda_rise;

    // ------------------------------------------------------------------
    // state machine
    // ------------------------------------------------------------------
    localparam [2:0] S_IDLE = 3'd0,
                     S_RXB  = 3'd1,   // receive 8 bits
                     S_ACKD = 3'd2,   // drive the ack bit low
                     S_WAIT = 3'd3,   // ack high phase, then decide
                     S_TX   = 3'd4,   // drive the read data byte
                     S_DONE = 3'd5;   // wait for stop / repeated start

    reg [2:0]  st;
    reg [3:0]  bitc;
    reg [7:0]  sh;
    reg [7:0]  byte_in;
    reg        ack_ok;
    reg        rw;
    reg [2:0]  byte_idx;
    reg [15:0] sub;
    reg [7:0]  mem [0:MEM_N-1];
    reg [7:0]  tx_byte;

    integer i;
    initial begin
        for (i = 0; i < MEM_N; i = i + 1) mem[i] = i[7:0] ^ INIT;
    end

    wire [7:0] rx_byte = {sh[6:0], sda_h};
    wire [MEM_AW-1:0] sub_idx = sub[MEM_AW-1:0];

    always @(posedge clk) begin
        if (rst) begin
            st       <= S_IDLE;
            bitc     <= 4'd0;
            sh       <= 8'd0;
            byte_in  <= 8'd0;
            ack_ok   <= 1'b0;
            rw       <= 1'b0;
            byte_idx <= 3'd0;
            sub      <= 16'd0;
            tx_byte  <= 8'd0;
            sda_oe   <= 1'b0;
        end else if (stop_c) begin
            st       <= S_IDLE;
            sda_oe   <= 1'b0;
            bitc     <= 4'd0;
            sh       <= 8'd0;
            byte_idx <= 3'd0;
        end else if (start_c) begin
            // fresh or repeated start: new address phase, sub address is kept
            st       <= S_RXB;
            bitc     <= 4'd0;
            sh       <= 8'd0;
            byte_idx <= 3'd0;
            sda_oe   <= 1'b0;
        end else begin
            case (st)
              // ------------------------------------------------ receive byte
              S_RXB: begin
                  if (scl_rise) begin
                      sh <= rx_byte;
                      if (bitc == 4'd7) begin
                          byte_in <= rx_byte;
                          if (byte_idx == 3'd0) begin
                              ack_ok   <= (rx_byte[7:1] == ADDR7);
                              rw       <= rx_byte[0];
                              byte_idx <= 3'd1;
                          end else begin
                              ack_ok <= 1'b1;
                              if (!rw) begin
                                  if (SUBLEN == 2) begin
                                      if (byte_idx == 3'd1)      sub[15:8] <= rx_byte;
                                      else if (byte_idx == 3'd2) sub[7:0]  <= rx_byte;
                                      else if (byte_idx == 3'd3) mem[sub_idx] <= rx_byte;
                                  end else if (SUBLEN == 1) begin
                                      if (byte_idx == 3'd1)      sub[7:0] <= rx_byte;
                                      else if (byte_idx == 3'd2) mem[sub_idx] <= rx_byte;
                                  end else begin
                                      if (byte_idx == 3'd1)      mem[sub_idx] <= rx_byte;
                                  end
                                  byte_idx <= byte_idx + 3'd1;
                              end
                          end
                          bitc <= 4'd0;
                          st   <= S_ACKD;
                      end else begin
                          bitc <= bitc + 4'd1;
                      end
                  end
              end
              // ------------------------------------------------ drive ack bit
              S_ACKD: begin
                  if (scl_fall) begin
                      sda_oe <= ack_ok;          // ack_ok -> pull SDA low
                      st     <= S_WAIT;
                  end
              end
              // ------------------------------------------------ ack high phase
              S_WAIT: begin
                  if (scl_fall) begin
                      sda_oe <= 1'b0;
                      if (!ack_ok) begin
                          st <= S_DONE;
                      end else if (rw && byte_idx == 3'd1) begin
                          tx_byte <= mem[sub_idx];
                          sda_oe  <= ~mem[sub_idx][7];
                          bitc    <= 4'd0;
                          st      <= S_TX;
                      end else begin
                          sh <= 8'd0;
                          st <= S_RXB;
                      end
                  end
              end
              // ------------------------------------------------ send read byte
              S_TX: begin
                  if (scl_fall) begin
                      if (bitc == 4'd7) begin
                          sda_oe <= 1'b0;
                          st     <= S_DONE;
                      end else begin
                          tx_byte <= {tx_byte[6:0], 1'b0};
                          sda_oe  <= ~tx_byte[6];
                          bitc    <= bitc + 4'd1;
                      end
                  end
              end
              // ------------------------------------------------ idle wait
              S_DONE: begin
                  sda_oe <= 1'b0;
              end
              default: st <= S_IDLE;
            endcase
        end
    end

endmodule
