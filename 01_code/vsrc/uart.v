// Minimal synthesizable 16550-style UART (TX only).
//   THR  (offset 0x0, write): byte to transmit
//   LSR  (offset 0x4, read) : bit5 = THR empty, bit6 = transmitter idle
// Frame: 1 start bit (0), 8 data bits (LSB first), 1 stop bit (1), no parity.
module uart #(
    parameter integer CLK_FREQ = 27000000,
    parameter integer BAUD     = 115200
)(
    input  wire        clk,
    input  wire        rst,            // active high
    // Slave port (request pulse is valid for one cycle on the request phase)
    input  wire        req_valid,
    input  wire        req_we,
    input  wire [3:0]  req_addr,       // low address bits
    input  wire [31:0] req_wdata,
    output reg  [31:0] rsp_rdata,      // captured on the request cycle, read next cycle
    // Physical pins
    output reg         tx,
    input  wire        rx
);
    localparam [11:0] CLKS_PER_BIT = CLK_FREQ / BAUD;   // 234

    // Transmitter state machine
    localparam [1:0] TX_IDLE=2'd0, TX_START=2'd1, TX_DATA=2'd2, TX_STOP=2'd3;
    reg [1:0]  tx_state;
    reg [7:0]  tx_data;
    reg [3:0]  tx_bit_idx;
    reg [11:0] tx_baud_cnt;
    reg        tx_done_pulse;

    wire tx_idle = (tx_state == TX_IDLE);
    wire lsr_thr_empty = tx_idle;
    wire lsr_tx_idle   = tx_idle;

    // Write THR: a new byte is accepted only when the transmitter is idle.
    wire wr_thr = req_valid && req_we && (req_addr[3:2] == 2'b00);
    wire rd_lsr = req_valid && !req_we && (req_addr[3:2] == 2'b01);

    // Capture read data on the request cycle (presented on the response cycle).
    always @(posedge clk) begin
        if (rst)
            rsp_rdata <= 32'b0;
        else if (rd_lsr)
            rsp_rdata <= {25'b0, lsr_tx_idle, lsr_thr_empty, 5'b0};
        else
            rsp_rdata <= 32'b0;
    end

    always @(posedge clk) begin
        if (rst) begin
            tx_state     <= TX_IDLE;
            tx           <= 1'b1;
            tx_data      <= 8'b0;
            tx_bit_idx   <= 4'b0;
            tx_baud_cnt  <= 12'b0;
            tx_done_pulse<= 1'b0;
        end else begin
            tx_done_pulse <= 1'b0;
            if (wr_thr && tx_idle)
                tx_data <= req_wdata[7:0];

            case (tx_state)
              TX_IDLE: begin
                  tx <= 1'b1;
                  tx_baud_cnt <= 12'b0;
                  tx_bit_idx  <= 4'b0;
                  if (wr_thr)
                      tx_state <= TX_START;
              end
              TX_START: begin
                  tx <= 1'b0;
                  if (tx_baud_cnt == CLKS_PER_BIT-1) begin
                      tx_baud_cnt <= 12'b0;
                      tx_state    <= TX_DATA;
                      tx_bit_idx  <= 4'b0;
                  end else begin
                      tx_baud_cnt <= tx_baud_cnt + 12'd1;
                  end
              end
              TX_DATA: begin
                  tx <= tx_data[tx_bit_idx[2:0]];
                  if (tx_baud_cnt == CLKS_PER_BIT-1) begin
                      tx_baud_cnt <= 12'b0;
                      if (tx_bit_idx == 4'd7) begin // 8 data bits; ==8 would resend bit0
                          tx_state   <= TX_STOP;
                          tx_bit_idx <= 4'b0;
                      end else begin
                          tx_bit_idx <= tx_bit_idx + 4'd1;
                      end
                  end else begin
                      tx_baud_cnt <= tx_baud_cnt + 12'd1;
                  end
              end
              TX_STOP: begin
                  tx <= 1'b1;
                  if (tx_baud_cnt == CLKS_PER_BIT-1) begin
                      tx_baud_cnt  <= 12'b0;
                      tx_state     <= TX_IDLE;
                      tx_done_pulse<= 1'b1;
                  end else begin
                      tx_baud_cnt <= tx_baud_cnt + 12'd1;
                  end
              end
              default: tx_state <= TX_IDLE;
            endcase
        end
    end

    // Simulation-only: emit the byte once the full frame has been transmitted.
    // synthesis translate_off
    always @(posedge clk) begin
        if (tx_done_pulse)
            $write("%c", tx_data);
    end
    // synthesis translate_on

    // RX is not used in the current design; keep the port to avoid a dangling pin.
    wire _unused_rx = rx;
endmodule
