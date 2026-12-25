//=============================================================================
// uart_tx_8n2.v -- High-speed 8N2 UART Transmitter (pure Verilog-2001)
// Two stop bits guarantee per-byte re-sync at 921600 baud from 27 MHz clock.
//=============================================================================
module uart_tx_8n2 #(
    parameter integer CLK_DIV = 29   // 27,000,000 / 29 = 931,034 baud (+0.86% vs CP2102 923,077)
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       tx_start,
    input  wire [7:0] tx_data,
    output reg        tx_busy,
    output reg        tx_pin
);
    reg [15:0] div_cnt;
    reg [3:0]  bit_idx;
    reg [10:0] shreg;   // {stop2=1, stop1=1, d[7:0], start=0}

    always @(posedge clk) begin
        if (rst) begin
            tx_busy <= 1'b0;
            tx_pin  <= 1'b1;
            div_cnt <= 16'd0;
            bit_idx <= 4'd0;
            shreg   <= 11'h7FF;
        end else if (!tx_busy) begin
            tx_pin <= 1'b1;
            if (tx_start) begin
                shreg   <= {2'b11, tx_data, 1'b0};
                tx_busy <= 1'b1;
                div_cnt <= 16'd0;
                bit_idx <= 4'd0;
                tx_pin  <= 1'b0; // start bit immediately
            end
        end else begin
            if (div_cnt == CLK_DIV - 1) begin
                div_cnt <= 16'd0;
                if (bit_idx == 4'd10) begin
                    tx_busy <= 1'b0;
                    tx_pin  <= 1'b1;
                end else begin
                    bit_idx <= bit_idx + 4'd1;
                    shreg   <= {1'b1, shreg[10:1]};
                    tx_pin  <= shreg[1];
                end
            end else begin
                div_cnt <= div_cnt + 16'd1;
            end
        end
    end
endmodule
