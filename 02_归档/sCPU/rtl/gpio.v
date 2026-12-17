// Minimal synthesizable GPIO: 8 LED outputs + 1 key input.
//   offset 0x0 (read/write): LED output register
//   offset 0x4 (read)       : key input (bit 0), synchronized to clk
module gpio (
    input  wire        clk,
    input  wire        rst,            // active high
    input  wire        req_valid,
    input  wire        req_we,
    input  wire [3:0]  req_addr,       // low address bits
    input  wire [31:0] req_wdata,
    output reg  [31:0] rsp_rdata,      // captured on the request cycle
    output reg  [7:0]  led,
    input  wire        key
);
    // Synchronize the asynchronous key into the clock domain.
    reg key_sync1, key_sync2;
    always @(posedge clk) begin
        if (rst) begin
            key_sync1 <= 1'b1;
            key_sync2 <= 1'b1;
        end else begin
            key_sync1 <= key;
            key_sync2 <= key_sync1;
        end
    end

    wire sel_led = (req_addr[3:2] == 2'b00);
    wire sel_key = (req_addr[3:2] == 2'b01);

    // LED output register
    always @(posedge clk) begin
        if (rst)
            led <= 8'b0;
        else if (req_valid && req_we && sel_led)
            led <= req_wdata[7:0];
    end

    // Capture read data on the request cycle (presented on the response cycle).
    always @(posedge clk) begin
        if (rst)
            rsp_rdata <= 32'b0;
        else if (req_valid && !req_we && sel_led)
            rsp_rdata <= {24'b0, led};
        else if (req_valid && !req_we && sel_key)
            rsp_rdata <= {31'b0, key_sync2};
        else
            rsp_rdata <= 32'b0;
    end
endmodule
