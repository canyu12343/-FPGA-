// =============================================================================
// crc16_ccitt.v — CRC-16/CCITT-FALSE 单周期字节步进校验器 (poly=0x1021, init=0xFFFF)
// 严格对齐 sim_python/udp_loopback_sim.py::crc16_ccitt_false ("123456789" -> 0x29B1)
// =============================================================================
module crc16_ccitt (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clr,       // 高电平时本拍将状态复位为 16'hFFFF (或清零后叠加当前字节)
    input  wire        valid,
    input  wire [7:0]  data_byte,
    output reg  [15:0] crc_out,
    output wire [15:0] crc_next   // 组合下一拍值，方便在最后一字节当拍直接出包尾 CRC
);
    function [15:0] step_crc;
        input [15:0] c_in;
        input [7:0]  d_in;
        integer b;
        reg [15:0] c;
        begin
            c = c_in ^ {d_in, 8'h00};
            for (b = 0; b < 8; b = b + 1) begin
                if (c[15])
                    c = {c[14:0], 1'b0} ^ 16'h1021;
                else
                    c = {c[14:0], 1'b0};
            end
            step_crc = c;
        end
    endfunction

    wire [15:0] seed = clr ? 16'hFFFF : crc_out;
    assign crc_next  = valid ? step_crc(seed, data_byte) : seed;

    always @(posedge clk) begin
        if (!rst_n)
            crc_out <= 16'hFFFF;
        else if (clr && !valid)
            crc_out <= 16'hFFFF;
        else if (valid)
            crc_out <= step_crc(seed, data_byte);
    end
endmodule
