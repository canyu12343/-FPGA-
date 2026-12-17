// PC trace wrapper for the new 8-stage core (matches main_pctrace ports)
`include "vsrc/soc_top.v"
module tb_top (
    input  wire        clk,
    input  wire        rstn,
    output wire        uart_tx,
    output wire [7:0]  led
`ifdef SIM_VERILATOR
    , output wire [31:0] pc_debug
    , output wire [31:0] magic
    , output wire        dbg_wb_valid
    , output wire [31:0] dbg_wb_pc
    , output wire        dbg_wb1_valid
    , output wire [31:0] dbg_wb1_pc
`endif
);
    reg key, uart_rx;
    initial begin key = 1'b1; uart_rx = 1'b1; end
    soc_top dut (
        .clk(clk), .rstn(rstn),
        .uart_tx(uart_tx), .uart_rx(uart_rx),
        .led(led), .key(key)
`ifdef SIM_VERILATOR
        , .pc_debug(pc_debug), .magic(magic)
`endif
    );
`ifdef SIM_VERILATOR
    assign dbg_wb_valid = dut.u_cpu.mw_valid;
    assign dbg_wb_pc    = dut.u_cpu.mw_pc4 - 32'd4;
    assign dbg_wb1_valid = 1'b0;
    assign dbg_wb1_pc    = 32'b0;
`endif
endmodule
