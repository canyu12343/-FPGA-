// 提交日志顶层（双写口 + 数据总线 store，SIM ONLY）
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
    , output wire [4:0]  dbg_wb_rd
    , output wire        dbg_wb_we
    , output wire [31:0] dbg_wb_data
    , output wire        dbg_wb1_valid
    , output wire [31:0] dbg_wb1_pc
    , output wire [4:0]  dbg_wb1_rd
    , output wire [31:0] dbg_wb1_data
    , output wire        dbg_st_valid
    , output wire [31:0] dbg_st_addr
    , output wire [31:0] dbg_st_data
    , output wire        dbg_frozen
`endif
);
    reg key, uart_rx;
    initial begin
        key     = 1'b1;
        uart_rx = 1'b1;
    end

    soc_top dut (
        .clk(clk), .rstn(rstn),
        .uart_tx(uart_tx), .uart_rx(uart_rx),
        .led(led), .key(key)
`ifdef SIM_VERILATOR
        , .pc_debug(pc_debug)
        , .magic(magic)
`endif
    );

`ifdef SIM_VERILATOR
    assign dbg_wb_valid  = dut.u_cpu.memwb_valid;
    assign dbg_wb_pc     = dut.u_cpu.memwb_pc4 - 32'd4;
    assign dbg_wb_rd     = dut.u_cpu.memwb_rd;
    assign dbg_wb_we     = dut.u_cpu.memwb_reg_we;
    assign dbg_wb_data   = dut.u_cpu.wb_data;
    assign dbg_wb1_valid = dut.u_cpu.memwb1_valid;
    assign dbg_wb1_pc    = dut.u_cpu.memwb1_pc;
    assign dbg_wb1_rd    = dut.u_cpu.memwb1_rd;
    assign dbg_wb1_data  = dut.u_cpu.memwb1_res;
    // store 统一从数据总线取（通道 0/1 共用一个出口），两种核心格式一致
    assign dbg_st_valid  = dut.u_cpu.dbus_req_valid && dut.u_cpu.dbus_req_we;
    assign dbg_st_addr   = dut.u_cpu.dbus_req_addr;
    assign dbg_st_data   = dut.u_cpu.dbus_req_wdata;
    assign dbg_frozen    = dut.u_cpu.mem_freeze;
`endif
endmodule
