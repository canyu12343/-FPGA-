// Simulation wrapper with performance counters (SIM ONLY, not synthesized).
`include "vsrc/soc_top.v"
module tb_top (
    input  wire        clk,
    input  wire        rstn,
    output wire        uart_tx,
    output wire [7:0]  led
`ifdef SIM_VERILATOR
    , output wire [31:0] pc_debug
    , output wire [31:0] magic
    , output wire [31:0] perf_cycles
    , output wire [31:0] perf_instret
    , output wire [31:0] perf_control
    , output wire [31:0] perf_mispredict
    , output wire [31:0] perf_load_stall
    , output wire [31:0] perf_mem_stall
    , output wire [31:0] perf_btb_pred
    , output wire [31:0] perf_btb_hit
    , output wire [31:0] perf_l1mem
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
    reg [31:0] c_cycles, c_instret, c_control, c_mispredict;
    reg [31:0] c_l1mem;
    reg [31:0] c_load_stall, c_mem_stall, c_btb_pred, c_btb_hit;

    always @(posedge clk) begin
        if (!rstn) begin
            c_cycles <= 0; c_instret <= 0; c_control <= 0; c_mispredict <= 0;
            c_load_stall <= 0; c_mem_stall <= 0; c_btb_pred <= 0; c_btb_hit <= 0; c_l1mem <= 0;
        end else begin
            c_cycles     <= c_cycles + 1;
            if (dut.u_cpu.ifid_valid && dut.u_cpu.c1_is_mem && !dut.u_cpu.dual_ok && !dut.u_cpu.swap_ok) c_l1mem <= c_l1mem + 1;
            if (dut.u_cpu.memwb_valid) c_instret <= c_instret + 1;
            if (dut.u_cpu.idex_valid &&
                (dut.u_cpu.ex_is_branch || dut.u_cpu.ex_is_jal || dut.u_cpu.ex_is_jalr))
                c_control <= c_control + 1;
            if (dut.u_cpu.redirect) c_mispredict <= c_mispredict + 1;
            if (dut.u_cpu.load_use_stall) c_load_stall <= c_load_stall + 1;
            if (dut.u_cpu.mem_freeze) c_mem_stall <= c_mem_stall + 1;
            if (dut.u_cpu.btb_pred_taken && dut.u_cpu.ibus_req_valid) c_btb_pred <= c_btb_pred + 1;
            if (dut.u_cpu.btb_hit) c_btb_hit <= c_btb_hit + 1;
        end
    end

    assign perf_cycles     = c_cycles;
    assign perf_instret    = c_instret;
    assign perf_control    = c_control;
    assign perf_mispredict = c_mispredict;
    assign perf_load_stall = c_load_stall;
    assign perf_mem_stall  = c_mem_stall;
    assign perf_btb_pred   = c_btb_pred;
    assign perf_btb_hit    = c_btb_hit;
    assign perf_l1mem      = c_l1mem;
`endif
endmodule
