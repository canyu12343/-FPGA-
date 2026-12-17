// trap debug wrapper for the new 8-stage core
`include "vsrc/soc_top.v"
module tb_top (
    input  wire        clk,
    input  wire        rstn,
    output wire        uart_tx,
    output wire [7:0]  led
`ifdef SIM_VERILATOR
    , output wire [31:0] pc_debug
    , output wire [31:0] magic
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
    always @(posedge clk) begin
        if (rstn && dut.u_cpu.trap)
            $display("TRAP e1_pc=%h cause=%h tval=%h mepc=%h", dut.u_cpu.e1_pc,
                     dut.u_cpu.trap_cause, dut.u_cpu.trap_tval, dut.u_cpu.csr_mepc);
        if (rstn && dut.u_cpu.do_mret)
            $display("MRET e1_pc=%h mepc=%h", dut.u_cpu.e1_pc, dut.u_cpu.csr_mepc);
        if (rstn && dut.u_cpu.csr_wen)
            $display("CSRW addr=%h data=%h", dut.u_cpu.e1_csr_addr, dut.u_cpu.csr_wdata);
    end
`endif
endmodule
