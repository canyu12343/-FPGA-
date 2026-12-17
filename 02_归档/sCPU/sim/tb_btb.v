// BTB / branch profiling wrapper for the new 8-stage core
`include "vsrc/soc_top.v"
module tb_top (
    input  wire        clk,
    input  wire        rstn,
    output wire        uart_tx,
    output wire [7:0]  led
`ifdef SIM_VERILATOR
    , output wire [31:0] pc_debug
    , output wire [31:0] magic
    , output wire [31:0] p_cyc
    , output wire [31:0] p_fetch
    , output wire [31:0] p_hit
    , output wire [31:0] p_pred
    , output wire [31:0] p_ctrl
    , output wire [31:0] p_redir
    , output wire [31:0] p_rbr
    , output wire [31:0] p_rjl
    , output wire [31:0] p_rjr
    , output wire [31:0] p_ret
    , output wire [31:0] p_pop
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
    reg [31:0] cyc, fetchc, hitc, predc, ctrlc, redir, rbr, rjl, rjr, retc, popc;
    always @(posedge clk) begin
        if (!rstn) begin
            cyc<=0; fetchc<=0; hitc<=0; predc<=0; ctrlc<=0; redir<=0;
            rbr<=0; rjl<=0; rjr<=0; retc<=0; popc<=0;
        end else begin
            cyc <= cyc + 1;
            if (dut.u_cpu.do_pop) popc <= popc + 1;
            if (dut.u_cpu.ibus_req_valid) begin
                fetchc <= fetchc + 1;
                if (dut.u_cpu.btb_hit) hitc <= hitc + 1;
                if (dut.u_cpu.btb_pred_taken) predc <= predc + 1;
            end
            if (dut.u_cpu.e1_valid && dut.u_cpu.ex_control) begin
                ctrlc <= ctrlc + 1;
                if (dut.u_cpu.ex_is_jalr && dut.u_cpu.e1_rd==0 &&
                    dut.u_cpu.e1_rs1==1 && dut.u_cpu.e1_imm==0)
                    retc <= retc + 1;
            end
            if (dut.u_cpu.redirect) begin
                redir <= redir + 1;
                if (dut.u_cpu.ex_is_branch) rbr <= rbr + 1;
                else if (dut.u_cpu.ex_is_jal) rjl <= rjl + 1;
                else rjr <= rjr + 1;
            end
        end
    end
    assign p_cyc = cyc; assign p_fetch = fetchc; assign p_hit = hitc; assign p_pred = predc;
    assign p_ctrl = ctrlc; assign p_redir = redir; assign p_rbr = rbr; assign p_rjl = rjl;
    assign p_rjr = rjr; assign p_ret = retc; assign p_pop = popc;
`endif
endmodule
