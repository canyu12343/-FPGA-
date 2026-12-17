// profiler for the new 8-stage core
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
    , output wire [31:0] p_ins
    , output wire [31:0] p_redir
    , output wire [31:0] p_ldstall
    , output wire [31:0] p_memstall
    , output wire [31:0] p_fetch
    , output wire [31:0] p_de
    , output wire [31:0] p_d
    , output wire [31:0] p_load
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
    reg [31:0] cyc, ins, redir, ldstall, memstall, fetchc, destall, dstall, loadc;
    reg mwv, emldq;
    always @(posedge clk) begin
        if (!rstn) begin
            cyc<=0; ins<=0; redir<=0; ldstall<=0; memstall<=0; fetchc<=0; mwv<=0;
            destall<=0; dstall<=0; loadc<=0; emldq<=0;
        end else begin
            cyc <= cyc + 1;
            if (dut.u_cpu.mw_valid && !mwv) ins <= ins + 1;
            mwv <= dut.u_cpu.mw_valid;
            if (dut.u_cpu.redirect) redir <= redir + 1;
            if (dut.u_cpu.ld_stall) ldstall <= ldstall + 1;
            if (dut.u_cpu.de_stall) destall <= destall + 1;
            if (dut.u_cpu.d_stall) dstall <= dstall + 1;
            if (dut.u_cpu.em_is_load && !emldq) loadc <= loadc + 1;
            emldq <= dut.u_cpu.em_is_load;
            if (dut.u_cpu.mem_stall) memstall <= memstall + 1;
            if (dut.u_cpu.ibus_req_valid) fetchc <= fetchc + 1;
        end
    end
    reg [31:0] last_pc;
    initial last_pc = 32'hffffffff;
    always @(posedge clk) begin
        if (rstn && dut.u_cpu.pc != last_pc) begin
            if (dut.u_cpu.pc >= 32'h00002700 && dut.u_cpu.pc < 32'h00002a00)
                $display("PF pc=%h a0=%h a1=%h a5=%h a6=%h s3=%h",
                    dut.u_cpu.pc, dut.u_cpu.regs[10], dut.u_cpu.regs[11],
                    dut.u_cpu.regs[15], dut.u_cpu.regs[16], dut.u_cpu.regs[19]);
            last_pc <= dut.u_cpu.pc;
        end
    end    integer stuckc;
    initial stuckc = 0;
    always @(posedge clk) begin
        if (rstn && dut.u_cpu.pc >= 32'h00002890 && dut.u_cpu.pc <= 32'h000028a8)
            stuckc <= stuckc + 1;
        else
            stuckc <= 0;
        if (stuckc == 2000)
            $display("STUCK pc=%h tx_state=%d baud=%d bit=%d lsr_q=%b lsr_tx=%b thr_req=%b",
                dut.u_cpu.pc, dut.u_uart.tx_state, dut.u_uart.tx_baud_cnt, dut.u_uart.tx_bit_idx,
                dut.u_uart.lsr_thr_empty, dut.u_uart.lsr_tx_idle, dut.u_uart.wr_thr);
    end    assign p_cyc = cyc; assign p_ins = ins; assign p_redir = redir;
    assign p_ldstall = ldstall; assign p_memstall = memstall; assign p_fetch = fetchc;
    assign p_de = destall; assign p_d = dstall; assign p_load = loadc;
`endif
endmodule
