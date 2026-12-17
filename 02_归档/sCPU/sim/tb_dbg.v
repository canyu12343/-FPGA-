// 提交日志 + trap/重复发射跟踪顶层（SIM ONLY）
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
    reg [31:0] cyc;
    always @(posedge clk) if (!rstn) cyc <= 0; else cyc <= cyc + 1;

`ifdef TRAPDBG
    // 最近 32 条进入 EX 的指令 PC，trap 时打印
    reg [31:0] hist [0:31];
    reg [4:0]  hp;
    integer    hi;
    always @(posedge clk) if (!rstn) hp <= 0; else if (dut.u_cpu.idex_valid) begin
        hist[hp] <= dut.u_cpu.idex_pc;
        hp <= hp + 5'd1;
    end
`ifdef TRAPSTOP
    always @(posedge clk) if (rstn && dut.u_cpu.trap) begin
        $display("HIST (old->new):");
        for (hi = 0; hi < 32; hi = hi + 1)
            $display("  %08x", hist[(hp + hi) % 32]);
        $display("IFID=%08x qhead=%08x qcnt=%0d idex=%08x/%0d idex1=%08x/%0d memfreeze=%0d loadwait=%0d",
                 dut.u_cpu.ifid_pc, dut.u_cpu.q_pc[dut.u_cpu.q_head], dut.u_cpu.q_cnt,
                 dut.u_cpu.idex_pc, dut.u_cpu.idex_valid,
                 dut.u_cpu.idex1_pc, dut.u_cpu.idex1_valid,
                 dut.u_cpu.mem_freeze, dut.u_cpu.load_wait);
    end
`endif
    always @(posedge clk) if (rstn) begin
        if (dut.u_cpu.trap1)
            $display("TRAP1 c=%0d pc=%08x addr=%08x f3=%0d rd=%0d",
                     cyc, dut.u_cpu.idex1_pc, dut.u_cpu.ex1_res,
                     dut.u_cpu.idex1_funct3, dut.u_cpu.idex1_rd);
        if (dut.u_cpu.redirect)
            $display("REDIR c=%0d pc=%08x -> %08x taken=%0d pred=%0d",
                     cyc, dut.u_cpu.idex_pc, dut.u_cpu.redirect_target,
                     dut.u_cpu.ex_actual_taken, dut.u_cpu.idex_pred_taken);
        if (dut.u_cpu.trap)
            $display("TRAP  c=%0d pc=%08x cause=%08x tval=%08x",
                     cyc, dut.u_cpu.idex_pc, dut.u_cpu.trap_cause, dut.u_cpu.trap_tval);
`ifdef TRAPSTOP
        if (dut.u_cpu.trap) $finish;
`endif
        if (dut.u_cpu.idex_valid && dut.u_cpu.idex1_valid && (dut.u_cpu.idex_pc == dut.u_cpu.idex1_pc))
            $display("DUPEX c=%0d pc=%08x", cyc, dut.u_cpu.idex_pc);
        if (dut.u_cpu.memwb_valid && dut.u_cpu.memwb1_valid &&
            ((dut.u_cpu.memwb_pc4 - 32'd4) == dut.u_cpu.memwb1_pc))
            $display("DUPWB c=%0d pc=%08x wb_rd=%0d wb1_rd=%0d wb_d=%08x wb1_d=%08x",
                     cyc, dut.u_cpu.memwb1_pc, dut.u_cpu.memwb_rd,
                     dut.u_cpu.memwb1_rd, dut.u_cpu.wb_data, dut.u_cpu.memwb1_res);
        if (dut.u_cpu.dual_mem1_ok && dut.u_cpu.dual_ok)
            $display("BOTHMEM c=%0d", cyc);
    end
`endif
    assign dbg_wb_valid  = dut.u_cpu.memwb_valid;
    assign dbg_wb_pc     = dut.u_cpu.memwb_pc4 - 32'd4;
    assign dbg_wb_rd     = dut.u_cpu.memwb_rd;
    assign dbg_wb_we     = dut.u_cpu.memwb_reg_we;
    assign dbg_wb_data   = dut.u_cpu.wb_data;
    assign dbg_wb1_valid = dut.u_cpu.memwb1_valid;
    assign dbg_wb1_pc    = dut.u_cpu.memwb1_pc;
    assign dbg_wb1_rd    = dut.u_cpu.memwb1_rd;
    assign dbg_wb1_data  = dut.u_cpu.memwb1_res;
    assign dbg_st_valid  = dut.u_cpu.dbus_req_valid && dut.u_cpu.dbus_req_we;
    assign dbg_st_addr   = dut.u_cpu.dbus_req_addr;
    assign dbg_st_data   = dut.u_cpu.dbus_req_wdata;
    assign dbg_frozen    = dut.u_cpu.mem_freeze;
`endif
endmodule
