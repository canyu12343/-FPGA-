// 性能计数 tb（SIM ONLY）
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
    , output wire [31:0] perf_blocked
    , output wire [31:0] perf_dm1
    , output wire [31:0] perf_dm1ld
    , output wire [31:0] perf_dm1st
    , output wire [31:0] perf_l1ld
    , output wire [31:0] perf_l1st
    , output wire [31:0] perf_stall1
    , output wire [31:0] perf_stall0
    , output wire [31:0] perf_dual
    , output wire [31:0] perf_swap
    , output wire [31:0] perf_memfreeze
    , output wire [31:0] perf_cm
    , output wire [31:0] perf_cm_q
    , output wire [31:0] perf_cm_f
    , output wire [31:0] perf_cm_s
    , output wire [31:0] perf_cm_r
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
    reg [31:0] c_cycles, c_instret, c_blocked, c_dm1, c_dm1ld, c_dm1st;
    reg [31:0] c_l1ld, c_l1st, c_stall1, c_stall0, c_dual, c_swap, c_memfreeze;
    reg [31:0] c_cm, c_cm_q, c_cm_f, c_cm_s, c_cm_r;

    always @(posedge clk) begin
        if (!rstn) begin
            c_cycles <= 0; c_instret <= 0; c_blocked <= 0; c_dm1 <= 0;
            c_dm1ld <= 0; c_dm1st <= 0; c_l1ld <= 0; c_l1st <= 0;
            c_stall1 <= 0; c_stall0 <= 0; c_dual <= 0; c_swap <= 0; c_memfreeze <= 0;
            c_cm <= 0; c_cm_q <= 0; c_cm_f <= 0; c_cm_s <= 0; c_cm_r <= 0;
        end else begin
            c_cycles <= c_cycles + 1;
            if (dut.u_cpu.memwb_valid) c_instret <= c_instret + 1;
            if (dut.u_cpu.memwb1_valid) c_instret <= c_instret + 1;
            if (dut.u_cpu.ifid_valid && dut.u_cpu.c1_is_mem && !dut.u_cpu.dual_ok && !dut.u_cpu.swap_ok)
                c_blocked <= c_blocked + 1;
            if (dut.u_cpu.dual_ok) c_dual <= c_dual + 1;
            if (dut.u_cpu.swap_ok) c_swap <= c_swap + 1;
            if (dut.u_cpu.mem_freeze) c_memfreeze <= c_memfreeze + 1;
`ifdef HAVE_STEP2
            if (dut.u_cpu.dual_mem1_ok) c_dm1 <= c_dm1 + 1;
            if (dut.u_cpu.dual_mem1_ok && dut.u_cpu.c1_is_load) c_dm1ld <= c_dm1ld + 1;
            if (dut.u_cpu.dual_mem1_ok && dut.u_cpu.c1_is_store) c_dm1st <= c_dm1st + 1;
            if (dut.u_cpu.ld1) c_l1ld <= c_l1ld + 1;
            if (dut.u_cpu.st1) c_l1st <= c_l1st + 1;
            if (dut.u_cpu.load_use_stall0) c_stall0 <= c_stall0 + 1;
            // (ctrl, mem) 配对在各门控上的损失
            if (dut.u_cpu.ifid_valid && dut.u_cpu.id_is_ctrl && dut.u_cpu.c1_is_mem) begin
                c_cm <= c_cm + 1;
                if (dut.u_cpu.q_cnt < 3'd2) c_cm_q <= c_cm_q + 1;
                if (dut.u_cpu.mem_freeze) c_cm_f <= c_cm_f + 1;
                if (dut.u_cpu.load_use_stall0) c_cm_s <= c_cm_s + 1;
                if (dut.u_cpu.c1_mem_raw || dut.u_cpu.c1_raw_ex_mem) c_cm_r <= c_cm_r + 1;
            end
`else
            if (dut.u_cpu.load_use_stall) c_stall0 <= c_stall0 + 1;
`endif
        end
    end

    assign perf_cycles     = c_cycles;
    assign perf_instret    = c_instret;
    assign perf_blocked    = c_blocked;
    assign perf_dm1        = c_dm1;
    assign perf_dm1ld      = c_dm1ld;
    assign perf_dm1st      = c_dm1st;
    assign perf_l1ld       = c_l1ld;
    assign perf_l1st       = c_l1st;
    assign perf_stall1     = c_stall1;
    assign perf_stall0     = c_stall0;
    assign perf_dual       = c_dual;
    assign perf_swap       = c_swap;
    assign perf_memfreeze  = c_memfreeze;
    assign perf_cm         = c_cm;
    assign perf_cm_q       = c_cm_q;
    assign perf_cm_f       = c_cm_f;
    assign perf_cm_s       = c_cm_s;
    assign perf_cm_r       = c_cm_r;
`endif
endmodule
