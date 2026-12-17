// 性能剖析 tb（SIM ONLY）
`include "vsrc/soc_top.v"
module tb_top (
    input  wire        clk,
    input  wire        rstn,
    output wire        uart_tx,
    output wire [7:0]  led
`ifdef SIM_VERILATOR
    , output wire [31:0] pc_debug
    , output wire [31:0] magic
    , output wire [31:0] p_cycles
    , output wire [31:0] p_i0
    , output wire [31:0] p_i1
    , output wire [31:0] p_mis
    , output wire [31:0] p_ctrl
    , output wire [31:0] p_ld
    , output wire [31:0] p_st
    , output wire [31:0] p_lw
    , output wire [31:0] p_bb
    , output wire [31:0] p_q0
    , output wire [31:0] p_fetch
    , output wire [31:0] p_freeze
    , output wire [31:0] p_stall0
    , output wire [31:0] p_dual
    , output wire [31:0] p_dm1
    , output wire [31:0] p_soft
    , output wire [31:0] p_softcyc
    , output wire [31:0] p_i32
    , output wire [31:0] p_i64
    , output wire [31:0] p_c32
    , output wire [31:0] p_c64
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
    reg [31:0] cyc, i0, i1, mis, ctrl, ldc, stc, lw, bb, q0, fetchc, frz, st0, dual, dm1, sft, sftcyc, i32, i64, c32, c64;
    reg        iv0, iv1;
    reg [31:0] ip0, ip1;

    always @(posedge clk) begin
        if (!rstn) begin
            cyc <= 0; i0 <= 0; i1 <= 0; mis <= 0; ctrl <= 0; ldc <= 0; stc <= 0;
            lw <= 0; bb <= 0; q0 <= 0; fetchc <= 0; frz <= 0; st0 <= 0; dual <= 0; dm1 <= 0;
            iv0 <= 0; iv1 <= 0; ip0 <= 0; ip1 <= 0; sft <= 0; sftcyc <= 0; i32 <= 0; i64 <= 0; c32 <= 0; c64 <= 0;
        end else begin
            cyc <= cyc + 1;
            if (dut.u_cpu.idex_valid && (!iv0 || dut.u_cpu.idex_pc != ip0)) begin i0 <= i0 + 1; if (dut.u_cpu.idex_pc >= 32'h00002a68 && dut.u_cpu.idex_pc < 32'h00003660) sft <= sft + 1; if (dut.u_cpu.idex_pc >= 32'h000034fc && dut.u_cpu.idex_pc < 32'h00003660) i32 <= i32 + 1; if (dut.u_cpu.idex_pc >= 32'h00002a68 && dut.u_cpu.idex_pc < 32'h000034fc) i64 <= i64 + 1; case (dut.u_cpu.idex_pc) 32'h000034fc,32'h000035ac,32'h000035b4,32'h000035fc,32'h00003630: c32 <= c32 + 1; 32'h00003520,32'h00002a68,32'h0000302c: c64 <= c64 + 1; endcase end;
            if (dut.u_cpu.idex1_valid && (!iv1 || dut.u_cpu.idex1_pc != ip1)) begin i1 <= i1 + 1; if (dut.u_cpu.idex1_pc >= 32'h00002a68 && dut.u_cpu.idex1_pc < 32'h00003660) sft <= sft + 1; if (dut.u_cpu.idex1_pc >= 32'h000034fc && dut.u_cpu.idex1_pc < 32'h00003660) i32 <= i32 + 1; if (dut.u_cpu.idex1_pc >= 32'h00002a68 && dut.u_cpu.idex1_pc < 32'h000034fc) i64 <= i64 + 1; case (dut.u_cpu.idex1_pc) 32'h000034fc,32'h000035ac,32'h000035b4,32'h000035fc,32'h00003630: c32 <= c32 + 1; 32'h00003520,32'h00002a68,32'h0000302c: c64 <= c64 + 1; endcase end;
            iv0 <= dut.u_cpu.idex_valid; ip0 <= dut.u_cpu.idex_pc;
            iv1 <= dut.u_cpu.idex1_valid; ip1 <= dut.u_cpu.idex1_pc;
            if (dut.u_cpu.redirect) mis <= mis + 1;
            if (dut.u_cpu.idex_valid && dut.u_cpu.ex_control) ctrl <= ctrl + 1;
            if (dut.u_cpu.ld0 || dut.u_cpu.ld1) ldc <= ldc + 1;
            if (dut.u_cpu.st0 || dut.u_cpu.st1) stc <= stc + 1;
            if (dut.u_cpu.load_wait) lw <= lw + 1;
            if (dut.u_cpu.bus_busy) bb <= bb + 1;
            if (dut.u_cpu.q_cnt == 4'd0) q0 <= q0 + 1;
            if (dut.u_cpu.ibus_req_valid) fetchc <= fetchc + 1;
            if (dut.u_cpu.mem_freeze) frz <= frz + 1;
            if (dut.u_cpu.idex_valid && dut.u_cpu.idex_pc >= 32'h00002a68 && dut.u_cpu.idex_pc < 32'h00003660) sftcyc <= sftcyc + 1;
            if (dut.u_cpu.load_use_stall0) st0 <= st0 + 1;
            if (dut.u_cpu.dual_ok) dual <= dual + 1;
            if (dut.u_cpu.dual_mem1_ok) dm1 <= dm1 + 1;
        end
    end

    assign p_cycles = cyc;  assign p_i0 = i0; assign p_i1 = i1;
    assign p_mis = mis;     assign p_ctrl = ctrl;
    assign p_ld = ldc;      assign p_st = stc; assign p_lw = lw; assign p_bb = bb;
    assign p_q0 = q0;       assign p_fetch = fetchc; assign p_freeze = frz;
    assign p_stall0 = st0;  assign p_dual = dual;    assign p_dm1 = dm1;
    assign p_soft = sft;   assign p_softcyc = sftcyc;
    assign p_i32 = i32; assign p_i64 = i64; assign p_c32 = c32; assign p_c64 = c64;
`endif
endmodule
