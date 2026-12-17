// 璋冭�?鍥炲綊鐢?testbench锛氬懆鏈?鍙戝�?閲嶅畾鍚?鍋滈】璁℃暟 + dmem 缁撴�?dump + 鍙€夊彂灏?trace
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
    , output wire [31:0] p_iss
    , output wire [31:0] p_redir
    , output wire [31:0] p_memstall
    , output wire [31:0] p_ldstall
    , output wire [31:0] p_dual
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
    reg [31:0] cyc, iss, redir, memstall, ldstall, dualc;
    always @(posedge clk) begin
        if (!rstn) begin
            cyc<=0; iss<=0; redir<=0; memstall<=0; ldstall<=0; dualc<=0;
        end else begin
            cyc <= cyc + 1;
`ifdef DUAL
            iss <= iss + (dut.u_cpu.do_pop ? 32'd1 : 32'd0) + (dut.u_cpu.dual_ok ? 32'd1 : 32'd0);
            if (dut.u_cpu.dual_ok) dualc <= dualc + 1;
`else
            iss <= iss + (dut.u_cpu.do_pop ? 32'd1 : 32'd0);
`endif
            if (dut.u_cpu.redirect)  redir <= redir + 1;
            if (dut.u_cpu.mem_stall) memstall <= memstall + 1;
            if (dut.u_cpu.ld_stall)  ldstall <= ldstall + 1;
        end
    end
    assign p_cyc = cyc; assign p_iss = iss; assign p_redir = redir;
    assign p_memstall = memstall; assign p_ldstall = ldstall; assign p_dual = dualc;

    // ---- 鍙€夛細鍙戝皠 trace锛堢▼搴忓簭锛屽惈閿欒璺緞鎸囦护�?---
    integer tfd, tmax, tcnt;
    reg tr_on;
    initial begin
        tr_on = 0; tcnt = 0; tmax = 0; tfd = 0;
        if ($test$plusargs("trace")) begin
            tr_on = 1;
            if (!$value$plusargs("tmax=%d", tmax)) tmax = 200000;
            tfd = $fopen("trace.txt", "w");
        end
    end
    always @(posedge clk) begin
        if (tr_on && rstn && tcnt < tmax) begin
            if (dut.u_cpu.do_pop) begin
                $fdisplay(tfd, "%08x %08x", dut.u_cpu.d_pc, dut.u_cpu.d_inst);
                tcnt = tcnt + 1;
            end
`ifdef DUAL
            if (dut.u_cpu.dual_ok && tcnt < tmax) begin
                $fdisplay(tfd, "%08x %08x", dut.u_cpu.c1_pc_dbg, dut.u_cpu.c1_inst);
                tcnt = tcnt + 1;
            end
`endif
            if (dut.magic == 32'hdeadbeef) tr_on <= 0;
        end
    end

    // ---- 瀹屾垚鏃?dump dmem[0..31]锛涙垨鐢?+dumpat=N 鍦ㄦ寚瀹氬懆鏈?dump ----
    integer k, dumpat;
    reg dumped;
    initial begin dumped = 0; dumpat = -1; end
    always @(posedge clk) begin
        if (!$value$plusargs("dumpat=%d", dumpat)) dumpat = -1;
        if (!dumped && (dut.magic == 32'hdeadbeef || (dumpat >= 0 && cyc == dumpat))) begin
            dumped <= 1;
            for (k=0;k<32;k=k+1) $display("MEM %0d %08x", k, dut.dmem[k]);
        end
    end
    // ---- 瀹氬悜鎺㈤拡锛氬綋鏌愭潯鎸囦护杩涘叆 E2 闃舵鏃舵墦鍗版搷浣滄暟/鍓嶉€掔姸鎬?----
    integer dbg_on;
    initial dbg_on = 0;
    always @(posedge clk) if ($test$plusargs("dbg")) dbg_on <= 1;
    always @(posedge clk) begin
        if (dbg_on && rstn && dut.u_cpu.e1_valid && dut.u_cpu.e1_pc == 32'h000000c0)
            $display("PROBE t=%0d pc=%08x inst=%08x a=%08x b=%08x x28=%08x x29=%08x e1rd=%0d e1v=%b c1xv=%b c1xrd=%0d c1res=%08x c1wv=%b c1wrd=%0d",
                     cyc, dut.u_cpu.e1_pc, dut.u_cpu.e1_inst, dut.u_cpu.e1_a, dut.u_cpu.e1_b,
                     dut.u_cpu.regs[28], dut.u_cpu.regs[29],
                     dut.u_cpu.e1_rd, dut.u_cpu.e1_valid,
`ifdef DUAL
                     dut.u_cpu.c1x_valid, dut.u_cpu.c1x_rd, dut.u_cpu.c1_result,
                     dut.u_cpu.c1w_valid, dut.u_cpu.c1w_rd
`else
                     1'b0, 5'd0, 32'd0, 1'b0, 5'd0
`endif
                     );
    end

    // ---- 取指正确性自检：进�?D 段的指令必须等于 imem[pc]（pc>=0x8000 时为 NOP�?----
    integer ferr;
    initial ferr = 0;
    always @(posedge clk) begin
        if (rstn && !ferr && cyc > 32 && dut.u_cpu.do_pop) begin
            if (dut.u_cpu.d_pc >= 32'h0000_8000) begin
                if (dut.u_cpu.d_inst !== 32'h00000013) begin
                    ferr = 1;
                    $display("FETCH_ERR cyc=%0d pc=%08x got=%08x exp=NOP", cyc, dut.u_cpu.d_pc, dut.u_cpu.d_inst);
                end
            end else if (dut.u_cpu.d_inst !== dut.imem[dut.u_cpu.d_pc[14:2]]) begin
                ferr = 1;
                $display("FETCH_ERR cyc=%0d pc=%08x got=%08x exp=%08x",
                         cyc, dut.u_cpu.d_pc, dut.u_cpu.d_inst, dut.imem[dut.u_cpu.d_pc[14:2]]);
            end
        end
    end

    // ---- 瀹氬悜鎺㈤拡 2锛氭寜鍛ㄦ湡绐楀�?dump 闃熷�?鍙戝皠鐘舵€?----
    integer dfrom, dto;
    initial begin dfrom = -1; dto = -1; end
    always @(posedge clk) begin
        if ($test$plusargs("dbgwin")) begin
            if (dfrom < 0) begin
                if (!$value$plusargs("df=%d", dfrom)) dfrom = 0;
                if (!$value$plusargs("dt=%d", dto)) dto = dfrom + 60;
            end
            if (rstn && cyc >= dfrom && cyc <= dto) begin
                $display("W t=%0d pc=%08x | qh=%0d qt=%0d qc=%0d pop=%b dual=%b | dv=%b dpc=%08x dinst=%08x | re=%b g2=%b rv=%b | clr=%b dsh=%b fh=%b",
                    cyc, dut.u_cpu.pc, dut.u_cpu.q_head, dut.u_cpu.q_tail, dut.u_cpu.q_cnt,
                    dut.u_cpu.do_pop,
`ifdef DUAL
                    dut.u_cpu.dual_ok,
`else
                    1'b0,
`endif
                    dut.u_cpu.d_valid, dut.u_cpu.d_pc, dut.u_cpu.d_inst,
                    dut.u_cpu.rsp_expect,
`ifdef DUAL
                    dut.u_cpu.req_grp2,
`else
                    1'b0,
`endif
                    dut.u_cpu.ibus_req_valid, dut.u_cpu.flush_reg,
                    dut.u_cpu.ld_stall, dut.u_cpu.front_hold);
            end
        end
    end

    // ---- 鎺㈤�?3锛歵rap / mret 搴忓�?----
    integer tm_on;
    initial tm_on = 0;
    always @(posedge clk) if ($test$plusargs("tm")) tm_on <= 1;
    always @(posedge clk) begin
        if (tm_on && rstn && (dut.u_cpu.trap || dut.u_cpu.do_mret || dut.u_cpu.trap_r || dut.u_cpu.mret_r))
            $display("TM t=%0d e1pc=%08x trap=%b mret=%b trap_r=%b mret_r=%b mepc=%08x mcause=%08x mtvec=%08x mstatus=%08x mwv=%b",
                     cyc, dut.u_cpu.e1_pc, dut.u_cpu.trap, dut.u_cpu.do_mret,
                     dut.u_cpu.trap_r, dut.u_cpu.mret_r,
                     dut.u_cpu.csr_mepc, dut.u_cpu.csr_mcause, dut.u_cpu.csr_mtvec,
                     dut.u_cpu.csr_mstatus, dut.u_cpu.mw_valid);
    end

    // ---- 鎺㈤�?4锛氶噸瀹氬悜鍘熷洜鍒嗙被锛堟柟鍚戦�?vs 鐩爣閿欙級+ 鎺у埗鎸囦护缁熻 ----
    reg [31:0] r_dir, r_tgt, r_ctl, r_br;
    always @(posedge clk) begin
        if (!rstn) begin r_dir<=0; r_tgt<=0; r_ctl<=0; r_br<=0; end
        else begin
            if (dut.u_cpu.e1_valid && dut.u_cpu.ex_control) begin
                r_ctl <= r_ctl + 1;
                if (dut.u_cpu.ex_is_branch) r_br <= r_br + 1;
            end
            if (dut.u_cpu.redirect) begin
                if (dut.u_cpu.e1_pred_taken != dut.u_cpu.ex_actual_taken) r_dir <= r_dir + 1;
                else r_tgt <= r_tgt + 1;
            end
        end
    end
    always @(posedge clk) begin
        if (dut.magic == 32'hdeadbeef)
            $display("RDIR dir_wrong=%0d tgt_wrong=%0d ctrl=%0d branch=%0d", r_dir, r_tgt, r_ctl, r_br);
    end

`endif
endmodule
