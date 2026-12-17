// trap/CSR event counters exposed as ports (reliable, no $display)
`include "vsrc/soc_top.v"
module tb_top (
    input  wire        clk,
    input  wire        rstn,
    output wire        uart_tx,
    output wire [7:0]  led
`ifdef SIM_VERILATOR
    , output wire [31:0] pc_debug
    , output wire [31:0] magic
    , output wire [31:0] p_trap
    , output wire [31:0] p_mret
    , output wire [31:0] p_csrw
    , output wire [31:0] p_ecall
    , output wire [31:0] p_ebreak
    , output wire [31:0] p_illegal
    , output wire [31:0] p_lastmepc
    , output wire [31:0] p_lastcause
    , output wire [31:0] p_firstmepc
    , output wire [31:0] p_firstcause
    , output wire [31:0] p_firstpc
    , output wire [31:0] p_mcread
    , output wire [31:0] p_mcread2
    , output wire [31:0] p_ncsrr
    , output wire [31:0] p_epcread
    , output wire [31:0] p_epcwdata
    , output wire [31:0] p_nepcw
    , output wire [31:0] p_mrettgt
    , output wire [31:0] p_mrete1pc
    , output wire [31:0] p_irqc
    , output wire [31:0] p_timerq
    , output wire [31:0] p_mst
    , output wire [31:0] p_mie
    , output wire [31:0] p_mtimecmp
    , output wire [31:0] p_mtime
    , output wire [31:0] p_lastpc_hist
    , output wire [31:0] p_trap2pc
    , output wire [31:0] p_mtimecmph
    , output wire [31:0] p_tirqw
    , output wire [31:0] p_mstw
    , output wire [31:0] p_mstd
    , output wire [31:0] p_mieor
    , output wire [31:0] p_cputirq
    , output wire [31:0] p_e1v
    , output wire [31:0] p_fmstd
    , output wire [31:0] p_fmstop
    , output wire [31:0] p_irqwin
    , output wire [31:0] p_mstbit3
    , output wire [31:0] p_irqwin2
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
    reg [31:0] trapc, mretc, csrwc, ecallc, ebreakc, illegalc, lastmepc, lastcause, firstmepc, firstcause, firstpc;
    reg [31:0] mcread, mcread2, ncsrr, epcread, epcwdata, nepccw, mrettgt, mrete1pc;
    reg [31:0] irqc, timerq, mst, mie, t2pc;
    reg [31:0] mstw, mstd, mieor, fmstd, fmstop, irqwin, mstbit3, irqwin2;
    reg [31:0] hist0, hist1, hist2, hist3;
    always @(posedge clk) begin
        if (!rstn) begin
            trapc<=0; mretc<=0; csrwc<=0; ecallc<=0; ebreakc<=0; illegalc<=0;
            lastmepc<=0; lastcause<=0; firstmepc<=0; firstcause<=0; firstpc<=0; mcread<=0; mcread2<=0; ncsrr<=0; epcread<=0; epcwdata<=0; nepccw<=0; mrettgt<=0; mrete1pc<=0;
            irqc<=0; timerq<=0; mst<=0; mie<=0; t2pc<=0; hist0<=0; hist1<=0; hist2<=0; hist3<=0; mstw<=0; mstd<=0; mieor<=0; fmstd<=0; fmstop<=0; irqwin<=0; mstbit3<=0; irqwin2<=0;
        end else begin
            hist0<=hist1; hist1<=hist2; hist2<=hist3; hist3<=dut.u_cpu.pc;
            if (dut.u_cpu.trap) begin trapc<=trapc+1; if (trapc==1) t2pc<=dut.u_cpu.pc; lastmepc<=dut.u_cpu.e1_pc; lastcause<=dut.u_cpu.trap_cause;
                if (trapc==0) begin firstmepc<=dut.u_cpu.e1_pc; firstcause<=dut.u_cpu.trap_cause; firstpc<=dut.u_cpu.pc; end
            end
            if (dut.u_cpu.do_mret) begin mretc<=mretc+1; mrettgt<=dut.u_cpu.mret_target_r; mrete1pc<=dut.u_cpu.e1_pc; end
            if (dut.u_cpu.irq_taken) irqc<=irqc+1;
            if (dut.timer_irq) timerq<=timerq+1;
            mst<=dut.u_cpu.csr_mstatus; mie<=dut.u_cpu.csr_mie; mieor<=mieor | dut.u_cpu.csr_mstatus;
            if (dut.u_cpu.csr_wen && dut.u_cpu.e1_csr_addr==12'h300) begin mstw<=mstw+1; mstd<=dut.u_cpu.csr_wdata; if (mstw==0) begin fmstd<=dut.u_cpu.csr_wdata; fmstop<=dut.u_cpu.e1_csr_op; end end
            if (dut.u_cpu.e1_valid && dut.u_cpu.timer_irq && dut.u_cpu.csr_mie[7]) irqwin<=irqwin+1;
            if (dut.u_cpu.csr_mstatus[3]) mstbit3<=mstbit3+1;
            if (dut.u_cpu.e1_valid && dut.u_cpu.timer_irq && dut.u_cpu.csr_mie[7] && dut.u_cpu.csr_mstatus[3]) irqwin2<=irqwin2+1;
            if (dut.u_cpu.csr_wen) csrwc<=csrwc+1;
            if (dut.u_cpu.e1_valid && dut.u_cpu.e1_is_csr && dut.u_cpu.e1_csr_addr==12'h341) epcread<=dut.u_cpu.csr_rdata;
            if (dut.u_cpu.csr_wen && dut.u_cpu.e1_csr_addr==12'h341) begin nepccw<=nepccw+1; epcwdata<=dut.u_cpu.csr_wdata; end
            if (dut.u_cpu.e1_valid && dut.u_cpu.e1_is_csr && dut.u_cpu.e1_csr_addr==12'h342) begin
                ncsrr<=ncsrr+1; mcread<=dut.u_cpu.csr_rdata; mcread2<=mcread;
            end
            if (dut.u_cpu.e1_valid && dut.u_cpu.e1_is_ecall) ecallc<=ecallc+1;
            if (dut.u_cpu.e1_valid && dut.u_cpu.e1_is_ebreak) ebreakc<=ebreakc+1;
            if (dut.u_cpu.e1_valid && dut.u_cpu.e1_illegal) illegalc<=illegalc+1;
        end
    end
    assign p_trap=trapc; assign p_mret=mretc; assign p_csrw=csrwc;
    assign p_ecall=ecallc; assign p_ebreak=ebreakc; assign p_illegal=illegalc;
    assign p_lastmepc=lastmepc; assign p_lastcause=lastcause;
    assign p_firstmepc=firstmepc; assign p_firstcause=firstcause; assign p_firstpc=firstpc;
    assign p_mcread=mcread; assign p_mcread2=mcread2; assign p_ncsrr=ncsrr;
    assign p_epcread=epcread; assign p_epcwdata=epcwdata; assign p_nepcw=nepccw;
    assign p_mrettgt=mrettgt; assign p_mrete1pc=mrete1pc;
    assign p_irqc=irqc; assign p_timerq=timerq; assign p_mst=mst; assign p_mie=mie;
    assign p_mtimecmp=dut.mtimecmp[31:0]; assign p_mtime=dut.mtime[31:0];
    assign p_mtimecmph=dut.mtimecmp[63:32];
    assign p_mstw=mstw; assign p_mstd=mstd; assign p_mieor=mieor;
    assign p_cputirq={31'b0, dut.u_cpu.timer_irq};
    assign p_fmstd=fmstd; assign p_fmstop=fmstop; assign p_irqwin=irqwin;
    assign p_mstbit3=mstbit3; assign p_irqwin2=irqwin2;
    assign p_e1v={31'b0, dut.u_cpu.e1_valid};
    assign p_tirqw={31'b0,dut.timer_irq};
    assign p_lastpc_hist=hist0; assign p_trap2pc=t2pc;
`endif
endmodule
