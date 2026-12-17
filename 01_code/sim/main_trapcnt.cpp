#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();
    for (unsigned long c = 1; c <= 200000UL; ++c) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
    }
    std::printf("trap=%u mret=%u csrw=%u ecall=%u ebreak=%u illegal=%u lastmepc=%08x lastcause=%08x pc=%08x magic=%08x firstmepc=%08x firstcause=%08x firstpc=%08x mcread=%08x prev=%08x ncsrr=%u epcread=%08x epcwdata=%08x nepccw=%u mrettgt=%08x mrete1pc=%08x irq=%u tim=%u mstatus=%08x mie=%08x mtimecmp=%08x mtime=%08x trap2pc=%08x cmph=%08x tirqw=%u mstw=%u mstd=%08x mstor=%08x cputirq=%u e1v=%u fmstd=%08x fmstop=%u irqwin=%u mstbit3=%u irqwin2=%u\n",
        (unsigned)top.p_trap, (unsigned)top.p_mret, (unsigned)top.p_csrw,
        (unsigned)top.p_ecall, (unsigned)top.p_ebreak, (unsigned)top.p_illegal,
        (unsigned)top.p_lastmepc, (unsigned)top.p_lastcause,
        (unsigned)top.pc_debug, (unsigned)top.magic, (unsigned)top.p_firstmepc, (unsigned)top.p_firstcause, (unsigned)top.p_firstpc, (unsigned)top.p_mcread, (unsigned)top.p_mcread2, (unsigned)top.p_ncsrr, (unsigned)top.p_epcread, (unsigned)top.p_epcwdata, (unsigned)top.p_nepcw, (unsigned)top.p_mrettgt, (unsigned)top.p_mrete1pc, (unsigned)top.p_irqc, (unsigned)top.p_timerq, (unsigned)top.p_mst, (unsigned)top.p_mie, (unsigned)top.p_mtimecmp, (unsigned)top.p_mtime, (unsigned)top.p_trap2pc, (unsigned)top.p_mtimecmph, (unsigned)top.p_tirqw, (unsigned)top.p_mstw, (unsigned)top.p_mstd, (unsigned)top.p_mieor, (unsigned)top.p_cputirq, (unsigned)top.p_e1v, (unsigned)top.p_fmstd, (unsigned)top.p_fmstop, (unsigned)top.p_irqwin, (unsigned)top.p_mstbit3, (unsigned)top.p_irqwin2);
    top.final();
    return 0;
}
