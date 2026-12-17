#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();
    unsigned magic = 0;
    for (unsigned long c = 1; c <= 12000000UL; ++c) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        magic = (unsigned)top.magic;
        if ((c % 2000000UL) == 0)
            std::fprintf(stderr, "c=%lu fetch=%u hit=%u pred=%u ctrl=%u redir=%u rbr=%u rjl=%u rjr=%u ret=%u pop=%u pc=%08x magic=%08x\n",
                c, (unsigned)top.p_fetch, (unsigned)top.p_hit, (unsigned)top.p_pred,
                (unsigned)top.p_ctrl, (unsigned)top.p_redir, (unsigned)top.p_rbr,
                (unsigned)top.p_rjl, (unsigned)top.p_rjr, (unsigned)top.p_ret, (unsigned)top.p_pop,
                (unsigned)top.pc_debug, magic);
        if (magic == 0xdeadbeefU) { std::fprintf(stderr, "DONE c=%lu\n", c); break; }
    }
    top.final();
    return 0;
}
