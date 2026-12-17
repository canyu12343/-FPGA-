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
    for (unsigned long c = 1; c <= 40000000UL; ++c) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        magic = (unsigned)top.magic;
        if ((c % 2000000UL) == 0)
            std::fprintf(stderr, "c=%lu pc=%08x ins=%u redir=%u ldstall=%u memstall=%u fetch=%u de=%u d=%u load=%u magic=%08x\n",
                c, (unsigned)top.pc_debug, (unsigned)top.p_ins, (unsigned)top.p_redir,
                (unsigned)top.p_ldstall, (unsigned)top.p_memstall, (unsigned)top.p_fetch, (unsigned)top.p_de, (unsigned)top.p_d, (unsigned)top.p_load, magic);
        if (magic == 0xdeadbeefU) { std::fprintf(stderr, "DONE c=%lu ins=%u redir=%u ldstall=%u memstall=%u\n",
                c, (unsigned)top.p_ins, (unsigned)top.p_redir, (unsigned)top.p_ldstall, (unsigned)top.p_memstall); break; }
    }
    top.final();
    return 0;
}
