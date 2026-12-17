#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>

// 进度探针：每 2M 周期打印一次 PC/magic
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();
    unsigned magic = 0;
    for (unsigned long c = 1; c <= 100000000UL; ++c) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        magic = (unsigned)top.magic;
        if ((c % 2000000UL) == 0)
            std::fprintf(stderr, "c=%lu pc=%08x magic=%08x\n", c, (unsigned)top.pc_debug, magic);
        if (magic == 0xdeadbeefU) { std::fprintf(stderr, "DONE c=%lu\n", c); break; }
    }
    top.final();
    return 0;
}
