#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>

// 退休 PC 轨迹：memwb/memwb1 有效且 PC 变化时记一条
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();

    unsigned p0 = 0xffffffffu, p1 = 0xffffffffu;
    unsigned magic = 0;
    for (unsigned long c = 0; c < 200000UL; ++c) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        magic = (unsigned)top.magic;
        if (top.dbg_wb_valid) {
            unsigned pc = (unsigned)top.dbg_wb_pc;
            if (pc != p0) { std::printf("P0 %08x\n", pc); p0 = pc; }
        } else {
            p0 = 0xffffffffu;
        }
        if (top.dbg_wb1_valid) {
            unsigned pc = (unsigned)top.dbg_wb1_pc;
            if (pc != p1) { std::printf("P1 %08x\n", pc); p1 = pc; }
        } else {
            p1 = 0xffffffffu;
        }
        if (magic == 0xdeadbeefU) break;
    }
    std::fprintf(stderr, "magic=%08x\n", magic);
    top.final();
    return magic == 0xdeadbeefU ? 0 : 1;
}
