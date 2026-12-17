#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>

// 提交日志（带通道标记）：W0=通道0 写回，W1=通道1 写回，S=store
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();

    const unsigned long LIMIT = 200000000UL;
    unsigned long c = 0;
    unsigned long events = 0;
    unsigned lpc=0xffffffffu, lrd=0, ldata=0, lsa=0xffffffffu, lsd=0;
    unsigned lpc1=0xffffffffu, lrd1=0, ldata1=0;
    unsigned magic = 0;
    for (c = 0; c < LIMIT; ++c) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        magic = (unsigned)top.magic;
        if (top.dbg_wb_valid && top.dbg_wb_we && top.dbg_wb_rd != 0) {
            unsigned p=(unsigned)top.dbg_wb_pc, r=(unsigned)top.dbg_wb_rd, d=(unsigned)top.dbg_wb_data;
            if (!(p==lpc && r==lrd && d==ldata)) { std::printf("W0 %08x %02u %08x\n", p, r, d); lpc=p; lrd=r; ldata=d; ++events; }
        }
        if (top.dbg_wb1_valid && top.dbg_wb1_rd != 0) {
            unsigned p=(unsigned)top.dbg_wb1_pc, r=(unsigned)top.dbg_wb1_rd, d=(unsigned)top.dbg_wb1_data;
            if (!(p==lpc1 && r==lrd1 && d==ldata1)) { std::printf("W1 %08x %02u %08x\n", p, r, d); lpc1=p; lrd1=r; ldata1=d; ++events; }
        }
        if (top.dbg_st_valid) {
            unsigned a=(unsigned)top.dbg_st_addr, d=(unsigned)top.dbg_st_data;
            if (!(a==lsa && d==lsd)) { std::printf("S  %08x %08x\n", a, d); lsa=a; lsd=d; ++events; }
        }
        if (magic == 0xdeadbeefU) break;
        if (events > 200000UL) break;
    }
    std::fprintf(stderr, "cycles=%lu magic=%08x\n", c, magic);
    top.final();
    return 0;
}
