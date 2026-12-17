#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>

// 提交日志（通道标记 + 按 valid 跳变去重），用于严格锁步对比
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();

    const unsigned long LIMIT = 200000000UL;
    unsigned long c = 0, events = 0;
    bool pv0 = false, pv1 = false, pst = false;
    unsigned p0pc=0, p0rd=0, p0d=0, p1pc=0, p1rd=0, p1d=0, psa=0, psd=0;
    bool p0we=false, p1we=false;
    unsigned magic = 0;
    for (c = 0; c < LIMIT; ++c) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        magic = (unsigned)top.magic;

        bool v0 = top.dbg_wb_valid;
        unsigned pc0 = (unsigned)top.dbg_wb_pc, rd0 = (unsigned)top.dbg_wb_rd, d0 = (unsigned)top.dbg_wb_data;
        bool we0 = top.dbg_wb_we;
        if (v0 && (!pv0 || pc0 != p0pc || rd0 != p0rd || d0 != p0d || we0 != p0we)) {
            if (we0 && rd0 != 0) { std::printf("W0 %08x %02u %08x\n", pc0, rd0, d0); ++events; }
        }
        pv0 = v0; p0pc = pc0; p0rd = rd0; p0d = d0; p0we = we0;

        bool v1 = top.dbg_wb1_valid;
        unsigned pc1 = (unsigned)top.dbg_wb1_pc, rd1 = (unsigned)top.dbg_wb1_rd, d1 = (unsigned)top.dbg_wb1_data;
        if (v1 && (!pv1 || pc1 != p1pc || rd1 != p1rd || d1 != p1d)) {
            if (rd1 != 0) { std::printf("W1 %08x %02u %08x\n", pc1, rd1, d1); ++events; }
        }
        pv1 = v1; p1pc = pc1; p1rd = rd1; p1d = d1;

        bool st = top.dbg_st_valid;
        unsigned sa = (unsigned)top.dbg_st_addr, sd = (unsigned)top.dbg_st_data;
        if (st && (!pst || sa != psa || sd != psd)) { std::printf("S  %08x %08x\n", sa, sd); ++events; }
        pst = st; psa = sa; psd = sd;

        if (magic == 0xdeadbeefU) break;
        if (events > 400000UL) break;
    }
    std::fprintf(stderr, "cycles=%lu magic=%08x events=%lu\n", c, magic, events);
    top.final();
    return 0;
}
