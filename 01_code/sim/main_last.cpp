#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>
#include <deque>

// 跑到 magic 或周期上限，打印最后 64 条提交事件，用于定位挂死循环
struct Ev { char t; unsigned pc, rd, data; };

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();

    const unsigned long LIMIT = 20000000UL;
    std::deque<Ev> ring;
    unsigned magic = 0;
    unsigned long c = 0;
    unsigned lpc = 0xffffffffu, lrd = 0xffffffffu, ldata = 0xffffffffu;
    for (c = 0; c < LIMIT; ++c) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        magic = (unsigned)top.magic;
        if (top.dbg_wb_valid && top.dbg_wb_we && top.dbg_wb_rd != 0) {
            unsigned p = (unsigned)top.dbg_wb_pc, r = (unsigned)top.dbg_wb_rd, d = (unsigned)top.dbg_wb_data;
            if (!(p == lpc && r == lrd && d == ldata)) {
                ring.push_back({'W', p, r, d}); lpc = p; lrd = r; ldata = d;
            }
        }
        if (top.dbg_wb1_valid && top.dbg_wb1_rd != 0) {
            unsigned p = (unsigned)top.dbg_wb1_pc, r = (unsigned)top.dbg_wb1_rd, d = (unsigned)top.dbg_wb1_data;
            ring.push_back({'W', p, r, d});
        }
        if (top.dbg_st_valid) ring.push_back({'S', (unsigned)top.dbg_st_addr, 0, (unsigned)top.dbg_st_data});
        while (ring.size() > 64) ring.pop_front();
        if (magic == 0xdeadbeefU) break;
        if (Verilated::gotFinish()) break;
    }
    std::printf("cycles=%lu magic=%08x pc=%08x\n", c, magic, (unsigned)top.pc_debug);
    for (std::deque<Ev>::iterator it = ring.begin(); it != ring.end(); ++it)
        std::printf("%c %08x %02x %08x\n", it->t, it->pc, it->rd, it->data);
    top.final();
    return magic == 0xdeadbeefU ? 0 : 1;
}
