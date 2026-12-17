#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();
    uint32_t magic = 0, cycle = 0, drain = 0;
    while (cycle < 300000000U) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        ++cycle; magic = (uint32_t)top.magic;
        if (magic == 0xdeadbeefU) { if (++drain >= 3000U) break; }
    }
    double c = (double)(uint32_t)top.p_cycles;
    auto pct = [c](uint32_t v) { return 100.0 * v / c; };
    std::printf("cycles=%u total_instr=%u (i0=%u i1=%u) ipc=%.3f\n",
                (uint32_t)top.p_cycles, (uint32_t)(top.p_i0 + top.p_i1),
                (uint32_t)top.p_i0, (uint32_t)top.p_i1,
                (double)(top.p_i0 + top.p_i1) / c);
    std::printf("mispredict=%u (ctrl=%u, rate=%.1f%%)  dual=%u dm1=%u\n",
                (uint32_t)top.p_mis, (uint32_t)top.p_ctrl,
                100.0 * top.p_mis / (top.p_ctrl ? top.p_ctrl : 1),
                (uint32_t)top.p_dual, (uint32_t)top.p_dm1);
    std::printf("cycles: ld0/1=%u(%.1f%%) st0/1=%u(%.1f%%) load_wait=%u(%.1f%%) bus_busy=%u(%.1f%%)\n",
                (uint32_t)top.p_ld, pct(top.p_ld), (uint32_t)top.p_st, pct(top.p_st),
                (uint32_t)top.p_lw, pct(top.p_lw), (uint32_t)top.p_bb, pct(top.p_bb));
    std::printf("cycles: mem_freeze=%u(%.1f%%) q_empty=%u(%.1f%%) fetch_active=%u(%.1f%%) stall0=%u(%.1f%%)\n",
                (uint32_t)top.p_freeze, pct(top.p_freeze),
                (uint32_t)top.p_q0, pct(top.p_q0),
                (uint32_t)top.p_fetch, pct(top.p_fetch),
                (uint32_t)top.p_stall0, pct(top.p_stall0));
    std::printf("magic=0x%08x\n", magic);
    std::printf("soft_muldiv: instr=%u (%.2f%% of %u), cycles=%u (%.2f%%)\n",
                (uint32_t)top.p_soft, 100.0 * top.p_soft / (top.p_i0 + top.p_i1),
                (uint32_t)(top.p_i0 + top.p_i1),
                (uint32_t)top.p_softcyc, pct(top.p_softcyc));
    std::printf("soft32: instr=%u calls=%u (%.1f instr/call)  soft64: instr=%u calls=%u (%.1f instr/call)\n",
                (uint32_t)top.p_i32, (uint32_t)top.p_c32, (double)top.p_i32 / (top.p_c32 ? top.p_c32 : 1),
                (uint32_t)top.p_i64, (uint32_t)top.p_c64, (double)top.p_i64 / (top.p_c64 ? top.p_c64 : 1));
    top.final();
    return magic == 0xdeadbeefU ? 0 : 1;
}
