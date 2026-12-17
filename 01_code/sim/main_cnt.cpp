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

    const uint32_t max_cycles = 300000000U;
    uint32_t cycle = 0, magic = 0, drain = 0;
    while (cycle < max_cycles) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        ++cycle;
        magic = (uint32_t)top.magic;
        if (magic == 0xdeadbeefU) { if (++drain >= 3000U) break; }
    }

    std::printf("cycles=%u instret=%u\n", (unsigned)top.perf_cycles, (unsigned)top.perf_instret);
    std::printf("blocked=%u  dual=%u swap=%u  dm1=%u (ld=%u st=%u)\n",
                (unsigned)top.perf_blocked, (unsigned)top.perf_dual, (unsigned)top.perf_swap,
                (unsigned)top.perf_dm1, (unsigned)top.perf_dm1ld, (unsigned)top.perf_dm1st);
    std::printf("l1ld_cycles=%u l1st_cycles=%u  stall0=%u stall1=%u memfreeze=%u\n",
                (unsigned)top.perf_l1ld, (unsigned)top.perf_l1st,
                (unsigned)top.perf_stall0, (unsigned)top.perf_stall1,
                (unsigned)top.perf_memfreeze);
    std::printf("ctrl_mem_cycles=%u  blocked_by: qcnt=%u memfreeze=%u stall=%u raw=%u\n",
                (unsigned)top.perf_cm, (unsigned)top.perf_cm_q,
                (unsigned)top.perf_cm_f, (unsigned)top.perf_cm_s,
                (unsigned)top.perf_cm_r);
    std::printf("magic=0x%08x\n", magic);
    top.final();
    return magic == 0xdeadbeefU ? 0 : 1;
}
