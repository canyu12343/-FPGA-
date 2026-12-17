#include "Vtb_top.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top top;
    top.clk = 0; top.rstn = 0; top.eval();
    for (int i = 0; i < 4; ++i) { top.clk = 0; top.eval(); top.clk = 1; top.eval(); }
    top.clk = 0; top.rstn = 1; top.eval();
    uint32_t magic = 0, cycle = 0, drain = 0;
    unsigned long MAXC = 60000000UL;
    for (int i = 1; i < argc; ++i) {
        if (std::strncmp(argv[i], "+maxc=", 6) == 0) MAXC = strtoul(argv[i] + 6, nullptr, 0);
    }
    while (cycle < MAXC) {
        top.clk = 0; top.eval();
        top.clk = 1; top.eval();
        ++cycle; magic = (uint32_t)top.magic;
        if (magic == 0xdeadbeefU) { if (++drain >= 50U) break; }
    }
    uint32_t iss = (uint32_t)top.p_iss;
    double ipc = iss ? (double)iss / (double)cycle : 0.0;
    std::printf("RESULT magic=%08x cyc=%u iss=%u ipc=%.3f redir=%u memstall=%u(%0.1f%%) ldstall=%u dual=%u\n",
                magic, (uint32_t)top.p_cyc, iss, ipc,
                (uint32_t)top.p_redir, (uint32_t)top.p_memstall,
                cycle ? 100.0 * top.p_memstall / cycle : 0.0,
                (uint32_t)top.p_ldstall, (uint32_t)top.p_dual);
    top.final();
    return magic == 0xdeadbeefU ? 0 : 1;
}
