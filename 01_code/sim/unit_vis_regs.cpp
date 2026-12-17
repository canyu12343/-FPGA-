//=============================================================================
// unit_vis_regs.cpp -- unit test for vis_regs (both ports, no CPU)
//-----------------------------------------------------------------------------
//  Drives the CPU register port directly and checks every register, the START /
//  SOFT_RESET pulses, the sticky status flags and the read-only protection.
//  The pipeline side is driven from C++ (that is the point: the SoC level test
//  can only exercise the CPU side, because no pipeline is instantiated yet).
//
//  build/run: bash sim/build_vis_unit.sh
//=============================================================================
#include "Vvis_regs.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>

static Vvis_regs *d;
static int fails = 0;
static int checks = 0;

static void tick() {
    d->clk = 0; d->eval();
    d->clk = 1; d->eval();
}

static void reset() {
    d->rst = 1;
    tick(); tick();
    d->rst = 0;
    tick();
}

static void cpu_write(uint32_t idx, uint32_t v) {
    d->req_valid = 1; d->req_we = 1; d->req_addr = idx; d->req_wdata = v;
    tick();
    d->req_valid = 0; d->req_we = 0; d->req_wdata = 0;
    tick();
}

/* stop right after the request posedge so that one cycle pulses stay visible */
static void cpu_write_pulse(uint32_t idx, uint32_t v) {
    d->req_valid = 1; d->req_we = 1; d->req_addr = idx; d->req_wdata = v;
    tick();
    d->req_valid = 0; d->req_we = 0; d->req_wdata = 0;
}

static uint32_t cpu_read(uint32_t idx) {
    d->req_valid = 1; d->req_we = 0; d->req_addr = idx; d->req_wdata = 0;
    tick();
    d->req_valid = 0;
    uint32_t v = d->rsp_rdata;
    tick();
    return v;
}

static void check(const char *what, uint32_t got, uint32_t exp) {
    checks++;
    if (got != exp) {
        fails++;
        std::printf("FAIL %-32s got=0x%08x exp=0x%08x\n", what, got, exp);
    }
}

/* word indices, see vis_regs.v */
enum {
    W_ID = 0, W_CTRL = 1, W_DRANGE = 2, W_WIN = 3, W_THRESH = 4,
    W_ROIX0 = 5, W_ROIY0 = 6, W_ROIX1 = 7, W_ROIY1 = 8,
    W_IMGW = 9, W_IMGH = 10, W_SCR0 = 11, W_SCR1 = 12,
    W_STAT = 16, W_FRAME = 17, W_DISP0 = 18, W_DEPTH0 = 19,
    W_INVAL = 20, W_PIX = 21, W_LINE = 22, W_START = 23
};

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    d = new Vvis_regs;

    d->clk = 0; d->rst = 0; d->req_valid = 0; d->req_we = 0;
    d->req_addr = 0; d->req_wdata = 0;
    d->st_present = 0; d->st_busy = 0; d->st_done = 0; d->st_overflow = 0;
    d->st_frame_cnt = 0; d->st_disp0 = 0; d->st_depth0 = 0;
    d->st_invalid_cnt = 0; d->st_pix_cnt = 0; d->st_line_cnt = 0;
    reset();

    /* ---------------- 1. identity + reset defaults ------------------- */
    check("ID", cpu_read(W_ID), 0x56495331u);
    check("default disp range", cpu_read(W_DRANGE), 63u);
    check("default win size", cpu_read(W_WIN), 7u);
    check("default thresh", cpu_read(W_THRESH), 0x0800u);
    check("default img_w", cpu_read(W_IMGW), 640u);
    check("default img_h", cpu_read(W_IMGH), 480u);
    check("default roi_x1", cpu_read(W_ROIX1), 639u);
    check("default roi_y1", cpu_read(W_ROIY1), 479u);
    check("default start_cnt", cpu_read(W_START), 0u);
    check("default status", cpu_read(W_STAT), 0u);

    /* ---------------- 2. scratch registers --------------------------- */
    cpu_write(W_SCR0, 0xA5A55A5Au);
    cpu_write(W_SCR1, 0x12345678u);
    check("scratch0", cpu_read(W_SCR0), 0xA5A55A5Au);
    check("scratch1", cpu_read(W_SCR1), 0x12345678u);

    /* ---------------- 3. configuration write / readback -------------- */
    cpu_write(W_DRANGE, 48);
    cpu_write(W_WIN, 11);
    cpu_write(W_THRESH, 0x0F00);
    cpu_write(W_ROIX0, 10); cpu_write(W_ROIY0, 20);
    cpu_write(W_ROIX1, 630); cpu_write(W_ROIY1, 470);
    cpu_write(W_IMGW, 1280); cpu_write(W_IMGH, 720);
    check("cfg disp range", cpu_read(W_DRANGE), 48u);
    check("cfg win size", cpu_read(W_WIN), 11u);
    check("cfg thresh", cpu_read(W_THRESH), 0x0F00u);
    check("cfg roi_x0", cpu_read(W_ROIX0), 10u);
    check("cfg roi_y0", cpu_read(W_ROIY0), 20u);
    check("cfg roi_x1", cpu_read(W_ROIX1), 630u);
    check("cfg roi_y1", cpu_read(W_ROIY1), 470u);
    check("cfg img_w", cpu_read(W_IMGW), 1280u);
    check("cfg img_h", cpu_read(W_IMGH), 720u);
    /* the same values must appear on the pipeline side */
    check("pipe disp range", d->cfg_disp_range, 48u);
    check("pipe win size", d->cfg_win_size, 11u);
    check("pipe thresh", d->cfg_thresh, 0x0F00u);
    check("pipe roi_x0", d->cfg_roi_x0, 10u);
    check("pipe roi_y1", d->cfg_roi_y1, 470u);
    check("pipe img_w", d->cfg_img_w, 1280u);

    /* ---------------- 4. START pulse + counter ---------------------- */
    cpu_write_pulse(W_CTRL, 0x1);
    check("start_pulse after START", d->start_pulse, 1u);
    tick();
    check("start_pulse is one cycle", d->start_pulse, 0u);
    check("start_cnt after 1 START", cpu_read(W_START), 1u);
    cpu_write(W_CTRL, 0x1);
    check("start_cnt after 2 START", cpu_read(W_START), 2u);

    /* ---------------- 5. CTRL mode bits ----------------------------- */
    cpu_write(W_CTRL, 0xC);
    check("ctrl readback", cpu_read(W_CTRL), 0xCu);
    check("pipe cont", d->cfg_cont, 1u);
    check("pipe mode", d->cfg_mode, 1u);

    /* ---------------- 6. pipeline status mirror --------------------- */
    d->st_present = 1; d->st_busy = 1;
    d->st_frame_cnt = 7; d->st_disp0 = 33; d->st_depth0 = 1234;
    d->st_invalid_cnt = 5; d->st_pix_cnt = 100; d->st_line_cnt = 480;
    check("status busy|present", cpu_read(W_STAT), (1u << 0) | (1u << 8));
    check("frame cnt", cpu_read(W_FRAME), 7u);
    check("disp0", cpu_read(W_DISP0), 33u);
    check("depth0", cpu_read(W_DEPTH0), 1234u);
    check("invalid cnt", cpu_read(W_INVAL), 5u);
    check("pix cnt", cpu_read(W_PIX), 100u);
    check("line cnt", cpu_read(W_LINE), 480u);

    /* ---------------- 7. DONE / OVERFLOW sticky + W1C --------------- */
    d->st_done = 1; tick(); d->st_done = 0;
    check("done sticky", cpu_read(W_STAT), (1u << 0) | (1u << 1) | (1u << 8));
    d->st_overflow = 1; tick(); d->st_overflow = 0;
    check("overflow sticky", cpu_read(W_STAT),
          (1u << 0) | (1u << 1) | (1u << 2) | (1u << 8));
    cpu_write(W_STAT, 0x2);
    check("W1C done", cpu_read(W_STAT), (1u << 0) | (1u << 2) | (1u << 8));

    /* ---------------- 8. SOFT_RESET clears both flags ---------------- */
    d->st_done = 1; tick(); d->st_done = 0;
    cpu_write_pulse(W_CTRL, 0x2);
    check("reset_pulse", d->reset_pulse, 1u);
    tick();
    check("soft reset cleared flags", cpu_read(W_STAT), (1u << 0) | (1u << 8));

    /* ---------------- 9. read only protection ---------------------- */
    cpu_write(W_ID, 0xFFFFFFFFu);
    check("ID is read only", cpu_read(W_ID), 0x56495331u);
    cpu_write(W_DISP0, 0x3FF);
    check("status is read only", cpu_read(W_DISP0), 33u);
    cpu_write(13, 0x1234);
    check("reserved word", cpu_read(13), 0u);

    std::printf("%s: %d checks, %d failures\n", fails ? "FAIL" : "PASS", checks, fails);
    delete d;
    return fails ? 1 : 0;
}
