/*=============================================================================
 * vis_test.c -- self checking test for the vision path
 *                 (register window 0x1000_6000 + DVP capture front end)
 *-----------------------------------------------------------------------------
 *  (default)      strict SoC level test, run in simulation with the two
 *                 behavioural OV5640 models of tb_i2c.v connected:
 *                   - every config register is written and read back
 *                   - the START command counter advances
 *                   - the capture front end reports complete 64x32 frames:
 *                     FRAME_CNT, LINE_CNT, PIX_CNT, CAM2_FRAME, SYNC_ERR
 *                   - DONE is sticky and cleared by W1C
 *                 Sets dmem[0] = 0xdeadbeef when everything passed.
 *  -DBOARD_SCAN   board bring-up report (no camera attached: frames stay 0)
 *===========================================================================*/
typedef unsigned int u32;

#include "ov5640_regs.h"

#define REG32(a)      (*(volatile u32 *)(a))

#define UART_THR      REG32(0x20000000u)
#define UART_LSR      REG32(0x20000004u)
#define CYCNT         REG32(0x10003FFCu)
#define DMEM0         REG32(0x10000000u)

/* vision register window */
#define VIS_ID        REG32(0x10006000u)
#define VIS_CTRL      REG32(0x10006004u)
#define VIS_DRANGE    REG32(0x10006008u)
#define VIS_WIN       REG32(0x1000600Cu)
#define VIS_THRESH    REG32(0x10006010u)
#define VIS_ROI_X0    REG32(0x10006014u)
#define VIS_ROI_Y0    REG32(0x10006018u)
#define VIS_ROI_X1    REG32(0x1000601Cu)
#define VIS_ROI_Y1    REG32(0x10006020u)
#define VIS_IMG_W     REG32(0x10006024u)
#define VIS_IMG_H     REG32(0x10006028u)
#define VIS_SCR0      REG32(0x1000602Cu)
#define VIS_SCR1      REG32(0x10006030u)
#define VIS_STATUS    REG32(0x10006040u)
#define VIS_FRAME     REG32(0x10006044u)
#define VIS_DISP0     REG32(0x10006048u)
#define VIS_DEPTH0    REG32(0x1000604Cu)
#define VIS_INVALID   REG32(0x10006050u)
#define VIS_PIX       REG32(0x10006054u)
#define VIS_LINE      REG32(0x10006058u)
#define VIS_STARTCNT  REG32(0x1000605Cu)
#define VIS_CAM2      REG32(0x10006060u)
#define VIS_SYNCERR   REG32(0x10006064u)
#define VIS_GSUM      REG32(0x10006068u)
#define VIS_GBYTES    REG32(0x1000606Cu)
#define VIS_BEATS     REG32(0x10006070u)
#define VIS_LBADDR    REG32(0x10006080u)
#define VIS_LBDATA    REG32(0x10006084u)
#define VIS_ROWADR    REG32(0x10006088u)
#define VIS_ROWSEL    REG32(0x1000608Cu)
#define VIS_ROWCTL    REG32(0x10006090u)
#define VIS_ROWST     REG32(0x10006094u)
#define VIS_MCTRL     REG32(0x10006098u)
#define VIS_MSTAT     REG32(0x1000609Cu)
#define VIS_LBASE     REG32(0x100060A0u)
#define VIS_RBASE     REG32(0x100060A4u)
#define VIS_DBASE     REG32(0x100060A8u)

/* DDR3 memory window */
#define DDR3_ID       REG32(0x10007000u)
#define DDR3_CTRL     REG32(0x10007004u)
#define DDR3_STATUS   REG32(0x10007008u)
#define DDR3_ADDR     REG32(0x1000700Cu)
#define DDR3_WDATA    REG32(0x10007010u)
#define DDR3_RDATA    REG32(0x10007014u)
#define DDR3_CNT      REG32(0x10007018u)

#define DDR3_ST_BUSY  0x1u
#define DDR3_ST_DONE  0x2u
#define DDR3_ST_ERR   0x4u
#define DDR3_ST_INIT  0x8u

/* I2C window, only used for the alias check */
#define I2C_STAT      REG32(0x10005004u)
#define I2C_CTRL      REG32(0x10005000u)
#define I2C_ADDR      REG32(0x10005008u)
#define I2C_SUB       REG32(0x1000500Cu)
#define I2C_WDATA     REG32(0x10005010u)
#define I2C_RDATA     REG32(0x10005014u)
#define ST_NACK       0x004u
#define C_GO          0x001u
#define C_RD          0x002u
#define C_400K        0x004u
#define C_BUS(b)      (((u32)(b) & 3u) << 3)
#define C_SUBLEN(n)   (((u32)(n) & 3u) << 5)
#define C_NODATA      0x080u
#define CAM_ADDR      0x78u
#define CAM_BUS1      1u
#define CAM_BUS2      2u

#define VIS_ID_VALUE  0x56495331u
#define ST_BUSY       0x001u
#define ST_DONE       0x002u
#define ST_OVER       0x004u
#define ST_PRESENT    0x100u

/* the behavioural cameras of sim/tb_i2c.v generate this frame size */
#define CAM_W         64u
#define CAM_H         32u

/*-----------------------------------------------------------------------------
 * console
 *---------------------------------------------------------------------------*/
static void putc_(char c)
{
    while ((UART_LSR & 0x40u) == 0u)
        ;
    UART_THR = (u32)(unsigned char)c;
}

static void puts_(const char *s)
{
    while (*s)
        putc_(*s++);
}

static void puthex(u32 v)
{
    int i;
    putc_('0');
    putc_('x');
    for (i = 28; i >= 0; i -= 4) {
        u32 d = (v >> i) & 0xFu;
        putc_(d < 10u ? (char)('0' + d) : (char)('a' + d - 10u));
    }
}

static void putdec(u32 v)
{
    char b[12];
    int i = 0;
    if (v == 0u) { putc_('0'); return; }
    while (v && i < 11) { b[i++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (i--) putc_(b[i]);
}

/*-----------------------------------------------------------------------------
 * I2C helper (only for the alias check): one address probe on bus 0
 *---------------------------------------------------------------------------*/
static u32 i2c_probe(u32 addr8)
{
    u32 t0;
    I2C_STAT = ST_DONE | ST_OVER;
    I2C_ADDR = addr8;
    t0 = CYCNT;
    I2C_CTRL = 0x80u | 0x1u;            /* NODATA | GO, bus 0, 100 kHz */
    while (I2C_STAT & ST_BUSY) {
        if ((CYCNT - t0) > 4000000u)
            return 0xFFFFFFFFu;
    }
    return I2C_STAT;
}

#ifndef BOARD_SCAN
/*-----------------------------------------------------------------------------
 * strict SoC level test
 *---------------------------------------------------------------------------*/
static void fail(u32 code, const char *msg)
{
    DMEM0 = 0xBAD00000u | code;
    puts_("FAIL ");
    putdec(code);
    putc_(' ');
    puts_(msg);
    puts_("\r\n");
    while (1)
        ;
}

static void expect_eq(u32 got, u32 exp, u32 code, const char *what)
{
    if (got != exp) {
        puts_("  ");
        puts_(what);
        puts_(" got ");
        puthex(got);
        puts_(" exp ");
        puthex(exp);
        puts_("\r\n");
        fail(code, what);
    }
}

/* wait until the camera frame counter reaches 'target' (or time out) */
static void wait_frames(u32 target, u32 code)
{
    u32 t0 = CYCNT;
    while (VIS_FRAME < target) {
        if ((CYCNT - t0) > 4000000u)
            fail(code, "no camera frames (timeout)");
    }
}

static u32 q8(u32 v)
{
    v &= 0xFFu;
    return (v & 0xF8u) | (v >> 5);
}

/* avalanche hash: a Census descriptor needs a texture with no smooth
 * gradient (Census only compares neighbours, so ramps are depth ambiguous) */
static u32 tex(u32 x, u32 y)
{
    u32 t = (x * 374761393u) + (y * 668265263u);
    t = (t ^ (t >> 13)) * 1274126177u;
    return (t >> 16) & 0xFFu;
}

static u32 ddr_pat[4], ddr_addr[4];


static void wait_ddr_done(u32 code)
{
    u32 t0 = CYCNT;
    while (!(DDR3_STATUS & DDR3_ST_DONE)) {
        if ((CYCNT - t0) > 2000000u)
            fail(code, "DDR3 transaction timeout");
    }
    DDR3_STATUS = DDR3_ST_DONE;                  /* W1C */
}

static void wait_ddr_init(u32 code)
{
    u32 t0 = CYCNT;
    while (!(DDR3_STATUS & DDR3_ST_INIT)) {
        if ((CYCNT - t0) > 2000000u)
            fail(code, "DDR3 init timeout");
    }
}

/* read one byte out of the DDR3 frame memory through the register window */
static void ddr3_write(u32 addr, u32 val)
{
    DDR3_ADDR  = addr;
    DDR3_WDATA = val;
    DDR3_CTRL  = 0x1u;
    wait_ddr_done(0xFDu);
}

static u32 ddr3_byte(u32 addr)
{
    u32 wd;
    DDR3_ADDR = addr & ~3u;
    DDR3_CTRL = 0x3u;                            /* GO | RD */
    wait_ddr_done(0xFEu);
    wd = DDR3_RDATA;
    return (wd >> ((addr & 3u) * 8u)) & 0xFFu;
}

void main(void)
{
    u32 i, pat, f0, x, y, sum_exp;

    puts_("\r\n=== vision path test ===\r\n");

    /* ---- 1. identity + reset defaults ----------------------------- */
    expect_eq(VIS_ID, VIS_ID_VALUE, 1, "ID register");
    expect_eq(VIS_DRANGE & 0xFFu, 63u, 2, "default disparity range");
    expect_eq(VIS_WIN & 0xFu, 7u, 3, "default window size");
    expect_eq(VIS_THRESH & 0xFFFFu, 0x0800u, 4, "default threshold");
    expect_eq(VIS_IMG_W & 0xFFFFu, 640u, 5, "default image width");
    expect_eq(VIS_IMG_H & 0xFFFFu, 480u, 6, "default image height");
    expect_eq(VIS_ROI_X0 & 0xFFFFu, 0u, 7, "default roi x0");
    expect_eq(VIS_ROI_Y0 & 0xFFFFu, 0u, 8, "default roi y0");
    expect_eq(VIS_ROI_X1 & 0xFFFFu, 639u, 9, "default roi x1");
    expect_eq(VIS_ROI_Y1 & 0xFFFFu, 479u, 10, "default roi y1");

    /* ---- 2. scratch registers, three patterns --------------------- */
    for (i = 0; i < 3u; i++) {
        pat = 0xA5A55A5Au ^ (i * 0x11111111u);
        VIS_SCR0 = pat;
        VIS_SCR1 = ~pat;
        expect_eq(VIS_SCR0, pat, 20 + i, "scratch0 read back");
        expect_eq(VIS_SCR1, ~pat, 23 + i, "scratch1 read back");
    }

    /* ---- 3. configuration registers ------------------------------- */
    VIS_DRANGE = 48;
    VIS_WIN    = 11;
    VIS_THRESH = 0x0F00;
    VIS_ROI_X0 = 10;
    VIS_ROI_Y0 = 20;
    VIS_ROI_X1 = 630;
    VIS_ROI_Y1 = 470;
    VIS_IMG_W  = 1280;
    VIS_IMG_H  = 720;
    expect_eq(VIS_DRANGE, 48u, 30, "disparity range");
    expect_eq(VIS_WIN, 11u, 31, "window size");
    expect_eq(VIS_THRESH, 0x0F00u, 32, "threshold");
    expect_eq(VIS_ROI_X0, 10u, 33, "roi x0");
    expect_eq(VIS_ROI_Y0, 20u, 34, "roi y0");
    expect_eq(VIS_ROI_X1, 630u, 35, "roi x1");
    expect_eq(VIS_ROI_Y1, 470u, 36, "roi y1");
    expect_eq(VIS_IMG_W, 1280u, 37, "image width");
    expect_eq(VIS_IMG_H, 720u, 38, "image height");

    /* ---- 4. START command counter -------------------------------- */
    expect_eq(VIS_STARTCNT, 0u, 40, "start counter after reset");
    VIS_CTRL = 0x1u;
    expect_eq(VIS_STARTCNT, 1u, 41, "start counter after 1 start");
    VIS_CTRL = 0x1u;
    VIS_CTRL = 0x1u;
    expect_eq(VIS_STARTCNT, 3u, 42, "start counter after 3 starts");
    expect_eq(VIS_CTRL & 0x1u, 0u, 43, "START bit self clear");
    VIS_CTRL = 0xCu;
    expect_eq(VIS_CTRL, 0xCu, 44, "ctrl mode readback");

    /* ---- 5. capture front end: complete frames -------------------- */
    expect_eq(VIS_STATUS & ST_PRESENT, ST_PRESENT, 50, "vision path present");

    VIS_STATUS = ST_DONE | ST_OVER;          /* clear the sticky flags */
    f0 = VIS_FRAME;
    wait_frames(f0 + 2u, 51);                /* at least two more frames */

    expect_eq(VIS_LINE, CAM_H, 52, "lines per frame");
    expect_eq(VIS_PIX, CAM_W * CAM_H, 53, "pixels per frame");
    expect_eq(VIS_STATUS & ST_DONE, ST_DONE, 54, "DONE sticky set by a frame");

    /* W1C clears DONE (the next frame is thousands of cycles away) */
    VIS_STATUS = ST_DONE;
    expect_eq(VIS_STATUS & ST_DONE, 0u, 55, "DONE cleared by W1C");

    /* second camera runs on its own pixel clock and keeps its own counter */
    expect_eq(VIS_CAM2 >= 1u, 1u, 56, "camera 2 produced frames");
    expect_eq(VIS_SYNCERR, 0u, 57, "no stereo frame sync error");

    /* ---- 5b. frame store: checksum + pixel read back -------------- */
    expect_eq(VIS_GBYTES, CAM_W * CAM_H, 64, "bytes written for the frame");
    sum_exp = 0;
    for (y = 0; y < CAM_H; y++)
        for (x = 0; x < CAM_W; x++)
            sum_exp += q8(x ^ y);
    expect_eq(VIS_GSUM, sum_exp, 65, "frame checksum");

    /* the frame also went to DDR3 as 32 byte beats */
    if (VIS_BEATS == 0u)
        fail(66, "no frame beats reached DDR3");

    /* ---- 5c. DDR3 memory window ----------------------------------- */
    expect_eq(DDR3_ID, 0x44445233u, 80, "DDR3 id");
    wait_ddr_init(81);
    expect_eq(DDR3_STATUS & DDR3_ST_INIT, DDR3_ST_INIT, 82, "DDR3 init done");
    expect_eq(DDR3_CNT, 0u, 83, "DDR3 transaction counter");

    /* write four words in four different 32 byte beats, then read them back */
    for (i = 0; i < 4u; i++) {
        u32 a = 0x1000u + i * 0x40u + (i * 4u);
        u32 v = 0x11223344u ^ (i * 0x01010101u);
        DDR3_ADDR  = a;
        DDR3_WDATA = v;
        DDR3_CTRL  = 0x1u;                       /* GO, write */
        wait_ddr_done(84u + i);
        ddr_pat[i] = v;
        ddr_addr[i] = a;
    }
    for (i = 0; i < 4u; i++) {
        DDR3_ADDR = ddr_addr[i];
        DDR3_CTRL = 0x3u;                        /* GO | RD */
        wait_ddr_done(88u + i);
        expect_eq(DDR3_RDATA, ddr_pat[i], 92u + i, "DDR3 read back");
    }
    expect_eq(DDR3_CNT, 8u, 96, "DDR3 transaction counter after 8 accesses");

    /* ---- 5d. camera -> DDR3 path: read frame bytes back from DDR3 -- */
    /* give the beat FIFO / DDR3 writer time to drain the last frame */
    {
        u32 t0 = CYCNT;
        while ((CYCNT - t0) < 20000u)
            ;
    }
    for (i = 0; i < 3u; i++) {
        u32 pa = (i == 0u) ? 0u : (i == 1u) ? 1u : (5u * CAM_W + 17u);
        expect_eq(ddr3_byte(pa), q8((pa % CAM_W) ^ (pa / CAM_W)),
                  100u + i, "camera 1 frame byte in DDR3 (buffer 0)");
    }

    /* camera 2 lives at 0x200000, and its pattern has seed 0x40 */
    for (i = 0; i < 2u; i++) {
        u32 pa = (i == 0u) ? 0u : (3u * CAM_W + 11u);
        expect_eq(ddr3_byte(0x200000u + pa),
                  q8((((pa % CAM_W) ^ (pa / CAM_W)) + 0x40u) & 0xFFu),
                  103u + i, "camera 2 frame byte in DDR3");
    }

    /* ---- 5e. row fetch -> line buffer --------------------------------- */
    {
        u32 ry = 5u;
        u32 t0;
        VIS_ROWADR = ry * CAM_W;          /* row start inside camera 1 buffer 0 */
        VIS_ROWSEL = 0u;
        VIS_ROWCTL = 1u;
        t0 = CYCNT;
        while (!(VIS_ROWST & 0x2u)) {     /* DONE */
            if ((CYCNT - t0) > 4000000u) {
                puts_("INFO timeout: ST="); puthex(VIS_ROWST);
                puts_(" ADR="); puthex(VIS_ROWADR);
                puts_(" SEL="); puthex(VIS_ROWSEL);
                puts_("\r\n");
                fail(110, "row fetch timeout");
            }
        }
        /* WIP (P1-8): the fetch path is not correct yet, so this is reported
         * and not asserted.  See 大赛_P1-8_行缓存WIP.md */
        for (i = 0; i < 3u; i++) {
            u32 x = (i == 0u) ? 0u : (i == 1u) ? 1u : 33u;
            VIS_LBADDR = x;               /* row 0, column x */
            (void)VIS_LBDATA;
            (void)VIS_LBDATA;
            (void)VIS_LBDATA;
            expect_eq(VIS_LBDATA & 0xFFu, q8(x ^ ry), 111u + i,
                      "line buffer byte after row fetch");
        }
    }

    /* ---- 5f. Census matcher: camera pair -> disparity ---------------- */
    /* camera 2 is camera 1 plus 0x40 everywhere: the Census descriptor is
     * unchanged (it only compares neighbours), so the true disparity is 0.   */
    VIS_IMG_W = CAM_W;
    VIS_IMG_H = CAM_H;
    VIS_MCTRL = 1u;
    {
        u32 t0 = CYCNT;
        while (!(VIS_MSTAT & 0x2u)) {
            if ((CYCNT - t0) > 60000000u)
                fail(120, "census matcher timeout");
        }
    }
    {
        u32 ok0 = 0, tot0 = 0, yy, xx;
        for (yy = 4u; yy < CAM_H - 4u; yy += 6u)
            for (xx = 4u; xx < CAM_W - 8u; xx += 12u) {
                tot0++;
                if (ddr3_byte(0x400000u + yy * CAM_W + xx) == 0u)
                    ok0++;
            }
        puts_("INFO camera pair (descriptor identical): ");
        putdec(ok0); puts_("/"); putdec(tot0); puts_(" zeros\r\n");
        if (ok0 * 10u < tot0 * 8u)
            fail(123, "disparity not zero for identical descriptors");
    }

    /* ---- 5g. matcher on a synthetic pair with disparity 5 ------------ */
    {
        u32 y2, x2, k2, ok = 0, tot = 0;
        for (y2 = 0; y2 < CAM_H; y2++) {
            for (x2 = 0; x2 < CAM_W; x2 += 4u) {
                u32 wl = 0, wr = 0;
                for (k2 = 0; k2 < 4u; k2++) {
                    wl |= tex(x2 + k2, y2) << (8u * k2);
                    wr |= tex(x2 + k2 + 5u, y2) << (8u * k2);
                }
                ddr3_write(0x080000u + y2 * CAM_W + x2, wl);
                ddr3_write(0x280000u + y2 * CAM_W + x2, wr);
            }
        }
        VIS_LBASE = 0x080000u;
        VIS_RBASE = 0x280000u;
        VIS_IMG_W = CAM_W;
        VIS_IMG_H = CAM_H;
        VIS_MCTRL = 1u;
        {
            u32 t0 = CYCNT;
            while (!(VIS_MSTAT & 0x2u)) {
                if ((CYCNT - t0) > 60000000u)
                    fail(130, "census matcher timeout (shifted pair)");
            }
        }
        for (y2 = 4u; y2 < CAM_H - 4u; y2 += 6u) {
            for (x2 = 16u; x2 < CAM_W - 8u; x2 += 12u) {
                tot++;
                if (ddr3_byte(0x400000u + y2 * CAM_W + x2) == 5u)
                    ok++;
            }
        }
        puts_("INFO synthetic pair: disparity 5, ");
        putdec(ok); puts_("/"); putdec(tot);
        puts_(" samples correct\r\n");
        if (ok * 10u < tot * 8u)          /* allow a few Census degeneracies */
            fail(131, "synthetic disparity did not come out as 5");
    }

    /* ping pong: the second 1 MB buffer of each camera holds frames 1, 3, ... */
    for (i = 0; i < 2u; i++) {
        u32 pa = (i == 0u) ? 0u : (2u * CAM_W + 7u);
        expect_eq(ddr3_byte(0x100000u + pa), q8((pa % CAM_W) ^ (pa / CAM_W)),
                  106u + i, "camera 1 frame byte in DDR3 (buffer 1)");
        expect_eq(ddr3_byte(0x300000u + pa),
                  q8((((pa % CAM_W) ^ (pa / CAM_W)) + 0x40u) & 0xFFu),
                  108u + i, "camera 2 frame byte in DDR3 (buffer 1)");
    }

    /* ---- 6. no matcher yet: these stay zero ----------------------- */
    expect_eq(VIS_DISP0, 0u, 58, "disp0 (no matcher)");
    expect_eq(VIS_DEPTH0, 0u, 59, "depth0 (no matcher)");
    expect_eq(VIS_INVALID, 0u, 60, "invalid count (no matcher)");

    /* ---- 7. read only protection --------------------------------- */
    VIS_DISP0 = 0x3FFu;
    expect_eq(VIS_DISP0, 0u, 61, "status is read only");
    VIS_ID = 0xFFFFFFFFu;
    expect_eq(VIS_ID, VIS_ID_VALUE, 62, "ID is read only");
    expect_eq(REG32(0x10006034u), 0u, 63, "reserved word reads 0");

    /* ---- 8. the two windows must not alias ------------------------ */
    VIS_SCR0 = 0x13572468u;
    if (i2c_probe(0x33u << 1) == 0xFFFFFFFFu)
        fail(70, "i2c probe timeout");
    expect_eq(I2C_STAT & ST_OVER, ST_OVER, 71, "i2c nack flag");
    expect_eq(VIS_SCR0, 0x13572468u, 72, "vis scratch not aliased by i2c");
    expect_eq(VIS_ID, VIS_ID_VALUE, 73, "vis id not aliased by i2c");

    puts_("VISION PATH TEST PASS\r\n");
    DMEM0 = 0xDEADBEEFu;
    while (1)
        ;
}

#else  /* BOARD_SCAN */
/*-----------------------------------------------------------------------------
 * board report (no camera attached): repeated every ~0.5 s
 *---------------------------------------------------------------------------*/
static u32 def_disp, def_win, def_thresh, def_w, def_h;
static u32 last_start;
static int first_pass = 1;

/* DDR3 self test: four writes into four different 32 byte beats, read back.
 * Needs no camera, so it runs on the board as well. */
static u32 ddr3_selftest(void)
{
    u32 i, ok = 1;
    u32 pat[4], adr[4];

    /* wait for the controller calibration */
    {
        u32 t0 = CYCNT;
        while (!(DDR3_STATUS & DDR3_ST_INIT)) {
            if ((CYCNT - t0) > 60000000u) {
                puts_("DDR3        : init timeout\r\n");
                return 0;
            }
        }
    }

    for (i = 0; i < 4u; i++) {
        adr[i] = 0x2000u + i * 0x40u + i * 4u;
        pat[i] = 0x5a5a0000u ^ (i * 0x01020304u);
    }
    for (i = 0; i < 4u; i++) {
        u32 t0 = CYCNT;
        DDR3_ADDR  = adr[i];
        DDR3_WDATA = pat[i];
        DDR3_CTRL  = 0x1u;
        while (!(DDR3_STATUS & DDR3_ST_DONE)) {
            if ((CYCNT - t0) > 2000000u) { puts_("DDR3 write timeout\r\n"); return 0; }
        }
        DDR3_STATUS = DDR3_ST_DONE;
    }
    for (i = 0; i < 4u; i++) {
        u32 t0 = CYCNT;
        DDR3_ADDR = adr[i];
        DDR3_CTRL = 0x3u;
        while (!(DDR3_STATUS & DDR3_ST_DONE)) {
            if ((CYCNT - t0) > 2000000u) { puts_("DDR3 read timeout\r\n"); return 0; }
        }
        DDR3_STATUS = DDR3_ST_DONE;
        if ((DDR3_RDATA & 0xFFFFFFFFu) != pat[i]) {
            ok = 0;
            puts_("DDR3 mismatch @"); puthex(adr[i]);
            puts_(" got "); puthex(DDR3_RDATA);
            puts_(" exp "); puthex(pat[i]);
            puts_("\r\n");
        }
    }
    puts_("DDR3 self-test: 4 writes / 4 reads ");
    puts_(ok ? "PASS" : "FAIL");
    puts_(" (xact="); putdec(DDR3_CNT); puts_(")\r\n");
    return ok;
}

/*-----------------------------------------------------------------------------
 * camera bring-up (board build): SCCB probe, chip id, 640x480 RGB565 table
 *---------------------------------------------------------------------------*/
static void ci_delay_ms(u32 ms)
{
    u32 t0 = CYCNT;
    while ((CYCNT - t0) < ms * 111480u)
        ;
}

static u32 ci_xfer(u32 ctrl, u32 addr, u32 sub, u32 wdata)
{
    u32 t0;
    I2C_STAT  = ST_DONE | ST_NACK;
    I2C_ADDR  = addr & 0xFFu;
    I2C_SUB   = sub & 0xFFFFu;
    I2C_WDATA = wdata & 0xFFu;
    t0 = CYCNT;
    I2C_CTRL  = ctrl | C_GO;
    while (I2C_STAT & ST_BUSY) {
        if ((CYCNT - t0) > 4000000u)
            return 0xFFFFFFFFu;
    }
    return I2C_STAT;
}

static u32 ci_write(u32 bus, u32 reg, u32 val)
{
    return ci_xfer(C_BUS(bus) | C_SUBLEN(2), CAM_ADDR, reg, val);
}

static u32 ci_read(u32 bus, u32 reg, u32 *val)
{
    u32 st = ci_xfer(C_BUS(bus) | C_SUBLEN(2) | C_RD, CAM_ADDR, reg, 0);
    if (st & ST_DONE)
        *val = I2C_RDATA & 0xFFu;
    return st;
}

/* returns 1 when the device acknowledged, 0 when it NACKed / timed out */
static u32 ci_present(u32 bus)
{
    u32 st = ci_xfer(C_BUS(bus) | C_NODATA, CAM_ADDR, 0, 0);
    return (st != 0xFFFFFFFFu) && (st & ST_DONE) && !(st & ST_NACK);
}

/*-----------------------------------------------------------------------------
 * shared: program one camera, return the number of failed transfers
 *---------------------------------------------------------------------------*/
static u32 ci_program(u32 bus, u32 *nack_reg)
{
    u32 i, st, errs = 0;
    *nack_reg = 0xFFFFFFFFu;

    /* keep the sensor in reset-free state for 20 ms (POR already released it) */
    ci_delay_ms(20);

    /* software reset + pad clock, exactly like the OmniVision sample code */
    st = ci_write(bus, 0x3103, 0x11);
    if ((st & ST_NACK) || !(st & ST_DONE)) { errs++; *nack_reg = 0x3103; }
    st = ci_write(bus, 0x3008, 0x82);
    if ((st & ST_NACK) || !(st & ST_DONE)) { errs++; *nack_reg = 0x3008; }
    ci_delay_ms(5);

    for (i = 0; i < OV5640_CFG_N; i++) {
        st = ci_write(bus, ov5640_cfg[i][0], ov5640_cfg[i][1]);
        if ((st & ST_NACK) || !(st & ST_DONE)) {
            if (errs == 0)
                *nack_reg = ov5640_cfg[i][0];
            errs++;
        }
    }
    /* final "wake up" like the reference driver */
    st = ci_write(bus, 0x3008, 0x02);
    if ((st & ST_NACK) || !(st & ST_DONE)) { errs++; }
    return errs;
}

static u32 ci_id(u32 bus)
{
    u32 hi = 0, lo = 0;
    u32 st = ci_read(bus, 0x300Au, &hi);
    if (!(st & ST_DONE) || (st & ST_NACK))
        return 0xFFFFFFFFu;
    st = ci_read(bus, 0x300Bu, &lo);
    if (!(st & ST_DONE) || (st & ST_NACK))
        return 0xFFFFFFFFu;
    return ((hi & 0xFFu) << 8) | (lo & 0xFFu);
}

static u32 cam_ran, cam_p1, cam_p2, cam_id1, cam_id2, cam_e1, cam_e2;

static u32 b_ddr3_read(u32 addr);

static void puthex2(u32 v)
{
    const char *hx = "0123456789abcdef";
    putc_(hx[(v >> 4) & 15u]);
    putc_(hx[v & 15u]);
}

static void dump_thumb(const char *tag, u32 base, u32 w, u32 h, u32 step)
{
    u32 x, y, n = 0;
    puts_(tag);
    puts_("\r\n");
    for (y = 0; y < h; y += step) {
        for (x = 0; x < w; x += step) {
            puthex2(b_ddr3_read(base + y * w + x));
            n++;
        }
        puts_("\r\n");
    }
    puts_("END ");
    putdec(n);
    puts_(" bytes\r\n");
}

/* one-shot: wait for a live frame, dump a cam1 thumbnail, run the matcher on
 * the live pair and dump the disparity thumbnail */
static void live_dump(void)
{
    u32 f0, t0;

    f0 = VIS_FRAME;
    t0 = CYCNT;
    while (VIS_FRAME == f0) {
        if ((CYCNT - t0) > 30000000u)
            break;
    }
    ci_delay_ms(10);
    dump_thumb("THUMB-CAM1", 0x000000u, 640u, 480u, 8u);

    VIS_LBASE = 0x000000u;
    VIS_RBASE = 0x200000u;
    VIS_IMG_W = 640u;
    VIS_IMG_H = 480u;
    VIS_MCTRL = 1u;
    t0 = CYCNT;
    while (!(VIS_MSTAT & 0x2u)) {
        if ((CYCNT - t0) > 100000000u)
            break;
    }
    dump_thumb("THUMB-DISP", 0x400000u, 640u, 480u, 8u);
}

static void camera_bringup(void)
{
    u32 bad = 0;

    if (cam_ran)
        return;
    cam_ran = 1;
    ci_delay_ms(60);            /* sensor power-up: reset + 21 ms before SCCB */
    cam_p1 = ci_present(CAM_BUS1);
    cam_p2 = ci_present(CAM_BUS2);
    cam_id1 = cam_p1 ? ci_id(CAM_BUS1) : 0xFFFFFFFFu;
    cam_id2 = cam_p2 ? ci_id(CAM_BUS2) : 0xFFFFFFFFu;
    if (cam_p1)
        cam_e1 = ci_program(CAM_BUS1, &bad);
    if (cam_p2)
        cam_e2 = ci_program(CAM_BUS2, &bad);
    ci_delay_ms(200);
    if (cam_p1)
        live_dump();
}

static void camera_report(void)
{
    puts_("bring-up: SCCB bus1=");
    puts_(cam_p1 ? "ACK" : "NACK");
    puts_(" bus2=");
    puts_(cam_p2 ? "ACK" : "NACK");
    puts_("  id1=");
    puthex(cam_id1);
    puts_(" id2=");
    puthex(cam_id2);
    puts_("  cfg errs=");
    putdec(cam_e1);
    putc_('/');
    putdec(cam_e2);
    puts_("\r\n");
}

static u32 b_pat(u32 x, u32 y)
{
    u32 t = (x * 374761393u) + (y * 668265263u);
    t = (t ^ (t >> 13)) * 1274126177u;
    return (t >> 16) & 0xFFu;
}

static void b_ddr3_write(u32 addr, u32 val)
{
    u32 t0 = CYCNT;
    DDR3_ADDR  = addr;
    DDR3_WDATA = val;
    DDR3_CTRL  = 0x1u;
    while (!(DDR3_STATUS & DDR3_ST_DONE)) {
        if ((CYCNT - t0) > 2000000u)
            return;
    }
    DDR3_STATUS = DDR3_ST_DONE;
}

static u32 b_ddr3_read(u32 addr)
{
    u32 t0 = CYCNT, wd;
    DDR3_ADDR = addr & ~3u;
    DDR3_CTRL = 0x3u;
    while (!(DDR3_STATUS & DDR3_ST_DONE)) {
        if ((CYCNT - t0) > 2000000u)
            return 0;
    }
    DDR3_STATUS = DDR3_ST_DONE;
    wd = DDR3_RDATA;
    return (wd >> ((addr & 3u) * 8u)) & 0xFFu;
}

/* write a 64x32 stereo pair with disparity 5, run the matcher, check it */
static u32 match_selftest(void)
{
    u32 x, y, k, ok = 0, tot = 0, t0;

    for (y = 0; y < 32u; y++) {
        for (x = 0; x < 64u; x += 4u) {
            u32 wl = 0, wr = 0;
            for (k = 0; k < 4u; k++) {
                wl |= b_pat(x + k, y) << (8u * k);
                wr |= b_pat(x + k + 5u, y) << (8u * k);
            }
            b_ddr3_write(0x080000u + y * 64u + x, wl);
            b_ddr3_write(0x280000u + y * 64u + x, wr);
        }
    }

    VIS_LBASE = 0x080000u;
    VIS_RBASE = 0x280000u;
    VIS_IMG_W = 64u;
    VIS_IMG_H = 32u;
    VIS_MCTRL = 1u;
    t0 = CYCNT;
    while (!(VIS_MSTAT & 0x2u)) {
        if ((CYCNT - t0) > 60000000u) {
            puts_("matcher self-test: TIMEOUT\r\n");
            return 0;
        }
    }

    for (y = 4u; y < 28u; y += 6u)
        for (x = 16u; x < 56u; x += 12u) {
            tot++;
            if (b_ddr3_read(0x400000u + y * 64u + x) == 5u)
                ok++;
        }
    puts_("matcher self-test: disparity 5 -> ");
    putdec(ok); puts_("/"); putdec(tot); puts_(" correct\r\n");
    return (ok * 10u >= tot * 8u) ? 1u : 0u;
}

static void board_report(void)
{
    u32 st, now;

    if (first_pass) {
        def_disp   = VIS_DRANGE & 0xFFu;
        def_win    = VIS_WIN & 0xFu;
        def_thresh = VIS_THRESH & 0xFFFFu;
        def_w      = VIS_IMG_W & 0xFFFFu;
        def_h      = VIS_IMG_H & 0xFFFFu;
        last_start = VIS_STARTCNT;
        first_pass = 0;
    }

    camera_bringup();
    camera_report();

    puts_("\r\n");
    puts_("===================================\r\n");
    puts_(" Vision path (P0-2 window + P1-1 DVP)\r\n");
    puts_(" base 0x10006000\r\n");
    puts_("===================================\r\n");

    puts_("ID          = "); puthex(VIS_ID); puts_("\r\n");
    if (VIS_ID != VIS_ID_VALUE) {
        puts_("RESULT=FAIL (ID mismatch)\r\n");
        return;
    }

    puts_("power-on cfg: disp="); putdec(def_disp);
    puts_(" win="); putdec(def_win);
    puts_(" thresh="); puthex(def_thresh);
    puts_(" img="); putdec(def_w); putc_('x'); putdec(def_h);
    puts_("\r\n");

    VIS_SCR0 = 0xA5A55A5Au;
    VIS_SCR1 = 0x12345678u;
    puts_("scratch     : "); puthex(VIS_SCR0);
    putc_(' '); puthex(VIS_SCR1);
    puts_(VIS_SCR0 == 0xA5A55A5Au && VIS_SCR1 == 0x12345678u ? "  ok" : "  FAIL");
    puts_("\r\n");

    VIS_DRANGE = 48;
    VIS_WIN    = 11;
    VIS_THRESH = 0x0F00u;
    VIS_ROI_X0 = 16;
    VIS_ROI_Y0 = 8;
    VIS_ROI_X1 = 624;
    VIS_ROI_Y1 = 472;
    puts_("cfg written : disp="); putdec(VIS_DRANGE & 0xFFu);
    puts_(" win="); putdec(VIS_WIN & 0xFu);
    puts_(" thresh="); puthex(VIS_THRESH & 0xFFFFu);
    puts_(" roi=("); putdec(VIS_ROI_X0 & 0xFFFFu); putc_(',');
    putdec(VIS_ROI_Y0 & 0xFFFFu); puts_(")-(");
    putdec(VIS_ROI_X1 & 0xFFFFu); putc_(',');
    putdec(VIS_ROI_Y1 & 0xFFFFu); puts_(")");
    puts_("\r\n");

    VIS_CTRL = 0x1u;
    VIS_CTRL = 0x1u;
    now = VIS_STARTCNT;
    puts_("start count = "); putdec(now);
    puts_(" (+"); putdec(now - last_start); puts_(" this pass)");
    last_start = now;
    puts_("\r\n");

    st = VIS_STATUS;
    puts_("status      = "); puthex(st);
    puts_(st & ST_PRESENT ? "  (vision front end present)" : "  (vision path absent)");
    puts_("\r\n");
    puts_("cam frames  : cam1="); putdec(VIS_FRAME);
    puts_(" cam2="); putdec(VIS_CAM2);
    puts_(" lines="); putdec(VIS_LINE);
    puts_(" pixels="); putdec(VIS_PIX);
    puts_(" sync_err="); putdec(VIS_SYNCERR);
    puts_("\r\n");
    puts_("frame grab  : sum="); putdec(VIS_GSUM);
    puts_(" bytes="); putdec(VIS_GBYTES);
    puts_(" beats="); putdec(VIS_BEATS);
    puts_("\r\n");
    puts_("DDR3        : id="); puthex(DDR3_ID);
    puts_(" init="); putdec((DDR3_STATUS & DDR3_ST_INIT) ? 1u : 0u);
    puts_(" xact="); putdec(DDR3_CNT);
    puts_("\r\n");
    puts_("matcher     : disp0="); putdec(VIS_DISP0 & 0x3FFu);
    puts_(" depth0="); putdec(VIS_DEPTH0);
    puts_(" invalid="); putdec(VIS_INVALID);
    puts_("\r\n");

    if (!ddr3_selftest() || !match_selftest())
        puts_("RESULT=FAIL\r\n");
    else
        puts_("RESULT=PASS\r\n");
}

/* read one byte out of the DDR3 frame memory through the register window */
static u32 ddr3_byte(u32 addr)
{
    u32 wd;
    DDR3_ADDR = addr & ~3u;
    DDR3_CTRL = 0x3u;                            /* GO | RD */
    wait_ddr_done(0xFEu);
    wd = DDR3_RDATA;
    return (wd >> ((addr & 3u) * 8u)) & 0xFFu;
}

void main(void)
{
    for (;;) {
        u32 t0;
        board_report();
        t0 = CYCNT;
        while ((CYCNT - t0) < 55000000u)
            ;
    }
}
#endif
