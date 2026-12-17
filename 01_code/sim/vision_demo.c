/*=============================================================================
 * vision_demo.c -- CPU side of the stereo algorithm chain
 *-----------------------------------------------------------------------------
 *  This is the "CPU 接进算法链" firmware: the matcher (hardware, not built yet)
 *  writes a disparity map into DDR3; this program
 *
 *      1. reads the disparity map back through the DDR3 window
 *      2. turns disparity into depth        Z = f*B/d      (reciprocal table)
 *      3. turns (u,v,depth) into a point    X,Y = (u-cx)*Z/f
 *      4. checksums everything and streams a coarse point cloud over the UART
 *
 *  All arithmetic is 32 bit fixed point, no floating point and no division
 *  (only a 64 entry Q16 reciprocal table), because RV32IM has no hardware
 *  divider and one frame at 30 fps only affords a handful of cycles per pixel.
 *
 *  The disparity map used here is synthetic (so the demo runs without a camera
 *  and without the matcher); it is written into DDR3 first and then read back,
 *  which exercises exactly the path the matcher will use later.
 *
 *  Expected values come from sim/gen_expected.py (an independent model), so the
 *  PASS here means the CPU arithmetic matches the specification bit for bit.
 *===========================================================================*/
typedef unsigned int   u32;
typedef int            s32;

#include "vision_demo_exp.h"

#define REG32(a)      (*(volatile u32 *)(a))

#define UART_THR      REG32(0x20000000u)
#define UART_LSR      REG32(0x20000004u)
#define CYCNT         REG32(0x10003FFCu)
#define DMEM0         REG32(0x10000000u)

/* DDR3 window */
#define DDR3_ID       REG32(0x10007000u)
#define DDR3_CTRL     REG32(0x10007004u)
#define DDR3_STATUS   REG32(0x10007008u)
#define DDR3_ADDR     REG32(0x1000700Cu)
#define DDR3_WDATA    REG32(0x10007010u)
#define DDR3_RDATA    REG32(0x10007014u)
#define DDR3_CNT      REG32(0x10007018u)

#define DDR3_ST_BUSY  0x1u
#define DDR3_ST_DONE  0x2u
#define DDR3_ST_INIT  0x8u

/* the disparity map lives where the matcher will put it */
#define DISP_BASE     0x00400000u

/*-----------------------------------------------------------------------------
 * console
 *---------------------------------------------------------------------------*/
static void putc_(char c)
{
    while ((UART_LSR & 0x40u) == 0u)
        ;
    UART_THR = (u32)(unsigned char)c;
}

static void puts_(const char *s) { while (*s) putc_(*s++); }

static void puthex(u32 v)
{
    int i;
    putc_('0'); putc_('x');
    for (i = 28; i >= 0; i -= 4) {
        u32 d = (v >> i) & 0xFu;
        putc_(d < 10u ? (char)('0' + d) : (char)('a' + d - 10u));
    }
}

static void putdec(u32 v)
{
    char b[12]; int i = 0;
    if (v == 0u) { putc_('0'); return; }
    while (v && i < 11) { b[i++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (i--) putc_(b[i]);
}

static void putint(s32 v)
{
    if (v < 0) { putc_('-'); putdec((u32)(-v)); }
    else       putdec((u32)v);
}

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

/*-----------------------------------------------------------------------------
 * DDR3 helpers
 *---------------------------------------------------------------------------*/
static void ddr3_wait(void)
{
    u32 t0 = CYCNT;
    while (!(DDR3_STATUS & DDR3_ST_DONE)) {
        if ((CYCNT - t0) > 2000000u)
            fail(1, "DDR3 transaction timeout");
    }
    DDR3_STATUS = DDR3_ST_DONE;
}

static void ddr3_write(u32 addr, u32 val)
{
    DDR3_ADDR  = addr;
    DDR3_WDATA = val;
    DDR3_CTRL  = 0x1u;
    ddr3_wait();
}

static u32 ddr3_read(u32 addr)
{
    DDR3_ADDR = addr;
    DDR3_CTRL = 0x3u;
    ddr3_wait();
    return DDR3_RDATA;
}

/*-----------------------------------------------------------------------------
 * the algorithms
 *---------------------------------------------------------------------------*/
static u32 recip_q16[64];      /* 65536 / d, d = 1..63 */

static void build_recip(void)
{
    u32 d;
    recip_q16[0] = 0u;
    for (d = 1u; d < 64u; d++)
        recip_q16[d] = 65536u / d;
}

/* high 32 bits of a 32x32 unsigned product (uses the M extension) */
static u32 mul_hi(u32 a, u32 b)
{
    return (u32)(((unsigned long long)a * (unsigned long long)b) >> 32);
}

/* depth in mm: Z = (f*B) / d, computed as (f*B * (65536/d)) >> 16 */
static u32 depth_of(u32 d)
{
    u32 r  = recip_q16[d & 63u];
    u32 lo = EXP_FB * r;
    u32 hi = mul_hi(EXP_FB, r);
    return (lo >> 16) | (hi << 16);
}

/* synthetic disparity: what the matcher will produce, 0 = invalid */
static u32 synth_disp(u32 u, u32 v)
{
    if (((u * 5u + v * 3u) & 15u) == 0u)
        return 0u;
    return 1u + ((u * 3u + v * 5u) & 47u);
}

/*-----------------------------------------------------------------------------
 * main
 *---------------------------------------------------------------------------*/
void main(void)
{
    u32 u, v, i, d, z, x, y;
    u32 valid = 0, invalid = 0, zmin = 0xFFFFFFFFu, zmax = 0;
    u32 sum_z = 0, sum_x = 0, sum_y = 0;
    u32 t_start, t_end;
    u32 ncloud = 0;

    puts_("\r\n=== CPU stereo chain demo: disparity -> depth -> point cloud ===\r\n");

    /* ---- 1. wait for DDR3, build the reciprocal table -------------- */
    {
        u32 t0 = CYCNT;
        while (!(DDR3_STATUS & DDR3_ST_INIT)) {
            if ((CYCNT - t0) > 60000000u)
                fail(2, "DDR3 init timeout");
        }
    }
    build_recip();

    puts_("config : f=");   putdec(EXP_F_PX);
    puts_(" px  B=");       putdec(EXP_B_MM);
    puts_(" mm  cx=");      putdec(EXP_CX);
    puts_(" cy=");          putdec(EXP_CY);
    puts_("  fb=");         putdec(EXP_FB);
    puts_("\r\n");

    /* ---- 2. the matcher's output: a synthetic disparity map in DDR3 - */
    t_start = CYCNT;
    for (v = 0; v < EXP_H; v++) {
        u32 base = DISP_BASE + v * EXP_W;
        for (u = 0; u < EXP_W; u += 4u) {
            u32 w = synth_disp(u, v)
                  | (synth_disp(u + 1u, v) << 8)
                  | (synth_disp(u + 2u, v) << 16)
                  | (synth_disp(u + 3u, v) << 24);
            ddr3_write(base + u, w);
        }
    }

    /* ---- 3. read it back and do the real work ----------------------- */
    for (v = 0; v < EXP_H; v++) {
        u32 base = DISP_BASE + v * EXP_W;
        for (u = 0; u < EXP_W; u += 4u) {
            u32 w = ddr3_read(base + u);
            for (i = 0; i < 4u; i++) {
                d = (w >> (i * 8u)) & 0xFFu;
                if (d == 0u) {
                    invalid++;
                } else {
                    valid++;
                    z = depth_of(d);
                    x = (u32)((((s32)(u + i) - (s32)EXP_CX) * (s32)z) >> 10);
                    y = (u32)((((s32)v - (s32)EXP_CY) * (s32)z) >> 10);
                    if (z < zmin) zmin = z;
                    if (z > zmax) zmax = z;
                    sum_z += z;
                    sum_x += x;
                    sum_y += y;
                }
            }
        }
    }
    t_end = CYCNT;

    /* ---- 4. report -------------------------------------------------- */
    puts_("disp   : valid=");   putdec(valid);
    puts_(" invalid=");         putdec(invalid);
    puts_("\r\n");
    puts_("depth  : min=");     putdec(zmin);
    puts_(" mm  max=");         putdec(zmax);
    puts_(" mm\r\n");
    puts_("sum Z  = ");         puthex(sum_z);  puts_("\r\n");
    puts_("sum X  = ");         puthex(sum_x);  puts_("\r\n");
    puts_("sum Y  = ");         puthex(sum_y);  puts_("\r\n");
    puts_("cycles = ");         putdec(t_end - t_start);
    puts_("  (");               putdec((t_end - t_start) / (EXP_W * EXP_H));
    puts_(" per pixel)\r\n");

    puts_("samples (u,v -> Z,X,Y):\r\n");
    {
        u32 su[5] = {EXP_SAMP_U0, EXP_SAMP_U1, EXP_SAMP_U2, EXP_SAMP_U3, EXP_SAMP_U4};
        u32 sv[5] = {EXP_SAMP_V0, EXP_SAMP_V1, EXP_SAMP_V2, EXP_SAMP_V3, EXP_SAMP_V4};
        s32 ez[5] = {EXP_SAMP_Z0, EXP_SAMP_Z1, EXP_SAMP_Z2, EXP_SAMP_Z3, EXP_SAMP_Z4};
        s32 ex[5] = {EXP_SAMP_X0, EXP_SAMP_X1, EXP_SAMP_X2, EXP_SAMP_X3, EXP_SAMP_X4};
        s32 ey[5] = {EXP_SAMP_Y0, EXP_SAMP_Y1, EXP_SAMP_Y2, EXP_SAMP_Y3, EXP_SAMP_Y4};
        for (i = 0; i < 5u; i++) {
            u32 dd = synth_disp(su[i], sv[i]);
            u32 zz = depth_of(dd);
            s32 xx = ((s32)su[i] - (s32)EXP_CX) * (s32)zz >> 10;
            s32 yy = ((s32)sv[i] - (s32)EXP_CY) * (s32)zz >> 10;
            puts_("  ("); putdec(su[i]); putc_(','); putdec(sv[i]);
            puts_(") d="); putdec(dd);
            puts_(" Z="); putint((s32)zz);
            puts_(" X="); putint(xx);
            puts_(" Y="); putint(yy);
            puts_("\r\n");
            if (zz != (u32)ez[i]) fail(10u + i, "sample depth mismatch");
            if (xx != ex[i])      fail(20u + i, "sample X mismatch");
            if (yy != ey[i])      fail(30u + i, "sample Y mismatch");
        }
    }

    /* ---- 5. a coarse point cloud, exactly what goes to the host ----- */
    puts_("cloud (8x6):\r\n");
    for (v = 0; v < 6u; v++) {
        for (u = 0; u < 8u; u++) {
            u32 cu = u * (EXP_W / 8u) + (EXP_W / 16u);
            u32 cv = v * (EXP_H / 6u) + (EXP_H / 12u);
            u32 dd = synth_disp(cu, cv);
            u32 zz, xx, yy;
            if (dd == 0u)
                continue;
            zz = depth_of(dd);
            xx = (u32)((((s32)cu - (s32)EXP_CX) * (s32)zz) >> 10);
            yy = (u32)((((s32)cv - (s32)EXP_CY) * (s32)zz) >> 10);
            if (v == 0u) {          /* one row is enough to show the stream */
                puts_("  P "); putdec(cu); putc_(' '); putdec(cv);
                puts_(" ");    putdec(zz);
                puts_(" ");    putint((s32)xx);
                puts_(" ");    putint((s32)yy);
                puts_("\r\n");
            }
            ncloud++;
        }
    }
    puts_("cloud points: "); putdec(ncloud); puts_("\r\n");

    /* ---- 6. verdict -------------------------------------------------- */
    if (valid   != EXP_VALID)   fail(40, "valid pixel count");
    if (invalid != EXP_INVALID) fail(41, "invalid pixel count");
    if (zmin != EXP_ZMIN)       fail(42, "zmin");
    if (zmax != EXP_ZMAX)       fail(43, "zmax");
    if (sum_z != EXP_SUM_Z)     fail(44, "sum Z");
    if (sum_x != EXP_SUM_X)     fail(45, "sum X");
    if (sum_y != EXP_SUM_Y)     fail(46, "sum Y");
    if (ncloud != EXP_NCLOUD)   fail(47, "cloud count");

    puts_("VISION DEMO PASS\r\n");
    DMEM0 = 0xDEADBEEFu;
    while (1)
        ;
}
