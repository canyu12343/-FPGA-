/*=============================================================================
 * i2c_test.c -- self checking test for the I2C / SCCB master
 *-----------------------------------------------------------------------------
 *  Two build flavours:
 *    (default)     strict self checking test against the behavioural slaves of
 *                  tb_i2c.v (bus0: 0x2B + 0x50, bus1/bus2: 0x3C), sets
 *                  dmem[0] = 0xdeadbeef when every check passed.
 *    -DBOARD_SCAN  bring-up / production test for the real board: prints the
 *                  idle bus levels, measures the SCL timing and scans all three
 *                  buses.  Always ends with RESULT=PASS when the bus hardware
 *                  behaves (a camera does not need to be attached).
 *
 *  Register map: see vsrc/i2c_master.v
 *===========================================================================*/
typedef unsigned int u32;

#define REG32(a)      (*(volatile u32 *)(a))

#define UART_THR      REG32(0x20000000u)
#define UART_LSR      REG32(0x20000004u)
#define CYCNT         REG32(0x10003FFCu)
#define DMEM0         REG32(0x10000000u)

#define I2C_CTRL      REG32(0x10005000u)
#define I2C_STAT      REG32(0x10005004u)
#define I2C_ADDR      REG32(0x10005008u)
#define I2C_SUB       REG32(0x1000500Cu)
#define I2C_WDATA     REG32(0x10005010u)
#define I2C_RDATA     REG32(0x10005014u)
#define I2C_DIV       REG32(0x10005018u)

#define ST_BUSY       0x001u
#define ST_DONE       0x002u
#define ST_NACK       0x004u
#define ST_SDAI       0x100u
#define ST_SCLI       0x200u

#define C_GO          0x001u
#define C_RD          0x002u
#define C_400K        0x004u
#define C_BUS(b)      (((u32)(b) & 3u) << 3)
#define C_SUBLEN(n)   (((u32)(n) & 3u) << 5)
#define C_NODATA      0x080u
#define C_ABORT       0x100u

#define TIMEOUT_CYC   4000000u          /* ~36 ms at 111.48 MHz */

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
 * I2C driver
 *---------------------------------------------------------------------------*/
/* returns the final STATUS value, or 0xFFFFFFFF on timeout */
static u32 i2c_xfer(u32 ctrl, u32 addr, u32 sub, u32 wdata)
{
    u32 t0;
    I2C_STAT  = ST_DONE | ST_NACK;      /* clear the sticky flags */
    I2C_ADDR  = addr & 0xFFu;
    I2C_SUB   = sub & 0xFFFFu;
    I2C_WDATA = wdata & 0xFFu;
    t0 = CYCNT;
    I2C_CTRL  = ctrl | C_GO;            /* GO latches the command */
    while (I2C_STAT & ST_BUSY) {
        if ((CYCNT - t0) > TIMEOUT_CYC)
            return 0xFFFFFFFFu;
    }
    return I2C_STAT;
}

static u32 i2c_write(u32 bus, u32 speed, u32 addr, u32 sublen, u32 sub, u32 data)
{
    return i2c_xfer(C_BUS(bus) | speed | C_SUBLEN(sublen), addr, sub, data);
}

static u32 i2c_read(u32 bus, u32 speed, u32 addr, u32 sublen, u32 sub, u32 *data)
{
    u32 st = i2c_xfer(C_BUS(bus) | speed | C_SUBLEN(sublen) | C_RD, addr, sub, 0);
    if (st & ST_DONE)
        *data = I2C_RDATA & 0xFFu;
    return st;
}

static u32 i2c_probe(u32 bus, u32 speed, u32 addr)
{
    return i2c_xfer(C_BUS(bus) | speed | C_NODATA, addr, 0, 0);
}

/*-----------------------------------------------------------------------------
 * shared helpers
 *---------------------------------------------------------------------------*/
static u32 probe_cycles(u32 bus, u32 speed, u32 addr)
{
    u32 t0 = CYCNT;
    (void)i2c_probe(bus, speed, addr);
    return CYCNT - t0;
}

static u32 scan_bus(u32 bus, u32 *found, u32 max)
{
    u32 a, n = 0;
    for (a = 0x08u; a <= 0x77u; a++) {
        u32 st = i2c_probe(bus, 0u, a << 1);       /* 7 bit address in [7:1] */
        if ((st & ST_DONE) && !(st & ST_NACK)) {
            if (n < max)
                found[n] = a;
            n++;
        }
    }
    return n;
}

#ifndef BOARD_SCAN
/*-----------------------------------------------------------------------------
 * strict self checking test (Verilator)
 *---------------------------------------------------------------------------*/
static u32 fail_code;

static void fail(u32 code, const char *msg)
{
    fail_code = code;
    DMEM0 = 0xBAD00000u | code;
    puts_("FAIL ");
    putdec(code);
    putc_(' ');
    puts_(msg);
    puts_("\r\n");
    while (1)
        ;
}

static void expect_done_ack(u32 st, u32 code)
{
    if (st == 0xFFFFFFFFu) fail(code, "timeout");
    if (!(st & ST_DONE))    fail(code, "no done flag");
    if (st & ST_NACK)       fail(code, "unexpected nack");
}

static void expect_write_read(u32 bus, u32 speed, u32 addr, u32 sublen,
                              u32 sub, u32 data, u32 code)
{
    u32 st, rd = 0xEEu;
    st = i2c_write(bus, speed, addr, sublen, sub, data);
    expect_done_ack(st, code);
    st = i2c_read(bus, speed, addr, sublen, sub, &rd);
    expect_done_ack(st, code + 1);
    if (rd != (data & 0xFFu)) {
        puts_("  write ");
        puthex(sub); putc_('='); puthex(data);
        puts_(" read back "); puthex(rd);
        puts_("\r\n");
        fail(code + 2, "read back mismatch");
    }
}

void main(void)
{
    u32 st, rd, t100, t400, n, found[8];

    puts_("\r\n=== I2C self test ===\r\n");

    /* ---- 1. reset / idle state ------------------------------------ */
    st = I2C_STAT;
    if (st & ST_BUSY)     fail(1, "busy right after reset");
    if (!(st & ST_SDAI))  fail(2, "SDA is not pulled high");
    if (!(st & ST_SCLI))  fail(3, "SCL is not pulled high");

    /* ---- 2. address acknowledge / negative acknowledge ------------- */
    st = i2c_probe(0, 0, 0x2Bu << 1);
    expect_done_ack(st, 10);

    st = i2c_probe(0, 0, 0x33u << 1);
    if (st == 0xFFFFFFFFu) fail(20, "nack probe timeout");
    if (!(st & ST_NACK))   fail(21, "absent device was acknowledged");
    st = I2C_STAT;
    if (st & ST_BUSY)      fail(22, "bus busy after nack");
    if (!(st & ST_SDAI))   fail(23, "SDA not released after nack");

    /* ---- 3. camera SCCB: 16 bit sub address, two buses ------------- */
    expect_write_read(1, 0, 0x78u, 2, 0x300Au, 0x56u, 30);
    expect_write_read(1, 0, 0x78u, 2, 0x0000u, 0x5Au, 40);
    expect_write_read(1, 0, 0x78u, 2, 0xFFFFu, 0xA5u, 50);

    expect_write_read(1, 0, 0x78u, 2, 0x300Au, 0x11u, 60);
    expect_write_read(2, 0, 0x78u, 2, 0x300Au, 0x22u, 70);

    /* both cameras must keep their own copy of 0x300A */
    st = i2c_read(1, 0, 0x78u, 2, 0x300Au, &rd);
    expect_done_ack(st, 80);
    if (rd != 0x11u) fail(81, "camera 1 lost its register");
    st = i2c_read(2, 0, 0x78u, 2, 0x300Au, &rd);
    expect_done_ack(st, 82);
    if (rd != 0x22u) fail(83, "camera 2 lost its register");

    /* ---- 4. one byte sub address device (EEPROM on bus 0) ---------- */
    expect_write_read(0, 0, 0xA0u, 1, 0x0010u, 0xC3u, 90);
    st = i2c_read(0, 0, 0xA0u, 1, 0x0020u, &rd);
    expect_done_ack(st, 92);
    if (rd != 0x85u) fail(93, "eeprom init content wrong");

    /* ---- 5. 400 kHz mode ------------------------------------------ */
    expect_write_read(1, C_400K, 0x78u, 2, 0x300Bu, 0x5Au, 100);

    /* ---- 6. timing: 100 kHz must be ~4x slower than 400 kHz -------- */
    t100 = probe_cycles(1, 0, 0x78u);
    t400 = probe_cycles(1, C_400K, 0x78u);
    if (t100 <= 3u * t400 || t100 >= 5u * t400) {
        puts_("  t100="); putdec(t100);
        puts_(" t400="); putdec(t400);
        puts_("\r\n");
        fail(110, "SCL frequency ratio is not 4:1");
    }

    /* ---- 7. bus scan: only 0x3C on bus 1 -------------------------- */
    n = scan_bus(1, found, 8);
    if (n != 1u || found[0] != 0x3Cu) {
        puts_("  scan hits ");
        putdec(n);
        if (n) { putc_(' '); puthex(found[0]); }
        puts_("\r\n");
        fail(120, "bus scan result wrong");
    }

    /* ---- 8. bus fully released after all traffic ------------------ */
    st = I2C_STAT;
    if (st & ST_BUSY)     fail(130, "bus still busy at the end");
    if (!(st & ST_SDAI))  fail(131, "SDA stuck low at the end");
    if (!(st & ST_SCLI))  fail(132, "SCL stuck low at the end");

    puts_("I2C TEST PASS\r\n");
    DMEM0 = 0xDEADBEEFu;
    while (1)
        ;
}

#else  /* BOARD_SCAN */
/*-----------------------------------------------------------------------------
 * board bring-up test: no external device required.
 * The whole report is repeated every ~0.5 s so that a serial capture started
 * at any time sees a complete run.
 *---------------------------------------------------------------------------*/
static void board_report(void)
{
    u32 st, t100, t400, b, n, found[8], i;

    puts_("\r\n");
    puts_("===================================\r\n");
    puts_(" I2C / SCCB master board test\r\n");
    puts_(" base 0x10005000, buses 0/1/2\r\n");
    puts_("===================================\r\n");

    st = I2C_STAT;
    puts_("idle status = "); puthex(st); puts_("\r\n");
    if (st & ST_BUSY) {
        puts_("ERROR: engine busy after reset\r\n");
        DMEM0 = 0xBAD00001u;
        return;
    }
    puts_("SDA idle level = ");
    putdec((st & ST_SDAI) ? 1u : 0u);
    puts_(", SCL idle level = ");
    putdec((st & ST_SCLI) ? 1u : 0u);
    puts_("\r\n");

    t100 = probe_cycles(0, 0, 0x2Bu << 1);
    t400 = probe_cycles(0, C_400K, 0x2Bu << 1);
    puts_("one address probe: 100k = "); putdec(t100);
    puts_(" cycles, 400k = "); putdec(t400); puts_(" cycles\r\n");
    /* 10 SCL periods per probe: f = 10 * 111.48e6 / cycles */
    puts_("measured SCL: 100k mode ~ ");
    putdec(t100 ? (1114800000u / t100) : 0u);
    puts_(" Hz, 400k mode ~ ");
    putdec(t400 ? (1114800000u / t400) : 0u);
    puts_(" Hz\r\n");

    for (b = 0; b < 3u; b++) {
        n = scan_bus(b, found, 8);
        puts_("bus "); putdec(b); puts_(": ");
        if (n == 0u) {
            puts_("no device acknowledged");
        } else {
            for (i = 0; i < n && i < 8u; i++) {
                puthex(found[i] << 1);
                putc_(' ');
            }
        }
        puts_("\r\n");
    }

    st = I2C_STAT;
    if (!(st & ST_SDAI) || !(st & ST_SCLI) || (st & ST_BUSY)) {
        puts_("RESULT=FAIL (bus not released)\r\n");
        DMEM0 = 0xBAD00002u;
        return;
    }
    puts_("RESULT=PASS\r\n");
    DMEM0 = 0xDEADBEEFu;
}

void main(void)
{
    for (;;) {
        u32 t0;
        board_report();
        t0 = CYCNT;
        while ((CYCNT - t0) < 55000000u)   /* ~0.5 s at 111.48 MHz */
            ;
    }
}
#endif
