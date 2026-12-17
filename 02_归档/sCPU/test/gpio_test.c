typedef unsigned int uint32_t;

#define UART_BASE 0x20000000u
#define UART_THR  (*(volatile uint32_t *)(UART_BASE + 0x00u))
#define UART_LSR  (*(volatile uint32_t *)(UART_BASE + 0x04u))
#define GPIO_OUT  (*(volatile uint32_t *)0x20001000u)
#define GPIO_KEY  (*(volatile uint32_t *)0x20001004u)
#define MAGIC_ADDR (*(volatile uint32_t *)0x10000000u)

static void uart_putchar(char c)
{
    while ((UART_LSR & 0x20u) == 0u) { }
    UART_THR = (uint32_t)(unsigned char)c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putchar(*s++);
}

static void uart_puthex(uint32_t v)
{
    static const char d[] = "0123456789abcdef";
    int i;
    uart_puts("0x");
    for (i = 28; i >= 0; i -= 4)
        uart_putchar(d[(v >> i) & 0xfu]);
}

int main(void)
{
    uint32_t rd1, keyv, rd2;

    GPIO_OUT = 0xA5u;
    rd1 = GPIO_OUT;                 /* expect 0x000000a5 */
    keyv = GPIO_KEY;                /* expect 0x00000001 (key held high) */

    GPIO_OUT = 0x5Au;
    rd2 = GPIO_OUT;                 /* expect 0x0000005a */

    uart_puts("GPIO LED readback1 "); uart_puthex(rd1); uart_puts("\n");
    uart_puts("GPIO key value     "); uart_puthex(keyv); uart_puts("\n");
    uart_puts("GPIO LED readback2 "); uart_puthex(rd2); uart_puts("\n");

    if ((rd1 == 0xA5u) && (keyv == 1u) && (rd2 == 0x5Au))
        uart_puts("GPIO TEST PASS\n");
    else
        uart_puts("GPIO TEST FAIL\n");

    MAGIC_ADDR = 0xdeadbeefu;
    for (;;) { }
}
