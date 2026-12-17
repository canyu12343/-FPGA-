    .section .text
    .globl _start
_start:
    la    t0, handler
    csrw  mtvec, t0
    li    s0, 0
    li    a0, 0x10000002
    lh    a1, 0(a0)
    j     done
done:
    li    t0, 0xdeadbeef
    li    t1, 0x10000000
    sw    t0, 0(t1)
pass:
    j     pass
handler:
    csrr  t0, mcause
    li    t1, 0x10000000
    sw    t0, 0(t1)
    j     pass
