    .section .text
    .globl _start
_start:
    la    t0, handler
    csrw  mtvec, t0
    li    s0, 0
    li    a0, 0x10000001
    lh    a1, 0(a0)
    li    t0, 4
    bne   s0, t0, fail
    li    t0, 0xdeadbeef
    li    t1, 0x10000000
    sw    t0, 0(t1)
pass:
    j     pass
fail:
    li    t0, 0xbad0bad0
    li    t1, 0x10000000
    sw    t0, 0(t1)
    j     fail
handler:
    csrr  t0, mcause
    li    s0, 0
    addi  s0, t0, 0
    csrr  t1, mepc
    addi  t1, t1, 4
    csrw  mepc, t1
    mret
