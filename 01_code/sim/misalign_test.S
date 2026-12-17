    .section .text
    .globl _start
_start:
    la    t0, handler
    csrw  mtvec, t0
    li    s0, 0               # recorded causes
    li    s1, 0

    # misaligned load: cause 4
    li    a0, 0x10000002
    lh    a1, 0(a0)

    # misaligned store: cause 6
    li    a0, 0x10000002
    li    a1, 0x1234
    sh    a1, 0(a0)

    # expected: s0=4, s1=6
    li    t0, 4
    bne   s0, t0, fail
    li    t0, 6
    bne   s1, t0, fail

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
    li    t1, 4
    beq   t0, t1, rec4
    li    t1, 6
    beq   t0, t1, rec6
    j     skip
rec4:
    li    s0, 4
    j     skip
rec6:
    li    s1, 6
skip:
    csrr  t0, mepc
    addi  t0, t0, 4
    csrw  mepc, t0
    mret
