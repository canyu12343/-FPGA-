    .section .text.init,"ax",@progbits
    .globl _start
_start:
    la      t0, handler
    csrw    mtvec, t0
    lui     t0, 0x20002
    addi    t1, zero, 100
    sw      t1, 8(t0)
    sw      zero, 12(t0)
    addi    t1, zero, 0x80
    csrw    mie, t1
    addi    t1, zero, 0x8
    csrw    mstatus, t1
    li      t2, 0
loop:
    addi    t2, t2, 1
    li      t3, 5000
    blt     t2, t3, loop
    csrw    mstatus, zero
    lui     t4, 0x10000
    lw      t5, 4(t4)
    sw      t5, 0(t4)
    li      t6, 0xdeadbeef
    sw      t6, 8(t4)
1:  j       1b

handler:
    lui     t3, 0x10000
    lw      t4, 4(t3)
    addi    t4, t4, 1
    sw      t4, 4(t3)
    lui     t3, 0x20002
    lw      t4, 8(t3)
    addi    t4, t4, 100
    sw      t4, 8(t3)
    sw      zero, 12(t3)
    mret
