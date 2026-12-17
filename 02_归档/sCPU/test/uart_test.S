    .section .text.init,"ax",@progbits
    .globl _start
_start:
    lui     t0, 0x20000
    addi    t0, t0, 4
    lw      t1, 0(t0)
    lui     t2, 0x10000
    sw      t1, 0(t2)
    li      t3, 0xdeadbeef
    sw      t3, 8(t2)
1:  j       1b
