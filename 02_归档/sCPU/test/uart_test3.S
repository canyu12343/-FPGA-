    .section .text.init,"ax",@progbits
    .globl _start
_start:
    lui     a3, 0x20000
    li      a0, 0
    lui     t1, 0x20000
    addi    a3, a3, 4
    lw      a4, 0(a3)
    lui     t2, 0x10000
    sw      a4, 0(t2)
    li      t3, 0xdeadbeef
    sw      t3, 8(t2)
1:  j       1b
