    .section .text.init,"ax",@progbits
    .globl _start
_start:
    lui     t0, 0x0
    lbu     t1, 0(t0)
    lui     t2, 0x10000
    sw      t1, 0(t2)
    lbu     t3, 3(t0)
    sw      t3, 4(t2)
    li      t4, 0xdeadbeef
    sw      t4, 8(t2)
1:  j       1b
