    .section .text.init,"ax",@progbits
    .globl _start
_start:
    lui     t0, 0x20000
    li      t1, 0x41
    sw      t1, 0(t0)          # write 'A' to THR
    addi    t2, t0, 4          # LSR
1:  lw      t3, 0(t2)
    andi    t3, t3, 32
    beqz    t3, 1b
    lui     t4, 0x10000
    sw      t3, 0(t4)          # magic = 0x20
    li      t5, 0xdeadbeef
    sw      t5, 8(t4)
2:  j       2b
