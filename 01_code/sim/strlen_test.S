    .section .text.init,"ax",@progbits
    .globl _start
_start:
    la      a0, msg
    li      a1, 0
1:  lbu     a2, 0(a0)
    beqz    a2, 2f
    addi    a0, a0, 1
    addi    a1, a1, 1
    j       1b
2:  lui     t0, 0x10000
    sw      a1, 0(t0)
    li      t1, 0xdeadbeef
    sw      t1, 4(t0)
3:  j       3b

    .section .rodata
msg:
    .asciz "HelloCoreMark"
