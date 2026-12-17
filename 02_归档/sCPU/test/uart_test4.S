    .section .text.init,"ax",@progbits
    .globl _start
_start:
    lui     t0, 0x20000
    li      t1, 0x41
    li      t2, 8
loop:
    beqz    t2, done
    sw      t1, 0(t0)
    addi    t2, t2, -1
poll:
    lw      t3, 4(t0)
    andi    t3, t3, 32
    beqz    t3, poll
    addi    t1, t1, 1
    j       loop
done:
    lui     t4, 0x10000
    li      t5, 0xdeadbeef
    sw      t5, 0(t4)
    sw      t2, 4(t4)
1:  j       1b
