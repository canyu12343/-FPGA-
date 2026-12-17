    /* RV32IM 定向自检 v2：失败时 dmem[0] = 失败编号（十六进制看第几项）
       通过：dmem[0]=0xdeadbeef
       编号�? mul 2 mulneg 3 mulh 4 mulhu 5 mulhsu 6 div 7 rem 8 divu 9 remu
             0xa div0 0xb rem0 0xc ovf 0xd ovfrem 0xe divu0
             0x15 mul-loop 0x16 div-loop 0x17 rem-loop 0x18 chain */
    .section .text.init,"ax",@progbits
    .globl _start
_start:
    lui     sp, 0x10004
    addi    sp, sp, -16
    lui     s0, 0x10000

    li      t6, 1
    li      a0, 12345
    li      a1, 6789
    mul     a2, a0, a1
    li      a3, 83810205
    bne     a2, a3, fail

    li      t6, 2
    li      a0, -7
    li      a1, 6
    mul     a2, a0, a1
    li      a3, -42
    bne     a2, a3, fail

    li      t6, 3
    mulh    a2, a0, a1
    li      a3, -1
    bne     a2, a3, fail

    li      t6, 4
    li      a0, -1
    li      a1, -1
    mulhu   a2, a0, a1
    li      a3, -2
    bne     a2, a3, fail

    li      t6, 5
    mulhsu  a2, a0, a1
    li      a3, -1
    bne     a2, a3, fail

    li      t6, 6
    li      a0, -7
    li      a1, 2
    div     a2, a0, a1
    li      a3, -3
    bne     a2, a3, fail

    li      t6, 7
    rem     a2, a0, a1
    li      a3, -1
    bne     a2, a3, fail

    li      t6, 8
    li      a0, -1
    li      a1, 2
    divu    a2, a0, a1
    li      a3, 0x7fffffff
    bne     a2, a3, fail

    li      t6, 9
    remu    a2, a0, a1
    li      a3, 1
    bne     a2, a3, fail

    li      t6, 0xa
    li      a0, -7
    li      a1, 0
    div     a2, a0, a1
    li      a3, -1
    bne     a2, a3, fail

    li      t6, 0xb
    rem     a2, a0, a1
    li      a3, -7
    bne     a2, a3, fail

    li      t6, 0xc
    li      a0, 0x80000000
    li      a1, -1
    div     a2, a0, a1
    li      a3, 0x80000000
    bne     a2, a3, fail

    li      t6, 0xd
    rem     a2, a0, a1
    li      a3, 0
    bne     a2, a3, fail

    li      t6, 0xe
    li      a0, -1
    li      a1, 0
    divu    a2, a0, a1
    li      a3, -1
    bne     a2, a3, fail

    li      t6, 0x15
    li      t0, 0
    li      t1, 0
    li      t2, 20
1:
    mul     t3, t1, t1
    add     t0, t0, t3
    addi    t1, t1, 1
    blt     t1, t2, 1b
    li      a3, 2470
    bne     t0, a3, fail

    li      t6, 0x16
    li      t0, 0
    li      t1, 0
2:
    mul     t3, t1, t1
    div     t4, t3, t2
    add     t0, t0, t4
    addi    t1, t1, 1
    blt     t1, t2, 2b
    li      a3, 117
    bne     t0, a3, fail

    li      t6, 0x17
    li      t0, 0
    li      t1, 0
3:
    mul     t3, t1, t1
    remu    t4, t3, t2
    add     t0, t0, t4
    addi    t1, t1, 1
    blt     t1, t2, 3b
    li      a3, 130
    bne     t0, a3, fail

    li      t6, 0x18
    li      t0, 7
    li      t1, 3
    mul     t2, t0, t1
    div     t3, t2, t1
    mul     t4, t3, t2
    divu    t5, t4, t0
    li      a3, 21
    bne     t5, a3, fail

    li      t0, 0xdeadbeef
    sw      t0, 0(s0)
9:  j       9b

fail:
    sw      t6, 0(s0)
    sw      a2, 4(s0)
8:  j       8b
