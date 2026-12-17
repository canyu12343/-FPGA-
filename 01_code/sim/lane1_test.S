    /* 第二套 LSU 定向测试：循环中的 load 与后向分支配对（branch, load）
       期望：PASS 时 dmem[0]=0xdeadbeef；失败时为 0xbad。 */
    .section .text.init,"ax",@progbits
    .globl _start
_start:
    lui     sp, 0x10004
    addi    sp, sp, -16
    lui     s0, 0x10000
    addi    s0, s0, 0x400          /* data base = 0x10000400 */
    li      t0, 0
    li      t1, 32

    /* data[i] = i*3 + 1 */
1:
    slli    t3, t0, 1
    add     t3, t3, t0
    addi    t3, t3, 1
    slli    t4, t0, 2
    add     t4, s0, t4
    sw      t3, 0(t4)
    addi    t0, t0, 1
    blt     t0, t1, 1b

    /* test1: sum(data[i])，load 在循环头，blt 在循环尾 */
    mv      a0, s0
    li      t0, 0
    li      s1, 0
2:
    lw      a1, 0(a0)
    add     s1, s1, a1
    addi    a0, a0, 4
    addi    t0, t0, 1
    blt     t0, t1, 2b
    li      t3, 1520
    bne     s1, t3, fail

    /* test2: load 后立即使用（前递/load-use） */
    mv      a0, s0
    li      t0, 0
    li      s1, 0
3:
    lw      a1, 0(a0)
    addi    a1, a1, 5
    add     s1, s1, a1
    addi    a0, a0, 4
    addi    t0, t0, 1
    blt     t0, t1, 3b
    li      t3, 1680
    bne     s1, t3, fail

    /* test3: lh/lhu/lb/lbu 在 lane1 上的符号扩展 */
    mv      a0, s0
    li      t0, 0
    li      s1, 0
4:
    lh      a1, 2(a0)
    add     s1, s1, a1
    addi    a0, a0, 4
    addi    t0, t0, 1
    blt     t0, t1, 4b
    bne     s1, zero, fail

    /* test4: load -> ALU -> 分支 的依赖链 */
    mv      a0, s0
    li      t0, 0
    li      s1, 0
5:
    lw      a1, 0(a0)
    slti    t3, a1, 200
    bnez    t3, 6f
    li      s1, 1
6:
    addi    a0, a0, 4
    addi    t0, t0, 1
    blt     t0, t1, 5b
    bnez    s1, fail

    /* test5: load -> store 数据依赖（store 在通道 0，数据来自 lane1 load） */
    mv      a0, s0
    li      t0, 0
7:
    lw      a1, 0(a0)
    sw      a1, 128(a0)
    addi    a0, a0, 4
    addi    t0, t0, 1
    blt     t0, t1, 7b
    mv      a0, s0
    li      t0, 0
8:
    lw      a1, 0(a0)
    lw      a2, 128(a0)
    bne     a1, a2, fail
    addi    a0, a0, 4
    addi    t0, t0, 1
    blt     t0, t1, 8b

    /* test6: jal 到「首指令是 load」的函数；返回目标是 load（ret+load 配对） */
    mv      a0, s0
    jal     ra, load_first
    lw      a2, 4(a0)              /* ret 的返回目标：与 ret 配对成 (ret, load) */
    li      t3, 4
    bne     a2, t3, fail
    li      t3, 1
    bne     a1, t3, fail

    /* test7: 嵌套调用，返回路径上连续 load */
    mv      a0, s0
    jal     ra, outer
    li      t3, 7
    bne     a3, t3, fail

    /* test8: 指针追逐（链表） */
    lui     s2, 0x10000
    addi    s2, s2, 0x500          /* node base */
    li      t0, 0
    li      t1, 16
9:                                 /* node[i].next = node[i+1] */
    slli    t3, t0, 3
    add     t3, s2, t3
    addi    t4, t3, 8
    sw      t4, 0(t3)
    addi    t4, t0, 1
    sw      t4, 4(t3)
    addi    t0, t0, 1
    blt     t0, t1, 9b
    slli    t3, t1, 3
    add     t3, s2, t3
    sw      zero, 0(t3)
    mv      a0, s2
    li      s1, 0
10:
    lw      a0, 0(a0)              /* 循环头 load（与后向分支配对） */
    beqz    a0, 11f
    lw      a1, 4(a0)
    add     s1, s1, a1
    j       10b
11:
    li      t3, 135
    bne     s1, t3, fail

pass:
    lui     t0, 0x10000
    li      t1, 0xdeadbeef
    sw      t1, 0(t0)
12:
    j       12b

fail:
    lui     t0, 0x10000
    li      t1, 0xbad
    sw      t1, 0(t0)
13:
    j       13b

load_first:
    lw      a1, 0(a0)
    ret

outer:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    jal     ra, middle
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

middle:
    lw      a3, 0(a0)
    addi    a3, a3, 6
    ret
