    /* 纯 ALU 配对定向测试（无访存，除最后 dump）
       20 条独立 ALU 链、每次循环 20 条互不相关指令 -> 最大配对机会
       全程覆盖 R/I 型全部 10 种 ALU 操作。
       结果：x5..x24 存到 0x10000020 起（dmem[8..27]），最后写 0xdeadbeef 到 0x10000000。
       判据：与单发版逐字相等。 */
    .section .text.init,"ax",@progbits
    .globl _start
_start:
    li      x5, 1
    li      x6, 2
    li      x7, 3
    li      x8, 4
    li      x9, 5
    li      x10, 6
    li      x11, 7
    li      x12, 8
    li      x13, 9
    li      x14, 10
    li      x15, 11
    li      x16, 12
    li      x17, 13
    li      x18, 14
    li      x19, 15
    li      x20, 16
    li      x21, 17
    li      x22, 18
    li      x23, 19
    li      x24, 20
    li      x25, 3          /* 操作数 reg A */
    li      x26, 1          /* 操作数 reg B */
    li      x27, 7          /* 操作数 reg C */
    li      x28, 0          /* 循环计数 */
    li      x29, 64         /* 迭代次数 */
    lui     x30, 0x10000    /* 数据基址 */
    addi    x30, x30, 0x20
1:
    addi    x5,  x5,  3
    add     x6,  x6,  x25
    sub     x7,  x7,  x26
    and     x8,  x8,  x27
    or      x9,  x9,  x25
    xor     x10, x10, x26
    sll     x11, x11, x25
    srl     x12, x12, x25
    sra     x13, x13, x25
    slt     x14, x14, x26
    sltu    x15, x15, x27
    addi    x16, x16, -7
    andi    x17, x17, 0x0f
    ori     x18, x18, 0x100
    xori    x19, x19, 0x5a
    slti    x20, x20, 100
    sltiu   x21, x21, 100
    slli    x22, x22, 1
    srli    x23, x23, 1
    srai    x24, x24, 1
    addi    x28, x28, 1
    bne     x28, x29, 1b

    /* dump x5..x24 -> 0x10000020 .. */
    sw      x5,  0(x30)
    sw      x6,  4(x30)
    sw      x7,  8(x30)
    sw      x8,  12(x30)
    sw      x9,  16(x30)
    sw      x10, 20(x30)
    sw      x11, 24(x30)
    sw      x12, 28(x30)
    sw      x13, 32(x30)
    sw      x14, 36(x30)
    sw      x15, 40(x30)
    sw      x16, 44(x30)
    sw      x17, 48(x30)
    sw      x18, 52(x30)
    sw      x19, 56(x30)
    sw      x20, 60(x30)
    sw      x21, 64(x30)
    sw      x22, 68(x30)
    sw      x23, 72(x30)
    sw      x24, 76(x30)
    li      x31, 0xdeadbeef
    lui     x30, 0x10000
    sw      x31, 0(x30)
2:  j       2b
