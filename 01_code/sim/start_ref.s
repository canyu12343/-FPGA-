    .section .text.init,"ax",@progbits
    .globl _start
    .type _start, @function

_start:
    /* 初始化 gp；关闭本条指令的 gp 松弛，避免尚未设置 gp 时被改写。 */
    .option push
    .option norelax
    la      gp, __global_pointer$
    .option pop

    /* cycle counter 占用 0x10003FFC；栈顶避开它并保持 16 字节对齐。 */
    lui     sp, 0x10004
    addi    sp, sp, -16

    /* 将 Flash 中的初始化数据复制到 RAM。链接脚本保证边界按字对齐。 */
    la      t0, __data_load_start
    la      t1, __data_start
    la      t2, __data_end
1:
    bgeu    t1, t2, 2f
    lw      t3, 0(t0)
    sw      t3, 0(t1)
    addi    t0, t0, 4
    addi    t1, t1, 4
    j       1b

    /* 清零 .bss，初始化静态存储期的零初始化对象。 */
2:
    la      t0, __bss_start
    la      t1, __bss_end
3:
    bgeu    t0, t1, 4f
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       3b

4:
    call    main
5:
    j       5b

    .size _start, .-_start
