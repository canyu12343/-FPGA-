OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 32K
    RAM   (rwx) : ORIGIN = 0x10000000, LENGTH = 16K
}

SECTIONS
{
    /* 指令和只读常量位于 Flash，启动入口必须是镜像第一个代码段。 */
    .text :
    {
        . = ALIGN(4);
        KEEP(*(.text.init))
        *(.text .text.*)
        . = ALIGN(4);
    } > FLASH

    .rodata :
    {
        . = ALIGN(4);
        *(.rodata .rodata.*)
        *(.srodata .srodata.*)
        . = ALIGN(4);
    } > FLASH

    /* .data 的运行地址在 RAM，加载映像地址位于 Flash；bin 必须包含它。 */
    .data : ALIGN(4)
    {
        __data_start = .;
        *(.sdata .sdata.*)
        *(.data .data.*)
        . = ALIGN(4);
        __data_end = .;
    } > RAM AT> FLASH
    __data_load_start = LOADADDR(.data);

    /* .bss 不占用 Flash 镜像，由启动代码按字清零。 */
    .bss (NOLOAD) : ALIGN(4)
    {
        . = ALIGN(4);
        __bss_start = .;
        *(.sbss .sbss.*)
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > RAM

    /* 小数据区使用 gp 相对寻址，启动代码必须初始化 gp。 */
    __global_pointer$ = ORIGIN(RAM) + 0x800;
    /* 0x10003FFC 为只读周期计数器，留出最后 16 字节，确保栈顶对齐。 */
    __stack_top = ORIGIN(RAM) + LENGTH(RAM) - 16;
    __ram_end = ORIGIN(RAM) + LENGTH(RAM);

    /DISCARD/ :
    {
        *(.comment)
        *(.eh_frame .eh_frame.*)
        *(.riscv.attributes)
    }

    ASSERT((__data_start & 3) == 0, ".data 起始地址未按 4 字节对齐")
    ASSERT((__data_end & 3) == 0, ".data 结束地址未按 4 字节对齐")
    ASSERT((__bss_start & 3) == 0, ".bss 起始地址未按 4 字节对齐")
    ASSERT(__bss_end <= __stack_top - 1024,
           "RAM 不足：.data/.bss 后至少需要保留 1KB 栈空间")
    ASSERT(LOADADDR(.data) + SIZEOF(.data) <= ORIGIN(FLASH) + LENGTH(FLASH),
           "Flash 不足：代码、只读常量和 .data 加载镜像超过 32KB")
}
