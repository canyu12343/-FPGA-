#!/usr/bin/env bash
# 编译一个测试 .S -> hex（rv32i, 链接到 0 起始 flash + 0x10000000 RAM）
set -e
S="$1"
OUTDIR="${2:-/root/alu_test}"
mkdir -p "$OUTDIR"
base=$(basename "$S" .S)
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -c "$S" -o "$OUTDIR/$base.o"
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
    "$OUTDIR/$base.o" -T /root/lane1test/test.ld -o "$OUTDIR/$base.elf"
riscv64-unknown-elf-objcopy -O binary "$OUTDIR/$base.elf" "$OUTDIR/$base.bin"
python3 /root/lane1test/bin2hex.py "$OUTDIR/$base.bin" "$OUTDIR/$base.hex"
riscv64-unknown-elf-objdump -d "$OUTDIR/$base.elf" | head -40
ls -l "$OUTDIR/$base.hex"
