#!/usr/bin/env bash
# 构建 lane1 定向测试镜像
set -e
rm -rf /root/lane1test
mkdir -p /root/lane1test
cd /root/lane1test
cp /root/q7/test/test.ld .
cp /root/q7/test/bin2hex.py .
cp '/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/lane1_test.S' .
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
    lane1_test.S -T test.ld -o lane1.elf
riscv64-unknown-elf-objcopy -O binary -j .text -j .rodata -j .data lane1.elf lane1.bin
python3 bin2hex.py lane1.bin lane1.hex
ls -l lane1.hex
