#!/usr/bin/env bash
# 构建固定迭代次数（seed4=20）的 CoreMark 仿真镜像，便于锁步对比/快速回归
set -e
rm -rf /root/simfix
mkdir -p /root/simfix
cp -r /root/q7/test /root/simfix/test
cd /root/simfix
sed -i 's/volatile ee_s32 seed4_volatile = 0;/volatile ee_s32 seed4_volatile = 20;/' test/core_portme.c

CF="-O2 -march=rv32i -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -Itest -DPERFORMANCE_RUN=1 -ffunction-sections -fdata-sections"
for f in core_main core_list_join core_matrix core_state core_util core_portme; do
  riscv64-unknown-elf-gcc $CF -c test/$f.c -o test/$f.o
done
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -c test/start.s -o test/start.o
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
  test/start.o test/core_main.o test/core_list_join.o test/core_matrix.o \
  test/core_state.o test/core_util.o test/core_portme.o \
  -T test/test.ld -Wl,--gc-sections -lgcc -o test/coremark.elf
riscv64-unknown-elf-objcopy -O binary -j .text -j .rodata -j .data test/coremark.elf test/coremark.bin
python3 test/bin2hex.py test/coremark.bin test/coremark.hex
wc -l test/coremark.hex
