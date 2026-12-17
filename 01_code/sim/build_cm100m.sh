#!/usr/bin/env bash
# 100MHz 版 CoreMark auto 镜像（EE_TICKS_PER_SEC = 100 000 000）
set -e
cd /root/cm112auto
CF="-O2 -march=rv32i -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -DPERFORMANCE_RUN=1 -ffunction-sections -fdata-sections -DEE_TICKS_PER_SEC=100000000U"
for f in core_main core_list_join core_matrix core_state core_util core_portme; do
  riscv64-unknown-elf-gcc $CF -c $f.c -o ${f}_100m.o
done
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -c start.s -o start_100m.o
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
  start_100m.o core_main_100m.o core_list_join_100m.o core_matrix_100m.o core_state_100m.o core_util_100m.o core_portme_100m.o \
  -T test.ld -Wl,--gc-sections -lgcc -o cm100mauto.elf
riscv64-unknown-elf-objcopy -O binary cm100mauto.elf cm100mauto.bin
python3 bin2hex.py cm100mauto.bin cm100mauto.hex
ls -l cm100mauto.hex
