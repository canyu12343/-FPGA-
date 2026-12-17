#!/usr/bin/env bash
set -e
rm -rf /root/cm108auto
cp -r /root/cm105auto /root/cm108auto
cd /root/cm108auto
sed -i 's/105468750U/108000000U/' core_portme.c
grep -n 'EE_TICKS_PER_SEC' core_portme.h | head -2
CF="-O2 -march=rv32i -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -DPERFORMANCE_RUN=1 -ffunction-sections -fdata-sections -DEE_TICKS_PER_SEC=108000000U"
for f in core_main core_list_join core_matrix core_state core_util core_portme; do
  riscv64-unknown-elf-gcc $CF -c $f.c -o $f.o
done
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -c start.s -o start.o
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
  start.o core_main.o core_list_join.o core_matrix.o core_state.o core_util.o core_portme.o \
  -T test.ld -Wl,--gc-sections -lgcc -o cm108auto.elf
riscv64-unknown-elf-size cm108auto.elf
riscv64-unknown-elf-objcopy -O binary cm108auto.elf cm108auto.bin
python3 bin2hex.py cm108auto.bin cm108auto.hex
ls -l cm108auto.hex
