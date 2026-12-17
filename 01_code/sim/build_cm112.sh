#!/usr/bin/env bash
set -e
cd /root/cm112auto
CF="-O2 -march=rv32i -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -DPERFORMANCE_RUN=1 -ffunction-sections -fdata-sections -DEE_TICKS_PER_SEC=111480000U"
for f in core_main core_list_join core_matrix core_state core_util core_portme; do
  riscv64-unknown-elf-gcc $CF -c $f.c -o $f.o
done
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -c start.s -o start.o
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
  start.o core_main.o core_list_join.o core_matrix.o core_state.o core_util.o core_portme.o \
  -T test.ld -Wl,--gc-sections -lgcc -o cm112auto.elf
riscv64-unknown-elf-size cm112auto.elf
riscv64-unknown-elf-objcopy -O binary cm112auto.elf cm112auto.bin
python3 bin2hex.py cm112auto.bin cm112auto.hex
ls -l cm112auto.hex
