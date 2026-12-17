#!/usr/bin/env bash
set -e
cd /root/simfix/test
CF="-O2 -march=rv32i -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -DPERFORMANCE_RUN=1 -ffunction-sections -fdata-sections -DEE_TICKS_PER_SEC=100000000U"
for f in core_main core_list_join core_matrix core_state core_util core_portme; do
  riscv64-unknown-elf-gcc $CF -c $f.c -o ${f}_100.o
  echo "OK $f"
done
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -c start.s -o start_100.o
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
  start_100.o core_main_100.o core_list_join_100.o core_matrix_100.o \
  core_state_100.o core_util_100.o core_portme_100.o \
  -T test.ld -Wl,--gc-sections -lgcc -o coremark100.elf
riscv64-unknown-elf-size coremark100.elf
riscv64-unknown-elf-objcopy -O binary coremark100.elf coremark100.bin
python3 bin2hex.py coremark100.bin coremark100.hex
ls -l coremark100.hex coremark100.elf
