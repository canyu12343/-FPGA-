#!/usr/bin/env bash
set -e
rm -rf /root/cm105auto
cp -r /root/simfix/test /root/cm105auto
cd /root/cm105auto
sed -i 's/volatile ee_s32 seed4_volatile = 20;/volatile ee_s32 seed4_volatile = 0;/' core_portme.c
grep -n 'seed4_volatile' core_portme.c
CF="-O2 -march=rv32i -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -DPERFORMANCE_RUN=1 -ffunction-sections -fdata-sections -DEE_TICKS_PER_SEC=105468750U"
for f in core_main core_list_join core_matrix core_state core_util core_portme; do
  riscv64-unknown-elf-gcc $CF -c $f.c -o $f.o
  echo "OK $f"
done
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -c start.s -o start.o
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
  start.o core_main.o core_list_join.o core_matrix.o core_state.o core_util.o core_portme.o \
  -T test.ld -Wl,--gc-sections -lgcc -o cm105auto.elf
riscv64-unknown-elf-size cm105auto.elf
riscv64-unknown-elf-objcopy -O binary cm105auto.elf cm105auto.bin
python3 bin2hex.py cm105auto.bin cm105auto.hex
ls -l cm105auto.hex
