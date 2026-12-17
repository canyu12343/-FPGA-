#!/usr/bin/env bash
# 生成指定 tick 频率的 CoreMark auto 镜像：build_cm_ticks.sh <hz>
set -e
HZ=${1:?hz}
cd /root/cm112auto
CF="-O2 -march=rv32i -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -DPERFORMANCE_RUN=1 -ffunction-sections -fdata-sections -DEE_TICKS_PER_SEC=${HZ}U"
for f in core_main core_list_join core_matrix core_state core_util core_portme; do
  riscv64-unknown-elf-gcc $CF -c $f.c -o ${f}_t.o
done
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -c start.s -o start_t.o
riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
  start_t.o core_main_t.o core_list_join_t.o core_matrix_t.o core_state_t.o core_util_t.o core_portme_t.o \
  -T test.ld -Wl,--gc-sections -lgcc -o cm_t.elf
riscv64-unknown-elf-objcopy -O binary cm_t.elf cm_t.bin
python3 bin2hex.py cm_t.bin cm_t.hex
cp cm_t.hex "/mnt/d/scpu_d1/vsrc/imem.hex"
echo "image for ${HZ} Hz written to D:/scpu_d1/vsrc/imem.hex"
