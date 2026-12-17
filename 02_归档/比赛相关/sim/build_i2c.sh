#!/usr/bin/env bash
# =============================================================================
# build_i2c.sh -- build the I2C test firmware + Verilator model and run it
#   usage: bash sim/build_i2c.sh [max_cycles]
# The authoritative RTL lives in /mnt/d/scpu_d1/vsrc; it is copied into the
# Verilator work tree first so simulation always matches synthesis.
# =============================================================================
set -e
Q=/root/q7                              # Verilator 工作目录
S="$(cd "$(dirname "$0")" && pwd)"       # 比赛相关/sim
D="$S/../rtl"                           # 比赛相关/rtl
C="$S/../../sCPU/rtl"                   # CPU 来自 sCPU
W=/root/i2ctest
MAXC=${1:-20000000}

echo "== 1. sync RTL from D:/scpu_d1/vsrc =="
cp "$D/soc_top.v"    "$Q/vsrc/soc_top.v"
cp "$D/i2c_master.v" "$Q/vsrc/i2c_master.v"
cp "$C/cpu_core.v"   "$Q/vsrc/cpu_core.v"
cp "$C/uart.v"       "$Q/vsrc/uart.v"
cp "$C/gpio.v"       "$Q/vsrc/gpio.v"
cp "$S/tb_i2c.v" "$Q/tb_i2c.v"
cp "$S/i2c_slave_model.v" "$Q/i2c_slave_model.v"
cp "$S/pll45_sim_stub.v" "$Q/pll45_sim_stub.v"

echo "== 2. build firmware =="
mkdir -p $W
cd $W
cp "$S/i2c_test.c" .
cp $Q/test/start.s $Q/test/test.ld $Q/test/bin2hex.py .
CF="-O2 -march=rv32im -mabi=ilp32 -ffreestanding -fno-builtin -nostdlib -nostartfiles -Wall -Wextra"

build_img () {   # $1 extra flags, $2 image name
  riscv64-unknown-elf-gcc $CF $1 -c i2c_test.c -o $2.o
  riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
      start.o $2.o -T test.ld -Wl,--gc-sections -lgcc -o $2.elf
  riscv64-unknown-elf-objcopy -O binary -j .text -j .rodata -j .data $2.elf $2.bin
  python3 bin2hex.py $2.bin $2.hex >/dev/null
  riscv64-unknown-elf-size $2.elf | tail -1
}

riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -c start.s -o start.o
build_img "" i2c_test
build_img "-DBOARD_SCAN" i2c_board

echo "== 3. verilator build =="
cd $Q
rm -rf obj_i2c
verilator --cc --exe --build --top-module tb_top --Mdir obj_i2c -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_core.v vsrc/i2c_master.v tb_i2c.v i2c_slave_model.v pll45_sim_stub.v \
  csrc/main_dv.cpp csrc/stubs.cpp > /tmp/v_i2c.log 2>&1 \
  || { echo "VERILATOR BUILD FAILED"; tail -40 /tmp/v_i2c.log; exit 1; }
echo "   build ok"

echo "== 4. run self checking test =="
cp $W/i2c_test.hex $Q/vsrc/imem.hex
timeout 600 ./obj_i2c/Vtb_top +maxc=$MAXC
