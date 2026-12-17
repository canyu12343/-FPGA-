#!/usr/bin/env bash
# inspect the WSL simulation environment
set -u
echo "=== /root/wip/sim ==="
ls -la /root/wip/sim
echo "=== test images ==="
ls -la /root/mdtest/*.hex 2>/dev/null
for d in /root/scpu_trap/test /root/lane1test /root/alu_test /root/simfix/test; do
  echo "-- $d"
  ls "$d"/*.hex 2>/dev/null | head
done
echo "=== toolchain ==="
which riscv64-unknown-elf-gcc python3 verilator
riscv64-unknown-elf-gcc --version | head -1
