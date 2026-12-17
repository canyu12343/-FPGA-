#!/usr/bin/env bash
set -e
cd /root/lock2
cp /root/q7/vsrc/cpu_core.v vsrc/cpu_v2.v
cp /root/q7/vsrc/cpu_m2.v vsrc/cpu_m2.v
cp /root/lane1test/lane1.hex vsrc/imem.hex
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_log3.cpp" csrc/main_log3.cpp
for n in v2 m2; do
  rm -rf obj_t$n
  verilator --cc --exe --build --top-module tb_top --Mdir obj_t$n -Wno-fatal \
    +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
    vsrc/cpu_$n.v vsrc/tb_top.v csrc/main_log3.cpp csrc/stubs.cpp > /tmp/b_$n.log 2>&1 || { tail -8 /tmp/b_$n.log; exit 1; }
  timeout 20 ./obj_t$n/Vtb_top > out/$n.log 2> out/$n.err || true
done
wc -l out/v2.log out/m2.log
python3 cmp_arch.py out/v2.log out/m2.log
