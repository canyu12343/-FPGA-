#!/usr/bin/env bash
set -e
cd /root/lock2
cp /root/q7/vsrc/cpu_core.v vsrc/cpu_v2.v
cp /root/q7/vsrc/cpu_m2.v vsrc/cpu_m2.v
cp /root/lane1test/lane1.hex vsrc/imem.hex
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_pctrace.cpp" csrc/main_pctrace.cpp
for n in v2 m2; do
  rm -rf obj_p$n
  verilator --cc --exe --build --top-module tb_top --Mdir obj_p$n -Wno-fatal \
    +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
    vsrc/cpu_$n.v vsrc/tb_top.v csrc/main_pctrace.cpp csrc/stubs.cpp > /tmp/pb_$n.log 2>&1 || { tail -8 /tmp/pb_$n.log; exit 1; }
  timeout 20 ./obj_p$n/Vtb_top > out/pc_$n.log 2> out/pc_$n.err || true
done
wc -l out/pc_v2.log out/pc_m2.log
diff out/pc_v2.log out/pc_m2.log | head -30
