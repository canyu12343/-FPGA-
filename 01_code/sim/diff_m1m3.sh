#!/usr/bin/env bash
set -e
cd /root/lock2
cp /root/q7/vsrc/cpu_core_p200_m1.v vsrc/cpu_m1.v
cp /root/q7/vsrc/cpu_m3.v vsrc/cpu_m3.v
cp /root/lane1test/lane1.hex vsrc/imem.hex
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_pctrace.cpp" csrc/main_pctrace.cpp
for n in m1 m3; do
  rm -rf obj_d$n
  verilator --cc --exe --build --top-module tb_top --Mdir obj_d$n -Wno-fatal \
    +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
    vsrc/cpu_$n.v vsrc/tb_top.v csrc/main_pctrace.cpp csrc/stubs.cpp > /tmp/db_$n.log 2>&1 || { tail -8 /tmp/db_$n.log; exit 1; }
  timeout 20 ./obj_d$n/Vtb_top > out/d_$n.log 2> out/d_$n.err || true
done
wc -l out/d_m1.log out/d_m3.log
diff out/d_m1.log out/d_m3.log | head -20
