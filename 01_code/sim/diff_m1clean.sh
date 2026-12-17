#!/usr/bin/env bash
set -e
cd /root/lock2
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/cpu_core_p200_m1.v" vsrc/cpu_m1clean.v
cp /root/q7/vsrc/cpu_m3.v vsrc/cpu_m3.v
cp /root/lane1test/lane1.hex vsrc/imem.hex
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_pctrace.cpp" csrc/main_pctrace.cpp
for n in m1clean m3; do
  rm -rf obj_e$n
  verilator --cc --exe --build --top-module tb_top --Mdir obj_e$n -Wno-fatal \
    +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
    vsrc/cpu_$n.v vsrc/tb_top.v csrc/main_pctrace.cpp csrc/stubs.cpp > /tmp/eb_$n.log 2>&1 || { tail -8 /tmp/eb_$n.log; exit 1; }
  timeout 20 ./obj_e$n/Vtb_top > out/e_$n.log 2> out/e_$n.err || true
done
wc -l out/e_m1clean.log out/e_m3.log
cat out/e_m1clean.err out/e_m3.err
diff out/e_m1clean.log out/e_m3.log | head -20
