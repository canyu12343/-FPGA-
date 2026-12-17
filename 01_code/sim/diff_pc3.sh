#!/usr/bin/env bash
set -e
cd /root/lock2
cp /root/q7/vsrc/cpu_core.v vsrc/cpu_v2.v
cp /root/q7/vsrc/cpu_m2.v vsrc/cpu_m2.v
cp /root/simfix/test/coremark.hex vsrc/imem.hex
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_pctrace.cpp" csrc/main_pctrace.cpp
sed 's/200000UL/2000000UL/' csrc/main_pctrace.cpp > csrc/main_pctrace2.cpp
for n in v2 m2; do
  rm -rf obj_pp$n
  verilator --cc --exe --build --top-module tb_top --Mdir obj_pp$n -Wno-fatal \
    +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
    vsrc/cpu_$n.v vsrc/tb_top.v csrc/main_pctrace2.cpp csrc/stubs.cpp > /tmp/ppb_$n.log 2>&1 || { tail -8 /tmp/ppb_$n.log; exit 1; }
  timeout 90 ./obj_pp$n/Vtb_top > out/pp_$n.log 2> out/pp_$n.err || true
done
wc -l out/pp_v2.log out/pp_m2.log
diff out/pp_v2.log out/pp_m2.log | head -16
