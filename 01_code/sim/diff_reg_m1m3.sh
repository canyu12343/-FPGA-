#!/usr/bin/env bash
set -e
cd /root/lock2
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/cpu_core_p200_m1.v" vsrc/cpu_m1clean.v
cp /root/q7/vsrc/cpu_m3.v vsrc/cpu_m3.v
cp /root/lane1test/lane1.hex vsrc/imem.hex
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_log3.cpp" csrc/main_log3.cpp
for n in m1clean m3; do
  rm -rf obj_f$n
  verilator --cc --exe --build --top-module tb_top --Mdir obj_f$n -Wno-fatal \
    +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
    vsrc/cpu_$n.v vsrc/tb_top.v csrc/main_log3.cpp csrc/stubs.cpp > /tmp/fb_$n.log 2>&1 || { tail -8 /tmp/fb_$n.log; exit 1; }
  timeout 20 ./obj_f$n/Vtb_top > out/f_$n.log 2> out/f_$n.err || true
done
wc -l out/f_m1clean.log out/f_m3.log
python3 cmp_arch.py out/f_m1clean.log out/f_m3.log
