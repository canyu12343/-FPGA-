#!/usr/bin/env bash
set -e
cd /root/lock2
cp /root/q7/vsrc/cpu_core.v vsrc/cpu_v2.v
cp /root/q7/vsrc/cpu_p200s1.v vsrc/cpu_new.v
cp /root/simfix/test/coremark.hex vsrc/imem.hex
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_trace_new.v" vsrc/tb_trace_new.v
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_pctrace.cpp" csrc/main_pctrace.cpp
sed 's/200000UL/3000000UL/' csrc/main_pctrace.cpp > csrc/main_pctrace3.cpp
# v2 (existing tb_top.v from lock2 has dbg signals)
rm -rf obj_lv2
verilator --cc --exe --build --top-module tb_top --Mdir obj_lv2 -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_v2.v vsrc/tb_top.v csrc/main_pctrace3.cpp csrc/stubs.cpp > /tmp/lv2.log 2>&1 || { tail -8 /tmp/lv2.log; exit 1; }
timeout 60 ./obj_lv2/Vtb_top > out/lv2.log 2> out/lv2.err || true
# new core
rm -rf obj_lnew
verilator --cc --exe --build --top-module tb_top --Mdir obj_lnew -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_new.v vsrc/tb_trace_new.v csrc/main_pctrace3.cpp csrc/stubs.cpp > /tmp/lnew.log 2>&1 || { tail -8 /tmp/lnew.log; exit 1; }
timeout 60 ./obj_lnew/Vtb_top > out/lnew.log 2> out/lnew.err || true
wc -l out/lv2.log out/lnew.log
sed 's/^P[01] //' out/lv2.log > out/lv2pc.txt
sed 's/^P[01] //' out/lnew.log > out/lnewpc.txt
diff out/lv2pc.txt out/lnewpc.txt | head -12
