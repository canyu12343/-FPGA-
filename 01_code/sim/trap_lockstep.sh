#!/usr/bin/env bash
set -e
cd /root/lock2
cp /root/q7/vsrc/cpu_p200s1.v vsrc/cpu_new.v
cp /root/scpu_trap/test/imem_trap.hex vsrc/imem.hex
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_pctrace.cpp" csrc/main_pctrace.cpp
sed 's/200000UL/100000UL/' csrc/main_pctrace.cpp > csrc/main_pctrace_t.cpp
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_trace_new.v" vsrc/tb_trace_new.v
rm -rf obj_tv2 obj_tnew
verilator --cc --exe --build --top-module tb_top --Mdir obj_tv2 -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_v2.v vsrc/tb_top.v csrc/main_pctrace_t.cpp csrc/stubs.cpp > /tmp/tv2.log 2>&1 || { tail -8 /tmp/tv2.log; exit 1; }
timeout 30 ./obj_tv2/Vtb_top > out/tv2.log 2> out/tv2.err || true
verilator --cc --exe --build --top-module tb_top --Mdir obj_tnew -Wno-fatal \
  +define=+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_new.v vsrc/tb_trace_new.v csrc/main_pctrace_t.cpp csrc/stubs.cpp > /tmp/tnew.log 2>&1 || { tail -8 /tmp/tnew.log; exit 1; }
timeout 30 ./obj_tnew/Vtb_top > out/tnew.log 2> out/tnew.err || true
wc -l out/tv2.log out/tnew.log
diff out/tv2.log out/tnew.log | head -16
