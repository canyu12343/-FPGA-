#!/usr/bin/env bash
# 实验 A：去掉 lane0 load-use 气泡（依赖 !mem_freeze 的异常/重定向门控）
set -e
cd /root/q7
cp vsrc/cpu_core.v vsrc/cpu_nostall.v
python3 - <<'PY'
p = "/root/q7/vsrc/cpu_nostall.v"
s = open(p).read()
old = "    wire load_use_stall  = load_use_stall0;"
new = "    wire load_use_stall  = 1'b0; // EXPERIMENT: 去掉 lane0 load-use 气泡"
assert old in s, old
open(p, "w").write(s.replace(old, new, 1))
print("patched nostall")
PY
rm -rf obj_ns
verilator --cc --exe --build --top-module tb_top --Mdir obj_ns -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_nostall.v vsrc/tb_prof.v csrc/main_prof.cpp csrc/stubs.cpp > /tmp/ns_build.log 2>&1 || { tail -20 /tmp/ns_build.log; exit 1; }
timeout 60 ./obj_ns/Vtb_top > results/nostall.log 2>&1 || true
grep -E 'Total ticks|Iterations  |crcfinal|RESULT' results/nostall.log || true
grep -E '^cycles|^mispredict|^cycles:' results/nostall.log || true
