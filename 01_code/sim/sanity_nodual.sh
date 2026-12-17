#!/usr/bin/env bash
# 性能对照：关掉 dual_ok，验证测量方法灵敏度
set -e
cd /root/q7
cp vsrc/cpu_core.v vsrc/cpu_nodual.v
python3 - <<'PY'
p = "/root/q7/vsrc/cpu_nodual.v"
s = open(p).read()
old = "    wire dual_ok = ifid_valid"
new = "    wire dual_ok = 1'b0 && ifid_valid"
assert old in s
open(p, "w").write(s.replace(old, new, 1))
print("patched")
PY
rm -rf obj_nd
verilator --cc --exe --build --top-module tb_top --Mdir obj_nd -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_nodual.v vsrc/tb_top.v csrc/main.cpp csrc/stubs.cpp > /dev/null 2>&1
timeout 90 ./obj_nd/Vtb_top > results/nodual.log 2>&1 || true
grep -E 'Total ticks|Iterations  |RESULT' results/nodual.log
