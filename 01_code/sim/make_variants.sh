#!/usr/bin/env bash
# 生成只允许 lane1 load / 只允许 lane1 store 的变体并仿真
set -e
cd /root/q7

make_variant() {
  local name=$1
  local tag=$2
  cp vsrc/cpu_core.v vsrc/cpu_$name.v
  python3 - "$name" "$tag" <<'PYEOF'
import sys
name, tag = sys.argv[1], sys.argv[2]
p = f"/root/q7/vsrc/cpu_{name}.v"
s = open(p).read()
old = "!c1_mem_raw && !c1_raw_ex_mem && ((!c1_is_load) || (c1_rd != 5'd0)) &&"
new = old + f" (c1_is_{tag}) &&"
assert old in s, "pattern not found"
open(p, "w").write(s.replace(old, new, 1))
print("patched", p)
PYEOF
  rm -rf obj_$name
  verilator --cc --exe --build --top-module tb_top --Mdir obj_$name -Wno-fatal \
    +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
    vsrc/cpu_$name.v vsrc/tb_top.v csrc/main.cpp csrc/stubs.cpp > /dev/null 2>&1
  echo "=== RUN $name ==="
  timeout 60 ./obj_$name/Vtb_top > results/$name.log 2>&1 || true
  tail -4 results/$name.log
  grep -E 'crcfinal|RESULT|Iterations  ' results/$name.log || true
}

make_variant ldonly load
make_variant stonly store
