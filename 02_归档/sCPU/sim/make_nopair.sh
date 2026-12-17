#!/usr/bin/env bash
# 生成"禁用配对"变体（dual_ok 恒 0），保留 2 宽取指/队列结构
set -e
cd /root/q7
python3 "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_dual_v6.py" vsrc/cpu_p200s1.v vsrc/cpu_d1.v >/dev/null
python3 - <<'EOF'
p="/root/q7/vsrc/cpu_d1.v"
s=open(p).read()
import re
m=re.search(r"    wire dual_ok  = .*?!ld_stall;\n", s, re.S)
assert m, "dual_ok not found"
s = s[:m.start()] + "    wire dual_ok  = 1'b0;   // 硬件二分：禁用配对\n" + s[m.end():]
open(p,"w").write(s)
print("pairing disabled")
EOF
grep -n "wire dual_ok" vsrc/cpu_d1.v
