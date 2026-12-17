#!/usr/bin/env bash
# v7(队列修好) + 关闭配对：验证队列修复是否解决硬件问题，并隔离 lane1
set -e
cd /root/q7
python3 "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_dual_v6.py" vsrc/cpu_p200s1.v vsrc/cpu_d1.v >/dev/null
python3 "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_dual_v7_qbank.py" vsrc/cpu_d1.v vsrc/cpu_d1b.v >/dev/null
python3 - <<'EOF'
p="/root/q7/vsrc/cpu_d1b.v"
s=open(p).read()
import re
m=re.search(r"    wire dual_ok  = d_valid .*?!ld_stall;\n", s, re.S)
assert m, "dual_ok not found"
s = s[:m.start()] + "    wire dual_ok  = 1'b0;   // 硬件二分：禁用配对\n" + s[m.end():]
open(p,"w").write(s)
print("v7 + pairing disabled")
EOF
grep -n "wire dual_ok" vsrc/cpu_d1b.v
cp vsrc/cpu_d1b.v /mnt/d/scpu_d1/vsrc/cpu_core.v
