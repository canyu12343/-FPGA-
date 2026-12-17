#!/usr/bin/env bash
# 生成「单发」和「仅 lane1 访存」两个变体，用于严格锁步对比
set -e
cd /root/q7
cp vsrc/cpu_core.v vsrc/cpu_single.v
cp vsrc/cpu_core.v vsrc/cpu_lane1only.v
python3 - <<'PYEOF'
def patch(path, disable_dual, disable_swap, disable_mem1):
    s = open(path).read()
    reps = []
    if disable_dual:
        reps.append(("    wire dual_ok = ifid_valid", "    wire dual_ok = 1'b0 && ifid_valid"))
    if disable_swap:
        reps.append(("    wire        swap_ok = ifid_valid", "    wire        swap_ok = 1'b0 && ifid_valid"))
    if disable_mem1:
        reps.append(("    wire dual_mem1_ok = ifid_valid", "    wire dual_mem1_ok = 1'b0 && ifid_valid"))
    for old, new in reps:
        assert old in s, (path, old)
        s = s.replace(old, new, 1)
    open(path, "w").write(s)

patch("/root/q7/vsrc/cpu_single.v", True, True, True)
patch("/root/q7/vsrc/cpu_lane1only.v", True, True, False)
print("variants ready")
PYEOF
