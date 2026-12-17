#!/usr/bin/env bash
# 实验：取指不再被 mem_stall/ld_stall 挡住（队列有空间就一直取）
# 期望：内存停顿期间队列保持满，停顿结束立刻能 2 条/拍发射
cd /root/q7 || exit 1
S=/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim
cp $S/tb_dv.v tb_dv.v
cp $S/main_dv.cpp csrc/main_dv.cpp
python3 $S/patch_dual_v6.py vsrc/cpu_p200s1.v vsrc/cpu_d1.v >/dev/null || exit 1
python3 - <<'EOF'
p="/root/q7/vsrc/cpu_d1.v"
s=open(p).read()
old="        ibus_req_valid  = !rst && !flush_reg && !mem_stall && !ld_stall && q_space;"
new="        ibus_req_valid  = !rst && !flush_reg && q_space;"
assert old in s
open(p,"w").write(s.replace(old,new,1))
print("fetch decoupled from stalls")
EOF
bash /root/wip/sim/build_cpu.sh cpu_d1.v obj_d1 +define+DUAL >/dev/null || exit 1
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 900 ./obj_d1/Vtb_top +maxc=40000000 > /tmp/q1.txt 2>&1
grep -a 'RESULT' /tmp/q1.txt | head -2
echo "--- 正确性: trap + lane1 + alu ---"
for img in /root/scpu_trap/test/imem_trap.hex /root/lane1test/lane1.hex /root/alu_test/lane1_alu.hex; do
  cp "$img" vsrc/imem.hex
  timeout 120 ./obj_d1/Vtb_top +maxc=200000 2>&1 | grep -a '^RESULT' | head -1
done
