#!/usr/bin/env bash
# 生成 v7（配对开 + 队列拆 bank）并拷到板级工程
set -e
cd /root/q7
S="/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim"
python3 $S/patch_dual_v6.py vsrc/cpu_p200s1.v vsrc/cpu_d1.v >/dev/null
python3 $S/patch_dual_v7_qbank.py vsrc/cpu_d1.v vsrc/cpu_d1b.v
cp vsrc/cpu_d1b.v /mnt/d/scpu_d1/vsrc/cpu_core.v
echo "--- 确认：配对使能 ---"
grep -n "wire dual_ok" /mnt/d/scpu_d1/vsrc/cpu_core.v
grep -c "q_inst0" /mnt/d/scpu_d1/vsrc/cpu_core.v
