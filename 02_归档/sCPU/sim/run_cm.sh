#!/usr/bin/env bash
# CoreMark 固定 20 迭代对比（单发基线 vs 双发）
cd /root/q7 || exit 1
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dv.v" tb_dv.v
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_dv.cpp" csrc/main_dv.cpp
timeout 600 ./obj_s1/Vtb_top +maxc=40000000 > /tmp/cm_s1.txt 2>&1
timeout 600 ./obj_d1/Vtb_top +maxc=40000000 > /tmp/cm_d1.txt 2>&1
{
echo "== s1 =="; grep -a RESULT /tmp/cm_s1.txt
echo "== d1 =="; grep -a RESULT /tmp/cm_d1.txt
} > /tmp/cm.log 2>&1
cat /tmp/cm.log
