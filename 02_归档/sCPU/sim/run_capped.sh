#!/usr/bin/env bash
# 跑“结果不是 deadbeef”的测试：给定周期上限，dump 最终 dmem
# 用法: run_capped.sh <image> <maxc> <dumpat>
cd /root/q7 || exit 1
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dv.v" tb_dv.v
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_dv.cpp" csrc/main_dv.cpp
bash /root/wip/sim/build_cpu.sh cpu_p200s1.v obj_s1 >/dev/null || exit 1
python3 "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_dual_v6.py" vsrc/cpu_p200s1.v vsrc/cpu_d1.v >/dev/null || exit 1
bash /root/wip/sim/build_cpu.sh cpu_d1.v obj_d1 +define+DUAL >/dev/null || exit 1
IMG=$1; MC=${2:-300000}; DA=${3:-250000}
cp "$IMG" vsrc/imem.hex
timeout 300 ./obj_s1/Vtb_top +maxc=$MC +dumpat=$DA > /tmp/cc_s1.txt 2>&1
timeout 300 ./obj_d1/Vtb_top +maxc=$MC +dumpat=$DA > /tmp/cc_d1.txt 2>&1
{
echo "== s1 RESULT =="; grep -a RESULT /tmp/cc_s1.txt
echo "== d1 RESULT =="; grep -a RESULT /tmp/cc_d1.txt
echo "== s1 MEM 0..4 =="; grep -a '^MEM' /tmp/cc_s1.txt | head -5
echo "== d1 MEM 0..4 =="; grep -a '^MEM' /tmp/cc_d1.txt | head -5
} > /tmp/dbga.log 2>&1
cat /tmp/dbga.log
