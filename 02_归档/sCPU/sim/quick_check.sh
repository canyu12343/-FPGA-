#!/usr/bin/env bash
# 重建双发 + 跑纯 ALU 定向测试与 CoreMark（快速验证）
cd /root/q7 || exit 1
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dv.v" tb_dv.v
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_dv.cpp" csrc/main_dv.cpp
python3 "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_dual_v6.py" vsrc/cpu_p200s1.v vsrc/cpu_d1.v || exit 1
bash /root/wip/sim/build_cpu.sh cpu_d1.v obj_d1 +define+DUAL || exit 1
{
echo "--- lane1_alu ---"
cp /root/alu_test/lane1_alu.hex vsrc/imem.hex
timeout 120 ./obj_d1/Vtb_top +maxc=200000 > /tmp/q_alu.txt 2>&1
grep -a RESULT /tmp/q_alu.txt
echo "--- trap ---"
cp /root/scpu_trap/test/imem_trap.hex vsrc/imem.hex
timeout 120 ./obj_d1/Vtb_top +maxc=200000 > /tmp/q_trap.txt 2>&1
grep -a RESULT /tmp/q_trap.txt
echo "--- lane1 ---"
cp /root/lane1test/lane1.hex vsrc/imem.hex
timeout 120 ./obj_d1/Vtb_top +maxc=200000 > /tmp/q_l1.txt 2>&1
grep -a RESULT /tmp/q_l1.txt
echo "--- coremark fixed20 ---"
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 900 ./obj_d1/Vtb_top +maxc=40000000 > /tmp/q_cm.txt 2>&1
grep -a RESULT /tmp/q_cm.txt
} > /tmp/quick.log 2>&1
cat /tmp/quick.log
