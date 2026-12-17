#!/usr/bin/env bash
# v6 + 队列 bank 拆分（硬件必需）：重建 + 全回归，结果必须与 v6 完全一致
cd /root/q7 || exit 1
S=/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim
cp $S/tb_dv.v tb_dv.v
cp $S/main_dv.cpp csrc/main_dv.cpp
python3 $S/patch_dual_v6.py vsrc/cpu_p200s1.v vsrc/cpu_d1.v >/dev/null || exit 1
python3 $S/patch_dual_v7_qbank.py vsrc/cpu_d1.v vsrc/cpu_d1b.v || exit 1
bash /root/wip/sim/build_cpu.sh cpu_d1b.v obj_d1b +define+DUAL >/dev/null || exit 1
echo "--- directed ---"
for img in /root/alu_test/lane1_alu.hex /root/scpu_trap/test/imem_trap.hex /root/lane1test/lane1.hex /root/lane1test/misalign2.hex; do
  cp "$img" vsrc/imem.hex
  printf "%-22s " "$(basename $img)"
  timeout 120 ./obj_d1b/Vtb_top +maxc=200000 2>&1 | grep -a '^RESULT' | head -1
done
echo "--- coremark fixed20 ---"
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 900 ./obj_d1b/Vtb_top +maxc=40000000 2>&1 | grep -a '^RESULT' | head -2
