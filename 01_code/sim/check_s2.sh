#!/usr/bin/env bash
# 单发基线前端优化验证：cpu_p200s1.v -> +取指解耦，跑 CoreMark/定向
cd /root/q7 || exit 1
S=/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim
cp $S/tb_dv.v tb_dv.v
cp $S/main_dv.cpp csrc/main_dv.cpp
python3 $S/patch_s_fetchfree.py vsrc/cpu_p200s1.v vsrc/cpu_s2.v || exit 1
bash /root/wip/sim/build_cpu.sh cpu_s2.v obj_s2 >/dev/null || { echo BUILD_FAIL; tail -25 /tmp/v_obj_s2.log; exit 1; }
echo "--- directed ---"
for img in /root/scpu_trap/test/imem_trap.hex /root/lane1test/lane1.hex /root/lane1test/misalign2.hex /root/alu_test/lane1_alu.hex; do
  cp "$img" vsrc/imem.hex
  printf "%-22s " "$(basename $img)"
  timeout 120 ./obj_s2/Vtb_top +maxc=200000 2>&1 | grep -a '^RESULT' | head -1
done
echo "--- coremark fixed20 ---"
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 900 ./obj_s2/Vtb_top +maxc=40000000 2>&1 | grep -a '^RESULT' | head -2
