#!/usr/bin/env bash
# 重定向原因分类（CoreMark 固定20）
cd /root/q7 || exit 1
S=/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim
cp $S/tb_dv.v tb_dv.v
cp $S/main_dv.cpp csrc/main_dv.cpp
bash /root/wip/sim/build_cpu.sh cpu_d1.v obj_d1 +define+DUAL >/dev/null || exit 1
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 900 ./obj_d1/Vtb_top +maxc=40000000 > /tmp/rdir.txt 2>&1
grep -a 'RESULT' /tmp/rdir.txt | head -2
grep -a 'RDIR' /tmp/rdir.txt | head -2
