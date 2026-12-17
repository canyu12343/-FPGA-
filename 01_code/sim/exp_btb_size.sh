#!/usr/bin/env bash
# BTB 扩容实验：v6 -> v6 + BTB N 项，跑 CoreMark 对比
cd /root/q7 || exit 1
S=/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim
N=${1:-512}
cp $S/tb_dv.v tb_dv.v
cp $S/main_dv.cpp csrc/main_dv.cpp
python3 $S/patch_dual_v6.py vsrc/cpu_p200s1.v vsrc/cpu_d1.v >/dev/null || exit 1
python3 $S/patch_btb_size.py vsrc/cpu_d1.v vsrc/cpu_d1_btb.v "$N" || exit 1
bash /root/wip/sim/build_cpu.sh cpu_d1_btb.v obj_btb +define+DUAL >/dev/null || exit 1
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 900 ./obj_btb/Vtb_top +maxc=40000000 > /tmp/btb_cm.txt 2>&1
grep -a 'RESULT' /tmp/btb_cm.txt | head -3
