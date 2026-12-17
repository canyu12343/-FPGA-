#!/usr/bin/env bash
set -e
SRC="/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim"
W=/root/wip
Q=/root/q7
mkdir -p $W/sim
cp $SRC/tb_dv.v $SRC/main_dv.cpp $SRC/patch_dual_v6.py $SRC/lane1_alu.S $SRC/build_alu.sh \
   $SRC/build_cpu.sh $SRC/run_cpu.sh $W/sim/
cp $W/sim/tb_dv.v $Q/tb_dv.v
cp $W/sim/main_dv.cpp $Q/csrc/main_dv.cpp
chmod +x $W/sim/*.sh
[ -f $Q/vsrc/imem.hex.orig ] || cp $Q/vsrc/imem.hex $Q/vsrc/imem.hex.orig
# 生成双发版本
python3 $W/sim/patch_dual_v6.py $Q/vsrc/cpu_p200s1.v $Q/vsrc/cpu_d1.v
# 编译纯 ALU 定向测试
bash $W/sim/build_alu.sh $W/sim/lane1_alu.S /root/alu_test | tail -20
echo SETUP_OK
