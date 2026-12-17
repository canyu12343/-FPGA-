#!/usr/bin/env bash
cd /root/q7 || exit 1
cp /root/scpu_trap/test/imem_trap.hex vsrc/imem.hex
timeout 120 ./obj_s1/Vtb_top +maxc=300000 > /tmp/z_s1.txt 2>&1
timeout 120 ./obj_d1/Vtb_top +maxc=300000 > /tmp/z_d1.txt 2>&1
echo "== RESULT s1 =="; grep -a RESULT /tmp/z_s1.txt
echo "== RESULT d1 =="; grep -a RESULT /tmp/z_d1.txt
echo "== MEM diff (只应差 dmem[1] 中断计数) =="
diff <(grep -a '^MEM' /tmp/z_s1.txt) <(grep -a '^MEM' /tmp/z_d1.txt)
echo "== 拷贝仿真资产到交付目录 =="
D="/mnt/d/紫光同创/sCPU_200H_dual_v6/sim"
mkdir -p "$D"
cp /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_dual_v6.py \
   /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dv.v \
   /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_dv.cpp \
   /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/lane1_alu.S \
   /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/build_cpu.sh \
   /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/quick_check.sh \
   /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/regress_dv.sh "$D/"
cp /root/q7/vsrc/cpu_d1.v "$D/cpu_core_dual_v6.v"
ls "$D"
