#!/usr/bin/env bash
cd /root/q7 || exit 1
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dv.v" tb_dv.v
bash /root/wip/sim/build_cpu.sh cpu_p200s1.v obj_s1 >/dev/null || exit 1
bash /root/wip/sim/build_cpu.sh cpu_d1.v obj_d1 +define+DUAL >/dev/null || exit 1
IMG=${1:-/root/scpu_trap/test/imem_trap.hex}
N=${2:-40}
cp "$IMG" vsrc/imem.hex
timeout 90 ./obj_s1/Vtb_top +tm > /tmp/tm_s1.txt 2>&1
timeout 90 ./obj_d1/Vtb_top +tm > /tmp/tm_d1.txt 2>&1
{
echo "== s1 RESULT =="; grep -a RESULT /tmp/tm_s1.txt
echo "== d1 RESULT =="; grep -a RESULT /tmp/tm_d1.txt
echo "== s1 TM first $N =="; grep -a '^TM' /tmp/tm_s1.txt | head -n $N
echo "== d1 TM first $N =="; grep -a '^TM' /tmp/tm_d1.txt | head -n $N
} > /tmp/dbg7.log 2>&1
cat /tmp/dbg7.log
