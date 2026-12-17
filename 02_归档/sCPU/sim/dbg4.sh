#!/usr/bin/env bash
cd /root/q7 || exit 1
IMG=${1:?image}
TMAX=${2:-3000}
cp "$IMG" vsrc/imem.hex
timeout 90 ./obj_s1/Vtb_top +trace +tmax=$TMAX > /tmp/t_s1.txt 2>&1; mv -f trace.txt /tmp/t_tr_s1.txt 2>/dev/null
timeout 90 ./obj_d1/Vtb_top +trace +tmax=$TMAX > /tmp/t_d1.txt 2>&1; mv -f trace.txt /tmp/t_tr_d1.txt 2>/dev/null
{
echo "== s1 =="; grep -a RESULT /tmp/t_s1.txt
echo "== d1 =="; grep -a RESULT /tmp/t_d1.txt
echo "== s1 MEM =="; grep -a '^MEM' /tmp/t_s1.txt | head -12
echo "== d1 MEM =="; grep -a '^MEM' /tmp/t_d1.txt | head -12
echo "trace lines: s1=$(wc -l < /tmp/t_tr_s1.txt) d1=$(wc -l < /tmp/t_tr_d1.txt)"
bash "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/find_div.sh" /tmp/t_tr_s1.txt /tmp/t_tr_d1.txt 14
} > /tmp/dbg4.log 2>&1
cat /tmp/dbg4.log
