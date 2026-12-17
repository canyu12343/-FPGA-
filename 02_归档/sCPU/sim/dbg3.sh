#!/usr/bin/env bash
cd /root/q7 || exit 1
IMG=${1:-/root/alu_test/lane1_alu.hex}
TMAX=${2:-4000}
cp "$IMG" vsrc/imem.hex
timeout 60 ./obj_s1/Vtb_top +trace +tmax=$TMAX > /dev/null 2>&1; mv -f trace.txt /tmp/tr_s1.txt
timeout 60 ./obj_d1/Vtb_top +trace +tmax=$TMAX > /dev/null 2>&1; mv -f trace.txt /tmp/tr_d1.txt
{
echo "s1 lines=$(wc -l < /tmp/tr_s1.txt)  d1 lines=$(wc -l < /tmp/tr_d1.txt)"
echo "---- s1 1430..1472 ----"; sed -n '1430,1472p' /tmp/tr_s1.txt
echo "---- d1 1430..1480 ----"; sed -n '1430,1480p' /tmp/tr_d1.txt
} > /tmp/dbg3.log 2>&1
cat /tmp/dbg3.log
