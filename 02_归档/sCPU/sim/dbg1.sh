#!/usr/bin/env bash
# 单发/双发 发射 trace 对比
cd /root/q7 || exit 1
IMG=${1:-/root/alu_test/lane1_alu.hex}
TMAX=${2:-200}
cp "$IMG" vsrc/imem.hex
timeout 60 ./obj_s1/Vtb_top +trace +tmax=$TMAX > /tmp/run_s1.txt 2>&1
mv -f trace.txt /tmp/tr_s1.txt 2>/dev/null
timeout 60 ./obj_d1/Vtb_top +trace +tmax=$TMAX > /tmp/run_d1.txt 2>&1
mv -f trace.txt /tmp/tr_d1.txt 2>/dev/null
{
echo "run_s1:"; grep -a RESULT /tmp/run_s1.txt
echo "run_d1:"; grep -a RESULT /tmp/run_d1.txt
echo "lines s1=$(wc -l < /tmp/tr_s1.txt) d1=$(wc -l < /tmp/tr_d1.txt)"
echo "first diff (single vs dual):"
diff /tmp/tr_s1.txt /tmp/tr_d1.txt | head -24
echo "s1 trace:"; head -n $TMAX /tmp/tr_s1.txt
echo "d1 trace:"; head -n $TMAX /tmp/tr_d1.txt
} > /tmp/dbg1.log 2>&1
cat /tmp/dbg1.log
