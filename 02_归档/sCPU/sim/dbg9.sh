#!/usr/bin/env bash
cd /root/q7 || exit 1
IMG=${1:?image}
cp "$IMG" vsrc/imem.hex
timeout 120 ./obj_s1/Vtb_top > /tmp/c_s1.txt 2>&1
timeout 120 ./obj_d1/Vtb_top > /tmp/c_d1.txt 2>&1
{
echo "== s1 =="; grep -a RESULT /tmp/c_s1.txt
echo "== d1 =="; grep -a RESULT /tmp/c_d1.txt
echo "== MEM diff (word: s1 d1) =="
diff <(grep -a '^MEM' /tmp/c_s1.txt) <(grep -a '^MEM' /tmp/c_d1.txt) | head -20
} > /tmp/dbg9.log 2>&1
cat /tmp/dbg9.log
