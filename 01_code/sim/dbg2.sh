#!/usr/bin/env bash
# 用 +dbg 探针跑两种核，抓 pc=0xc0 的 E2 状态
cd /root/q7 || exit 1
IMG=${1:-/root/alu_test/lane1_alu.hex}
cp "$IMG" vsrc/imem.hex
timeout 60 ./obj_s1/Vtb_top +dbg > /tmp/p_s1.txt 2>&1
timeout 60 ./obj_d1/Vtb_top +dbg > /tmp/p_d1.txt 2>&1
{
echo "== s1 last 6 probe =="; grep -a PROBE /tmp/p_s1.txt | tail -6
echo "== d1 last 8 probe =="; grep -a PROBE /tmp/p_d1.txt | tail -8
echo "== s1 RESULT =="; grep -a RESULT /tmp/p_s1.txt
echo "== d1 RESULT =="; grep -a RESULT /tmp/p_d1.txt
} > /tmp/dbg2.log 2>&1
cat /tmp/dbg2.log
