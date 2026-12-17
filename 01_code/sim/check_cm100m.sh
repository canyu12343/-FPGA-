#!/usr/bin/env bash
# 校验 100MHz CoreMark 镜像（EE_TICKS=100M）在双发上跑出的分数
cd /root/q7 || exit 1
cp /root/cm112auto/cm100mauto.hex vsrc/imem.hex
timeout 300 ./obj_d1/Vtb_top +maxc=40000000 > /tmp/cm100.txt 2>&1
grep -a 'Iterations' /tmp/cm100.txt | head -3
grep -a 'CoreMark 1.0' /tmp/cm100.txt | head -2
grep -a 'Total ticks' /tmp/cm100.txt | head -2
grep -a 'RESULT' /tmp/cm100.txt | tail -2
