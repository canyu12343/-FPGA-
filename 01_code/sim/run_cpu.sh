#!/usr/bin/env bash
# 运行：run_cpu.sh <objdir> <hex镜像> [额外 plusargs...]
set -e
cd /root/q7
OBJ=$1; IMG=$2; shift 2
cp "$IMG" vsrc/imem.hex
timeout ${RUNTO:-180} ./$OBJ/Vtb_top "$@" > /tmp/run_$OBJ.out 2>&1 || true
grep -a '^RESULT' /tmp/run_$OBJ.out || echo "NO RESULT (timeout/hang)"
grep -a '^MEM' /tmp/run_$OBJ.out | head -32
