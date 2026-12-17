#!/usr/bin/env bash
# 构建：build_cpu.sh <vsrc中的cpu文件> <objdir> [extra verilator defines...]
set -e
cd /root/q7
CPU=$1; OBJ=$2; shift 2
rm -rf "$OBJ"
verilator --cc --exe --build --top-module tb_top --Mdir "$OBJ" -Wno-fatal \
  +define+SIM_VERILATOR "$@" -CFLAGS '-std=c++17 -O2' \
  vsrc/$CPU tb_dv.v csrc/main_dv.cpp csrc/stubs.cpp > /tmp/v_$OBJ.log 2>&1 \
  || { echo "BUILD FAILED: $OBJ"; tail -30 /tmp/v_$OBJ.log; exit 1; }
echo "built $OBJ ($CPU $*)"
