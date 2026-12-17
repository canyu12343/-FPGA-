#!/usr/bin/env bash
# 用 lane1 定向镜像跑指定核心
set -e
cd /root/lock2
cp /root/lane1test/lane1.hex vsrc/imem.hex
name=$1
src=$2
def=$3
rm -rf obj_t_$name
verilator --cc --exe --build --top-module tb_top --Mdir obj_t_$name -Wno-fatal \
  +define+SIM_VERILATOR $def -CFLAGS '-std=c++17 -O2' \
  $src vsrc/tb_top.v csrc/main_last.cpp csrc/stubs.cpp > /tmp/vbuild_$name.log 2>&1 || { tail -20 /tmp/vbuild_$name.log; exit 1; }
timeout 60 ./obj_t_$name/Vtb_top > out/t_$name.log 2>&1 || true
echo "=== $name"
grep -E '^TRAP|^DUP|^cycles' out/t_$name.log | head -8
tail -3 out/t_$name.log
