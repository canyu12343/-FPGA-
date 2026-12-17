#!/usr/bin/env bash
# 严格锁步：单发参考 vs lane1 访存变体（main_log3 按 valid 跳变去重）
set -e
cd /root/lock2
cp '/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_log3.cpp' csrc/main_log3.cpp
cp '/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dbg.v' vsrc/tb_top.v
cp /root/q7/vsrc/cpu_single.v vsrc/cpu_core_ref.v
cp /root/simfix/test/coremark.hex vsrc/imem.hex

build_run() {
  local name=$1
  local src=$2
  local def=$3
  rm -rf obj_$name
  verilator --cc --exe --build --top-module tb_top --Mdir obj_$name -Wno-fatal \
    +define+SIM_VERILATOR $def -CFLAGS '-std=c++17 -O2' \
    $src vsrc/tb_top.v csrc/main_log3.cpp csrc/stubs.cpp > /dev/null 2>&1
  ./obj_$name/Vtb_top > out/$name.log 2> out/$name.err || true
  echo "=== $name: $(tail -1 out/$name.err) lines=$(wc -l < out/$name.log)"
}

build_run ref vsrc/cpu_core_ref.v ""
build_run dut "$1" "+define+TRAPDBG"
python3 cmp_trace.py out/ref.log out/dut.log
