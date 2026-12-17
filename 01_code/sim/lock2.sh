#!/usr/bin/env bash
# 带通道标记的锁步日志对比（DUT 额外定义 TRAPDBG 做 trap/重复检查）
set -e
cd /root/lock2
cp '/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/main_log2.cpp' csrc/main_log2.cpp
cp '/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dbg.v' vsrc/tb_top.v

build_run() {
  local name=$1
  local src=$2
  local def=$3
  rm -rf obj_$name
  verilator --cc --exe --build --top-module tb_top --Mdir obj_$name -Wno-fatal \
    +define+SIM_VERILATOR $def -CFLAGS '-std=c++17 -O2' \
    $src vsrc/tb_top.v csrc/main_log2.cpp csrc/stubs.cpp > /dev/null 2>&1
  ./obj_$name/Vtb_top > out/$name.log 2> out/$name.err || true
  echo "=== $name: $(tail -1 out/$name.err) events=$(wc -l < out/$name.log)"
}

build_run ref vsrc/cpu_core_ref.v ""
build_run dut "$1" "+define+TRAPDBG"
diff out/ref.log out/dut.log > out/diff2.txt || true
echo "diff lines: $(wc -l < out/diff2.txt)"
head -20 out/diff2.txt
