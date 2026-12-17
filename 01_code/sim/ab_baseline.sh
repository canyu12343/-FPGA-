#!/usr/bin/env bash
# =============================================================================
# ab_baseline.sh -- A/B check: run the failing directed tests on the pristine
# pre-I2C SoC top level (soc_top_base.v) with exactly the same flow
# =============================================================================
set -u
Q=/root/q7
S="/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim"
D=/mnt/d/scpu_d1/vsrc

cp "$D/soc_top_base.v" "$Q/vsrc/soc_top.v"
cp "$D/cpu_core.v"     "$Q/vsrc/cpu_core.v"
cp "$D/uart.v"         "$Q/vsrc/uart.v"
cp "$D/gpio.v"         "$Q/vsrc/gpio.v"
cp "$S/tb_dv.v"        "$Q/tb_dv.v"
cp "$S/pll45_sim_stub.v" "$Q/pll45_sim_stub.v"
cd $Q || exit 1
rm -rf obj_ab
verilator --cc --exe --build --top-module tb_top --Mdir obj_ab -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_core.v tb_dv.v pll45_sim_stub.v \
  csrc/main_dv.cpp csrc/stubs.cpp > /tmp/v_ab.log 2>&1 \
  || { echo "BUILD FAILED"; tail -30 /tmp/v_ab.log; exit 1; }

run_one () {
  cp "$1" vsrc/imem.hex
  printf "  %-12s " "$2"
  timeout 300 ./obj_ab/Vtb_top +maxc=$3 2>&1 | grep -a -e '^RESULT' -e '^MEM 0 ' | head -2 | tr '\n' ' '
  echo
}
run_one /root/lane1test/lb_test.hex     lb       300000
run_one /root/lane1test/strlen_test.hex strlen   300000
run_one /root/lane1test/irq_test.hex    irq      300000
run_one /root/simfix/test/coremark.hex  coremark 40000000
