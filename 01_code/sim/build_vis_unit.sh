#!/usr/bin/env bash
# =============================================================================
# build_vis_unit.sh -- unit test of vis_regs alone (both register ports)
# =============================================================================
set -e
Q=/root/q7
S="/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim"
D=/mnt/d/scpu_d1/vsrc

cp "$D/vis_regs.v" "$Q/vis_regs.v"
cp "$S/unit_vis_regs.cpp" "$Q/unit_vis_regs.cpp"
cd "$Q"

rm -rf obj_vis_unit
verilator --cc --exe --build --top-module vis_regs --Mdir obj_vis_unit -Wno-fatal \
  -CFLAGS '-std=c++17 -O2' \
  vis_regs.v unit_vis_regs.cpp > /tmp/v_vis_unit.log 2>&1 \
  || { echo "VERILATOR BUILD FAILED"; tail -40 /tmp/v_vis_unit.log; exit 1; }

./obj_vis_unit/Vvis_regs
