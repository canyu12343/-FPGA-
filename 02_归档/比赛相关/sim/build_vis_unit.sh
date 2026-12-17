#!/usr/bin/env bash
# =============================================================================
# build_vis_unit.sh -- unit test of vis_regs alone (both register ports)
# =============================================================================
set -e
Q=/root/q7                              # Verilator 工作目录
S="$(cd "$(dirname "$0")" && pwd)"       # 比赛相关/sim
D="$S/../rtl"                           # 比赛相关/rtl
C="$S/../../sCPU/rtl"                   # CPU 来自 sCPU

cp "$D/vis_regs.v" "$Q/vis_regs.v"
cp "$S/unit_vis_regs.cpp" "$Q/unit_vis_regs.cpp"
cd "$Q"

rm -rf obj_vis_unit
verilator --cc --exe --build --top-module vis_regs --Mdir obj_vis_unit -Wno-fatal \
  -CFLAGS '-std=c++17 -O2' \
  vis_regs.v unit_vis_regs.cpp > /tmp/v_vis_unit.log 2>&1 \
  || { echo "VERILATOR BUILD FAILED"; tail -40 /tmp/v_vis_unit.log; exit 1; }

./obj_vis_unit/Vvis_regs
