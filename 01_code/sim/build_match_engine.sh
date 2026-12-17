#!/usr/bin/env bash
# Standalone bench for match_engine (fake DDR3 read responder).
set -e
Q=/root/q7
S="$(cd "$(dirname "$0")" && pwd)"
if [ -d "$S/../rtl" ]; then D="$S/../rtl"; else D=/mnt/d/scpu_d1/vsrc; fi

cp "$D/match_engine.v" "$D/census7.v" "$D/stereo_match.v" "$D/line_buf7.v" "$D/row_fetch.v" "$Q/vsrc/"
cp "$S/tb_match_engine.v" "$Q/tb_match_engine.v"

cd $Q
rm -rf obj_me
verilator --binary --top-module tb_match_engine -Wno-fatal --Mdir obj_me \
  tb_match_engine.v vsrc/match_engine.v vsrc/census7.v vsrc/stereo_match.v \
  vsrc/line_buf7.v vsrc/row_fetch.v > /tmp/v_me.log 2>&1 \
  || { echo "BUILD FAILED"; tail -25 /tmp/v_me.log; exit 1; }
./obj_me/Vtb_match_engine
