#!/usr/bin/env bash
# Build and run the Census stereo matcher bench (no CPU, no DDR3 involved).
set -e
Q=/root/q7
S="$(cd "$(dirname "$0")" && pwd)"
# RTL lives next to the script in the archive, or in the work tree
if [ -d "$S/../rtl" ]; then D="$S/../rtl"; else D=/mnt/d/scpu_d1/vsrc; fi

cp "$D/census7.v"      "$Q/vsrc/census7.v"
cp "$D/stereo_match.v" "$Q/vsrc/stereo_match.v"
cp "$S/tb_census.v"    "$Q/tb_census.v"

cd $Q
rm -rf obj_census
verilator --binary --top-module tb_census -Wno-fatal --Mdir obj_census \
  tb_census.v vsrc/census7.v vsrc/stereo_match.v > /tmp/v_census.log 2>&1 \
  || { echo "BUILD FAILED"; tail -30 /tmp/v_census.log; exit 1; }
./obj_census/Vtb_census
