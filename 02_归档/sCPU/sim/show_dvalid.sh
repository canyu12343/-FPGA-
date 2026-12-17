#!/usr/bin/env bash
F=${1:-/root/q7/vsrc/cpu_d2.v}
echo "=== d_valid / d1_valid 赋值位置 ==="
grep -n 'd_valid <=' "$F"
grep -n 'd1_valid <=' "$F"
echo "=== always 块起始行 ==="
grep -n 'always @(posedge clk)' "$F"
