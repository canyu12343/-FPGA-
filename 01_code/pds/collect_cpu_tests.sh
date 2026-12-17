#!/usr/bin/env bash
# Copy the original sCPU test sources (directed tests + coremark) into the snapshot.
set -e
D="/mnt/d/集创赛紫光同创/sCPU/test"
mkdir -p "$D"
n=0
for src in /root/mdtest /root/lane1test /root/alu_test /root/scpu_trap /root/simfix/test; do
    [ -d "$src" ] || continue
    tag=$(basename "$(dirname "$src")")_$(basename "$src")
    for f in "$src"/*.c "$src"/*.s "$src"/*.S; do
        [ -f "$f" ] || continue
        cp "$f" "$D/$(basename "$f")" && n=$((n+1))
    done
done
cp /root/q7/test/start.s /root/q7/test/test.ld /root/q7/test/bin2hex.py "$D/" 2>/dev/null || true
echo "copied $n CPU test sources"
ls "$D" | head -40
