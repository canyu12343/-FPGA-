#!/usr/bin/env bash
cd /root/q7 || exit 1
echo "=== base lines 12-26 ==="
sed -n '12,26p' trace_base.txt
echo "=== v2 lines 12-26 ==="
sed -n '12,26p' trace_v2.txt
