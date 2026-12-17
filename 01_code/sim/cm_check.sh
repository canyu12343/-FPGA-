#!/usr/bin/env bash
cd /root/q7 || exit 1
echo "=== s1 RESULT lines ==="; grep -a 'RESULT' /tmp/cm_s1.txt
echo "=== d1 RESULT lines ==="; grep -a 'RESULT' /tmp/cm_d1.txt
echo "=== d1 tail (uart output) ==="; tail -25 /tmp/cm_d1.txt
echo "=== s1 tail (uart output) ==="; tail -25 /tmp/cm_s1.txt
