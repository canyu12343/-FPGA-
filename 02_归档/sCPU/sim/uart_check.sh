#!/usr/bin/env bash
echo "=== q_cm.txt 里 uart 输出（前 40 行非 MEM/RESULT） ==="
grep -a -v '^MEM' /tmp/q_cm.txt | head -40
echo "=== 行数 ==="; wc -l /tmp/q_cm.txt
echo "=== 之前成功的 cm_d1 输出 ==="
grep -a -v '^MEM' /tmp/cm_d1.txt | head -30
