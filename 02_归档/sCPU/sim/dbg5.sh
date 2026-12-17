#!/usr/bin/env bash
cd /root/q7 || exit 1
{
echo "=== s1 trace 1..40 ==="; sed -n '1,40p' /tmp/t_tr_s1.txt
echo "=== d1 trace 1..40 ==="; sed -n '1,40p' /tmp/t_tr_d1.txt
} > /tmp/dbg5.log 2>&1
cat /tmp/dbg5.log
