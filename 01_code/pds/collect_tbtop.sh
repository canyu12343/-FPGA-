#!/usr/bin/env bash
# Add the shared CPU testbench top to the sCPU snapshot.
set -e
D="/mnt/d/集创赛紫光同创/sCPU"
cp /root/q7/vsrc/tb_top.v "$D/sim/" && echo "copied tb_top.v"
cp /root/q7/vsrc/tb_btb.v /root/q7/vsrc/tb_min.v /root/q7/vsrc/tb_cnt.v "$D/sim/" 2>/dev/null || true
ls "$D/sim/" | wc -l
