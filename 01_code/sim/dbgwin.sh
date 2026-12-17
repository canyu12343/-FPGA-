#!/usr/bin/env bash
cd /root/q7 || exit 1
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dv.v" tb_dv.v
bash /root/wip/sim/build_cpu.sh cpu_d1.v obj_d1 +define+DUAL > /dev/null || exit 1
IMG=${1:-/root/alu_test/lane1_alu.hex}
FROM=${2:-740}
TO=${3:-790}
cp "$IMG" vsrc/imem.hex
timeout 60 ./obj_d1/Vtb_top +dbgwin +df=$FROM +dt=$TO > /tmp/win_d1.txt 2>&1
grep -a '^W ' /tmp/win_d1.txt
