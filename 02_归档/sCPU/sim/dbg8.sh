#!/usr/bin/env bash
cd /root/q7 || exit 1
echo "--- trap line in cpu_d1.v ---"
grep -n 'wire trap' vsrc/cpu_d1.v
echo "--- run tm probe ---"
bash /mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/dbg7.sh "${1:-/root/scpu_trap/test/imem_trap.hex}" "${2:-26}"
