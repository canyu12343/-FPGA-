#!/usr/bin/env bash
# line buffer v2 (full: double buffer + pipelined fill + prefetch) regression
cd /root/q7 || exit 1
S=/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim
cp $S/tb_dv.v tb_dv.v
cp $S/main_dv.cpp csrc/main_dv.cpp
python3 $S/patch_s_lb8.py vsrc/cpu_p200s1.v vsrc/cpu_lb8.v || exit 1
bash /root/wip/sim/build_cpu.sh cpu_lb8.v obj_lb8 >/dev/null || { echo BUILD_FAIL; tail -25 /tmp/v_obj_lb8.log; exit 1; }
echo "--- directed ---"
for img in /root/scpu_trap/test/imem_trap.hex /root/lane1test/lane1.hex /root/lane1test/misalign2.hex /root/alu_test/lane1_alu.hex /root/lane1test/lb_test.hex /root/lane1test/strlen_test.hex /root/lane1test/uart_test4.hex /root/lane1test/irq_test.hex; do
  cp "$img" vsrc/imem.hex
  printf "%-20s " "$(basename $img)"
  timeout 200 ./obj_lb8/Vtb_top +maxc=300000 2>&1 | grep -a '^RESULT' | head -1
done
echo "--- coremark fixed20 ---"
cp /root/simfix/test/coremark.hex vsrc/imem.hex
timeout 900 ./obj_lb8/Vtb_top +maxc=60000000 2>&1 | grep -a -e '^RESULT' -e 'FETCH_ERR' | head -3
