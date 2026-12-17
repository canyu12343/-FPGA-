#!/usr/bin/env bash
# 双发 vs 单发 回归对比：magic 与 dmem 内容必须完全一致
cd /root/q7 || exit 1
cp "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/tb_dv.v" tb_dv.v
python3 "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_dual_v6.py" vsrc/cpu_p200s1.v vsrc/cpu_d1.v || exit 1
bash /root/wip/sim/build_cpu.sh cpu_p200s1.v obj_s1 >/dev/null || exit 1
bash /root/wip/sim/build_cpu.sh cpu_d1.v obj_d1 +define+DUAL >/dev/null || exit 1
IMGS="$*"
[ -z "$IMGS" ] && IMGS="/root/scpu_trap/test/imem_trap.hex /root/lane1test/lane1.hex \
/root/lane1test/misalign2.hex /root/lane1test/uart_test2.hex /root/lane1test/uart_test4.hex \
/root/lane1test/strlen_test.hex /root/lane1test/lb_test.hex /root/lane1test/irq_test.hex \
/root/alu_test/lane1_alu.hex"
fail=0
for img in $IMGS; do
  cp "$img" vsrc/imem.hex
  timeout ${RUNTO:-900} ./obj_s1/Vtb_top > /tmp/r_s1.txt 2>&1
  timeout ${RUNTO:-900} ./obj_d1/Vtb_top > /tmp/r_d1.txt 2>&1
  s1=$(grep -a '^RESULT' /tmp/r_s1.txt | sed 's/ cyc=.*//')
  d1=$(grep -a '^RESULT' /tmp/r_d1.txt | sed 's/ cyc=.*//')
  cs1=$(grep -a '^MEM' /tmp/r_s1.txt | md5sum | cut -c1-8)
  cd1=$(grep -a '^MEM' /tmp/r_d1.txt | md5sum | cut -c1-8)
  m1=$(grep -a '^RESULT' /tmp/r_s1.txt | sed 's/.*magic=\([0-9a-f]*\).*/\1/')
  m2=$(grep -a '^RESULT' /tmp/r_d1.txt | sed 's/.*magic=\([0-9a-f]*\).*/\1/')
  rc1=$(grep -a '^RESULT' /tmp/r_s1.txt | sed 's/.*cyc=\([0-9]*\).*/\1/')
  rc2=$(grep -a '^RESULT' /tmp/r_d1.txt | sed 's/.*cyc=\([0-9]*\).*/\1/')
  pi2=$(grep -a '^RESULT' /tmp/r_d1.txt | sed 's/.*ipc=\([0-9.]*\).*/\1/')
  pd2=$(grep -a '^RESULT' /tmp/r_d1.txt | sed 's/.*dual=\([0-9]*\).*/\1/')
  st=OK
  [ "$m1" != "$m2" ] && st=MAGIC_DIFF
  [ "$cs1" != "$cd1" ] && st="$st+MEM_DIFF"
  [ "$m2" != "deadbeef" ] && st="$st(NO_MAGIC)"
  case "$st" in OK*) ;; *) fail=1;; esac
  printf "%-34s %-22s cyc %8s -> %8s  ipc=%s dual=%s\n" "$(basename $img)" "$st" "$rc1" "$rc2" "$pi2" "$pd2"
done
echo "REGRESS_FAIL=$fail"
