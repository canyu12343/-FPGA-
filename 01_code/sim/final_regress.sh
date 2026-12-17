#!/usr/bin/env bash
cd /root/q7
for img in /root/lane1test/lane1.hex /root/scpu_trap/test/imem_trap.hex \
           /root/lane1test/uart_test2.hex /root/lane1test/uart_test4.hex \
           /root/lane1test/strlen_test.hex /root/lane1test/lb_test.hex \
           /root/lane1test/irq_test.hex; do
  cp "$img" vsrc/imem.hex
  name=$(basename "$img")
  r=$(timeout 25 ./obj_reg/Vtb_top 2>&1 | grep -a 'DONE' | head -1)
  if [ -z "$r" ]; then r="NO DONE (timeout or fail)"; fi
  echo "$name : $r"
done
# CoreMark fixed-20
cp /root/simfix/test/coremark.hex vsrc/imem.hex
r=$(timeout 120 ./obj_reg/Vtb_top 2>&1 | grep -a 'DONE' | head -1)
echo "coremark(fixed20) : $r"
