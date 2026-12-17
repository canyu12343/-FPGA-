#!/usr/bin/env bash
cd /root/q7
for img in /root/lane1test/uart_test2.hex /root/lane1test/strlen_test.hex \
           /root/lane1test/lb_test.hex /root/lane1test/irq_test.hex; do
  cp "$img" vsrc/imem.hex
  name=$(basename "$img")
  line=$(timeout 40 ./obj_reg/Vtb_top 2>&1 | grep -a '^c=2000000' | head -1)
  echo "$name : $line"
done
