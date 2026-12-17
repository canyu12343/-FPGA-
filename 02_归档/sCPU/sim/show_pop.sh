#!/usr/bin/env bash
cd /root/q7 || exit 1
echo "=== do_pop / q_next ==="
grep -n 'do_pop' vsrc/cpu_d1b.v
echo "=== q_next ==="
grep -n 'q_next' vsrc/cpu_d1b.v
echo "=== pop block ==="
grep -n 'if (do_pop)' vsrc/cpu_d1b.v
sed -n '/if (do_pop) begin/,/^                q_cnt <= q_next;/p' vsrc/cpu_d1b.v
echo "=== d 声明 ==="
grep -n 'reg        d_valid\|reg \[31:0\] d_inst\|d_pred_target;' vsrc/cpu_d1b.v
