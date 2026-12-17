#!/usr/bin/env bash
# 实验：取指队列 4 -> 8
set -e
cd /root/q7
cp vsrc/cpu_core.v vsrc/cpu_q8.v
python3 - <<'PY'
p = "/root/q7/vsrc/cpu_q8.v"
s = open(p).read()
reps = [
 ("reg [31:0] q_inst [0:3];", "reg [31:0] q_inst [0:7];"),
 ("reg [31:0] q_pc   [0:3];", "reg [31:0] q_pc   [0:7];"),
 ("reg [31:0] q_ptgt [0:3];", "reg [31:0] q_ptgt [0:7];"),
 ("reg        q_ptk  [0:3];", "reg        q_ptk  [0:7];"),
 ("reg [1:0]  q_head, q_tail;", "reg [2:0]  q_head, q_tail;"),
 ("reg [2:0]  q_cnt;", "reg [3:0]  q_cnt;"),
 ("wire [3:0] q_next = {1'b0, q_cnt} + {2'b0, push_n} - (do_pop ? 4'd1 : 4'd0);",
  "wire [4:0] q_next = {1'b0, q_cnt} + {3'b0, push_n} - (do_pop ? 5'd1 : 5'd0);"),
 ("wire q_space   = q_next <= 4'd2;", "wire q_space   = q_next <= 5'd6;"),
 ("wire do_pop    = (q_cnt != 3'd0) && ifid_take;", "wire do_pop    = (q_cnt != 4'd0) && ifid_take;"),
]
for old, new in reps:
    assert old in s, old
    s = s.replace(old, new, 1)
# 复位与计数常量
s = s.replace("q_cnt<=0; q_head<=0; q_tail<=0;", "q_cnt<=0; q_head<=0; q_tail<=0;")
s = s.replace("q_cnt <= 3'd0; q_head <= 2'd0; q_tail <= 2'd0;", "q_cnt <= 4'd0; q_head <= 3'd0; q_tail <= 3'd0;")
s = s.replace("q_head <= 2'd0;", "q_head <= 3'd0;")
s = s.replace("q_tail <= 2'd0;", "q_tail <= 3'd0;")
s = s.replace("q_cnt <= 3'd0;", "q_cnt <= 4'd0;")
s = s.replace("(q_cnt >= 3'd2)", "(q_cnt >= 4'd2)")
open(p, "w").write(s)
print("patched q8")
PY
rm -rf obj_q8
verilator --cc --exe --build --top-module tb_top --Mdir obj_q8 -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_q8.v vsrc/tb_top.v csrc/main.cpp csrc/stubs.cpp > /tmp/q8build.log 2>&1 || { tail -20 /tmp/q8build.log; exit 1; }
timeout 90 ./obj_q8/Vtb_top > results/q8.log 2>&1 || true
grep -E 'Total ticks|Iterations  |RESULT' results/q8.log
