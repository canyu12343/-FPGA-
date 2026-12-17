#!/usr/bin/env bash
# 测量：任意核心 + 取指队列 4/8，跑固定 20 次迭代 CoreMark
set -e
cd /root/q7
SRC=$1
NAME=$2
DEEP=$3
cp "$SRC" vsrc/cpu_$NAME.v
python3 - "$NAME" "$DEEP" <<'PY'
import sys
name, deep = sys.argv[1], sys.argv[2]
p = f"/root/q7/vsrc/cpu_{name}.v"
s = open(p).read()
if deep == "8":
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
    s = s.replace("q_cnt <= 3'd0; q_head <= 2'd0; q_tail <= 2'd0;", "q_cnt <= 4'd0; q_head <= 3'd0; q_tail <= 3'd0;")
    s = s.replace("q_head <= 2'd0;", "q_head <= 3'd0;")
    s = s.replace("q_tail <= 2'd0;", "q_tail <= 3'd0;")
    s = s.replace("q_cnt <= 3'd0;", "q_cnt <= 4'd0;")
    s = s.replace("(q_cnt >= 3'd2)", "(q_cnt >= 4'd2)")
open(p, "w").write(s)
print("variant ready:", p, "depth", deep)
PY
rm -rf obj_$NAME
verilator --cc --exe --build --top-module tb_top --Mdir obj_$NAME -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_$NAME.v vsrc/tb_top.v csrc/main.cpp csrc/stubs.cpp > /tmp/build_$NAME.log 2>&1 || { tail -25 /tmp/build_$NAME.log; exit 1; }
timeout 120 ./obj_$NAME/Vtb_top > results/$NAME.log 2>&1 || true
grep -E 'Total ticks|Iterations  |crcfinal|RESULT|RESULT: ran' results/$NAME.log
