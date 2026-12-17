#!/usr/bin/env bash
# 实验 C：取指队列 8 -> 16
set -e
cd /root/q7
SRC=$1
NAME=$2
cp "$SRC" vsrc/cpu_$NAME.v
python3 - "$NAME" <<'PY'
import sys
name = sys.argv[1]
p = f"/root/q7/vsrc/cpu_{name}.v"
s = open(p).read()
reps = [
 ("reg [31:0] q_inst [0:7];", "reg [31:0] q_inst [0:15];"),
 ("reg [31:0] q_pc   [0:7];", "reg [31:0] q_pc   [0:15];"),
 ("reg [31:0] q_ptgt [0:7];", "reg [31:0] q_ptgt [0:15];"),
 ("reg        q_ptk  [0:7];", "reg        q_ptk  [0:15];"),
 ("reg [2:0]  q_head, q_tail;", "reg [3:0]  q_head, q_tail;"),
 ("reg [3:0]  q_cnt;", "reg [4:0]  q_cnt;"),
 ("wire [4:0] q_next = {1'b0, q_cnt} + {3'b0, push_n} - (do_pop ? 5'd1 : 5'd0);",
  "wire [5:0] q_next = {1'b0, q_cnt} + {4'b0, push_n} - (do_pop ? 6'd1 : 6'd0);"),
 ("wire q_space   = q_next <= 5'd6;", "wire q_space   = q_next <= 6'd14;"),
 ("wire do_pop    = (q_cnt != 4'd0) && ifid_take;", "wire do_pop    = (q_cnt != 5'd0) && ifid_take;"),
 ("(q_cnt >= 4'd2)", "(q_cnt >= 5'd2)"),
 ("q_cnt <= 4'd0; q_head <= 3'd0; q_tail <= 3'd0;", "q_cnt <= 5'd0; q_head <= 4'd0; q_tail <= 4'd0;"),
 ("q_cnt  <= 4'd0;", "q_cnt  <= 5'd0;"),
 ("q_head <= 3'd0;", "q_head <= 4'd0;"),
 ("q_tail <= 3'd0;", "q_tail <= 4'd0;"),
]
for old, new in reps:
    assert old in s, old
    s = s.replace(old, new)
open(p, "w").write(s)
print("patched q16:", p)
PY
rm -rf obj_$NAME
verilator --cc --exe --build --top-module tb_top --Mdir obj_$NAME -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_$NAME.v vsrc/tb_prof.v csrc/main_prof.cpp csrc/stubs.cpp > /tmp/${NAME}_build.log 2>&1 || { tail -20 /tmp/${NAME}_build.log; exit 1; }
timeout 60 ./obj_$NAME/Vtb_top > results/$NAME.log 2>&1 || true
grep -E 'Total ticks|crcfinal|RESULT' results/$NAME.log || true
grep -E '^cycles|^mispredict' results/$NAME.log || true
