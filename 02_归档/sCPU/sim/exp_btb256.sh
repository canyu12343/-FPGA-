#!/usr/bin/env bash
# 实验 D：BTB 128 -> 256（索引 pc[9:2]，tag pc[31:10]）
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
 ("reg        btb_valid  [0:127];", "reg        btb_valid  [0:255];"),
 ("reg [22:0] btb_tag    [0:127];", "reg [21:0] btb_tag    [0:255];"),
 ("reg [31:0] btb_target [0:127];", "reg [31:0] btb_target [0:255];"),
 ("reg [1:0]  btb_cnt    [0:127];", "reg [1:0]  btb_cnt    [0:255];"),
 ("reg        btb_ret    [0:127];", "reg        btb_ret    [0:255];"),
 ("wire [6:0]  btb_idx  = pc[8:2];", "wire [7:0]  btb_idx  = pc[9:2];"),
 ("(btb_tag[btb_idx] == pc[31:9]);", "(btb_tag[btb_idx] == pc[31:10]);"),
 ("wire [6:0]  btb1_idx = pc1[8:2];", "wire [7:0]  btb1_idx = pc1[9:2];"),
 ("(btb_tag[btb1_idx] == pc1[31:9]);", "(btb_tag[btb1_idx] == pc1[31:10]);"),
 ("btb_ret[idex_pc[8:2]]", "btb_ret[idex_pc[9:2]]"),
 ("btb_valid[idex_pc[8:2]]", "btb_valid[idex_pc[9:2]]"),
 ("btb_tag[idex_pc[8:2]]    <= idex_pc[31:9]", "btb_tag[idex_pc[9:2]]    <= idex_pc[31:10]"),
 ("btb_target[idex_pc[8:2]]", "btb_target[idex_pc[9:2]]"),
 ("btb_cnt[idex_pc[8:2]]", "btb_cnt[idex_pc[9:2]]"),
 ("for (bi = 0; bi < 128; bi = bi + 1)", "for (bi = 0; bi < 256; bi = bi + 1)"),
]
for old, new in reps:
    assert old in s, old
    s = s.replace(old, new)
open(p, "w").write(s)
print("patched btb256:", p)
PY
rm -rf obj_$NAME
verilator --cc --exe --build --top-module tb_top --Mdir obj_$NAME -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_$NAME.v vsrc/tb_prof.v csrc/main_prof.cpp csrc/stubs.cpp > /tmp/${NAME}_build.log 2>&1 || { tail -20 /tmp/${NAME}_build.log; exit 1; }
timeout 60 ./obj_$NAME/Vtb_top > results/$NAME.log 2>&1 || true
grep -E 'Total ticks|crcfinal|RESULT' results/$NAME.log || true
grep -E '^cycles|^mispredict' results/$NAME.log || true
