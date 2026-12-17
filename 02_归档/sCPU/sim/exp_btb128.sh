#!/usr/bin/env bash
# 实验 B：BTB 32 -> 128（索引 pc[8:2]，tag pc[31:9]），复位改用 initial（仿真/FPGA 均可）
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
 ("reg        btb_valid  [0:31];", "reg        btb_valid  [0:127];"),
 ("reg [24:0] btb_tag    [0:31];", "reg [22:0] btb_tag    [0:127];"),
 ("reg [31:0] btb_target [0:31];", "reg [31:0] btb_target [0:127];"),
 ("reg [1:0]  btb_cnt    [0:31];", "reg [1:0]  btb_cnt    [0:127];"),
 ("reg        btb_ret    [0:31];", "reg        btb_ret    [0:127];"),
 ("wire [4:0]  btb_idx  = pc[6:2];", "wire [6:0]  btb_idx  = pc[8:2];"),
 ("wire        btb_hit  = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:7]);",
  "wire        btb_hit  = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:9]);"),
 ("wire [4:0]  btb1_idx = pc1[6:2];", "wire [6:0]  btb1_idx = pc1[8:2];"),
 ("wire        btb1_hit = btb_valid[btb1_idx] && (btb_tag[btb1_idx] == pc1[31:7]);",
  "wire        btb1_hit = btb_valid[btb1_idx] && (btb_tag[btb1_idx] == pc1[31:9]);"),
 ("btb_ret[idex_pc[6:2]]", "btb_ret[idex_pc[8:2]]"),
 ("btb_valid[idex_pc[6:2]]", "btb_valid[idex_pc[8:2]]"),
 ("btb_tag[idex_pc[6:2]]    <= idex_pc[31:7]", "btb_tag[idex_pc[8:2]]    <= idex_pc[31:9]"),
 ("btb_target[idex_pc[6:2]]", "btb_target[idex_pc[8:2]]"),
 ("btb_cnt[idex_pc[6:2]]", "btb_cnt[idex_pc[8:2]]"),
 ("for (bi=0;bi<32;bi=bi+1)", "for (bi=0;bi<128;bi=bi+1)"),
]
for old, new in reps:
    assert old in s, old
    s = s.replace(old, new)
# 复位循环改成 initial（Verilator 不支持 128 次非阻塞数组复位）
import re
s = re.sub(r"\n            for \(bi=0;bi<128;bi=bi\+1\) begin\n                btb_valid\[bi\]<=0; btb_tag\[bi\]<=0; btb_target\[bi\]<=0; btb_cnt\[bi\]<=2'b00; btb_ret\[bi\]<=0;\n            end\n", "\n", s)
assert "btb_valid[bi]<=0" not in s
anchor = "    integer    bi;\n"
assert anchor in s
init = anchor + """
    initial begin
        for (bi = 0; bi < 128; bi = bi + 1) begin
            btb_valid[bi] = 1'b0; btb_tag[bi] = 0; btb_target[bi] = 0;
            btb_cnt[bi] = 2'b00; btb_ret[bi] = 1'b0;
        end
    end
"""
s = s.replace(anchor, init, 1)
open(p, "w").write(s)
print("patched btb128:", p)
PY
rm -rf obj_$NAME
verilator --cc --exe --build --top-module tb_top --Mdir obj_$NAME -Wno-fatal \
  +define+SIM_VERILATOR -CFLAGS '-std=c++17 -O2' \
  vsrc/cpu_$NAME.v vsrc/tb_prof.v csrc/main_prof.cpp csrc/stubs.cpp > /tmp/${NAME}_build.log 2>&1 || { tail -20 /tmp/${NAME}_build.log; exit 1; }
timeout 60 ./obj_$NAME/Vtb_top > results/$NAME.log 2>&1 || true
grep -E 'Total ticks|crcfinal|RESULT' results/$NAME.log || true
grep -E '^cycles|^mispredict' results/$NAME.log || true
