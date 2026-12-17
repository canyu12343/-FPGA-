#!/usr/bin/env python3
# BTB 扩容补丁：在双发 v6 输出上把 BTB 从 128 项（pc[8:2]，只覆盖 512B 代码）扩到 N 项。
# CoreMark 代码约 12KB，128 项严重别名，实测 18.4M 条指令里有 956k 次重定向（≈1/19）。
# 用法: patch_btb_size.py <输入.v> <输出.v> [entries]   entries 默认 512
import sys
src, dst = sys.argv[1], sys.argv[2]
N = int(sys.argv[3]) if len(sys.argv) > 3 else 512
# 参数：位宽 = log2(N)
import math
w = int(math.log2(N))
assert (1 << w) == N, "N must be a power of 2"
idx_msb = 2 + w - 1          # 索引最高位
tag_lsb = idx_msb + 1        # tag 最低位
tag_bits = 31 - tag_lsb + 1  # tag 位宽
last = N - 1

s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---- 声明 ----
rep("    reg        btb_valid [0:127];", "    reg        btb_valid [0:%d];" % last, "valid")
rep("    reg [22:0] btb_tag   [0:127];", "    reg [%d:0] btb_tag   [0:%d];" % (tag_bits - 1, last), "tag")
rep("    reg [31:0] btb_target[0:127];", "    reg [31:0] btb_target[0:%d];" % last, "target")
rep("    reg [1:0]  btb_cnt   [0:127];", "    reg [1:0]  btb_cnt   [0:%d];" % last, "cnt")
rep("    reg        btb_ret   [0:127];", "    reg        btb_ret   [0:%d];" % last, "ret")
rep("    reg [6:0]  bt_upd_idx;", "    reg [%d:0]  bt_upd_idx;" % (w - 1), "upd idx")
rep("    reg [22:0] bt_upd_tag;", "    reg [%d:0] bt_upd_tag;" % (tag_bits - 1), "upd tag")

# ---- 第一槽索引/tag ----
rep("    wire [6:0]  btb_idx = pc[8:2];",
    "    wire [%d:0]  btb_idx = pc[%d:2];" % (w - 1, idx_msb), "idx")
rep("    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:9]);",
    "    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:%d]);" % tag_lsb, "hit")

# ---- 第二槽索引/tag ----
rep("    wire [6:0]  btb_idx_b = pc_b[8:2];",
    "    wire [%d:0]  btb_idx_b = pc_b[%d:2];" % (w - 1, idx_msb), "idx_b")
rep("    wire        btb_hit_b = btb_valid[btb_idx_b] && (btb_tag[btb_idx_b] == pc_b[31:9]);",
    "    wire        btb_hit_b = btb_valid[btb_idx_b] && (btb_tag[btb_idx_b] == pc_b[31:%d]);" % tag_lsb, "hit_b")

# ---- 更新索引/tag ----
rep("            bt_upd_idx  <= e1_pc[8:2];", "            bt_upd_idx  <= e1_pc[%d:2];" % idx_msb, "upd idx src")
rep("            bt_upd_tag  <= e1_pc[31:9];", "            bt_upd_tag  <= e1_pc[31:%d];" % tag_lsb, "upd tag src")

open(dst, "w").write(s)
print("BTB %d entries (idx pc[%d:2], tag pc[31:%d]) -> %s" % (N, idx_msb, tag_lsb, dst))
