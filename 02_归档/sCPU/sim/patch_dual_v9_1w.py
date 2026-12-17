#!/usr/bin/env python3
# v9：单宽取指 + D 两槽 + 取指与停顿解耦
#
# 动机（实测）：
#  - v8（D 两槽）把 dual_ok 组合环切掉了，关键路径换成了“第二取指槽的 BTB 查找”
#    （pc → pc+4 → BTB tag RAM → 比较 → btb_tk_b → pc_next），100.17MHz 下 -0.452ns，
#    只能跑到 ~95MHz，分数反而不如单发 111.48MHz。
#  - 但双发平均只需要 ~1.0 条/拍（其余是停顿），8 深队列足以吸收“配对时一拍取 2 条”的突发。
#    → 退回单宽取指（1 条/拍），第二个 BTB 查找整段消失，取指时序回到单发基线水平。
#  - 同时把取指从 mem_stall/ld_stall 解耦（停顿期间继续填队列），补偿单宽取指的带宽。
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) 关闭第二取指槽（grp2 恒 0、pc_next 只用第一槽预测） ----------------
rep("    wire        grp2      = !btb_pred_taken;",
    "    wire        grp2      = 1'b0;   // v9：单宽取指，第二槽关闭", "grp2")

rep("""    wire [31:0] pc_next   = btb_pred_taken ? btb_pred_target :
                            (btb_tk_b ? btb_tgt_b : (pc_b + 32'd4));""",
    """    wire [31:0] pc_next   = btb_pred_taken ? btb_pred_target : (pc + 32'd4);""",
    "pc_next")

# ---------------- 2) 取指与停顿解耦：请求/PC 更新移出 !mem_stall ----------------
rep("        ibus_req_valid  = !rst && !flush_reg && !mem_stall && !ld_stall && q_space;",
    "        ibus_req_valid  = !rst && !flush_reg && q_space;   // v9：停顿期间继续填队列",
    "ibus_req_valid")

rep("""                rsp_expect <= ibus_req_valid && ibus_req_ready;
                if (!mem_stall) begin
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    req_pc1_r  <= pc_b;
                    req_ptk1_r <= btb_tk_b;
                    req_ptgt1_r<= btb_tgt_b;
                    req_grp2   <= grp2;
                    pc <= pc_next;
                end""",
    """                rsp_expect <= ibus_req_valid && ibus_req_ready;
                // v9：取指不再被 mem_stall/ld_stall 挡住（只看队列空间），
                // 这样停顿期间队列仍在填充，停顿结束立刻能连续配对
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    req_pc1_r  <= pc_b;
                    req_ptk1_r <= btb_tk_b;
                    req_ptgt1_r<= btb_tgt_b;
                    req_grp2   <= grp2;
                    pc <= pc_next;
                end
                if (!mem_stall) begin""", "fetch decouple")

open(dst, "w").write(s)
print("v9 single-width fetch ->", dst)
