#!/usr/bin/env python3
# s0：单发基线的前端优化——取指与停顿解耦
#
# 现状：ibus_req_valid 带 !mem_stall && !ld_stall，且请求/PC 更新在 if (!mem_stall) 里，
# 所以每次访存停顿/load-use 停顿期间取指也停了，队列（本来就浅）被抽干；
# 停顿结束后还要等 2 拍取指才能继续发指令。
#
# 改法：取指只看队列空间（q_space），停顿期间继续预取；请求捕获/PC 更新移出 !mem_stall 块。
# 队列只有 8 深，q_space 会自然限制预取深度，不会溢出。
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

rep("        ibus_req_valid  = !rst && !flush_reg && !mem_stall && !ld_stall && q_space;",
    "        ibus_req_valid  = !rst && !flush_reg && q_space;   // 停顿期间继续预取", "req valid")

rep("""                rsp_expect <= ibus_req_valid && ibus_req_ready;
                if (!mem_stall) begin
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end""",
    """                rsp_expect <= ibus_req_valid && ibus_req_ready;
                // 请求与 PC 更新不再被 mem_stall 挡住
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end
                if (!mem_stall) begin""", "req capture")

open(dst, "w").write(s)
print("single-core fetch decouple ->", dst)
