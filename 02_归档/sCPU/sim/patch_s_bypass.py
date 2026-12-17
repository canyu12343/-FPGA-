#!/usr/bin/env python3
# s3：队列空时"取指响应直通 D 段"（省 1 拍/次重定向，实测重定向 95 万次 → 约 4%）
#
# 现状路径：pc 更新 → 发请求(1 拍) → imem 回数据(1 拍) → 入队(1 拍) → 弹出(1 拍) → 发射
# 重定向后队列必为空，所以"入队→弹出"这一拍是纯浪费。
# 改法：队列空 + D 空 + 有在途响应时，把响应直接写进 D（不入队）。
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# 1) 直通条件
rep("    wire do_pop = (q_cnt != 4'd0) && !front_hold && !flush_reg;",
    """    wire do_pop = (q_cnt != 4'd0) && !front_hold && !flush_reg;
    // 队列空、D 空、有在途取指响应 → 直通进 D（省掉入队再弹出的一拍）
    wire d_bypass = rsp_expect && (q_cnt == 4'd0) && !d_valid && !ld_stall && !flush_reg;""",
    "d_bypass")

# 2) q_next 不计这次“入队”
rep("    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);",
    "    wire [3:0] q_next = {1'b0, q_cnt} + ((rsp_expect && !d_bypass) ? 4'd1 : 4'd0)"
    " - (do_pop ? 4'd1 : 4'd0);", "q_next")

# 3) 响应处理：直通时写 D，否则照旧入队
rep("""                if (rsp_expect) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;
                    q_tail <= q_tail + 2'd1;
                end""",
    """                if (rsp_expect && !d_bypass) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;
                    q_tail <= q_tail + 2'd1;
                end""", "enqueue")

# 4) 直通写 D（放在 pop 逻辑之后，优先级最高）
rep("""                end else if (!d_valid || ld_stall) begin
                    d_valid <= d_valid && ld_stall; // hold D on ld_stall
                end else begin
                    d_valid <= 1'b0;
                end""",
    """                end else if (!d_valid || ld_stall) begin
                    d_valid <= d_valid && ld_stall; // hold D on ld_stall
                end else begin
                    d_valid <= 1'b0;
                end
                if (d_bypass) begin
                    d_inst <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    d_pc   <= req_pc_r;
                    d_pred_taken  <= req_ptk_r;
                    d_pred_target <= req_ptgt_r;
                    d_valid <= 1'b1;
                end""", "bypass write")

open(dst, "w").write(s)
print("single-core queue bypass ->", dst)
