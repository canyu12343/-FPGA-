#!/usr/bin/env python3
# v8：D 段两槽（D0/D1），切断“译码→dual_ok→队列读地址→d_inst”组合环
#
# 现状（v6/v7）：
#   lane0 = d_*（寄存器）
#   lane1 = q_inst[q_head]（组合读队列）
#   弹出索引 = q_head + (dual_ok ? 1 : 0)
# → dual_ok 同时影响“队列读地址”和“读出来的数据”，与 d_inst 的译码构成一条
#   d_inst → 译码 → dual_ok → 索引/8:1读 → d_inst 的长组合环（实测 9.7–11.4ns，
#   布点随机性极大，111.48MHz 下 -0.7…-0.8ns，板上跑飞）。
#
# v8 结构（D 两槽）：
#   lane0 = d_*（D0），lane1 = d1_*（D1，D0 的后继，同样是寄存器）
#   队列读地址只依赖 q_head / q_head+1（不再含 dual_ok）
#   每拍按“发出条数”补槽：
#     双发/空槽(refill2) → D0<=q[h], D1<=q[h+1]，h += 2
#     单发               → D1→D0，D1<=q[h]，h += 1
#   这样 dual_ok 只落在 D 寄存器的数据 mux 上，组合环被切断。
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) 声明第二槽 ----------------
rep("""    reg        d_valid;
    reg [31:0] d_inst, d_pc;
    reg        d_pred_taken;
    reg [31:0] d_pred_target;""",
    """    reg        d_valid;
    reg [31:0] d_inst, d_pc;
    reg        d_pred_taken;
    reg [31:0] d_pred_target;

    // ---- D 第二槽（lane1）：d1_* 恒为 d_* 的后继指令 ----
    reg        d1_valid;
    reg [31:0] d1_inst, d1_pc;
    reg        d1_pred_taken;
    reg [31:0] d1_pred_target;""", "d1 decls")

# ---------------- 2) lane1 改从 D1 取，不再组合读队列 ----------------
rep("    wire [31:0] c1_inst  = qi_rd(q_head);",
    "    wire [31:0] c1_inst  = d1_inst;", "c1_inst")
rep("    wire [31:0] c1_pc_dbg = qpc_rd(q_head);   // 仅供仿真 trace",
    "    wire [31:0] c1_pc_dbg = d1_pc;   // 仅供仿真 trace", "c1_pc_dbg")
rep("                c1e_pc    <= qpc_rd(q_head);",
    "                c1e_pc    <= d1_pc;", "c1e_pc")

# ---------------- 3) 配对要求第二槽有效（两槽都在寄存器里，队列深度不再限制配对） ----------------
rep("    wire dual_ok  = d_valid && (q_cnt >= 4'd2) && c1_legal &&",
    "    wire dual_ok  = d_valid && d1_valid && c1_legal &&", "dual_ok")

# ---------------- 4) 新的取指/补槽逻辑（替换 do_pop 与 q_next） ----------------
rep("""    wire do_pop = (q_cnt != 4'd0) && !front_hold && !flush_reg;""",
    """    // ---- D 两槽补槽逻辑 ----
    wire        adv     = !front_hold && !flush_reg;                       // 流水推进
    wire [1:0]  niss    = adv ? ({1'b0, d_valid} + {1'b0, dual_ok}) : 2'd0; // 本拍发出条数
    wire        refill2 = (niss != 2'd1) || !d1_valid;  // 双发/槽空/无后继 → 补两条；否则单发补一条
    wire [1:0]  qav     = (q_cnt >= 4'd2) ? 2'd2 : ((q_cnt != 4'd0) ? 2'd1 : 2'd0);
    wire [1:0]  popn    = adv ? (refill2 ? qav : ((qav >= 2'd1) ? 2'd1 : 2'd0)) : 2'd0;
    wire        do_pop  = (popn != 2'd0);""", "adv/popn")

rep("    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? (req_grp2 ? 4'd2 : 4'd1) : 4'd0)\n"
    "                        - (do_pop ? (dual_ok ? 4'd2 : 4'd1) : 4'd0);",
    "    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? (req_grp2 ? 4'd2 : 4'd1) : 4'd0)\n"
    "                        - {2'b0, popn};", "q_next")

# ---------------- 5) 补槽（替换旧的单槽弹出） ----------------
rep("""                if (do_pop) begin
                    d_inst <= qi_rd (q_head + (dual_ok ? 3'd1 : 3'd0));
                    d_pc   <= qpc_rd(q_head + (dual_ok ? 3'd1 : 3'd0));
                    d_pred_taken  <= qpk_rd(q_head + (dual_ok ? 3'd1 : 3'd0));
                    d_pred_target <= qpt_rd(q_head + (dual_ok ? 3'd1 : 3'd0));
                    d_valid <= 1'b1;
                    q_head <= q_head + (dual_ok ? 3'd2 : 3'd1);
                end else if (!d_valid || ld_stall) begin
                    d_valid <= d_valid && ld_stall; // hold D on ld_stall
                end else begin
                    d_valid <= 1'b0;
                end""",
    """                if (adv) begin
                    if (refill2) begin
                        // 两个槽都重填：地址只有 q_head / q_head+1，与 dual_ok 无关
                        d_valid  <= (popn >= 2'd1);
                        d_inst   <= qi_rd (q_head);
                        d_pc     <= qpc_rd(q_head);
                        d_pred_taken  <= qpk_rd(q_head);
                        d_pred_target <= qpt_rd(q_head);
                        d1_valid <= (popn >= 2'd2);
                        d1_inst  <= qi_rd (q_head + 3'd1);
                        d1_pc    <= qpc_rd(q_head + 3'd1);
                        d1_pred_taken  <= qpk_rd(q_head + 3'd1);
                        d1_pred_target <= qpt_rd(q_head + 3'd1);
                    end else begin
                        // 单发：D1 升到 D0，队列头补进 D1
                        d_valid  <= d1_valid;
                        d_inst   <= d1_inst;
                        d_pc     <= d1_pc;
                        d_pred_taken  <= d1_pred_taken;
                        d_pred_target <= d1_pred_target;
                        d1_valid <= (popn >= 2'd1);
                        d1_inst  <= qi_rd (q_head);
                        d1_pc    <= qpc_rd(q_head);
                        d1_pred_taken  <= qpk_rd(q_head);
                        d1_pred_target <= qpt_rd(q_head);
                    end
                    q_head <= q_head + {1'b0, popn};
                end""", "refill")

# ---------------- 6) 复位/flush 清第二槽 ----------------
rep("            d_valid<=0; d_inst<=0; d_pc<=0; d_pred_taken<=0; d_pred_target<=0;",
    "            d_valid<=0; d_inst<=0; d_pc<=0; d_pred_taken<=0; d_pred_target<=0;\n"
    "            d1_valid<=0; d1_inst<=0; d1_pc<=0; d1_pred_taken<=0; d1_pred_target<=0;", "reset d1")

rep("""            if (flush_reg) begin
                d_valid <= 1'b0;
                de_valid <= 1'b0;
                e1_valid <= 1'b0;
            end""",
    """            if (flush_reg) begin
                d_valid <= 1'b0;
                d1_valid <= 1'b0;
                de_valid <= 1'b0;
                e1_valid <= 1'b0;
            end""", "flush d1")

open(dst, "w").write(s)
print("v8 two-slot D ->", dst)
