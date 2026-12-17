#!/usr/bin/env python3
# s4：分支方向预测改成 gshare（全局历史 7 位 XOR PC 索引，128×2bit 计数器）
#
# 依据（本轮实测）：CoreMark 20 迭代里重定向 956,074 次，其中
#   **方向错 950,236（99.4%）**、目标错只有 5,836；控制指令 4,834,245 条（占 26%），
#   条件分支方向错误率 19.7%。BTB 扩到 512 项只改善 0.7% → 不是别名问题，
#   是"每个 PC 一个 2 位计数器"这种纯局部预测器太弱。
#
# 改法：
#   - 128 项 2 位计数器 BHT，索引 = pc[8:2] ^ ghr[6:0]（与原来 BTB 同深度，不加深取指 mux）
#   - 7 位全局历史 ghr，每条**控制指令**（条件分支/jal/jalr）在 E2 更新
#   - 预测：btb_hit && (返回地址栈命中 ? 1 : bht_dir)
#   - 预测时的索引随指令流水带下去（req → 队列 → d → de → e1），更新才准
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) 声明 BHT / GHR / 流水携带 ----------------
rep("""    reg        btb_ret   [0:127];""",
    """    reg        btb_ret   [0:127];

    // ---- gshare 方向预测器 ----
    reg [1:0]  bht  [0:127];
    reg [6:0]  ghr;
    reg [6:0]  req_bht_r;
    reg [6:0]  q_bhti [0:7];
    reg [6:0]  d_bhti, de_bhti, e1_bhti;""", "bht decls")

# ---------------- 2) 预测 ----
rep("    wire        btb_pred_taken  = btb_hit && (btb_ret_hit ? 1'b1 : btb_cnt[btb_idx][1]);",
    """    wire [6:0]  bht_idx = pc[8:2] ^ ghr;
    wire        bht_dir = bht[bht_idx][1];
    wire        btb_pred_taken  = btb_hit && (btb_ret_hit ? 1'b1 : bht_dir);""",
    "predict")

# ---------------- 3) 请求时把索引带下去 ----------------
rep("""                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);""",
    """                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    req_bht_r  <= bht_idx;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);""",
    "req bht")

# ---------------- 4) 队列 / 流水携带 ----------------
rep("""                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;""",
    """                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;
                    q_bhti[q_tail] <= req_bht_r;""", "enqueue bhti")

rep("""                    d_inst <= q_inst[q_head];
                    d_pc   <= q_pc[q_head];
                    d_pred_taken  <= q_ptk[q_head];
                    d_pred_target <= q_ptgt[q_head];""",
    """                    d_inst <= q_inst[q_head];
                    d_pc   <= q_pc[q_head];
                    d_pred_taken  <= q_ptk[q_head];
                    d_pred_target <= q_ptgt[q_head];
                    d_bhti <= q_bhti[q_head];""", "pop bhti")

rep("                de_valid <= d_valid && !trap && !do_mret;\n                de_pc    <= d_pc;",
    "                de_valid <= d_valid && !trap && !do_mret;\n                de_bhti  <= d_bhti;\n                de_pc    <= d_pc;",
    "de bhti")

rep("                e1_valid <= de_valid && !trap && !do_mret;\n                e1_a     <= de_rs1_fwd;",
    "                e1_valid <= de_valid && !trap && !do_mret;\n                e1_bhti  <= de_bhti;\n                e1_a     <= de_rs1_fwd;",
    "e1 bhti")

# ---------------- 5) E2 更新 BHT + GHR ----------------
rep("""            // BTB / RAS: capture the update at EX2, write the arrays one cycle later""",
    """            // gshare：控制指令（条件分支/jal/jalr）在 E2 更新方向计数器与全局历史
            if (e1_valid && ex_control) begin
                if (ex_actual_taken)
                    bht[e1_bhti] <= (bht[e1_bhti] == 2'b11) ? 2'b11 : bht[e1_bhti] + 2'b01;
                else
                    bht[e1_bhti] <= (bht[e1_bhti] == 2'b00) ? 2'b00 : bht[e1_bhti] - 2'b01;
                ghr <= {ghr[5:0], ex_actual_taken};
            end

            // BTB / RAS: capture the update at EX2, write the arrays one cycle later""",
    "bht update")

# ---------------- 6) 复位 ----------------
rep("            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;",
    "            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;\n"
    "            ghr<=0; req_bht_r<=0; d_bhti<=0; de_bhti<=0; e1_bhti<=0;", "reset")

open(dst, "w").write(s)
print("gshare predictor ->", dst)
