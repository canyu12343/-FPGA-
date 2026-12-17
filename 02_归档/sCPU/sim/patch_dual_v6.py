#!/usr/bin/env python3
# 双发 v6：在已验证单发版上重建 2 发（lane0 任意合法非 system 指令，lane1 纯 ALU）
# 相对 v3/v4/v5 的关键修正：
#  1) 队列取指偏移：D 里放的是“上一拍弹出的指令”，其后继就是 q_head（不是 q_head+1）；
#     配对时把 q_head+1 弹进 D、q_head 前进 2。
#  2) lane1 与主流水“锁步”：de 不前进（mem_stall / ld_stall&&de_stall）时 c1 也冻结，
#     保证 写回时序关系、休眠窗口、flush 对齐全部可证。
#  3) lane1 操作数捕获与 lane0 同窗（E1 末），新增 c1x(ALU 组合结果) 前递，
#     补齐“上一拍 lane1 结果”这一档。
#  4) 配对规则：lane1 不得读 lane0 的 rd（同拍无前递通路）、rd 不得与 lane0 相同(WAW)、
#     不得依赖 de/e1 的在途 load、停顿/flush 时不允许配对。
import sys
src = sys.argv[1] if len(sys.argv) > 1 else "/root/q7/vsrc/cpu_p200s1.v"
dst = sys.argv[2] if len(sys.argv) > 2 else "/root/q7/vsrc/cpu_d1.v"
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) lane1 寄存器声明 ----------------
rep("""    // ---------------- IF/ID (D input) ----------------
    reg        d_valid;
    reg [31:0] d_inst, d_pc;
    reg        d_pred_taken;
    reg [31:0] d_pred_target;""",
    """    // ---------------- IF/ID (D input) ----------------
    reg        d_valid;
    reg [31:0] d_inst, d_pc;
    reg        d_pred_taken;
    reg [31:0] d_pred_target;

    // ---------------- lane1 (dual issue, ALU only) ----------------
    // 与主流水锁步：c1e 对应 de 里的那条指令（同拍发出），c1x 采操作数，c1w 写回
    reg        c1e_valid, c1x_valid, c1w_valid;
    reg [4:0]  c1e_rs1, c1e_rs2, c1e_rd, c1e_aluop, c1x_rd, c1x_aluop, c1w_rd;
    reg [1:0]  c1e_kind, c1x_kind;
    reg        c1e_isi;
    reg [31:0] c1e_imm, c1e_pc, c1x_a, c1x_b, c1x_pc, c1w_data;
    reg [31:0] c1_result;""", "decls")

# ---------------- 2) E1 前递链加入 c1x / c1w（并缩短关键路径） ----------------
# 关键路径是 e1_a -> ALU(ex_wb_value) -> 前递 mux -> e1_b，每多一级 mux 约 0.8ns。
# 1) 去掉 (de_rs1==0)?0: 这一级多余 mux（所有前递源都排除 rd==0，fallback 已是 0）
# 2) 把“组合来源”的 e1 / c1x 放在最前，让它们少过 mux 级
rep("""    wire [31:0] de_rs1_fwd = (de_rs1==0) ? 32'b0 :
        (ld_fwd && (em_rd==de_rs1)) ? ld_ext :
        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs1)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs1)) ? wb_data : de_rs1_val;
    wire [31:0] de_rs2_fwd = (de_rs2==0) ? 32'b0 :
        (ld_fwd && (em_rd==de_rs2)) ? ld_ext :
        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs2)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs2)) ? wb_data : de_rs2_val;""",
    """    wire [31:0] de_rs1_fwd =
        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :
        (c1x_valid && (c1x_rd==de_rs1)) ? c1_result :
        (ld_fwd && (em_rd==de_rs1)) ? ld_ext :
        (c1w_valid && (c1w_rd==de_rs1)) ? c1w_data :
        (em_can_fwd && (em_rd==de_rs1)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs1)) ? wb_data : de_rs1_val;
    wire [31:0] de_rs2_fwd =
        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :
        (c1x_valid && (c1x_rd==de_rs2)) ? c1_result :
        (ld_fwd && (em_rd==de_rs2)) ? ld_ext :
        (c1w_valid && (c1w_rd==de_rs2)) ? c1w_data :
        (em_can_fwd && (em_rd==de_rs2)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs2)) ? wb_data : de_rs2_val;""", "de fwd")

# ---------------- 3) D 级读旁路加 c1w ----------------
rep("""    wire [31:0] id_rs1_val = (id_rs1==0) ? 32'b0 :
                            (mw_can_fwd && (mw_rd==id_rs1)) ? wb_data : regs[id_rs1];
    wire [31:0] id_rs2_val = (id_rs2==0) ? 32'b0 :
                            (mw_can_fwd && (mw_rd==id_rs2)) ? wb_data : regs[id_rs2];""",
    """    wire [31:0] id_rs1_val = (id_rs1==0) ? 32'b0 :
                            (c1w_valid && (c1w_rd==id_rs1)) ? c1w_data :
                            (mw_can_fwd && (mw_rd==id_rs1)) ? wb_data : regs[id_rs1];
    wire [31:0] id_rs2_val = (id_rs2==0) ? 32'b0 :
                            (c1w_valid && (c1w_rd==id_rs2)) ? c1w_data :
                            (mw_can_fwd && (mw_rd==id_rs2)) ? wb_data : regs[id_rs2];""", "id bypass")

# ---------------- 4) lane1 译码 / 配对规则 / ALU ----------------
rep("""    wire ld_stall = de_stall || d_stall;
    wire front_hold = mem_stall || ld_stall;""",
    """    wire ld_stall = de_stall || d_stall;
    wire front_hold = mem_stall || ld_stall;

    // ================= lane1（第二发，仅 ALU） =================
    // D 里是本拍要发出的指令，队列头 q_head 就是它的后继指令
    wire [31:0] c1_inst  = q_inst[q_head];
    wire [6:0]  c1_op    = c1_inst[6:0];
    wire [2:0]  c1_f3    = c1_inst[14:12];
    wire [6:0]  c1_f7    = c1_inst[31:25];
    wire        c1_is_r  = (c1_op == 7'b0110011);
    wire        c1_is_i  = (c1_op == 7'b0010011);
    wire        c1_is_lui= (c1_op == 7'b0110111);
    wire        c1_is_aup= (c1_op == 7'b0010111);
    wire        c1_uses_rs = c1_is_r || c1_is_i;
    wire [4:0]  c1_rs1   = c1_inst[19:15];
    wire [4:0]  c1_rs2   = c1_inst[24:20];
    wire [4:0]  c1_rd    = c1_inst[11:7];
    wire [31:0] c1_imm   = (c1_is_lui || c1_is_aup) ? {c1_inst[31:12], 12'b0}
                                                     : {{20{c1_inst[31]}}, c1_inst[31:20]};
    wire [1:0]  c1_kind  = c1_is_lui ? 2'd1 : (c1_is_aup ? 2'd2 : 2'd0);
    wire        c1_r_ok  = c1_is_r && ((c1_f7==7'b0000000) ||
                            (c1_f7==7'b0100000 && (c1_f3==3'b000 || c1_f3==3'b101)));
    wire        c1_i_ok  = c1_is_i && ((c1_f3!=3'b001 && c1_f3!=3'b101) ||
                            (c1_f7==7'b0000000) ||
                            (c1_f7==7'b0100000 && c1_f3==3'b101));
    wire        c1_legal = c1_r_ok || c1_i_ok || c1_is_lui || c1_is_aup;
    wire [4:0]  c1_aluop = c1_is_i ?
        ((c1_f3==3'b000) ? ALU_ADD : (c1_f3==3'b010) ? ALU_SLT : (c1_f3==3'b011) ? ALU_SLTU :
         (c1_f3==3'b100) ? ALU_XOR : (c1_f3==3'b110) ? ALU_OR  : (c1_f3==3'b111) ? ALU_AND :
         (c1_f3==3'b001) ? ALU_SLL : (c1_inst[30] ? ALU_SRA : ALU_SRL)) :
        ((c1_f3==3'b000) ? (c1_inst[30] ? ALU_SUB : ALU_ADD) : (c1_f3==3'b001) ? ALU_SLL :
         (c1_f3==3'b010) ? ALU_SLT : (c1_f3==3'b011) ? ALU_SLTU : (c1_f3==3'b100) ? ALU_XOR :
         (c1_f3==3'b101) ? (c1_inst[30] ? ALU_SRA : ALU_SRL) : (c1_f3==3'b110) ? ALU_OR : ALU_AND);

    always @* begin
        if (c1x_kind == 2'd1)      c1_result = c1x_b;              // lui : 立即数
        else if (c1x_kind == 2'd2) c1_result = c1x_pc + c1x_b;     // auipc : pc + 立即数
        else case (c1x_aluop)
          ALU_ADD: c1_result = c1x_a + c1x_b;
          ALU_SUB: c1_result = c1x_a - c1x_b;
          ALU_AND: c1_result = c1x_a & c1x_b;
          ALU_OR:  c1_result = c1x_a | c1x_b;
          ALU_XOR: c1_result = c1x_a ^ c1x_b;
          ALU_SLL: c1_result = c1x_a << c1x_b[4:0];
          ALU_SRL: c1_result = c1x_a >> c1x_b[4:0];
          ALU_SRA: c1_result = $signed(c1x_a) >>> c1x_b[4:0];
          ALU_SLT: c1_result = ($signed(c1x_a) < $signed(c1x_b)) ? 32'd1 : 32'd0;
          ALU_SLTU:c1_result = (c1x_a < c1x_b) ? 32'd1 : 32'd0;
          default: c1_result = 32'b0;
        endcase
    end

    // lane1 操作数：与 lane0 同一前递窗口（E1 末采样）
    wire [31:0] c1_rs1_fwd =
        (e1_can_fwd && (e1_rd==c1e_rs1)) ? ex_wb_value :
        (c1x_valid && (c1x_rd==c1e_rs1)) ? c1_result :
        (ld_fwd && (em_rd==c1e_rs1)) ? ld_ext :
        (c1w_valid && (c1w_rd==c1e_rs1)) ? c1w_data :
        (em_can_fwd && (em_rd==c1e_rs1)) ? em_alu :
        (mw_can_fwd && (mw_rd==c1e_rs1)) ? wb_data : regs[c1e_rs1];
    wire [31:0] c1_rs2_fwd = c1e_isi ? c1e_imm :
        (e1_can_fwd && (e1_rd==c1e_rs2)) ? ex_wb_value :
        (c1x_valid && (c1x_rd==c1e_rs2)) ? c1_result :
        (ld_fwd && (em_rd==c1e_rs2)) ? ld_ext :
        (c1w_valid && (c1w_rd==c1e_rs2)) ? c1w_data :
        (em_can_fwd && (em_rd==c1e_rs2)) ? em_alu :
        (mw_can_fwd && (mw_rd==c1e_rs2)) ? wb_data : regs[c1e_rs2];

    // 配对合法性
    wire c1_raw0  = id_reg_we && (id_rd!=0) &&
                    ((c1_uses_rs && (c1_rs1==id_rd)) || (c1_is_r && (c1_rs2==id_rd)));
    wire c1_waw0  = (c1_rd != 0) && (c1_rd == id_rd);
    wire c1_ldhaz = (de_ld && ((c1_uses_rs && c1_rs1==de_rd) || (c1_is_r && c1_rs2==de_rd))) ||
                    (e1_ld && ((c1_uses_rs && c1_rs1==e1_rd) || (c1_is_r && c1_rs2==e1_rd)));
    // 注意：这里故意不再检查 id_legal —— 非法指令照样可以当 lane0（它在 E2 才 trap，
    // trap 的 flush 会把 lane1 一起冲掉），这样关键路径 d_inst->译码->dual_ok->队列读地址
    // 上少掉一整棵 funct3/funct7 合法性树（实测省 ~2ns）。
    wire dual_ok  = d_valid && (q_cnt >= 4'd2) && c1_legal &&
                    !id_is_system && (c1_rd != 0) &&
                    !c1_raw0 && !c1_waw0 && !c1_ldhaz && !flush_reg &&
                    !mem_stall && !ld_stall;

    // lane1 与 de 锁步：de 被冻结时 c1 一起冻结
    wire c1_hold  = mem_stall || (ld_stall && de_stall);""", "lane1 logic")

# ---------------- 5) 队列双弹 ----------------
rep("""                if (do_pop) begin
                    d_inst <= q_inst[q_head];
                    d_pc   <= q_pc[q_head];
                    d_pred_taken  <= q_ptk[q_head];
                    d_pred_target <= q_ptgt[q_head];
                    d_valid <= 1'b1;
                    q_head <= q_head + 2'd1;
                end else if (!d_valid || ld_stall) begin""",
    """                if (do_pop) begin
                    d_inst <= q_inst[q_head + (dual_ok ? 3'd1 : 3'd0)];
                    d_pc   <= q_pc  [q_head + (dual_ok ? 3'd1 : 3'd0)];
                    d_pred_taken  <= q_ptk [q_head + (dual_ok ? 3'd1 : 3'd0)];
                    d_pred_target <= q_ptgt[q_head + (dual_ok ? 3'd1 : 3'd0)];
                    d_valid <= 1'b1;
                    q_head <= q_head + (dual_ok ? 3'd2 : 3'd1);
                end else if (!d_valid || ld_stall) begin""", "queue pop")

# ---------------- 6) q_next（同时考虑双填/双弹） ----------------
rep("    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);",
    "    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? (req_grp2 ? 4'd2 : 4'd1) : 4'd0)\n"
    "                        - (do_pop ? (dual_ok ? 4'd2 : 4'd1) : 4'd0);",
    "q_next")

# ---------------- 7) lane1 流水寄存器 ----------------
rep("""            // pc on registered redirect""",
    """            // ---- lane1（第二发）：控制 -> 操作数 -> ALU/写回 ----
            if (rst) begin
                c1e_valid <= 1'b0; c1x_valid <= 1'b0; c1w_valid <= 1'b0;
                c1e_rs1 <= 0; c1e_rs2 <= 0; c1e_rd <= 0; c1e_kind <= 0; c1e_isi <= 0;
                c1e_imm <= 0; c1e_pc <= 0; c1e_aluop <= 0; c1x_rd <= 0; c1x_aluop <= 0;
                c1x_kind <= 0; c1x_pc <= 0;
                c1x_a <= 0; c1x_b <= 0; c1w_rd <= 0; c1w_data <= 0;
            end else if (flush_reg) begin
                c1e_valid <= 1'b0; c1x_valid <= 1'b0; c1w_valid <= 1'b0;
                c1e_rd <= 0; c1x_rd <= 0; c1w_rd <= 0;
            end else if (c1_hold) begin
                // 与主流水一起冻结（不清在途结果）
            end else begin
                c1e_valid <= dual_ok;
                c1x_valid <= c1e_valid;
                c1w_valid <= c1x_valid;
                c1e_rs1   <= c1_rs1;
                c1e_rs2   <= c1_rs2;
                c1e_rd    <= c1_rd;
                c1e_kind  <= c1_kind;
                c1e_isi   <= (c1_is_i || c1_is_lui || c1_is_aup);
                c1e_imm   <= c1_imm;
                c1e_pc    <= q_pc[q_head];
                c1e_aluop <= c1_aluop;
                c1x_a     <= c1_rs1_fwd;
                c1x_b     <= c1_rs2_fwd;
                c1x_rd    <= c1e_rd;
                c1x_kind  <= c1e_kind;
                c1x_pc    <= c1e_pc;
                c1x_aluop <= c1e_aluop;
                c1w_rd    <= c1x_rd;
                c1w_data  <= c1_result;
            end

            // pc on registered redirect""", "lane1 regs")

# ---------------- 8) 第二写口 ----------------
rep("""            if (mw_valid && mw_reg_we && (mw_rd!=0)) regs[mw_rd] <= wb_data;""",
    """            if (mw_valid && mw_reg_we && (mw_rd!=0)) regs[mw_rd] <= wb_data;
            // lane1 写回（年轻者后写，同拍冲突时 lane1 优先）
            if (c1w_valid && (c1w_rd!=0) && !flush_reg) regs[c1w_rd] <= c1w_data;""", "wb2")

# ================= 前段双取（2 word/拍，用第二 imem 口） =================
# 单发版每拍最多取 1 条，队列深度恒为 1，双发永远配不上对。
# 这里用 SoC 的第二取指通道同时取 pc / pc+4，队列可 2 条/拍填充。
rep("""    reg        rsp_expect;
    reg        req_ptk_r;
    reg [31:0] req_pc_r, req_ptgt_r;""",
    """    reg        rsp_expect;
    reg        req_ptk_r;
    reg [31:0] req_pc_r, req_ptgt_r;
    reg        req_ptk1_r, req_grp2;
    reg [31:0] req_pc1_r, req_ptgt1_r;""", "req regs")

rep("""    wire        btb_pred_taken  = btb_hit && (btb_ret_hit ? 1'b1 : btb_cnt[btb_idx][1]);""",
    """    wire        btb_pred_taken  = btb_hit && (btb_ret_hit ? 1'b1 : btb_cnt[btb_idx][1]);

    // 第二取指槽（pc+4）：只在第一槽“预测不跳”时才属于同一条预测路径
    wire [31:0] pc_b      = pc + 32'd4;
    wire [6:0]  btb_idx_b = pc_b[8:2];
    wire        btb_hit_b = btb_valid[btb_idx_b] && (btb_tag[btb_idx_b] == pc_b[31:9]);
    wire        btb_tk_b  = btb_hit_b && (btb_ret[btb_idx_b] ? 1'b1 : btb_cnt[btb_idx_b][1]);
    wire [31:0] btb_tgt_b = btb_target[btb_idx_b];
    wire        grp2      = !btb_pred_taken;
    wire [31:0] pc_next   = btb_pred_taken ? btb_pred_target :
                            (btb_tk_b ? btb_tgt_b : (pc_b + 32'd4));""", "btb slot b")

rep("""    always @* begin
        ibus_req_valid  = !rst && !flush_reg && !mem_stall && !ld_stall && q_space;
        ibus_req_addr   = pc;
        ibus1_req_valid = 1'b0;
        ibus1_req_addr  = 32'b0;
    end
    assign ibus1_rsp_ready = 1'b0;""",
    """    always @* begin
        ibus_req_valid  = !rst && !flush_reg && !mem_stall && !ld_stall && q_space;
        ibus_req_addr   = pc;
        ibus1_req_valid = ibus_req_valid && grp2;
        ibus1_req_addr  = pc_b;
    end
    assign ibus1_rsp_ready = !flush_reg;""", "req block")

rep("""                if (rsp_expect) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;
                    q_tail <= q_tail + 2'd1;
                end
                rsp_expect <= ibus_req_valid && ibus_req_ready;
                if (!mem_stall) begin
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end""",
    """                if (rsp_expect) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;
                    if (req_grp2) begin
                        q_inst[q_tail + 3'd1] <= (req_pc1_r >= 32'h0000_8000) ? 32'h00000013 : ibus1_rsp_rdata;
                        q_pc[q_tail + 3'd1]   <= req_pc1_r;
                        q_ptk[q_tail + 3'd1]  <= req_ptk1_r;
                        q_ptgt[q_tail + 3'd1] <= req_ptgt1_r;
                        q_tail <= q_tail + 3'd2;
                    end else begin
                        q_tail <= q_tail + 3'd1;
                    end
                end
                rsp_expect <= ibus_req_valid && ibus_req_ready;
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
                end""", "enqueue")

rep("            req_pc_r<=0; req_ptgt_r<=0; req_ptk_r<=0;",
    "            req_pc_r<=0; req_ptgt_r<=0; req_ptk_r<=0;\n"
    "            req_pc1_r<=0; req_ptgt1_r<=0; req_ptk1_r<=0; req_grp2<=0;", "req reset")

rep("""                end else begin
                    q_cnt <= q_cnt + (rsp_expect ? 4'd1 : 4'd0);
                end""",
    """                end else begin
                    // mem_stall 时 do_pop/dual_ok 均被 front_hold 关掉，q_next 仍然精确
                    q_cnt <= q_next;
                end""", "q_cnt stall")

# ---------------- 9) trap 不得在 flush 拍被“重入” ----------------
# 现象：mret 指令因 store 占用 mem_stall 而停在 E1 两拍；第一拍已按 mret_r 生效
# （mstatus.MIE 恢复），第二拍同一条 mret 仍在 E1 上，定时器中断把它当成普通指令
# 再次 trap，mepc 被记成 0xdc，形成 mret/中断风暴。flush_reg=1 时 E1 里的指令
# 一定会被冲掉，因此该拍不应再判 trap/中断。
rep("    wire trap           = (exc_any || irq_taken) && !redirect_r;",
    "    wire trap           = (exc_any || irq_taken) && !redirect_r && !flush_reg;",
    "trap flush gate")

open(dst, "w").write(s)
print("dual v6+2wide-fetch ->", dst)
