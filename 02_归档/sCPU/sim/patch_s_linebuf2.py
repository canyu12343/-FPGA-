#!/usr/bin/env python3
# s8: 取指行缓冲 v2 —— 双缓冲（2×4 字）+ 预取，BTB 只在填充时查
#
# v1（patch_s_linebuf.py）已验证：把 BTB 移出 pc 环后 setup 从 -0.062 → +0.345ns
# （Fmax 111.5 → 115.9MHz，关键路径不再是 pc 环），但 v1 的填行是阻塞的，
# CoreMark 40.26M 拍（慢 1.67×）。
#
# v2 结构：
#   - 两个 4 字行缓冲（buf 0/1，各 4 字，共 8 个槽：lb_data[0..7] 等，索引 {buf,word}）；
#   - 消费者读"命中哪个缓冲就用哪个"（组合选择），换行时交换 cur；
#   - 预取：当当前行填好后，由"该行第一个 taken 字"算出下一条取指行基址
#         next = tk[w] ? tgt[w] : line_base + 16
#     并把它填进另一个缓冲（1 字/拍，与消费并行）→ 换行时无需等待；
#   - 预测错/未命中：直接用新行覆盖另一个缓冲（此时会停 2 拍，与基线一致）。
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) BTB 索引改成“在途填充请求”的地址 ----------------
rep("""    wire [6:0]  btb_idx = pc[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:9]);""",
    """    // BTB 只在填充回填那一刻查，地址用“在途请求”（fl_pcw），不在取指关键路径上
    wire [31:0] fl_pcw = {fl_tagw, fl_ww, 2'b00};
    wire [6:0]  btb_idx = fl_pcw[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == fl_pcw[31:9]);""",
    "btb idx")

# ---------------- 2) 声明：双缓冲 + 填充/预取状态 ----------------
rep("""    // ---------------- fetch queue ----------------
    reg [31:0] q_inst [0:7];""",
    """    // ---------------- 取指行缓冲 v2：双缓冲 2x4 字 + 预取 ----------------
    reg [31:0] lb_data [0:7];      // 索引 = {buf, word}
    reg [31:0] lb_tgt  [0:7];
    reg        lb_tk   [0:7];
    reg  [7:0] lb_rdy;
    reg [27:0] lb_tag  [0:1];      // pc[31:4]
    reg  [1:0] lb_valid;
    reg        cur;                // 当前消费的缓冲
    reg        fl_busy;            // 正在填一个缓冲
    reg        fl_pend;            // 有响应在途
    reg        fl_buf;             // 正在填的缓冲
    reg [27:0] fl_tag;             // 正在填的行号
    reg  [1:0] fl_w, fl_cnt;
    reg [27:0] fl_tagw;
    reg  [1:0] fl_ww;
    integer    lbi;

    // ---------------- fetch queue ----------------
    reg [31:0] q_inst [0:7];""", "lb decls")

# ---------------- 3) 组合逻辑 ----------------
rep("""    // ---------------- fetch ----------------
    wire flush_reg = redirect_r || trap_r || mret_r;
    wire do_pop = (q_cnt != 4'd0) && !front_hold && !flush_reg;
    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);
    wire q_space = q_next <= 4'd6;
    assign ibus_rsp_ready = !flush_reg;
    always @* begin
        ibus_req_valid  = !rst && !flush_reg && !mem_stall && !ld_stall && q_space;
        ibus_req_addr   = pc;
        ibus1_req_valid = 1'b0;
        ibus1_req_addr  = 32'b0;
    end
    assign ibus1_rsp_ready = 1'b0;""",
    """    // ---------------- fetch ----------------
    wire flush_reg = redirect_r || trap_r || mret_r;
    wire do_pop = (q_cnt != 4'd0) && !front_hold && !flush_reg;

    wire [1:0]  fw      = pc[3:2];
    wire [27:0] lt      = pc[31:4];
    wire        cm      = lb_valid[cur]      && (lb_tag[cur]      == lt);
    wire        om      = lb_valid[~cur]     && (lb_tag[~cur]     == lt);
    wire        use_o   = !cm && om;
    wire [2:0]  ix      = {use_o ? ~cur : cur, fw};
    wire        lb_ok   = (cm || om) && lb_rdy[ix];
    wire        q_space = (q_cnt <= 4'd6);
    wire        fetch_go= lb_ok && q_space && !flush_reg;
    wire        need_ln = !(cm || om);
    wire [31:0] pc_next = lb_tk[ix] ? lb_tgt[ix] : (pc + 32'd4);

    // 当前行填完后的“下一条取指行”基址（由行内第一个 taken 字决定）
    wire [2:0]  i0 = {cur, 2'd0}, i1 = {cur, 2'd1}, i2 = {cur, 2'd2}, i3 = {cur, 2'd3};
    wire        c_ftk = lb_tk[i0] | lb_tk[i1] | lb_tk[i2] | lb_tk[i3];
    wire [2:0]  c_ftw = lb_tk[i0] ? i0 : lb_tk[i1] ? i1 : lb_tk[i2] ? i2 : i3;
    wire [31:0] c_nxt = c_ftk ? lb_tgt[c_ftw] : ({lb_tag[cur], 4'b0} + 32'd16);
    wire [27:0] pf_tag = c_nxt[31:4];
    // 需要预取：另一个缓冲里没有这一行（且当前行已填好、没有别的填充在跑）
    wire        pf_need = (lb_valid[cur] && (lb_rdy[{cur,2'd0}]|lb_rdy[{cur,2'd1}]|lb_rdy[{cur,2'd2}]|lb_rdy[{cur,2'd3}]))
                          && !(lb_valid[~cur] && (lb_tag[~cur] == pf_tag));

    wire [3:0] q_next = {1'b0, q_cnt} + (fetch_go ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);
    assign ibus_rsp_ready = !flush_reg;

    // 填充请求地址
    wire [31:0] fl_pc = {fl_tag, fl_w, 2'b00};
    wire        fl_req = fl_busy || need_ln || pf_need;
    always @* begin
        ibus_req_valid  = !rst && !flush_reg && fl_req && !fl_pend;
        ibus_req_addr   = fl_busy ? fl_pc :
                          (need_ln ? {pc[31:4], fw, 2'b00} : {pf_tag, 2'd0, 2'b00});
        ibus1_req_valid = 1'b0;
        ibus1_req_addr  = 32'b0;
    end
    assign ibus1_rsp_ready = 1'b0;""", "fetch comb")

# ---------------- 4) 顺序块：填充 + 消费 ----------------
rep("""            // ---- fetch queue ----
            if (flush_reg) begin
                q_cnt <= 4'd0; q_head <= 3'd0; q_tail <= 3'd0; rsp_expect <= 1'b0;
                d_valid <= 1'b0;
            end else begin
                // pending fetch response must be enqueued even in a freeze cycle
                if (rsp_expect) begin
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
    """            // ---- fetch queue ----
            if (flush_reg) begin
                q_cnt <= 4'd0; q_head <= 3'd0; q_tail <= 3'd0; rsp_expect <= 1'b0;
                d_valid <= 1'b0;
                fl_busy <= 1'b0; fl_pend <= 1'b0; lb_valid <= 2'b00;
            end else begin
                // ---- 行缓冲填充（响应回填 + BTB 查询都在这里） ----
                if (fl_pend) begin
                    lb_data[fl_ww + {fl_buf, 2'd0}] <= (fl_pcw >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    lb_rdy [fl_ww + {fl_buf, 2'd0}] <= 1'b1;
                    lb_tk  [fl_ww + {fl_buf, 2'd0}] <= btb_pred_taken;
                    lb_tgt [fl_ww + {fl_buf, 2'd0}] <= btb_pred_target;
                end
                fl_pend <= ibus_req_valid && ibus_req_ready;
                if (fl_busy) begin
                    // 继续填同一缓冲的剩余字
                    if (ibus_req_valid && ibus_req_ready) begin
                        fl_tagw <= fl_tag;
                        fl_ww   <= fl_w;
                        fl_w    <= fl_w + 2'd1;
                        fl_cnt  <= fl_cnt + 2'd1;
                        if (fl_cnt == 2'd3) fl_busy <= 1'b0;
                    end
                end else if (need_ln) begin
                    // 未命中：直接覆盖另一个缓冲，填新行（从被请求的字开始）
                    lb_valid[~cur] <= 1'b1;
                    lb_tag[~cur]   <= pc[31:4];
                    lb_rdy[{~cur, 2'd0}] <= 1'b0; lb_rdy[{~cur, 2'd1}] <= 1'b0;
                    lb_rdy[{~cur, 2'd2}] <= 1'b0; lb_rdy[{~cur, 2'd3}] <= 1'b0;
                    fl_busy <= 1'b1;
                    fl_buf  <= ~cur;
                    fl_tag  <= pc[31:4];
                    fl_w    <= fw;
                    fl_cnt  <= 2'd0;
                end else if (pf_need) begin
                    // 预取“当前行的下一条取指行”到另一个缓冲
                    lb_valid[~cur] <= 1'b1;
                    lb_tag[~cur]   <= pf_tag;
                    lb_rdy[{~cur, 2'd0}] <= 1'b0; lb_rdy[{~cur, 2'd1}] <= 1'b0;
                    lb_rdy[{~cur, 2'd2}] <= 1'b0; lb_rdy[{~cur, 2'd3}] <= 1'b0;
                    fl_busy <= 1'b1;
                    fl_buf  <= ~cur;
                    fl_tag  <= pf_tag;
                    fl_w    <= 2'd0;
                    fl_cnt  <= 2'd0;
                end

                if (!mem_stall) begin
                // ---- 取指：行缓冲命中就出队 ----
                if (fetch_go) begin
                    q_inst[q_tail] <= lb_data[ix];
                    q_pc[q_tail]   <= pc;
                    q_ptk[q_tail]  <= lb_tk[ix];
                    q_ptgt[q_tail] <= lb_tgt[ix];
                    q_tail <= q_tail + 2'd1;
                    pc     <= pc_next;
                    if (use_o) cur <= ~cur;      // 消费到另一个缓冲 → 交换
                end""", "fetch seq")

# ---------------- 5) 复位 ----------------
rep("            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;",
    "            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;\n"
    "            lb_valid<=0; cur<=0; lb_tag[0]<=0; lb_tag[1]<=0;\n"
    "            for (lbi=0;lbi<8;lbi=lbi+1) begin lb_rdy[lbi]<=0; lb_tk[lbi]<=0; lb_tgt[lbi]<=0; lb_data[lbi]<=0; end\n"
    "            fl_busy<=0; fl_pend<=0; fl_buf<=0; fl_tag<=0; fl_w<=0; fl_cnt<=0; fl_tagw<=0; fl_ww<=0;",
    "reset lb")

# ---------------- 6) mem_stall 分支的 q_cnt ----------------
rep("""                q_cnt <= q_next;
                end else begin
                    q_cnt <= q_cnt + (rsp_expect ? 4'd1 : 4'd0);
                end""",
    """                q_cnt <= q_next;
                end else begin
                    q_cnt <= q_next;
                end""", "mem_stall q_cnt")

open(dst, "w").write(s)
print("fetch line buffer v2 (double buffered) ->", dst)
