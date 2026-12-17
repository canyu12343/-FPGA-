#!/usr/bin/env python3
# s8: 取指行缓�?v2 —�?双缓冲（2x4 字）+ 预取，BTB 只在填充时查
#
# v1 已验证时序：setup -0.062 -> +0.345ns（Fmax 111.5 -> 115.9MHz，pc 环不再是关键路径）�?# v1 的问题：填行阻塞，CoreMark 40.26M 拍（�?1.67x）�?#
# v2�?#   - 两个 4 字行缓冲（索�?{buf,word}=0..7），消费者按 tag 命中哪个用哪个，换行时交�?cur�?#   - 填充是流水线式的：每拍发一个请求，1 拍后回填（fl_tagw/fl_ww/fl_bufw 记录在途请求）�?#   - 预取：当前行**填满�?*，由行内第一�?taken 字算出下一条取指行
#         next = tk[w] ? tgt[w] : line_base + 16
#     并填进另一个缓冲（与消费并行）�?换行不用等；
#   - 真未命中：直接用新行覆盖另一个缓冲（�?~2 拍，与基线相同）�?import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) BTB 索引 = 在途填充请求的地址 ----------------
rep("""    wire [6:0]  btb_idx = pc[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:9]);""",
    """    // BTB 只在填充回填那一刻查，地址用“在途请求”（不在取指关键路径上）
    wire [31:0] fl_pcw = {fl_tagw, fl_ww, 2'b00};
    wire [6:0]  btb_idx = fl_pcw[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == fl_pcw[31:9]);""",
    "btb idx")

# ---------------- 2) 声明 ----------------
rep("""    // ---------------- fetch queue ----------------
    reg [31:0] q_inst [0:7];""",
    """    // ---------------- 取指行缓�?v2：双缓冲 2x4 �?+ 预取 ----------------
    reg [31:0] lb_data [0:7];      // 索引 = {buf, word}
    reg [31:0] lb_tgt  [0:7];
    reg        lb_tk   [0:7];
    reg  [7:0] lb_rdy;
    reg [27:0] lb_tag  [0:1];
    reg  [1:0] lb_valid;
    reg        cur;
    reg        fl_busy;
    reg        fl_vld;
    reg        fl_buf;
    reg [27:0] fl_tag;
    reg  [1:0] fl_w, fl_cnt;
    reg [27:0] fl_tagw;
    reg  [1:0] fl_ww;
    reg        fl_bufw;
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
    wire        cm      = lb_valid[cur]  && (lb_tag[cur]  == lt);
    wire        om      = lb_valid[~cur] && (lb_tag[~cur] == lt);
    wire        use_o   = !cm && om;
    wire [2:0]  ix      = {use_o ? ~cur : cur, fw};
    wire        lb_ok   = (cm || om) && lb_rdy[ix];
    wire        q_space = (q_cnt <= 4'd6);
    wire        fetch_go= lb_ok && q_space && !flush_reg;
    wire        need_ln = !(cm || om);
    wire [31:0] pc_next = lb_tk[ix] ? lb_tgt[ix] : (pc + 32'd4);

    // 当前缓冲是否填满；填满后由“行内第一�?taken 字”算下一条取指行
    wire [2:0]  i0 = {cur, 2'd0}, i1 = {cur, 2'd1}, i2 = {cur, 2'd2}, i3 = {cur, 2'd3};
    wire        cur_ok4 = lb_valid[cur] & lb_rdy[i0] & lb_rdy[i1] & lb_rdy[i2] & lb_rdy[i3];
    wire        c_ftk = lb_tk[i0] | lb_tk[i1] | lb_tk[i2] | lb_tk[i3];
    wire [2:0]  c_ftw = lb_tk[i0] ? i0 : lb_tk[i1] ? i1 : lb_tk[i2] ? i2 : i3;
    wire [31:0] c_nxt = c_ftk ? lb_tgt[c_ftw] : ({lb_tag[cur], 4'b0} + 32'd16);
    wire [27:0] pf_tag = c_nxt[31:4];
    wire        pf_need = cur_ok4 && !(lb_valid[~cur] && (lb_tag[~cur] == pf_tag)) && (pf_tag != lb_tag[cur]);

    wire [3:0] q_next = {1'b0, q_cnt} + (fetch_go ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);
    assign ibus_rsp_ready = !flush_reg;

    // 填充请求地址（发起新�?�?继续当前行）
    wire [31:0] fl_pc = {fl_tag, fl_w, 2'b00};
    // ����������䲻��ͬ�Ĳ���ͬһ�ۣ�NBA ˳�����������ǻ���� �������Ĳ����������
    wire        need_ln_s = need_ln && !fl_vld;
    wire        pf_need_s = pf_need && !fl_vld;
    wire [31:0] st_pc = need_ln_s ? {pc[31:4], fw, 2'b00} : {pf_tag, 2'd0, 2'b00};
    always @* begin
        ibus_req_valid  = !rst && !flush_reg && (fl_busy || need_ln_s || pf_need_s);
        ibus_req_addr   = fl_busy ? fl_pc : st_pc;
        ibus1_req_valid = 1'b0;
        ibus1_req_addr  = 32'b0;
    end
    assign ibus1_rsp_ready = 1'b0;""", "fetch comb")

# ---------------- 4) 顺序�?----------------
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
                fl_busy <= 1'b0; fl_vld <= 1'b0; lb_valid <= 2'b00;
            end else begin
                // ---- 填充回填�? 拍前的请求；用记录下来的在途地址�?BTB�?----
                if (fl_vld) begin
                    lb_data[{fl_bufw, fl_ww}] <= (fl_pcw >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    lb_rdy [{fl_bufw, fl_ww}] <= 1'b1;
                    lb_tk  [{fl_bufw, fl_ww}] <= btb_pred_taken;
                    lb_tgt [{fl_bufw, fl_ww}] <= btb_pred_target;
                end
                fl_vld <= ibus_req_valid && ibus_req_ready;
                // 记录在途请�?                if (ibus_req_valid && ibus_req_ready) begin
                    fl_tagw <= fl_busy ? fl_tag : (need_ln_s ? pc[31:4] : pf_tag);
                    fl_ww   <= fl_busy ? fl_w   : (need_ln_s ? fw : 2'd0);
                    fl_bufw <= fl_busy ? fl_buf : ~cur;
                end
                // 填充控制
                if (fl_busy) begin
                    if (ibus_req_valid && ibus_req_ready) begin
                        fl_w   <= fl_w + 2'd1;
                        fl_cnt <= fl_cnt + 2'd1;
                        if (fl_cnt == 2'd3) fl_busy <= 1'b0;
                    end
                end else if (need_ln_s) begin
                    lb_valid[~cur] <= 1'b1;
                    lb_tag[~cur]   <= pc[31:4];
                    lb_rdy[{~cur, 2'd0}] <= 1'b0; lb_rdy[{~cur, 2'd1}] <= 1'b0;
                    lb_rdy[{~cur, 2'd2}] <= 1'b0; lb_rdy[{~cur, 2'd3}] <= 1'b0;
                    fl_busy <= 1'b1;
                    fl_buf  <= ~cur;
                    fl_tag  <= pc[31:4];
                    fl_w    <= fw;
                    fl_cnt  <= 2'd0;
                end else if (pf_need_s) begin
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
                // ---- 取指：行缓冲命中就出�?----
                if (fetch_go) begin
                    q_inst[q_tail] <= lb_data[ix];
                    q_pc[q_tail]   <= pc;
                    q_ptk[q_tail]  <= lb_tk[ix];
                    q_ptgt[q_tail] <= lb_tgt[ix];
                    q_tail <= q_tail + 2'd1;
                    pc     <= pc_next;
                    if (use_o) cur <= ~cur;
                end""", "fetch seq")

# ---------------- 5) 复位 ----------------
rep("            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;",
    "            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;\n"
    "            lb_valid<=0; cur<=0; lb_tag[0]<=0; lb_tag[1]<=0;\n"
    "            for (lbi=0;lbi<8;lbi=lbi+1) begin lb_rdy[lbi]<=0; lb_tk[lbi]<=0; lb_tgt[lbi]<=0; lb_data[lbi]<=0; end\n"
    "            fl_busy<=0; fl_vld<=0; fl_buf<=0; fl_tag<=0; fl_w<=0; fl_cnt<=0; fl_tagw<=0; fl_ww<=0; fl_bufw<=0;",
    "reset lb")

# ---------------- 6) mem_stall 分支 q_cnt ----------------
rep("""                q_cnt <= q_next;
                end else begin
                    q_cnt <= q_cnt + (rsp_expect ? 4'd1 : 4'd0);
                end""",
    """                q_cnt <= q_next;
                end else begin
                    q_cnt <= q_next;
                end""", "mem_stall q_cnt")

open(dst, "w").write(s)
print("fetch line buffer v2 ->", dst)
