#!/usr/bin/env python3
# s7: 取指行缓冲（I-cache 雏形）—— 4 字/行 + 行内预测信息，BTB 只在填充时查
#
# 动机（实测关键路径就是这条）：
#   pc -> btb_idx -> BTB tag/target/cnt RAM -> 比较 -> btb_pred_taken -> pc_next -> pc
# 单发基线 111.48MHz 的 setup 只有 -0.062ns，这条环就是瓶颈；
# 双发加"第二取指槽"后更是 -0.7…-0.9ns（频率掉到 96MHz）。
#
# 做法：
#   1) 4 字行缓冲（lb_data/lb_tgt/lb_tk/lb_rdy + lb_tag=pc[31:4]），命中时取指直接从寄存器出；
#   2) 行内每个字在"填行"时查一次 BTB，把 {taken,target} 存进行缓冲 →
#      pc_next = lb_tk[fw] ? lb_tgt[fw] : pc+4（只有一个 4:1 mux + 加法，BTB 完全离开 pc 环）；
#   3) 填行：从被请求的字开始顺序填 4 个字（1 字/拍），关键宇优先 → 重定向后延迟不变；
#   4) 循环里的回边目标行通常还在行缓冲里 → 重定向后 0 拍就能出指令。
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) BTB 索引改成“填充地址” ----------------
rep("""    wire [6:0]  btb_idx = pc[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:9]);""",
    """    // BTB 只在“填充回填”那一刻查，且必须用在途请求的地址（不是正在发的下一个字）
    wire [31:0] fl_pc  = {fl_tag, fl_w, 2'b00};
    wire [31:0] fl_pcw = {fl_tagw, fl_ww, 2'b00};
    wire [6:0]  btb_idx = fl_pcw[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == fl_pcw[31:9]);""",
    "btb idx")

# ---------------- 2) 行缓冲声明 ----------------
rep("""    // ---------------- fetch queue ----------------
    reg [31:0] q_inst [0:7];""",
    """    // ---------------- 取指行缓冲（4 字/行，行内带预测信息） ----------------
    reg [31:0] lb_data [0:3];
    reg [31:0] lb_tgt  [0:3];
    reg        lb_tk   [0:3];
    reg  [3:0] lb_rdy;
    reg [27:0] lb_tag;
    reg        lb_valid;
    reg        fl_busy;        // 正在填行（还有字没发请求）
    reg [27:0] fl_tag;         // 正在填的行号
    reg  [1:0] fl_w;           // 下一个要发请求的字
    reg  [1:0] fl_cnt;         // 已发请求个数
    reg        fl_pend;        // 有一个响应在途
    reg [27:0] fl_tagw;        // 在途请求的行号
    reg  [1:0] fl_ww;          // 在途请求的字号
    integer    lbi;

    // ---------------- fetch queue ----------------
    reg [31:0] q_inst [0:7];""", "lb decls")

# ---------------- 3) 取指组合逻辑 ----------------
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
    wire        lb_hit  = lb_valid && (lb_tag == pc[31:4]);
    wire        lb_ok   = lb_hit && lb_rdy[fw];
    wire        q_space = (q_cnt <= 4'd6);
    wire        fetch_go= lb_ok && q_space && !flush_reg;
    wire        need_fill = !lb_ok && !fl_busy && !flush_reg;
    wire [31:0] pc_next = lb_tk[fw] ? lb_tgt[fw] : (pc + 32'd4);

    wire [3:0] q_next = {1'b0, q_cnt} + (fetch_go ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);
    assign ibus_rsp_ready = !flush_reg;
    always @* begin
        ibus_req_valid  = !rst && !flush_reg && (fl_busy || need_fill);
        ibus_req_addr   = fl_busy ? fl_pc : {pc[31:4], fw, 2'b00};
        ibus1_req_valid = 1'b0;
        ibus1_req_addr  = 32'b0;
    end
    assign ibus1_rsp_ready = 1'b0;""", "fetch comb")

# ---------------- 4) 顺序块：取指 + 填行 ----------------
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
            end else begin
                // ---- 取指行缓冲填充（响应回填行缓冲，BTB 查询在这里做） ----
                if (fl_pend) begin
                    lb_data[fl_ww] <= (fl_pcw >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    lb_rdy [fl_ww] <= 1'b1;
                    lb_tk  [fl_ww] <= btb_pred_taken;
                    lb_tgt [fl_ww] <= btb_pred_target;
                end
                fl_pend <= ibus_req_valid && ibus_req_ready;
                if (ibus_req_valid && ibus_req_ready) begin
                    fl_tagw <= fl_busy ? fl_tag : pc[31:4];
                    fl_ww   <= fl_busy ? fl_w   : fw;
                end
                if (need_fill) begin
                    // 开始填新行：从被请求的字开始，填满 4 个字
                    fl_busy  <= 1'b1;
                    fl_tag   <= pc[31:4];
                    fl_w     <= fw;
                    fl_cnt   <= 2'd0;
                    lb_tag   <= pc[31:4];
                    lb_valid <= 1'b1;
                    lb_rdy   <= 4'b0000;
                end else if (fl_busy && ibus_req_valid && ibus_req_ready) begin
                    fl_w   <= fl_w + 2'd1;
                    fl_cnt <= fl_cnt + 2'd1;
                    if (fl_cnt == 2'd3) fl_busy <= 1'b0;
                end

                // ---- 取指：行缓冲命中就出队（1 条/拍） ----
                if (fetch_go) begin
                    q_inst[q_tail] <= lb_data[fw];
                    q_pc[q_tail]   <= pc;
                    q_ptk[q_tail]  <= lb_tk[fw];
                    q_ptgt[q_tail] <= lb_tgt[fw];
                    q_tail <= q_tail + 2'd1;
                    pc     <= pc_next;
                end
                if (!mem_stall) begin""", "fetch seq (part 1)")

# mem_stall 分支也要把 fetch_go 记进 q_cnt
rep("""                q_cnt <= q_next;
                end else begin
                    q_cnt <= q_cnt + (rsp_expect ? 4'd1 : 4'd0);
                end""",
    """                q_cnt <= q_next;
                end else begin
                    q_cnt <= q_next;
                end""", "mem_stall q_cnt")

# ---------------- 5) 复位：行缓冲无效 + flush 中止填充 ----------------
rep("""            if (flush_reg) begin
                q_cnt <= 4'd0; q_head <= 3'd0; q_tail <= 3'd0; rsp_expect <= 1'b0;
                d_valid <= 1'b0;
            end else begin""",
    """            if (flush_reg) begin
                q_cnt <= 4'd0; q_head <= 3'd0; q_tail <= 3'd0; rsp_expect <= 1'b0;
                d_valid <= 1'b0;
                // flush 会丢掉在途的取指响应（SoC 的 i_phase 被 branch_taken 清掉），
                // 所以必须中止填充并让该行失效，否则会缺字/死等
                fl_busy <= 1'b0; fl_pend <= 1'b0; lb_valid <= 1'b0;
            end else begin""", "flush abort")
rep("            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;",
    "            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;\n"
    "            lb_valid<=0; lb_tag<=0; lb_rdy<=0; lb_tk[0]<=0; lb_tk[1]<=0; lb_tk[2]<=0; lb_tk[3]<=0;\n"
    "            lb_tgt[0]<=0; lb_tgt[1]<=0; lb_tgt[2]<=0; lb_tgt[3]<=0;\n"
    "            lb_data[0]<=0; lb_data[1]<=0; lb_data[2]<=0; lb_data[3]<=0;\n"
    "            fl_busy<=0; fl_tag<=0; fl_w<=0; fl_cnt<=0; fl_pend<=0; fl_tagw<=0; fl_ww<=0;", "reset lb")

open(dst, "w").write(s)
print("fetch line buffer ->", dst)
