#!/usr/bin/env python3
# s8: fetch line buffer v2 -- double buffered (2x4 words) + prefetch, BTB off the pc loop
#
# v1 timing result (measured): setup -0.062 -> +0.345ns (Fmax 111.5 -> 115.9MHz),
# pc loop is no longer critical. v1 was 1.67x slower because the fill blocked fetch.
#
# v2: two 4-word buffers, consumer picks whichever matches the tag (swap cur on line change),
# fill is pipelined (1 request/cycle, write back next cycle using the recorded in-flight
# address fl_tagw/fl_ww/fl_bufw), and the next fetch line is prefetched into the other
# buffer as soon as the current line is complete:
#     next = first taken word in the line ? its target : line_base + 16
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) BTB index = in-flight fill request address ----------------
rep("""    wire [6:0]  btb_idx = pc[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:9]);""",
    """    // BTB is only consulted when a fill response comes back (off the fetch critical path)
    wire [31:0] fl_pcw = {fl_tagw, fl_ww, 2'b00};
    wire [6:0]  btb_idx = fl_pcw[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == fl_pcw[31:9]);""",
    "btb idx")

# ---------------- 2) declarations ----------------
rep("""    // ---------------- fetch queue ----------------
    reg [31:0] q_inst [0:7];""",
    """    // ---------------- fetch line buffer v2: 2 x 4 words + prefetch ----------------
    reg [31:0] lb_data [0:7];      // index = {buf, word}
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

# ---------------- 3) combinational ----------------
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
    wire [11:0] lt      = pc[15:4];
    wire        cm      = lb_valid[cur]  && (lb_tag[cur][11:0]  == lt);
    wire        om      = lb_valid[~cur] && (lb_tag[~cur][11:0] == lt);
    wire        use_o   = !cm && om;
    wire [2:0]  ix      = {use_o ? ~cur : cur, fw};
    wire        lb_ok   = (cm || om) && lb_rdy[ix];
    wire        q_space = (q_cnt <= 4'd6);
    wire        fetch_go= lb_ok && q_space && !flush_reg;
    wire        need_ln = !(cm || om);
    wire [31:0] pc_next = lb_tk[ix] ? lb_tgt[ix] : (pc + 32'd4);

    wire [2:0]  i0 = {cur, 2'd0}, i1 = {cur, 2'd1}, i2 = {cur, 2'd2}, i3 = {cur, 2'd3};
    wire        cur_ok4 = lb_valid[cur] & lb_rdy[i0] & lb_rdy[i1] & lb_rdy[i2] & lb_rdy[i3];
    wire        c_ftk = lb_tk[i0] | lb_tk[i1] | lb_tk[i2] | lb_tk[i3];
    wire [2:0]  c_ftw = lb_tk[i0] ? i0 : lb_tk[i1] ? i1 : lb_tk[i2] ? i2 : i3;
    wire [31:0] c_nxt = c_ftk ? lb_tgt[c_ftw] : ({lb_tag[cur], 4'b0} + 32'd16);
    wire [27:0] pf_tag = c_nxt[31:4];
    wire        pf_need = cur_ok4 && !(lb_valid[~cur] && (lb_tag[~cur][11:0] == pf_tag[15:4]))
                        && (pf_tag[15:4] != lb_tag[cur][11:0]);

    wire [3:0] q_next = {1'b0, q_cnt} + (fetch_go ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);
    assign ibus_rsp_ready = !flush_reg;

    // NOTE: the in-flight write-back below is textually AFTER the fill control, so a
    // response can never be clobbered by a same-cycle fill start -> no need to gate
    // the start on fl_vld (that gate cost one cycle per line).
    wire        need_ln_s = need_ln;
    wire        pf_need_s = pf_need;
    wire [31:0] fl_pc = {fl_tag, fl_w, 2'b00};
    wire [31:0] st_pc = need_ln_s ? {pc[31:4], fw, 2'b00} : {pf_tag, 2'd0, 2'b00};
    always @* begin
        ibus_req_valid  = !rst && !flush_reg && (fl_busy || need_ln_s || pf_need_s);
        ibus_req_addr   = fl_busy ? fl_pc : st_pc;
        ibus1_req_valid = 1'b0;
        ibus1_req_addr  = 32'b0;
    end
    assign ibus1_rsp_ready = 1'b0;""", "fetch comb")

# ---------------- 4) sequential ----------------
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
                // ---- fill control (before the response write, see note above) ----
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
                // ---- write back the in-flight fill request (BTB lookup uses its address) ----
                if (fl_vld) begin
                    lb_data[{fl_bufw, fl_ww}] <= (fl_pcw >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    lb_rdy [{fl_bufw, fl_ww}] <= 1'b1;
                    lb_tk  [{fl_bufw, fl_ww}] <= btb_pred_taken;
                    lb_tgt [{fl_bufw, fl_ww}] <= btb_pred_target;
                end
                fl_vld <= ibus_req_valid && ibus_req_ready;
                if (ibus_req_valid && ibus_req_ready) begin
                    fl_tagw <= fl_busy ? fl_tag : (need_ln_s ? pc[31:4] : pf_tag);
                    fl_ww   <= fl_busy ? fl_w   : (need_ln_s ? fw : 2'd0);
                    fl_bufw <= fl_busy ? fl_buf : ~cur;
                end

                // ---- fetch: line buffer hit -> enqueue (NOT gated by mem_stall) ----
                if (fetch_go) begin
                    q_inst[q_tail] <= lb_data[ix];
                    q_pc[q_tail]   <= pc;
                    q_ptk[q_tail]  <= lb_tk[ix];
                    q_ptgt[q_tail] <= lb_tgt[ix];
                    q_tail <= q_tail + 2'd1;
                    pc     <= pc_next;
                    if (use_o) cur <= ~cur;
                end
                if (!mem_stall) begin""", "fetch seq")

# ---------------- 5) reset ----------------
rep("            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;",
    "            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;\n"
    "            lb_valid<=0; cur<=0; lb_tag[0]<=0; lb_tag[1]<=0;\n"
    "            for (lbi=0;lbi<8;lbi=lbi+1) begin lb_rdy[lbi]<=0; lb_tk[lbi]<=0; lb_tgt[lbi]<=0; lb_data[lbi]<=0; end\n"
    "            fl_busy<=0; fl_vld<=0; fl_buf<=0; fl_tag<=0; fl_w<=0; fl_cnt<=0; fl_tagw<=0; fl_ww<=0; fl_bufw<=0;",
    "reset lb")

# ---------------- 6) mem_stall branch q_cnt ----------------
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
