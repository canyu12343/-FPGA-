#!/usr/bin/env python3
# 队列 bank 拆分 + 合并写口（硬件必需，v7 修正版）
#
# 背景：PDS 综合报
#   W: Sdm-2010: Not support multi-write simultaneously for RAM q_inst/q_pc/q_ptgt/q_ptk
# 2 宽取指每拍要往队列写 2 条（q_tail、q_tail+1）。FPGA 的 RAM 不支持同拍双写，
# 硬件上会丢写 → 指令流错乱。Verilator 无此限制，所以仿真一直通过、上板就死。
#
# 做法（两级保险）：
#  1) 每个队列数组按索引最低位拆成 bank0（偶地址）/bank1（奇地址）：
#     q_tail 与 q_tail+1 必分属两个 bank，q_head 与 q_head+1 也是 → 每 bank 每拍最多 1 读 1 写；
#  2) 写口合并：两个槽的数据/索引先用 wire 选好，每个 bank **只有一条**赋值语句
#     （否则综合器把 if/else 两个分支也当成"多写"而继续报警）。
# 纯结构等价，仿真结果必须与 v6 逐拍一致。
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) 声明 + 读函数 + 合并后的写口 wire ----------------
rep("""    reg [31:0] q_inst [0:7];
    reg [31:0] q_pc   [0:7];
    reg [31:0] q_ptgt [0:7];
    reg        q_ptk  [0:7];""",
    """    // 队列按索引最低位拆 2 个 bank：保证每拍每 bank 最多 1 读 1 写（FPGA RAM 限制）
    reg [31:0] q_inst0 [0:3];
    reg [31:0] q_inst1 [0:3];
    reg [31:0] q_pc0   [0:3];
    reg [31:0] q_pc1   [0:3];
    reg [31:0] q_ptgt0 [0:3];
    reg [31:0] q_ptgt1 [0:3];
    reg        q_ptk0  [0:3];
    reg        q_ptk1  [0:3];

    function [31:0] qi_rd;   input [2:0] a; begin qi_rd   = a[0] ? q_inst1[a[2:1]] : q_inst0[a[2:1]]; end endfunction
    function [31:0] qpc_rd;  input [2:0] a; begin qpc_rd  = a[0] ? q_pc1  [a[2:1]] : q_pc0  [a[2:1]]; end endfunction
    function [31:0] qpt_rd;  input [2:0] a; begin qpt_rd  = a[0] ? q_ptgt1[a[2:1]] : q_ptgt0[a[2:1]]; end endfunction
    function        qpk_rd;  input [2:0] a; begin qpk_rd  = a[0] ? q_ptk1 [a[2:1]] : q_ptk0 [a[2:1]]; end endfunction""",
    "queue banks")

# 写口 wire 必须在 q_tail / rsp_expect / req_* 声明之后，否则综合器报 used before declaration
rep("    reg [31:0] req_pc1_r, req_ptgt1_r;",
    """    reg [31:0] req_pc1_r, req_ptgt1_r;

    // 队列写口：两个槽合并，每个 bank 每拍只有一次写（FPGA RAM 不支持同拍双写）
    wire [2:0] q_tail1 = q_tail + 3'd1;
    wire        q_w0b0 = rsp_expect && !q_tail[0];                // 槽0 写 bank0
    wire        q_w1b0 = rsp_expect && req_grp2 &&  q_tail[0];    // 槽1 写 bank0
    wire        q_w0b1 = rsp_expect &&  q_tail[0];                // 槽0 写 bank1
    wire        q_w1b1 = rsp_expect && req_grp2 && !q_tail[0];    // 槽1 写 bank1
    wire [1:0]  q_b0i  = q_w0b0 ? q_tail[2:1] : q_tail1[2:1];
    wire [1:0]  q_b1i  = q_w0b1 ? q_tail[2:1] : q_tail1[2:1];
    wire [31:0] q_iA   = (req_pc_r  >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
    wire [31:0] q_iB   = (req_pc1_r >= 32'h0000_8000) ? 32'h00000013 : ibus1_rsp_rdata;
    wire [31:0] q_b0i_d = q_w0b0 ? q_iA : q_iB;
    wire [31:0] q_b1i_d = q_w0b1 ? q_iA : q_iB;
    wire [31:0] q_b0i_p = q_w0b0 ? req_pc_r   : req_pc1_r;
    wire [31:0] q_b1i_p = q_w0b1 ? req_pc_r   : req_pc1_r;
    wire [31:0] q_b0i_t = q_w0b0 ? req_ptgt_r : req_ptgt1_r;
    wire [31:0] q_b1i_t = q_w0b1 ? req_ptgt_r : req_ptgt1_r;
    wire        q_b0i_k = q_w0b0 ? req_ptk_r  : req_ptk1_r;
    wire        q_b1i_k = q_w0b1 ? req_ptk_r  : req_ptk1_r;""",
    "queue write wires")

# ---------------- 2) 读 ----------------
rep("    wire [31:0] c1_inst  = q_inst[q_head];",
    "    wire [31:0] c1_inst  = qi_rd(q_head);\n"
    "    wire [31:0] c1_pc_dbg = qpc_rd(q_head);   // 仅供仿真 trace", "c1_inst")

rep("                c1e_pc    <= q_pc[q_head];",
    "                c1e_pc    <= qpc_rd(q_head);", "c1e_pc")

rep("""                if (do_pop) begin
                    d_inst <= q_inst[q_head + (dual_ok ? 3'd1 : 3'd0)];
                    d_pc   <= q_pc  [q_head + (dual_ok ? 3'd1 : 3'd0)];
                    d_pred_taken  <= q_ptk [q_head + (dual_ok ? 3'd1 : 3'd0)];
                    d_pred_target <= q_ptgt[q_head + (dual_ok ? 3'd1 : 3'd0)];""",
    """                if (do_pop) begin
                    d_inst <= qi_rd (q_head + (dual_ok ? 3'd1 : 3'd0));
                    d_pc   <= qpc_rd(q_head + (dual_ok ? 3'd1 : 3'd0));
                    d_pred_taken  <= qpk_rd(q_head + (dual_ok ? 3'd1 : 3'd0));
                    d_pred_target <= qpt_rd(q_head + (dual_ok ? 3'd1 : 3'd0));""", "pop read")

# ---------------- 3) 写：每 bank 一条赋值 ----------------
rep("""                if (rsp_expect) begin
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
                end""",
    """                if (q_w0b0 || q_w1b0) begin
                    q_inst0[q_b0i] <= q_b0i_d;
                    q_pc0  [q_b0i] <= q_b0i_p;
                    q_ptk0 [q_b0i] <= q_b0i_k;
                    q_ptgt0[q_b0i] <= q_b0i_t;
                end
                if (q_w0b1 || q_w1b1) begin
                    q_inst1[q_b1i] <= q_b1i_d;
                    q_pc1  [q_b1i] <= q_b1i_p;
                    q_ptk1 [q_b1i] <= q_b1i_k;
                    q_ptgt1[q_b1i] <= q_b1i_t;
                end
                if (rsp_expect) begin
                    q_tail <= q_tail + (req_grp2 ? 3'd2 : 3'd1);
                end""", "enqueue")

open(dst, "w").write(s)
print("queue bank split (merged write ports) ->", dst)
