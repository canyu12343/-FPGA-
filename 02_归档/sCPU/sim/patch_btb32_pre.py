p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    s = s.replace(old, new, 1)

# ---- BTB 32 entries: index pc[6:2], tag pc[31:7] ----
rep("    reg        btb_valid [0:127];", "    reg        btb_valid [0:31];", "valid")
rep("    reg [22:0] btb_tag   [0:127];", "    reg [24:0] btb_tag   [0:31];", "tag")
rep("    reg [31:0] btb_target[0:127];", "    reg [31:0] btb_target[0:31];", "target")
rep("    reg [1:0]  btb_cnt   [0:127];", "    reg [1:0]  btb_cnt   [0:31];", "cnt")
rep("    reg        btb_ret   [0:127];", "    reg        btb_ret   [0:31];", "ret")
rep("    wire [6:0]  btb_idx = pc[8:2];", "    wire [4:0]  btb_idx = pc[6:2];", "idx")
rep("    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:9]);",
    "    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:7]);", "hit")

# staged update index/tag widths
rep("    reg [6:0]  bt_upd_idx;", "    reg [4:0]  bt_upd_idx;", "upd idx")
rep("    reg [22:0] bt_upd_tag;", "    reg [24:0] bt_upd_tag;", "upd tag")
rep("            bt_upd_idx  <= e1_pc[8:2];", "            bt_upd_idx  <= e1_pc[6:2];", "upd idx assign")
rep("            bt_upd_tag  <= e1_pc[31:9];", "            bt_upd_tag  <= e1_pc[31:7];", "upd tag assign")

# ---- uses_rs pre-decode into the queue (same as the earlier experiment) ----
rep("""    reg        q_ptk  [0:7];""",
    """    reg        q_ptk  [0:7];
    reg [1:0]  q_ctl  [0:7];""", "q_ctl")
rep("    reg [31:0] d_inst, d_pc;", "    reg [31:0] d_inst, d_pc;\n    reg [1:0]  d_ctl;", "d_ctl")
rep("""    // ---------------- IF/ID (D input) ----------------""",
    """    wire [31:0] push_inst = (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
    wire [6:0]  push_op   = push_inst[6:0];
    wire [1:0]  push_ctl  = { ~((push_op==7'b0110111) || (push_op==7'b0010111) || (push_op==7'b1101111)),
                              (push_op==7'b0110011) || (push_op==7'b0100011) || (push_op==7'b1100011) };

    // ---------------- IF/ID (D input) ----------------""", "predecode")
rep("""                if (rsp_expect) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;""",
    """                if (rsp_expect) begin
                    q_inst[q_tail] <= push_inst;
                    q_ctl[q_tail]  <= push_ctl;
                    q_pc[q_tail]   <= req_pc_r;""", "push")
rep("""                if (do_pop) begin
                    d_inst <= q_inst[q_head];
                    d_pc   <= q_pc[q_head];""",
    """                if (do_pop) begin
                    d_inst <= q_inst[q_head];
                    d_ctl  <= q_ctl[q_head];
                    d_pc   <= q_pc[q_head];""", "pop")
rep("""    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd)));""",
    """    wire d_haz  = (de_ld && ((d_ctl[1] && id_rs1==de_rd) || (d_ctl[0] && id_rs2==de_rd))) ||
                  (e1_ld && ((d_ctl[1] && id_rs1==e1_rd) || (d_ctl[0] && id_rs2==e1_rd)));""", "d_haz")
rep("                de_uses_rs1<= id_uses_rs1; de_uses_rs2<= id_uses_rs2;",
    "                de_uses_rs1<= d_ctl[1]; de_uses_rs2<= d_ctl[0];", "de uses")
rep("            d_valid<=0; d_inst<=0; d_pc<=0; d_pred_taken<=0; d_pred_target<=0;",
    "            d_valid<=0; d_inst<=0; d_pc<=0; d_pred_taken<=0; d_pred_target<=0; d_ctl<=0;", "reset")

open(p, "w").write(s)
print("BTB32 + predecode applied")
