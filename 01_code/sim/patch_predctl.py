p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

# 1) queue ctl array + d_ctl
old = """    reg        q_ptk  [0:7];"""
new = """    reg        q_ptk  [0:7];
    reg [1:0]  q_ctl  [0:7];   // {uses_rs1, uses_rs2} pre-decoded at push"""
assert old in s, "q_ctl decl"
s = s.replace(old, new, 1)

old = """    reg [31:0] d_inst, d_pc;"""
new = """    reg [31:0] d_inst, d_pc;
    reg [1:0]  d_ctl;"""
assert old in s, "d_ctl decl"
s = s.replace(old, new, 1)

# 2) pre-decode wires near the queue push
old = """    // ---------------- IF/ID (D input) ----------------"""
new = """    // small pre-decode of the pushed instruction for hazard checks
    wire [31:0] push_inst = (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
    wire [6:0]  push_op   = push_inst[6:0];
    wire [1:0]  push_ctl  = { ~((push_op==7'b0110111) || (push_op==7'b0010111) || (push_op==7'b1101111)),
                              (push_op==7'b0110011) || (push_op==7'b0100011) || (push_op==7'b1100011) };

    // ---------------- IF/ID (D input) ----------------"""
assert old in s, "predecode"
s = s.replace(old, new, 1)

# 3) push/pop the ctl
old = """                if (rsp_expect) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;"""
new = """                if (rsp_expect) begin
                    q_inst[q_tail] <= push_inst;
                    q_ctl[q_tail]  <= push_ctl;
                    q_pc[q_tail]   <= req_pc_r;"""
assert old in s, "push"
s = s.replace(old, new, 1)

old = """                if (do_pop) begin
                    d_inst <= q_inst[q_head];
                    d_pc   <= q_pc[q_head];"""
new = """                if (do_pop) begin
                    d_inst <= q_inst[q_head];
                    d_ctl  <= q_ctl[q_head];
                    d_pc   <= q_pc[q_head];"""
assert old in s, "pop"
s = s.replace(old, new, 1)

# 4) hazards use d_ctl instead of decoding d_inst
old = """    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd)));"""
new = """    wire d_haz  = (de_ld && ((d_ctl[1] && id_rs1==de_rd) || (d_ctl[0] && id_rs2==de_rd))) ||
                  (e1_ld && ((d_ctl[1] && id_rs1==e1_rd) || (d_ctl[0] && id_rs2==e1_rd)));"""
assert old in s, "d_haz"
s = s.replace(old, new, 1)

# 5) de uses flags also from d_ctl
old = """                de_uses_rs1<= id_uses_rs1; de_uses_rs2<= id_uses_rs2;"""
new = """                de_uses_rs1<= d_ctl[1]; de_uses_rs2<= d_ctl[0];"""
assert old in s, "de uses"
s = s.replace(old, new, 1)

# 6) reset d_ctl
old = """            d_valid<=0; d_inst<=0; d_pc<=0; d_pred_taken<=0; d_pred_target<=0;"""
new = """            d_valid<=0; d_inst<=0; d_pc<=0; d_pred_taken<=0; d_pred_target<=0; d_ctl<=0;"""
assert old in s, "reset"
s = s.replace(old, new, 1)

open(p, "w").write(s)
print("uses-rs predecode into queue applied")
