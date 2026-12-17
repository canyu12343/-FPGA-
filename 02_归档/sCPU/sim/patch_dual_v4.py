p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    s = s.replace(old, new, 1)

# lane0 E1 forwarding must see lane1's result (c1w), younger than EM/WB
rep("""        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs1)) ? em_alu :""",
    """        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :
        (c1w_valid && (c1w_rd==de_rs1)) ? c1w_data :
        (em_can_fwd && (em_rd==de_rs1)) ? em_alu :""", "de_rs1 c1w")
rep("""        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs2)) ? em_alu :""",
    """        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :
        (c1w_valid && (c1w_rd==de_rs2)) ? c1w_data :
        (em_can_fwd && (em_rd==de_rs2)) ? em_alu :""", "de_rs2 c1w")

# D-stage read bypass
rep("""    wire [31:0] id_rs1_val = (id_rs1==0) ? 32'b0 :
                            (mw_can_fwd && (mw_rd==id_rs1)) ? wb_data : regs[id_rs1];""",
    """    wire [31:0] id_rs1_val = (id_rs1==0) ? 32'b0 :
                            (c1w_valid && (c1w_rd==id_rs1)) ? c1w_data :
                            (mw_can_fwd && (mw_rd==id_rs1)) ? wb_data : regs[id_rs1];""", "id_rs1 c1w")
rep("""    wire [31:0] id_rs2_val = (id_rs2==0) ? 32'b0 :
                            (mw_can_fwd && (mw_rd==id_rs2)) ? wb_data : regs[id_rs2];""",
    """    wire [31:0] id_rs2_val = (id_rs2==0) ? 32'b0 :
                            (c1w_valid && (c1w_rd==id_rs2)) ? c1w_data :
                            (mw_can_fwd && (mw_rd==id_rs2)) ? wb_data : regs[id_rs2];""", "id_rs2 c1w")

open(p, "w").write(s)
print("c1w forwarding added")
