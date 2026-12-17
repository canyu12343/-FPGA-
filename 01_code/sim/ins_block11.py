import io
p = "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_rv32im.py"
s = io.open(p, encoding="utf-8").read()

block = '''
# ---------------- 11) div/rem behave like a load for hazard purposes ----------------
rep("""    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && !ld_rsp && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));
    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd)));""",
    """    // a divide keeps its destination busy while it runs, exactly like a load
    wire e1_dv = e1_valid && e1_div;
    wire em_dv = em_valid && em_div;
    wire de_dv = de_valid && de_div;
    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && !ld_rsp && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd))) ||
                  (e1_dv && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_dv && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));
    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd))) ||
                  (de_dv && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_dv && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd)));""",
    "div hazards")

'''

marker = 'open(dst, "w").write(s)'
assert s.count(marker) == 1
s = s.replace(marker, block + marker, 1)
io.open(p, "w", encoding="utf-8").write(s)
print("inserted block 11")
