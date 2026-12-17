import io, re
p = "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_rv32im.py"
s = io.open(p, encoding="utf-8").read()

block = '''
# ---------------- 10) carry divider operands into M1 ----------------
rep("""    reg        em_reg_we, em_mem_we, em_mem_ren;
    reg        em_div;""",
    """    reg        em_reg_we, em_mem_we, em_mem_ren;
    reg        em_div;
    reg [31:0] em_a, em_b;          // divider operands carried into M1
    reg [4:0]  em_aluop;""", "em operands decl")

# every pipeline advance that writes em_alu must carry the operands too
OLD_EM = "                em_alu   <= ex_wb_value;"
NEW_EM = ("                em_alu   <= ex_wb_value;\\n"
          "                em_a     <= e1_a;\\n"
          "                em_b     <= e1_b;\\n"
          "                em_aluop <= e1_aluop;")
assert s.count(OLD_EM) == 3, s.count(OLD_EM)
s = s.replace(OLD_EM, NEW_EM)

# divider start: use the EM-stage operands / aluop
for _a, _b in [
    ("div_q    <= div_uns ? e1_a : (e1_a[31] ? (~e1_a + 32'd1) : e1_a);",
     "div_q    <= div_uns ? em_a : (em_a[31] ? (~em_a + 32'd1) : em_a);"),
    ("div_d    <= div_uns ? e1_b : (e1_b[31] ? (~e1_b + 32'd1) : e1_b);",
     "div_d    <= div_uns ? em_b : (em_b[31] ? (~em_b + 32'd1) : em_b);"),
    ("div_is_rem <= (e1_aluop == ALU_REM) || (e1_aluop == ALU_REMU);",
     "div_is_rem <= (em_aluop == ALU_REM) || (em_aluop == ALU_REMU);"),
    ("div_uns    <= (e1_aluop == ALU_DIVU) || (e1_aluop == ALU_REMU);",
     "div_uns    <= (em_aluop == ALU_DIVU) || (em_aluop == ALU_REMU);"),
    ("div_sqn    <= e1_a[31] ^ e1_b[31];", "div_sqn    <= em_a[31] ^ em_b[31];"),
    ("div_sqr    <= e1_a[31];", "div_sqr    <= em_a[31];"),
    ("div_zero   <= (e1_b == 32'b0);", "div_zero   <= (em_b == 32'b0);"),
    ("div_ovf    <= (e1_a == 32'h80000000) && (e1_b == 32'hFFFFFFFF);",
     "div_ovf    <= (em_a == 32'h80000000) && (em_b == 32'hFFFFFFFF);"),
    ("div_a0     <= e1_a;", "div_a0     <= em_a;"),
]:
    assert _a in s, _a
    s = s.replace(_a, _b)

# reset the new regs
_a = "            div_is_rem<=0; div_uns<=0; div_sqn<=0; div_sqr<=0; div_zero<=0; div_ovf<=0; div_a0<=0;"
assert _a in s
s = s.replace(_a, _a + "\\n            em_a<=0; em_b<=0; em_aluop<=0;", 1)

'''

marker = 'open(dst, "w").write(s)'
assert s.count(marker) == 1
s = s.replace(marker, block + "\n" + marker, 1)
io.open(p, "w", encoding="utf-8").write(s)
print("inserted block 10 before the write")
