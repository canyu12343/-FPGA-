import io
p = "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_rv32im.py"
s = io.open(p, encoding="utf-8").read()

# 1) declare combinational start values next to the other divider wires
a = "    wire [31:0] div_final = div_zero ? (div_is_rem ? div_a0 : 32'hFFFFFFFF) :"
b = """    // start values must be combinational: div_uns/div_is_rem are registers and would
    // still hold the PREVIOUS divide's flags at the start cycle (NBA read-before-write).
    wire        st_uns = (em_aluop == ALU_DIVU) || (em_aluop == ALU_REMU);
    wire        st_rem = (em_aluop == ALU_REM)  || (em_aluop == ALU_REMU);
    wire [31:0] st_a = st_uns ? em_a : (em_a[31] ? (~em_a + 32'd1) : em_a);
    wire [31:0] st_b = st_uns ? em_b : (em_b[31] ? (~em_b + 32'd1) : em_b);
    wire [31:0] div_final = div_zero ? (div_is_rem ? div_a0 : 32'hFFFFFFFF) :"""
assert a in s
s = s.replace(a, b, 1)

# 2) use them when starting a divide
for _a, _b in [
    ("div_q    <= div_uns ? em_a : (em_a[31] ? (~em_a + 32'd1) : em_a);", "div_q    <= st_a;"),
    ("div_d    <= div_uns ? em_b : (em_b[31] ? (~em_b + 32'd1) : em_b);", "div_d    <= st_b;"),
    ("div_is_rem <= (em_aluop == ALU_REM) || (em_aluop == ALU_REMU);", "div_is_rem <= st_rem;"),
    ("div_uns    <= (em_aluop == ALU_DIVU) || (em_aluop == ALU_REMU);", "div_uns    <= st_uns;"),
]:
    assert _a in s, _a
    s = s.replace(_a, _b)

io.open(p, "w", encoding="utf-8").write(s)
print("divider start values made combinational")
