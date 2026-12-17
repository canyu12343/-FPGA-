p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

# 1) remove the dedicated trap/mret advance branch
old = """            end else if (trap || do_mret) begin
                e1_valid <= 1'b0;
                de_valid <= 1'b0;
            end else if (1'b0) begin"""
new = """            end else if (1'b0) begin"""
assert old in s, "trap branch"
s = s.replace(old, new, 1)

# 2) gate the valid bits in the normal advance instead of using a whole branch
old = """                // normal advance
                em_valid <= e1_valid;
                em_alu   <= ex_wb_value;"""
new = """                // normal advance
                em_valid <= e1_valid && !trap && !do_mret;
                em_alu   <= ex_wb_value;"""
assert old in s, "em_valid"
s = s.replace(old, new, 1)

old = """                e1_valid <= de_valid;
                e1_a     <= de_rs1_fwd;"""
new = """                e1_valid <= de_valid && !trap && !do_mret;
                e1_a     <= de_rs1_fwd;"""
assert old in s, "e1_valid"
s = s.replace(old, new, 1)

old = """                de_valid <= d_valid;
                de_pc    <= d_pc;"""
new = """                de_valid <= d_valid && !trap && !do_mret;
                de_pc    <= d_pc;"""
assert old in s, "de_valid"
s = s.replace(old, new, 1)

# 3) ld_stall branch also must not advance the faulting instruction
old = """                if (de_stall) begin
                    // consumer in E1: hold de, bubble into E2
                    e1_valid <= 1'b0;"""
new = """                if (de_stall) begin
                    // consumer in E1: hold de, bubble into E2
                    e1_valid <= 1'b0;"""
assert old in s, "ld_stall"
# (leave ld_stall as is: trap can't coexist with a load hazard consumer in E1)

# 4) CSR write must be suppressed on a trap (e.g. timer irq at a CSR instruction)
old = """    wire csr_wen = e1_valid && e1_is_csr && !redirect_r &&
                   ((e1_csr_op == 3'b001) || (csr_src != 32'b0));"""
new = """    wire csr_wen = e1_valid && e1_is_csr && !redirect_r && !trap &&
                   ((e1_csr_op == 3'b001) || (csr_src != 32'b0));"""
assert old in s, "csr_wen"
s = s.replace(old, new, 1)

open(p, "w").write(s)
print("trap CE restructure applied")
