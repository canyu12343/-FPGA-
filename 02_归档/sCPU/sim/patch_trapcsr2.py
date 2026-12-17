p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

old = """        if (rst) begin
            trap_r <= 1'b0;
            mret_r <= 1'b0;
            trap_target_r <= 32'b0;
        end else begin"""
new = """        if (rst) begin
            trap_r <= 1'b0;
            mret_r <= 1'b0;
            trap_target_r <= 32'b0;
            trap_epc_r <= 32'b0;
            trap_cause_r <= 32'b0;
            trap_tval_r <= 32'b0;
            trap_irq_r <= 1'b0;
        end else begin"""
assert old in s, "trap reset"
s = s.replace(old, new, 1)

old = """
            trap_epc_r<=0; trap_cause_r<=0; trap_tval_r<=0; trap_irq_r<=0;"""
assert old in s, "main reset line"
s = s.replace(old, "", 1)

open(p, "w").write(s)
print("single-driver trap payload fixed")
