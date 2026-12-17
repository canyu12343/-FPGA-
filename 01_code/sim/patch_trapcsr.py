p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

# 1) declare the registered trap payload
old = """    reg        bt_upd_en, bt_upd_tk, bt_upd_ret, bt_upd_push, bt_upd_pop;"""
new = """    reg [31:0] trap_epc_r, trap_cause_r, trap_tval_r;
    reg        trap_irq_r;
    reg        bt_upd_en, bt_upd_tk, bt_upd_ret, bt_upd_push, bt_upd_pop;"""
assert old in s, "decl"
s = s.replace(old, new, 1)

# 2) capture at the trap cycle
old = """            trap_r <= trap && !trap_r;
            trap_target_r <= trap_vector;"""
new = """            trap_r <= trap && !trap_r;
            trap_target_r <= trap_vector;
            trap_epc_r   <= e1_pc;
            trap_cause_r <= trap_cause;
            trap_tval_r  <= trap_tval;
            trap_irq_r   <= irq_taken;"""
assert old in s, "capture"
s = s.replace(old, new, 1)

# 3) move the trap CSR updates to the registered cycle
old = """            if (trap) begin
                csr_mepc   <= e1_pc;
                csr_mcause <= trap_cause;
                csr_mtval  <= trap_tval;
                csr_mstatus[7] <= csr_mstatus[3];
                csr_mstatus[3] <= 1'b0;
            end"""
new = """            if (trap_r) begin
                csr_mepc   <= trap_epc_r;
                csr_mcause <= trap_cause_r;
                csr_mtval  <= trap_tval_r;
                csr_mstatus[7] <= csr_mstatus[3];
                csr_mstatus[3] <= 1'b0;
            end"""
assert old in s, "csr update"
s = s.replace(old, new, 1)

# 4) reset
old = "            bt_upd_en<=0; bt_upd_tk<=0; bt_upd_ret<=0; bt_upd_push<=0; bt_upd_pop<=0; bt_upd_idx<=0; bt_upd_tag<=0; bt_upd_tgt<=0; bt_upd_link<=0;"
new = "            bt_upd_en<=0; bt_upd_tk<=0; bt_upd_ret<=0; bt_upd_push<=0; bt_upd_pop<=0; bt_upd_idx<=0; bt_upd_tag<=0; bt_upd_tgt<=0; bt_upd_link<=0;\n            trap_epc_r<=0; trap_cause_r<=0; trap_tval_r<=0; trap_irq_r<=0;"
assert old in s, "reset"
s = s.replace(old, new, 1)

open(p, "w").write(s)
print("trap CSR updates registered")
