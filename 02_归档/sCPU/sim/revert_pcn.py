p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

# revert request pc update
old = """                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc   <= pc_n;
                    pc_n <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end"""
new = """                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end"""
assert old in s, "request update"
s = s.replace(old, new, 1)

old = """            if (trap_r) begin
                pc   <= trap_target_r;
                pc_n <= trap_target_r + 32'd4;
            end else if (mret_r) begin
                pc   <= csr_mepc;
                pc_n <= csr_mepc + 32'd4;
            end else if (redirect_r) begin
                pc   <= redirect_target_r;
                pc_n <= redirect_target_r + 32'd4;
            end"""
new = """            if (trap_r) pc <= trap_target_r;
            else if (mret_r) pc <= csr_mepc;
            else if (redirect_r) pc <= redirect_target_r;"""
assert old in s, "priority"
s = s.replace(old, new, 1)

old = "    reg [31:0] pc;\n    reg [31:0] pc_n;   // next fetch address (computed from the current pc's BTB lookup)"
new = "    reg [31:0] pc;"
assert old in s, "decl"
s = s.replace(old, new, 1)

old = "            pc <= 32'b0;\n            pc_n <= 32'd4;"
new = "            pc <= 32'b0;"
assert old in s, "reset"
s = s.replace(old, new, 1)

open(p, "w").write(s)
print("two-stage fetch reverted")
