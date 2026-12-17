p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()
old = """                if (flush_reg || mem_stall || ld_stall)
                    c1e_valid <= 1'b0;
                else
                    c1e_valid <= dual_ok;
                c1e_rd    <= c1_rd;
                c1e_aluop <= c1_aluop;
                c1e_a     <= c1_a;
                c1e_b     <= c1_b;
                c1w_valid <= c1e_valid;
                c1w_rd    <= c1e_rd;
                c1w_data  <= c1_result;"""
new = """                if (flush_reg || mem_stall || ld_stall)
                    c1e_valid <= 1'b0;
                else
                    c1e_valid <= dual_ok;
                c1e_rd    <= c1_rd;
                c1e_aluop <= c1_aluop;
                c1e_a     <= c1_a;
                c1e_b     <= c1_b;
                if (flush_reg || trap || do_mret)
                    c1w_valid <= 1'b0;
                else
                    c1w_valid <= c1e_valid;
                c1w_rd    <= c1e_rd;
                c1w_data  <= c1_result;"""
assert old in s, "c1w flush"
s = s.replace(old, new, 1)
open(p, "w").write(s)
print("c1w flush gating added")
