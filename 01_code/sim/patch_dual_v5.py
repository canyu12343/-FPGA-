p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()
old = """                if (flush_reg || mem_stall || ld_stall) begin
                    c1e_valid <= 1'b0;
                    c1x_valid <= 1'b0;
                    c1w_valid <= 1'b0;
                end else begin
                    c1e_valid <= dual_ok;
                    c1x_valid <= c1e_valid;
                    c1w_valid <= c1x_valid;
                end"""
new = """                if (flush_reg) begin
                    c1e_valid <= 1'b0;
                    c1x_valid <= 1'b0;
                    c1w_valid <= 1'b0;
                end else begin
                    // stalls freeze issue only; in-flight lane1 results keep flowing
                    c1e_valid <= (mem_stall || ld_stall) ? 1'b0 : dual_ok;
                    c1x_valid <= c1e_valid;
                    c1w_valid <= c1x_valid;
                end"""
assert old in s, "c1 stall fix"
s = s.replace(old, new, 1)
open(p, "w").write(s)
print("lane1 stall fix applied")
