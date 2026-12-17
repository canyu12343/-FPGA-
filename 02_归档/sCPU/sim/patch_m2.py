import sys
p = "/root/q7/vsrc/cpu_m2.v"
s = open(p).read()
old = """    always @(posedge clk) begin
        redirect_r <= redirect;
        redirect_target_r <= redirect_target;
    end"""
new = """    always @(posedge clk) begin
        // wrong-path instruction in the flush cycle must not redirect again
        redirect_r <= redirect && !flush_young;
        redirect_target_r <= redirect_target;
    end"""
assert old in s, "pattern not found"
open(p, "w").write(s.replace(old, new, 1))
print("patched redirect_r flush priority")
