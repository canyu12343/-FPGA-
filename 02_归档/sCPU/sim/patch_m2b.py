import sys
p = "/root/q7/vsrc/cpu_m2.v"
s = open(p).read()
old = "        redirect_r <= redirect && !flush_young;"
new = "        redirect_r <= redirect && !redirect_r;"
assert old in s, "pattern not found"
open(p, "w").write(s.replace(old, new, 1))
print("patched redirect_r gating to !redirect_r")
