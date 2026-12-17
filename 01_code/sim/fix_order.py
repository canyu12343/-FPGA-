import io
p = "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_rv32im.py"
s = io.open(p, encoding="utf-8").read()
head, tail = s.split('open(dst, "w").write(s)', 1)
# tail = '\nprint("RV32IM ->", dst)\n\n# ---- 9) ... rep(...)\n'
assert "legal M" in tail, tail[-400:]
body = tail.replace('print("RV32IM ->", dst)', "")
s2 = head + body + '\nopen(dst, "w").write(s)\nprint("RV32IM ->", dst)\n'
# make sure only one write remains
assert s2.count('open(dst, "w").write(s)') == 1
io.open(p, "w", encoding="utf-8").write(s2)
print("reordered ok")
print(s2[-700:])
